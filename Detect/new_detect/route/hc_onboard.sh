#!/usr/bin/env bash
# =============================================================================
# hc_onboard.sh — 花創（或任何新場地）錄完圖之後，一行打通：
#
#   .stcm → keyframe → plan_*.csv（含驗證＋離線循跡模擬）
#         → 沿路線的避障離線模擬（每段在中點放一個障礙物）
#         → register_leg（先 dry-run）→ 重啟 bridge/agent → 確認 bridge 起來
#
#   在車上跑：
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh              # 預設 HC_MAIN_SIDE HC_SIDE_MAIN
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh --check-only # 只抽 plan、跑驗證，不登錄
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh --replace    # 重新示教後覆寫舊的 checksum
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh HC_MAIN_SIDE # 只做一段
#
# 任何一步沒過就停，不會登錄驗證失敗的路線。
# 不會打開任何安全開關（資料庫簽核、route_validation_enabled、capabilityEnabled），
# 登錄後車子仍然不會自己動 —— 那三道刻意留給人決定。
# 後台地圖模式會自動出現新路段（/api/map/site 每次重讀），不用重啟後台。
# =============================================================================
set -u
ROOT="$HOME/Go_by_my_self"
ROUTE_DIR="$ROOT/Detect/new_detect/route"
AVOID_DIR="$ROOT/Detect/new_detect/avoid"
RI="$ROOT/robot_integration"
MAPS="${MAPS:-$HOME/maps}"
KF="${KF:-$HOME/kf}"
OUT="${OUT:-$ROUTE_DIR}"        # routes_<leg>/ 產生在哪（測試用；登錄只認 ROUTE_DIR）

REGISTER=1
REPLACE=""
LEGS=()
for a in "$@"; do
    case "$a" in
        --check-only) REGISTER=0 ;;
        --replace)    REPLACE="--replace" ;;
        -h|--help)    sed -n 2,20p "$0"; exit 0 ;;
        -*)           echo "不認得的參數 $a" >&2; exit 2 ;;
        *)            LEGS+=("$a") ;;
    esac
done
[ ${#LEGS[@]} -eq 0 ] && LEGS=(HC_MAIN_SIDE HC_SIDE_MAIN)

ok()   { printf '  \033[1;32m✓\033[0m %s\n' "$*"; }
bad()  { printf '  \033[1;31m✗\033[0m %s\n' "$*"; }
step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
die()  { bad "$*"; exit 1; }
T0=$(date +%s)

# ------------------------------------------------------------------ 0. 地圖在不在
step "0/5 檢查地圖"
for leg in "${LEGS[@]}"; do
    f="$MAPS/$leg.stcm"
    [ -s "$f" ] || die "找不到 $f（aurora_map.sh save $f）"
    ok "$leg.stcm  $(du -hL "$f" | cut -f1)"
done

# ------------------------------------------------------------------ 1. 抽 keyframe（並行）
step "1/5 抽 keyframe（每張圖 1–3 分鐘，並行）"
mkdir -p "$KF"
pids=()
for leg in "${LEGS[@]}"; do
    python3 "$ROUTE_DIR/extract_oneway.py" "$MAPS/$leg.stcm" --dump-kf "$KF/${leg}_kf.csv" \
        > "/tmp/hc_onboard_kf_$leg.log" 2>&1 &
    pids+=($!)
done
fail=0
for i in "${!LEGS[@]}"; do
    if wait "${pids[$i]}" && [ -s "$KF/${LEGS[$i]}_kf.csv" ]; then
        ok "${LEGS[$i]}  $(($(wc -l < "$KF/${LEGS[$i]}_kf.csv") - 1)) keyframes"
    else
        bad "${LEGS[$i]} 抽不出來 —— 看 /tmp/hc_onboard_kf_${LEGS[$i]}.log"; fail=1
    fi
done
[ $fail -eq 0 ] || exit 1

# ------------------------------------------------------------------ 2. plan + 驗證
step "2/5 產生 plan 並驗證（waypoint 間距、前視塌陷、離線循跡模擬）"
if ! python3 "$ROUTE_DIR/build_routes.py" --kf-dir "$KF" --maps "$MAPS" --out-root "$OUT" "${LEGS[@]}"; then
    die "驗證沒過 —— 不登錄。多半是轉角太急或錄圖中途跳點，那段要重錄"
fi

# ------------------------------------------------------------------ 3. 避障模擬
step "3/5 沿路線的避障離線模擬（中點放 0.5×0.4 m 障礙物）"
for leg in "${LEGS[@]}"; do
    plan=$(ls "$OUT/routes_$leg"/plan_*.csv 2>/dev/null | head -1)
    [ -n "$plan" ] || die "$leg 沒有 plan"
    len=$(awk -F, '!/^#/ { if (n++) d += sqrt(($1-x)^2 + ($2-y)^2); x = $1; y = $2 } END { printf "%.1f", d }' "$plan")
    mid=$(awk -v l="$len" 'BEGIN { printf "%.1f", l / 2 }')
    out=$(cd "$ROUTE_DIR/.." && timeout 600 python3 "$AVOID_DIR/straight_bypass.py" --sim --plan "$plan" \
          --obstacle "$mid:0:0.5:0.4" 2>&1)
    gap=$(echo "$out" | sed -n 's/.*最小距離 \([0-9.]*\).*/\1/p' | tail -1)
    if echo "$out" | grep -q "到達終點" && [ -n "$gap" ] && awk -v g="$gap" 'BEGIN { exit !(g >= 0.05) }'; then
        ok "$leg  ${len} m，障礙物在 ${mid} m：繞過，最小距離 ${gap} m"
    else
        echo "$out" | tail -6
        die "$leg 避障模擬沒過（沒到終點或擦撞）"
    fi
done

if [ $REGISTER -eq 0 ]; then
    step "--check-only：驗證都過了，沒有登錄（用了 $(( $(date +%s) - T0 )) 秒）"
    exit 0
fi

# ------------------------------------------------------------------ 4. 登錄
step "4/5 登錄到 legs.json"
cd "$RI" || die "沒有 $RI"
python3 scripts/register_leg.py --dry-run $REPLACE "${LEGS[@]}" || die "dry-run 失敗"
python3 scripts/register_leg.py $REPLACE "${LEGS[@]}" || die "登錄失敗"

# ------------------------------------------------------------------ 5. 重啟並確認
step "5/5 重啟 gbm-bridge、gbm-agent"
mark=$(wc -l < "$HOME/gbm-bridge.log" 2>/dev/null || echo 0)
sudo -n systemctl restart gbm-bridge gbm-agent || die "重啟失敗（sudo？）"
for _ in $(seq 60); do
    tail -n +"$((mark + 1))" "$HOME/gbm-bridge.log" 2>/dev/null | grep -q "bridge ready" && break
    sleep 2
done
if tail -n +"$((mark + 1))" "$HOME/gbm-bridge.log" | grep -q "bridge ready"; then
    ok "bridge 起來了"
else
    tail -n 15 "$HOME/gbm-bridge.log"; die "bridge 兩分鐘內沒有 ready"
fi
for s in gbm-bridge gbm-agent; do
    [ "$(systemctl is-active $s)" = active ] && ok "$s active" || bad "$s $(systemctl is-active $s)"
done

printf '\n\033[1;32m完成\033[0m，用了 %d 秒。\n' $(( $(date +%s) - T0 ))
cat <<EOF

還要人做的：
  1. 現場重定位試一次（車停在起站）：
       bash $ROOT/Detect/new_detect/aurora/aurora_map.sh load ~/maps/${LEGS[0]}.stcm
       bash $ROOT/Detect/new_detect/aurora/aurora_map.sh reloc
  2. 跑圖避障實測（在 PC 上，會開俯瞰決策視窗）：
       bash Detect/new_detect/route/field_avoid_pc.sh ~/maps/${LEGS[0]}.stcm routes_${LEGS[0]}
  3. 三道安全開關仍然關著（見 robot_integration/HUACHUANG_SITE.md 第 4 步）。
EOF
