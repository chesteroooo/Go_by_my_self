#!/usr/bin/env bash
# =============================================================================
# hc_onboard.sh — 花創（或任何新場地）錄完圖之後，一行打通：
#
#   .stcm → keyframe → plan_*.csv（含驗證＋離線循跡模擬）
#         → 避障離線模擬（預設：中點一個障礙物；--sweep：每 20 m 一個）
#   各段整條鏈並行，車上兩段約 6 秒（不含重啟）；--sweep 約半分鐘。
#         → register_leg（先 dry-run）→ 重啟 bridge/agent → 確認 bridge 起來
#
#   在車上跑：
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh              # 預設 HC_MAIN_SIDE HC_SIDE_MAIN
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh --check-only # 只抽 plan、跑驗證，不登錄
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh --replace    # 重新示教後覆寫舊的 checksum
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh HC_MAIN_SIDE # 只做一段
#     bash ~/Go_by_my_self/Detect/new_detect/route/hc_onboard.sh --sweep      # 避障改成每 20 m 一點（~1 分鐘，錄完第一次建議跑）
#
# 任何一步沒過就停，不會登錄驗證失敗的路線。
# 不會打開任何安全開關（資料庫簽核、route_validation_enabled、capabilityEnabled），
# 登錄後車子仍然不會自己動 —— 那三道刻意留給人決定。
# 後台地圖模式會自動出現新路段（/api/map/site 每次重讀），不用重啟後台。
# =============================================================================
set -u
# ★ numpy 的 OpenBLAS 預設每個 process 開「核心數」條執行緒。好幾個 process 並行、
#   又跟 SLAM／感測器搶 6 顆核心時會嚴重超額：單段 13 s → 6 s、兩段 19 s → 6 s，
#   輸出逐位元相同（這裡的矩陣都很小，多執行緒本來就沒幫上忙）。
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ROOT="$HOME/Go_by_my_self"
ROUTE_DIR="$ROOT/Detect/new_detect/route"
AVOID_DIR="$ROOT/Detect/new_detect/avoid"
RI="$ROOT/robot_integration"
MAPS="${MAPS:-$HOME/maps}"
KF="${KF:-$HOME/kf}"
OUT="${OUT:-$ROUTE_DIR}"        # routes_<leg>/ 產生在哪（測試用；登錄只認 ROUTE_DIR）

REGISTER=1
REPLACE=""
SWEEP=0
LEGS=()
for a in "$@"; do
    case "$a" in
        --check-only) REGISTER=0 ;;
        --replace)    REPLACE="--replace" ;;
        --sweep)      SWEEP=1 ;;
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

# ------------------------------------------------------------------ 1–3. 每段一條鏈，各段並行
# 每段：抽 keyframe → plan＋驗證（build_routes，含整條循跡模擬）→ 沿線避障掃描
# （avoid_sweep：每 20 m 放一個障礙物，各位置並行）。各段互不相干，所以整條鏈並行，
# 總時間 ≈ 最慢那一段，而不是各步驟相加。每段的完整輸出在 /tmp/hc_onboard_<leg>.log。
step "1–3/5 抽 keyframe → plan＋驗證 → 避障模擬（各段並行）"
mkdir -p "$KF"
JOBS=$(( $(nproc) > 4 ? 2 : 1 ))      # 每段的避障掃描並行數：車上留核心給 SLAM/感測器
leg_chain() {
    local leg=$1
    python3 "$ROUTE_DIR/extract_oneway.py" "$MAPS/$leg.stcm" --dump-kf "$KF/${leg}_kf.csv" \
        || { echo "STAGE extract"; return 1; }
    python3 "$ROUTE_DIR/build_routes.py" --kf-dir "$KF" --maps "$MAPS" --out-root "$OUT" "$leg" \
        || { echo "STAGE build"; return 1; }
    local plan
    plan=$(ls "$OUT/routes_$leg"/plan_*.csv 2>/dev/null | head -1)
    [ -n "$plan" ] || { echo "STAGE build（沒有 plan）"; return 1; }
    if [ $SWEEP -eq 1 ]; then
        python3 "$ROUTE_DIR/avoid_sweep.py" "$plan" -j "$JOBS" || { echo "STAGE sweep"; return 1; }
    else
        python3 "$ROUTE_DIR/avoid_sweep.py" "$plan" --mid-only || { echo "STAGE sweep"; return 1; }
    fi
}
pids=()
for leg in "${LEGS[@]}"; do
    leg_chain "$leg" > "/tmp/hc_onboard_$leg.log" 2>&1 &
    pids+=($!)
done
fail=0
for i in "${!LEGS[@]}"; do
    leg=${LEGS[$i]}; log="/tmp/hc_onboard_$leg.log"
    if wait "${pids[$i]}"; then
        ok "$leg"
        grep -E "驗證 ✓|到達終點：|橫向誤差：" "$log" | tail -3 | sed 's/^ */      /'
        tail -1 "$log" | sed 's/^/      避障 /'
    else
        bad "$leg 沒過（$(grep '^STAGE' "$log" | tail -1 | cut -c7-)）—— 完整輸出：$log"
        grep -v '^STAGE' "$log" | grep -E "✗|驗證|錯誤|Error|找不到" | tail -8 | sed 's/^/      /'
        fail=1
    fi
done
[ $fail -eq 0 ] || die "有路段沒過 —— 不登錄。驗證沒過多半是轉角太急或錄圖中途跳點，那段要重錄"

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
