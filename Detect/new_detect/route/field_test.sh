#!/usr/bin/env bash
# =============================================================================
# field_test.sh — 一鍵現場測試（單一終端跑完整流程）
#
#   ./field_test.sh                 # ★正常就這樣跑：用預設地圖 ~/maps/A_D.stcm
#   MAP=~/maps/compus5.2.stcm PLANS=routes_compus5_2 ./field_test.sh   # 換別張圖
#     ⚠ MAP 和 PLANS 必須是同一張圖 —— 不同 .stcm 的座標系不通用，
#       混用會把車開到完全錯的地方。腳本啟動時會擋下不一致的組合。
#
# 依序自動完成：
#   0. 連線檢查（機器人 WiFi / Aurora 乙太網 / 地圖檔）
#   1. 車上底盤 roslaunch（ssh，一次密碼；已在線則跳過）
#   2. Aurora SLAM（背景啟動；已在發佈位姿則跳過）
#   3. rosbag 錄製（背景，結束時自動關檔＋跑分析）
#   4. 載入地圖（sync_set_stcm，~75 秒位姿會暫停—正常）
#   5. ★重定位（上次 0706 測試失敗的根因：load 不會自動重定位！）
#      交給 aurora/reloc_wait.py —— 它先訂閱再送請求，不會漏接只發一次的
#      RelocalizationSucceed；並先取消殘留請求，讓重試真的有效
#   6. 行駛選單（出發前自動檢查「在路線上＋朝向正確」才啟動跟線）
#
# 結束（選單按 q 或 Ctrl-C）：自動停 rosbag、關 Aurora、跑 analyze_aurora_bag.py
# 底盤 roslaunch 留在車上繼續跑（不影響下次執行）。
# =============================================================================
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"      # Go_by_my_self
ROUTE_DIR="$ROOT/Detect/new_detect/route"
AURORA_DIR="$ROOT/Detect/new_detect/aurora"
PLANS="${PLANS:-$ROUTE_DIR/routes_A_D}"
[ -d "$PLANS" ] || PLANS="$ROUTE_DIR/$PLANS"          # 允許只給資料夾名
MAP="${MAP:-$HOME/maps/A_D.stcm}"
BAGDIR="$HOME/aurora_bags"
TS=$(date +%m%d_%H%M)
LOG="$BAGDIR/logs_$TS"
ROBOT=wheeltec@10.0.11.2
NS=/slamware_ros_sdk_server_node
RELOC_TIMEOUT="${RELOC_TIMEOUT:-180}"          # 重定位等待上限（秒）
PREFLIGHT_OFF_M="${PREFLIGHT_OFF_M:-3.0}"      # 出發前：離路線多遠以內放行
PREFLIGHT_YAW_DEG="${PREFLIGHT_YAW_DEG:-120}"  # 出發前：與路線方向差多少以內放行

die_early() { echo -e "\033[1;31m!! $*\033[0m"; exit 1; }

mkdir -p "$BAGDIR" "$LOG"
source /opt/ros/noetic/setup.bash
[ -f "$HOME/aurora_ros/devel/setup.bash" ] && source "$HOME/aurora_ros/devel/setup.bash"
export ROS_MASTER_URI=http://10.0.11.2:11311
# ROS_IP 必須是**這台機器自己擁有**、而且機器人連得回來的位址。原本寫死的
# 10.0.11.3 是 PC 那張 USB 網卡某一次的 DHCP 租約，換機器或換租約就錯
# （CLAUDE.md 有專門警告這件事），而在 Jetson 上跑時更是直接錯的 —— 它自己是
# 10.0.11.2。用路由表推導，哪台機器跑都對。
export ROS_IP="$(ip route get 10.0.11.2 2>/dev/null | grep -oP 'src \K\S+')"
[ -n "$ROS_IP" ] || die_early "推不出 ROS_IP —— 這台機器連得到 10.0.11.2 嗎？"

# 在 Jetson 上跑（本機就擁有 10.0.11.2）時，有幾步是對自己做的，要跳過。
ON_ROBOT=0
ip -4 addr 2>/dev/null | grep -q 'inet 10.0.11.2/' && ON_ROBOT=1

say() { echo -e "\n\033[1;36m== $* ==\033[0m"; }
die() { echo -e "\033[1;31m!! $*\033[0m"; exit 1; }
pose_alive() { timeout 3 rostopic echo -n1 $NS/robot_pose >/dev/null 2>&1; }

# ---------------------------------------------------------------- 收尾
AURORA_PID=""
BAG_PID=""
MON_PID=""
cleanup() {
    say "收尾"
    [ -n "$MON_PID" ] && kill "$MON_PID" 2>/dev/null      # 關即時儀表板
    if [ -n "$BAG_PID" ] && kill -0 "$BAG_PID" 2>/dev/null; then
        echo "停止 rosbag（乾淨關檔，避免 .active）…"
        kill -INT "$BAG_PID" 2>/dev/null
        wait "$BAG_PID" 2>/dev/null
    fi
    [ -n "$AURORA_PID" ] && kill -INT "$AURORA_PID" 2>/dev/null
    local bagfile
    bagfile=$(ls -t "$BAGDIR"/test_"$TS"*.bag 2>/dev/null | head -1)
    if [ -n "$bagfile" ]; then
        say "自動分析 $bagfile"
        python3 "$AURORA_DIR/analyze_aurora_bag.py" "$bagfile" || true
        echo "（log 在 $LOG）"
    fi
}
trap cleanup EXIT

# ---------------------------------------------------------------- 重定位（可重入，選單也會用）
do_reloc() {
    # reloc_wait.py 取代原本的 `rostopic echo | grep -m1 Succeed`：那個做法會漏接
    # 只發一次的 RelocalizationSucceed（SDK 是 edge-triggered），也沒清掉殘留請求
    # 導致重試變空操作 —— 兩者疊起來就是「起點一直抓不到」的體感。
    say "重定位（沒有這步，位姿就不在地圖座標系！）"
    local rc
    while true; do
        python3 "$AURORA_DIR/reloc_wait.py" --timeout "$RELOC_TIMEOUT" 2>&1 \
            | tee "$LOG/reloc.txt"
        rc=${PIPESTATUS[0]}
        [ "$rc" -eq 0 ] && { echo -e "\033[1;32m✓ 重定位成功\033[0m"; return 0; }
        echo -e "\033[1;31m✗ 重定位未成功\033[0m"
        read -rp "Enter=重試（先把車推到特徵多、有建築物的地方）/ f=強制繼續 / q=放棄: " a
        case "$a" in
            f) echo -e "\033[1;33m！強制繼續 —— 位姿很可能不在地圖座標系。"
               echo -e "  出發前檢查還會再擋一次，看清楚它印出的「對到路線里程」再決定。\033[0m"
               return 0 ;;
            q) return 1 ;;
        esac
    done
}

# ---------------------------------------------------------------- 出發前檢查
preflight() {   # $1 = plan csv；門檻見 PREFLIGHT_OFF_M / PREFLIGHT_YAW_DEG
    python3 "$ROUTE_DIR/preflight.py" --plan "$1" \
        --max-off "$PREFLIGHT_OFF_M" --max-yaw "$PREFLIGHT_YAW_DEG"
}

drive() {       # $1 = plan csv
    if ! preflight "$1"; then
        read -rp "仍要強制出發？輸入 YES（其他=取消）: " f
        [ "$f" = "YES" ] || return 1
    fi
    echo "（空白鍵=急停/解除，q=結束回選單）"
    python3 "$ROUTE_DIR/ros_move_follow_route.py" --plan "$1" $CMD_REMAP
}

# 來回一次：去程 → 原地轉到回程航向 → 回程。
# 轉向用 rotate_to_heading.py 的閉迴路（吃 Aurora 位姿），不是開迴路計時：
# ros_move_turn_right.py 那種 TURN_TIME_SCALE 的做法要隨電量/地面重調。
# 目標航向取「回程路線的起始航向」而不是「轉 180°」—— 去程收尾時車頭和路線
# 本來就有殘差，轉 180° 會把它原封不動帶進回程，而 preflight 等一下檢查的
# 正是對路線的航向差。
round_trip() {  # $1 = 去程 plan, $2 = 回程 plan
    say "來回 1/3：去程 $(basename "$1")"
    drive "$1" || { echo "去程未完成，中止來回"; return 1; }
    say "來回 2/3：原地轉向，對準回程"
    if ! python3 "$ROUTE_DIR/rotate_to_heading.py" --plan "$2" $CMD_REMAP; then
        echo -e "\033[1;31m轉向未完成 —— 不自動開回程\033[0m"
        read -rp "手動把車轉好後按 Enter 繼續，或 q 放棄: " a
        [ "$a" = "q" ] && return 1
    fi
    say "來回 3/3：回程 $(basename "$2")"
    drive "$2"
}

snapshot() {
    echo "-- 位姿 --"
    timeout 3 rostopic echo -n1 $NS/robot_pose/pose/position 2>/dev/null || echo "沒有位姿！"
    echo "-- 位姿頻率（應 ~15Hz）--"
    timeout 5 rostopic hz $NS/robot_pose 2>/dev/null | tail -1
    echo "-- 重定位狀態 --"
    timeout 3 rostopic echo -n1 $NS/relocalization_status/status 2>/dev/null
}

# ================================================================ 主流程
say "0/6 連線檢查"
[ -f "$MAP" ] || die "找不到地圖 $MAP"
[ -d "$PLANS" ] || die "找不到路線資料夾 $PLANS"
# 路線與地圖必須出自同一張 .stcm —— 不同 session 的座標系不通用
PLAN_SRC=$(awk '/^source:/{print $2; exit}' "$PLANS/index.yaml" 2>/dev/null)
PLAN_SRC="${PLAN_SRC##*[\\/]}"          # 有些舊 index.yaml 存的是 Windows 路徑
if [ -n "$PLAN_SRC" ] && [ "$PLAN_SRC" != "$(basename "$MAP")" ]; then
    die "路線 $(basename "$PLANS") 抽自 $PLAN_SRC，但要載的是 $(basename "$MAP")。
   座標系不通用，車會照著別張圖的座標亂開。請讓 MAP= 和 PLANS= 一致。"
fi
ping -c1 -W2 10.0.11.2   >/dev/null || die "連不上機器人 10.0.11.2（WiFi 網卡接了嗎？）"
ping -c1 -W2 192.168.11.1 >/dev/null || die "連不上 Aurora 192.168.11.1（乙太網路線？）"
echo "✓ 地圖 $MAP／機器人／Aurora 都通"

say "0.5/6 避障閘門"
# 跟線節點預設直接發 /cmd_vel。車上若有 avoid/safety_gate.py 在跑，兩個 publisher
# 會搶同一個 topic —— 底盤聽最後到的那個，可能在閘門說「停」的下一刻又收到「走」。
# 所以有閘門時就改發 /cmd_vel_raw，讓循跡經過自動煞停；沒有就維持原本直發。
CMD_REMAP=""
if pgrep -f "avoid/safety_gate.py" >/dev/null 2>&1; then
    CMD_REMAP="/cmd_vel:=/cmd_vel_raw"
    echo "✓ safety_gate 在跑 —— 跟線與轉向改走 /cmd_vel_raw，經過自動煞停"
    for n in $(rostopic info /cmd_vel 2>/dev/null | awk '/Publishers:/{f=1;next}/Subscribers:/{f=0}f&&/^ \*/{print $2}'); do
        case "$n" in
            */safety_gate*) ;;
            *) die "$n 也在發 /cmd_vel，會跟閘門搶。先把它關掉（teleop 要帶 /cmd_vel:=/cmd_vel_raw）" ;;
        esac
    done
    echo "✓ /cmd_vel 只有 safety_gate 在發"
else
    echo "⚠ safety_gate 沒在跑 —— 跟線會直接發 /cmd_vel，\033[1;33m沒有自動煞停\033[0m"
fi

say "1/6 車上底盤"
if rostopic list >/dev/null 2>&1; then
    echo "✓ ROS master 已在線（底盤已啟動，跳過）"
else
    if [ "$ON_ROBOT" = 1 ]; then
        echo "在車上直接啟動 roslaunch…"
        nohup roslaunch turn_on_wheeltec_robot mapping.launch >/tmp/base.log 2>&1 &
        sleep 3
    else
        echo "啟動車上 roslaunch（輸入 wheeltec 的密碼）…"
        ssh "$ROBOT" 'bash -ic "nohup roslaunch turn_on_wheeltec_robot mapping.launch >/tmp/base.log 2>&1 & sleep 3; echo 底盤啟動中"' \
            || die "ssh 失敗"
    fi
    for _ in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done
    rostopic list >/dev/null 2>&1 || die "等不到 ROS master（看車上 /tmp/base.log）"
    echo "✓ ROS master 上線"
fi

say "2/6 Aurora SLAM"
if pose_alive; then
    echo "✓ Aurora 已在發佈位姿（跳過啟動）"
else
    echo "背景啟動 Aurora（手機 App 要先關掉—單一 client！）…"
    roslaunch "$AURORA_DIR/aurora_slam.launch" >"$LOG/aurora.log" 2>&1 &
    AURORA_PID=$!
    echo -n "等待位姿"
    for _ in $(seq 1 40); do pose_alive && break; echo -n .; done; echo
    pose_alive || die "等不到 Aurora 位姿（看 $LOG/aurora.log；App 關了嗎？）"
    echo "✓ Aurora 位姿上線"
fi

say "3/6 rosbag 錄製（背景）"
rosbag record -O "$BAGDIR/test_$TS.bag" \
    $NS/robot_pose $NS/system_status $NS/relocalization_status \
    /cmd_vel /route_plan >"$LOG/rosbag.log" 2>&1 &
BAG_PID=$!
echo "✓ 錄到 $BAGDIR/test_$TS.bag"

say "3.5/6 即時儀表板（唯讀，會彈出視窗）"
# 只訂閱不發 /cmd_vel，可與駕駛節點同時跑。
# --leg：這一段的位姿會被換算到「八段整合地圖」的座標，所以不管跑哪一段，
# 看到的都是同一張整合地圖，車子畫在正確位置上。
# 切出來的路線（extract_straight.py）不是八段之一，但座標系是母路線的，
# 所以 index.yaml 會寫 site_leg: 指出該用哪一段的整合地圖變換。
LEG=$(awk '/^site_leg:/{print $2; exit}' "$PLANS/index.yaml" 2>/dev/null)
if [ -z "$LEG" ]; then LEG="$(basename "$PLANS")"; LEG="${LEG#routes_}"; fi
python3 "$ROUTE_DIR/route_monitor.py" --leg "$LEG" >"$LOG/monitor.log" 2>&1 &
MON_PID=$!
echo "✓ 儀表板已啟動（整合地圖，目前路段 $LEG；無畫面/出錯會自動退回網頁，URL 見 $LOG/monitor.log）"

say "4/6 載入地圖"
read -rp "車放 A 點、車頭朝路線方向後按 Enter 載圖（這次開機已載過就輸入 s 跳過）: " ans
if [ "$ans" != "s" ]; then
    echo "上傳中（$(du -h "$MAP" | cut -f1)，約 $(( $(stat -c%s "$MAP") / 5000000 )) 秒，期間位姿暫停是正常的）…"
    "$AURORA_DIR/aurora_map.sh" load "$MAP" || die "載圖失敗"
    echo -n "等位姿恢復"
    for _ in $(seq 1 60); do pose_alive && break; echo -n .; done; echo
    pose_alive || die "載圖後位姿沒恢復（0706 後段就是位姿死掉——重開 Aurora 電源再來）"
    echo "✓ 位姿恢復"
fi

# 5/6 —— 上次漏掉的關鍵步驟
do_reloc || die "沒有重定位成功就不能自動駕駛（0706 的教訓）"

say "6/6 行駛選單"
# 選單由 $PLANS/plan_*.csv 自動產生 —— 換地圖/加路線都不必再改這支腳本
mapfile -t PLANFILES < <(ls "$PLANS"/plan_*.csv 2>/dev/null)
[ ${#PLANFILES[@]} -eq 0 ] && die "$PLANS 裡沒有任何 plan_*.csv"
# 來回的順序照 index.yaml 的 passes 排（extract_straight.py 先寫去程），
# 不照 ls 的字母序 —— plan_E1_S1 排在 plan_S1_E1 前面，照字母跑會先跑回程。
TRIP_A=""; TRIP_B=""
if [ ${#PLANFILES[@]} -eq 2 ]; then
    mapfile -t ORDER < <(awk '/^- file:/{print $3}' "$PLANS/index.yaml" 2>/dev/null)
    if [ ${#ORDER[@]} -eq 2 ] && [ -f "$PLANS/${ORDER[0]}" ] && [ -f "$PLANS/${ORDER[1]}" ]; then
        TRIP_A="$PLANS/${ORDER[0]}"; TRIP_B="$PLANS/${ORDER[1]}"
    else
        TRIP_A="${PLANFILES[0]}"; TRIP_B="${PLANFILES[1]}"
    fi
    TRIP_A_NAME=$(basename "$TRIP_A" .csv); TRIP_A_NAME="${TRIP_A_NAME#plan_}"
    TRIP_B_NAME=$(basename "$TRIP_B" .csv); TRIP_B_NAME="${TRIP_B_NAME#plan_}"
fi
while true; do
    echo
    echo "──────────────────────────────────"
    echo " 地圖 $(basename "$MAP")   路線 $(basename "$PLANS")"
    for i in "${!PLANFILES[@]}"; do
        # 第一行註解就是「路線 A→D, 433.7 m …」
        echo " $((i+1))) $(head -1 "${PLANFILES[$i]}" | sed 's/^# *//; s/ *(x,y,yaw_rad)//')"
    done
    [ ${#PLANFILES[@]} -eq 2 ] && echo " t) 來回一次（${TRIP_A_NAME} → 轉向 → ${TRIP_B_NAME}）"
    echo " s) 位姿/狀態快照      r) 重新重定位"
    echo " q) 結束（自動關 bag＋跑分析）"
    echo "──────────────────────────────────"
    read -rp "> " c
    case "$c" in
        ''|*[!0-9]*)
            case "$c" in
                s) snapshot ;;
                r) do_reloc ;;
                t) if [ ${#PLANFILES[@]} -eq 2 ]; then
                       round_trip "$TRIP_A" "$TRIP_B"
                   else echo "來回模式需要資料夾裡剛好兩條路線（去程+回程）"; fi ;;
                q) break ;;
                *) echo "?" ;;
            esac ;;
        *)  f="${PLANFILES[$((c-1))]:-}"
            if [ -n "$f" ] && [ "$c" -ge 1 ]; then drive "$f"; else echo "?"; fi ;;
    esac
done
