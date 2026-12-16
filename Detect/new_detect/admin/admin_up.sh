#!/usr/bin/env bash
# =============================================================================
# admin_up.sh — 在車上把後台管理頁需要的東西帶起來（只補沒在跑的）。
#
#   bash admin_up.sh start            感測器 + 後台
#   bash admin_up.sh start --no-sensors   只開後台（感測器自己管）
#   bash admin_up.sh status
#   bash admin_up.sh stop             只停後台；感測器可能有別人在用，不動它
#
# 感測器：
#   avoid/lidar_fixed.sh                    → /scan（雷達、俯視圖）
#   aurora/aurora_sensor_bridge.py --preview → /aurora/preview/image_raw（魚眼）
#                                             /aurora/rect/depth（深度）
# 感測橋已經在跑但沒有 --preview 時（例如 avoid_chain.sh 帶起來的），只提醒、
# 不重啟 —— 避障鏈可能正在用它。
#
# 後台只綁 127.0.0.1:8780；PC 上用 admin/pc_admin.sh 開 tunnel。
# 日誌：/tmp/admin_<name>.log
# =============================================================================
# set -u 要放在 source 之後：ROS 的 setup.bash 會讀未設定的變數
source /opt/ros/noetic/setup.bash
[ -f "$HOME/aurora_ros/devel/setup.bash" ] && source "$HOME/aurora_ros/devel/setup.bash"
set -u
export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=localhost
unset ROS_IP
# 系統 Python：conda 的 env 缺 netifaces，rospy 訂閱會在連線執行緒崩潰（見 avoid_chain.sh）
export PATH=/usr/bin:$PATH

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ND="$(dirname "$HERE")"
PORT=${ADMIN_PORT:-8780}

ok()   { echo -e "  \033[1;32m✓\033[0m $*"; }
warn() { echo -e "  \033[1;33m!\033[0m $*"; }
bad()  { echo -e "  \033[1;31m✗\033[0m $*"; }
running() { pgrep -f "$1" >/dev/null; }
launch() {      # launch NAME PATTERN CMD...
    local name=$1 pat=$2; shift 2
    if running "$pat"; then ok "$name 已在跑"; return 0; fi
    nohup "$@" >"/tmp/admin_${name}.log" 2>&1 &
    sleep 1
    if running "$pat"; then ok "$name 啟動"; else bad "$name 啟動失敗（看 /tmp/admin_${name}.log）"; return 1; fi
}

if ! rostopic list >/dev/null 2>&1; then
    bad "連不到 roscore（gbm-roscore.service 有在跑嗎？）"; exit 1
fi

case "${1:-status}" in
start)
    if [ "${2:-}" != "--no-sensors" ]; then
        echo "== 感測器"
        if running "lslidar_driver_node"; then
            ok "光達 driver 已在跑"
            running "avoid/scan_fix.py" || launch scan_fix "avoid/scan_fix.py" python3 -u "$ND/avoid/scan_fix.py"
        else
            launch lidar "avoid/lidar_fixed.sh" bash "$ND/avoid/lidar_fixed.sh"
        fi
        if running "aurora/aurora_sensor_bridge.py"; then
            if pgrep -af "aurora/aurora_sensor_bridge.py" | grep -q -- "--preview"; then
                ok "Aurora 感測橋已在跑（含魚眼）"
            else
                warn "Aurora 感測橋已在跑，但沒有 --preview：深度有、魚眼沒有。"
                warn "  要魚眼：先 kill 它（避障鏈會暫時沒深度），再重跑本腳本"
            fi
        elif ping -c1 -W2 192.168.11.1 >/dev/null 2>&1; then
            launch sensor_bridge "aurora/aurora_sensor_bridge.py" \
                python3 -u "$ND/aurora/aurora_sensor_bridge.py" --preview
        else
            bad "Aurora 192.168.11.1 連不上（乙太網路線？）—— 沒有魚眼和深度"
        fi
    fi
    echo "== 後台"
    launch dashboard "admin/admin_dashboard.py" python3 -u "$HERE/admin_dashboard.py" --port "$PORT"
    for _ in 1 2 3 4 5 6 7 8 9 10; do
        curl -s -o /dev/null -m 1 "http://127.0.0.1:$PORT/api/state" && { ok "後台回應正常 127.0.0.1:$PORT"; exit 0; }
        sleep 1
    done
    bad "後台沒有回應（看 /tmp/admin_dashboard.log）"; exit 1
    ;;
status)
    for p in lslidar_driver_node avoid/scan_fix.py aurora/aurora_sensor_bridge.py admin/admin_dashboard.py; do
        running "$p" && ok "$(basename "$p")" || bad "$(basename "$p") 沒跑"
    done
    curl -s -o /dev/null -m 2 "http://127.0.0.1:$PORT/api/state" && ok "後台 :$PORT 有回應" || bad "後台 :$PORT 沒回應"
    ;;
stop)
    P=$(pgrep -f "admin/admin_dashboard.py"); [ -n "$P" ] && kill $P && ok "停後台" || ok "後台本來就沒跑"
    ;;
*)
    sed -n 4,9p "$0"; exit 1 ;;
esac
