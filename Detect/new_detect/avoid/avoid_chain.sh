#!/usr/bin/env bash
# =============================================================================
# avoid_chain.sh — bring the whole obstacle-avoidance chain up (or down) in one go.
#
#   bash avoid_chain.sh start        start whatever is not running yet (idempotent)
#   bash avoid_chain.sh status       what runs, and whether the key topics flow
#   bash avoid_chain.sh stop         stop the avoidance nodes (sensors stay up)
#   bash avoid_chain.sh stop --all   also stop the lidar and the Aurora bridge
#
# Chain (all on the Jetson; logs in /tmp/avoid_<node>.log):
#   lidar_fixed.sh (M10P driver + scan_fix)  → /scan
#   aurora_sensor_bridge                     → /aurora/rect/points …
#   tier1_geometry --quiet --margin 0.05     → /obstacle_info, /obstacle_extent
#   lidar_clearance                          → /lidar_points, /lidar_obstacle
#   bypass_policy --open-road                → /bypass_decision, /bypass_debug
#   safety_gate --allow-turn                 /cmd_vel_raw → /cmd_vel
#
# The driver on top (straight_bypass.py, teleop_live.sh --avoid) publishes
# /cmd_vel_raw; the gate is the only thing that writes /cmd_vel.
# =============================================================================
source /opt/ros/noetic/setup.bash
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ND="$(dirname "$HERE")"

ok()   { echo -e "  \033[1;32m✓\033[0m $*"; }
warn() { echo -e "  \033[1;33m!\033[0m $*"; }
bad()  { echo -e "  \033[1;31m✗\033[0m $*"; }

running() { pgrep -f "$1" >/dev/null; }

launch() {      # launch NAME PATTERN CMD...
    local name=$1 pat=$2; shift 2
    if running "$pat"; then ok "$name 已在跑"; return 0; fi
    nohup "$@" >"/tmp/avoid_${name}.log" 2>&1 &
    sleep 1
    if running "$pat"; then ok "$name 啟動"; else bad "$name 啟動失敗（看 /tmp/avoid_${name}.log）"; return 1; fi
}

wait_topic() {  # wait_topic TOPIC SECONDS
    local t=$1 n=$2
    for _ in $(seq 1 "$n"); do
        timeout 2 rostopic echo -n1 "$t" >/dev/null 2>&1 && return 0
    done
    return 1
}

rate() {        # rate TOPIC → "12.3 Hz" or empty
    timeout 4 rostopic hz -w 5 "$1" 2>/dev/null | awk '/average rate/{printf "%.1f Hz", $3; exit}'
}

if ! rostopic list >/dev/null 2>&1; then
    bad "連不到 roscore（gbm-roscore.service 有在跑嗎？）"; exit 1
fi

case "${1:-status}" in
start)
    echo "== 感測器"
    if running "lslidar_driver_node"; then
        ok "光達 driver 已在跑"
        running "avoid/scan_fix.py" || launch scan_fix "avoid/scan_fix.py" python3 -u "$HERE/scan_fix.py"
    else
        launch lidar "avoid/lidar_fixed.sh" bash "$HERE/lidar_fixed.sh"
    fi
    if running "aurora/aurora_sensor_bridge.py"; then
        ok "aurora_sensor_bridge 已在跑"
    elif ping -c1 -W2 192.168.11.1 >/dev/null 2>&1; then
        launch bridge "aurora/aurora_sensor_bridge.py" python3 -u "$ND/aurora/aurora_sensor_bridge.py"
    else
        bad "Aurora 192.168.11.1 連不上（乙太網路線？）—— 沒有相機深度，閘門會一直 STOP"
    fi
    echo "   等感測器資料…"
    wait_topic /scan 10 && ok "/scan 有資料" || warn "/scan 沒資料（看 /tmp/avoid_lidar.log）"
    wait_topic /aurora/rect/points 15 && ok "/aurora/rect/points 有資料" \
        || warn "/aurora/rect/points 沒資料（看 /tmp/avoid_bridge.log）"

    echo "== 避障節點"
    launch tier1  "avoid/tier1_geometry.py"  python3 -u "$HERE/tier1_geometry.py" --quiet --margin 0.05
    launch lidar_clearance "avoid/lidar_clearance.py" python3 -u "$HERE/lidar_clearance.py"
    launch policy "avoid/bypass_policy.py"   python3 -u "$HERE/bypass_policy.py" --open-road
    launch gate   "avoid/safety_gate.py"     python3 -u "$HERE/safety_gate.py" --allow-turn
    wait_topic /obstacle_info 10 && ok "/obstacle_info 有資料" || warn "/obstacle_info 沒資料（看 /tmp/avoid_tier1.log）"
    ;;
status)
    echo "== 節點"
    for p in lslidar_driver_node avoid/scan_fix.py aurora/aurora_sensor_bridge.py avoid/tier1_geometry.py \
             avoid/lidar_clearance.py avoid/bypass_policy.py avoid/safety_gate.py; do
        running "$p" && ok "$(basename "$p")" || bad "$(basename "$p") 沒跑"
    done
    echo "== 資料流"
    for t in /scan /aurora/rect/points /obstacle_info /lidar_obstacle /bypass_decision; do
        r=$(rate "$t"); [ -n "$r" ] && ok "$t  $r" || bad "$t  靜默"
    done
    ;;
stop)
    for p in avoid/safety_gate.py avoid/bypass_policy.py avoid/lidar_clearance.py avoid/tier1_geometry.py; do
        P=$(pgrep -f "$p"); [ -n "$P" ] && kill $P && ok "停 $(basename "$p")"
    done
    if [ "${2:-}" = "--all" ]; then
        for p in aurora/aurora_sensor_bridge.py avoid/lidar_fixed.sh avoid/scan_fix.py lslidar_driver_node; do
            P=$(pgrep -f "$p"); [ -n "$P" ] && kill $P && ok "停 $(basename "$p")"
        done
    fi
    ;;
*)
    sed -n 4,8p "$0"; exit 1 ;;
esac
