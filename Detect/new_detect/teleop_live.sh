#!/usr/bin/env bash
# =============================================================================
# teleop_live.sh — 在 Jetson 上一鍵開「遙控 + 即時影像 + 自動煞停」。
#
#   ./teleop_live.sh             彈出視窗（預設），另外兩個獨立視窗顯示 RGB 和光達
#   ./teleop_live.sh --no-avoid  關掉自動煞停，遙控直接驅動車（預設就是這個）
#   ./teleop_live.sh --avoid     開啟自動煞停，遙控經過 safety_gate
#   ./teleop_live.sh --web       改開瀏覽器 http://10.0.11.2:8765
#   ./teleop_live.sh --no-view   不要影像，只有遙控
#
# 彈出視窗需要 X：這台的 Xorg 在 :0，NoMachine 的連線在 :1001。SSH 進來不會帶
# DISPLAY，所以沒設定時自動挑一個現有的。真的沒有 X 就自動退回瀏覽器模式。
# 影像一律由 aurora_viewer.py（埠 8766）算好，視窗和網頁都只是去抓現成的。
#
# 接線：
#     teleop ──/cmd_vel_raw──> safety_gate ──/cmd_vel──> 車
#                                   ↑
#              /obstacle_info（Aurora 深度，有高度）＋ /lidar_obstacle（光達 360°）
#
# 為什麼要走 safety_gate 而不是直接發 /cmd_vel：兩個 publisher 搶同一個 topic 時，
# 底盤聽最後到的那個 —— 可能在閘門說「停」的下一刻又收到「走」，表現出來就是
# 走走停停。本腳本啟動時會檢查，有別人在發 /cmd_vel 就擋下。
#
# ⚠ 面板上那行閘門狀態就是「車為什麼停」的答案。最常見的三種：
#     STOP: /obstacle_info stale   Aurora 斷線（多半是乙太網路線鬆了）
#     STOP: Tier-1 UNKNOWN         看不到地面（被擋住、或正對著牆）
#     STOP: obstacle ... <= ...    前面真的有東西
# =============================================================================
set -eo pipefail          # 不用 -u：ROS 的 setup.bash 會讀未設定的變數
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VIEW=1
WEB=0
# 預設不經過避障閘門：遙控時人就在旁邊看著，自動煞停反而會在感測器一有閃失時
# 把車停住。要純手動以外的保護就加 --avoid。
AVOID=0
for a in "$@"; do
    case "$a" in
        --no-view)  VIEW=0 ;;
        --web)      WEB=1 ;;
        --avoid)    AVOID=1 ;;
        --no-avoid) AVOID=0 ;;
    esac
done

# 彈出視窗要有 X。SSH 進來不會帶 DISPLAY，得自己挑一個。
#
# ⚠ 不能用「掃 /tmp/.X11-unix 挑一個」：那裡會留下**沒有 X server 在跑的殘留
# socket**（這台就有一個 X1001，是舊的 NoMachine session 留下的，連過去只會拿到
# `No protocol specified`）。而 NoMachine 在 Linux 預設是**鏡射實體桌面**，不是
# 另開虛擬 display —— 所以要找的是「真的有人登入的那個」。
#
# `who` 會把本機圖形 session 的 display 印在括號裡（例：wheeltec tty7 ... (:0)），
# 那才是 NoMachine 正在顯示的那一個。
if [ "$WEB" = 0 ] && [ -z "${DISPLAY:-}" ]; then
    D=$(who 2>/dev/null | grep -oE '\(:[0-9]+\)' | tr -d '():' | head -1)
    [ -n "$D" ] && export DISPLAY=":$D"
    # 本機 session 的 cookie；不給通常也能開，給了比較保險。
    [ -z "${XAUTHORITY:-}" ] && [ -f "$HOME/.Xauthority" ] \
        && export XAUTHORITY="$HOME/.Xauthority"
fi
# 想指定的話：DISPLAY=:0 ./teleop_live.sh

source /opt/ros/noetic/setup.bash
[ -f "$HOME/aurora_ros/devel/setup.bash" ] && source "$HOME/aurora_ros/devel/setup.bash"
export ROS_MASTER_URI=http://10.0.11.2:11311
export ROS_IP="$(ip route get 10.0.11.2 2>/dev/null | grep -oP 'src \K\S+')"

say()  { echo -e "\n\033[1;36m== $* ==\033[0m"; }
warn() { echo -e "\033[1;33m⚠ $*\033[0m"; }
die()  { echo -e "\033[1;31m!! $*\033[0m"; exit 1; }

rostopic list >/dev/null 2>&1 || die "ROS master 連不上 —— 底盤 roslaunch 起來了嗎？"

# `timeout` 殺掉 rostopic 時回傳 124，配上 pipefail 會讓整條管線算失敗 ——
# 即使 grep 已經抓到速率。所以先把結果收進變數，再判斷有沒有東西。
hz_of() { timeout 5 rostopic hz "$1" 2>/dev/null | grep -m1 "average rate" || true; }

say "感測器"
printf "  %-22s " "/scan (光達)"
R=$(hz_of /scan); echo "${R:-靜默}"
printf "  %-22s " "/aurora/rect/points"
R=$(hz_of /aurora/rect/points); echo "${R:-靜默}"

# 沒資料時分兩種情況，不要一律叫人去看線：
#   線也斷了      -> 真的要去接線
#   線通但沒資料  -> bridge 卡死了。Aurora 斷線時 SDK 呼叫會卡住不返回，進程
#                    還在、CPU 剩不到 1%，但永遠不會自己恢復；線接回去也一樣。
#                    這種就直接重拉，免得看起來像「Aurora 沒開」。
if [ -z "$R" ]; then
    if [ "$(cat /sys/class/net/eth0/carrier 2>/dev/null)" != "1" ] \
       || ! ping -c1 -W2 192.168.11.1 >/dev/null 2>&1; then
        warn "Aurora 連不上 —— 乙太網路線鬆了（carrier=$(cat /sys/class/net/eth0/carrier 2>/dev/null))"
        echo "   這條線鬆掉時會反覆通斷，閘門就會跟著走走停停。"
    else
        warn "線是通的，但 bridge 沒在送資料 —— 多半是之前斷線時卡死了。重拉…"
        for n in aurora_sensor_bridge tier1_geometry; do
            P=$(pgrep -f "$n" || true); [ -n "$P" ] && kill -9 $P 2>/dev/null || true
        done
        sleep 2
        nohup python3 "$HERE/aurora/aurora_sensor_bridge.py" >/tmp/bridge.log 2>&1 &
        sleep 12
        nohup python3 "$HERE/avoid/tier1_geometry.py" --quiet --margin 0.05 \
              >/tmp/t1.log 2>&1 &
        sleep 8
        printf "  %-22s " "重拉後"
        R=$(hz_of /aurora/rect/points); echo "${R:-仍然靜默（看 /tmp/bridge.log）}"
    fi
fi

say "避障鏈"
for n in aurora_sensor_bridge tier1_geometry lidar_clearance safety_gate; do
    printf "  %-22s " "$n"
    pgrep -f "$n" >/dev/null && echo "跑著" || echo -e "\033[1;33m沒跑\033[0m"
done

# /cmd_vel 同一時間只能有一個 publisher —— 兩個的話底盤聽最後到的那個，可能在
# 閘門說「停」的下一刻又收到「走」，表現出來就是走走停停。所以兩種模式都要把
# 另一邊清乾淨。
GATE_UP=0
if [ "$AVOID" = 1 ]; then
    pgrep -f "avoid/safety_gate.py" >/dev/null && GATE_UP=1
    if [ "$GATE_UP" = 0 ]; then
        warn "--avoid 但 safety_gate 沒在跑 —— 遙控會直接發 /cmd_vel，沒有自動煞停"
    else
        for n in $(rostopic info /cmd_vel 2>/dev/null \
                   | awk '/Publishers:/{f=1;next}/Subscribers:/{f=0}f&&/^ \*/{print $2}'); do
            case "$n" in
                */safety_gate*) ;;
                *) die "$n 也在發 /cmd_vel，會跟閘門搶。先關掉它" ;;
            esac
        done
        echo "  ✓ 自動煞停開啟：遙控 → /cmd_vel_raw → safety_gate → /cmd_vel"
    fi
else
    # 關閉避障：遙控直接發 /cmd_vel。safety_gate 現在沒人經過它開車時就「安靜」
    # （最後一筆 /cmd_vel_raw 之後只再送 1 秒零速度，之後完全不發 /cmd_vel），
    # 所以不必再把它關掉 —— 關掉反而讓之後的 straight_bypass 開不起來。
    # 只有在還有人往 /cmd_vel_raw 發指令時（例如 straight_bypass 還開著），閘門
    # 才會持續發 /cmd_vel 跟你搶 —— 那種情況擋下來。
    RAW=$(rostopic info /cmd_vel_raw 2>/dev/null \
          | awk '/Publishers:/{f=1;next}/Subscribers:/{f=0}f&&/^ \*/{print $2}')
    if [ -n "$RAW" ] && pgrep -f "avoid/safety_gate.py" >/dev/null; then
        die "還有人在發 /cmd_vel_raw（$RAW）—— 閘門會一直發 /cmd_vel 跟遙控搶，走走停停。先關掉它（straight_bypass 按 q）"
    fi
    echo -e "  \033[1;33m⚠ 避障關閉：遙控直接驅動車，撞到東西不會自己停\033[0m"
    echo "     要開回來：./teleop_live.sh --avoid（需先啟動 avoid/safety_gate.py）"
fi

PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null || true; done; }
trap cleanup EXIT INT TERM

if [ "$VIEW" = 1 ]; then
    if pgrep -f "aurora/aurora_viewer.py" >/dev/null; then
        echo "  ✓ aurora_viewer 已在跑（埠 8766）"
    else
        say "啟動影像伺服器"
        python3 "$HERE/aurora/aurora_viewer.py" >/tmp/viewer.log 2>&1 &
        PIDS+=($!); sleep 4
        pgrep -f "aurora/aurora_viewer.py" >/dev/null \
            && echo "  ✓ 埠 8766" || warn "影像伺服器沒起來，看 /tmp/viewer.log"
    fi
fi

say "遙控面板"
VIEWARG=""
[ "$VIEW" = 1 ] && VIEWARG="--view 8766"
CMDARG=""
[ "$GATE_UP" = 1 ] && CMDARG="/cmd_vel:=/cmd_vel_raw"

if [ "$WEB" = 0 ] && [ -n "${DISPLAY:-}" ]; then
    echo "  彈出視窗（DISPLAY=$DISPLAY）"
    [ "$VIEW" = 1 ] && echo "  （RGB＋光達俯視就在視窗裡，4 Hz）"
    echo "  關窗或 Ctrl-C 結束（結束前會發零速度停車）"
    python3 "$HERE/ros_teleop_panel.py" $VIEWARG $CMDARG
else
    [ "$WEB" = 0 ] && warn "找不到 X display —— 退回瀏覽器模式"
    echo -e "  \033[1;32m開瀏覽器：http://${ROS_IP}:8765\033[0m"
    [ "$VIEW" = 1 ] && echo "  （RGB＋光達俯視就在面板上；網路卡的話按「暫停影像」）"
    echo "  Ctrl-C 結束"
    python3 "$HERE/ros_teleop_panel.py" --web $VIEWARG $CMDARG
fi
