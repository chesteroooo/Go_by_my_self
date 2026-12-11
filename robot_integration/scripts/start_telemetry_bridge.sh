#!/usr/bin/env bash
# 啟動真車 bridge + agent —— 遙測用，底盤物理上不會動。
#
# 不會動的保險在這裡只有一道（CMD_VEL_TOPIC 指向沒人訂閱的 topic）；另一道
# 在伺服器（vehicles.operational_status='maintenance'）。兩道都在 REAL_VEHICLE_TELEMETRY.md。
#
# 用法：start_telemetry_bridge.sh <boot_leg>
#   boot_leg 是車現在停的那一段的起點，例如車在圖資中心就給 A_D。
#   不給就不啟動 —— 猜錯會讓車以為自己在別站，那個錯誤會一路傳到派車。
set -eo pipefail   # 不用 -u：ROS 的 setup.bash 讀未設定的 ROS_DISTRO

BOOT_LEG="${1:-}"
if [ -z "$BOOT_LEG" ]; then
  echo "用法: $0 <boot_leg|none>   車停在圖資中心: $0 A_D" >&2
  echo "      車不在任何示教站點上（例如搬到室內開發）: $0 none" >&2
  exit 2
fi

REPO="$HOME/Go_by_my_self/robot_integration"
BRIDGE_LOG="$HOME/gbm-bridge.log"
AGENT_LOG="$HOME/gbm-agent.log"
PY312=/home/wheeltec/.local/py312/bin/python3

cd "$REPO"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
[ -f "$HOME/aurora_ros/devel/setup.bash" ] && source "$HOME/aurora_ros/devel/setup.bash"

set -a
. "$HOME/.config/gbm/vehicle.env"
. "$HOME/.config/gbm/token.env"
set +a

export GBM_BRIDGE_SOCKET=/tmp/gbm-ros-bridge.sock
export PYTHON_AGENT_ADAPTER=bridge-socket
# "none" = 車不在任何示教站點上（搬進室內、剛從車庫推出來…）。
# 這時候沒有起點可以驗，也沒有路徑可以把位姿換算成位置 —— 網站上不會顯示
# 位置，但遙測、電壓、連線狀態都照常。誠實地不知道，好過在地圖上畫錯一台車。
if [ "$BOOT_LEG" = "none" ]; then
  echo "boot_leg=none：不驗起點、網站上不會顯示位置。"
else
  export GBM_BOOT_LEG="$BOOT_LEG"
fi

# ★ 這一行就是「不會動」的保險：底盤訂閱 /cmd_vel，指到別的地方之後
#   這個 bridge 送出的速度指令沒有任何人收得到。
export CMD_VEL_TOPIC=/gbm_telemetry_only_cmd_vel

# 已經有一支在跑就不要再起第二支：第二支綁不到 socket，只會在 log 裡留下
# 一個看起來像 bridge 壞掉的錯誤，而其實好好的那支還在服務。
if pgrep -f "ros_bridge/bridge.py" > /dev/null; then
  echo "bridge 已經在跑（pid $(pgrep -f 'ros_bridge/bridge.py' | tr '\n' ' ')）；只補起 agent。"
else
echo "=== bridge start $(date -Is) boot_leg=$BOOT_LEG ===" >> "$BRIDGE_LOG"
# -u：log 是這支服務唯一的觀測窗，被區塊緩衝的話出事當下什麼都看不到。
nohup python3 -u ros_bridge/bridge.py >> "$BRIDGE_LOG" 2>&1 &
BRIDGE_PID=$!            # 在這裡取，不要隔幾行才取 —— $! 會被後續的背景指令蓋掉
echo "bridge pid $BRIDGE_PID"
fi

# agent 同理：兩支 agent 會各自輪詢同一個 vehicle，指令會被領兩次。
if pgrep -f "agent/agent.py" > /dev/null; then
  echo "agent 已經在跑；不重複啟動。"
  exit 0
fi

# bridge 開機要先載圖 + 重定位（實測約 65 秒），這段期間 socket 還不存在。
# 不等就直接起 agent 的話，它會 Connection refused 然後整支退出 —— 車看起來
# 「起來了」，實際上沒有任何東西在收派車指令。
# 測「連得上」而不是「檔案在」：bridge 被 kill 之後 socket 檔案會留下來，
# 只看 -S 會在殘檔上直接放行，agent 隨即 Connection refused 然後整支退出。
socket_is_live() {
  python3 - "$GBM_BRIDGE_SOCKET" <<'PYEOF'
import socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(2.0)
try:
    s.connect(sys.argv[1])
except OSError:
    sys.exit(1)
finally:
    s.close()
PYEOF
}

echo -n "等待 bridge 開始服務 "
for _ in $(seq 1 90); do
  socket_is_live && break
  # bridge 可能已經拒絕啟動並退出了（例如車不在 GBM_BOOT_LEG 說的地方）。
  # 不看這件事的話，這裡會對著一個死掉的程序空等 450 秒才說「起不來」。
  if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo
    echo "bridge 已經退出。原因看 $BRIDGE_LOG 最後幾行：" >&2
    tail -3 "$BRIDGE_LOG" >&2
    exit 1
  fi
  echo -n "."
  sleep 5
done
echo
if ! socket_is_live; then
  echo "bridge 在 450 秒內沒有開始服務；不啟動 agent。看 $BRIDGE_LOG" >&2
  exit 1
fi

echo "=== agent start $(date -Is) ===" >> "$AGENT_LOG"
nohup "$PY312" -u agent/agent.py >> "$AGENT_LOG" 2>&1 &
echo "agent pid $!"
