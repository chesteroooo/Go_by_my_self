#!/usr/bin/env bash
# 啟動真車 bridge + agent —— ★ 這一支會真的驅動底盤 ★
#
# 與 start_telemetry_bridge.sh 是兩支不同的腳本，不是同一支加參數：遙測那一支
# 永遠不該有機會驅動車輛，把兩件事放在同一個入口就是給自己留一個打錯字的機會。
#
# 安全邊界只有一道，就是距離上限 —— follower 走滿之後安全停車。所以：
#   * 一定要有人站在車旁邊
#   * 距離上限由呼叫者明確給，沒有預設
#
# 用法：start_supervised_drive.sh <boot_leg> <距離公尺|full>
#   例：車停在圖資中心、要跑 A_D 二十公尺
#       start_supervised_drive.sh A_D 20
#   跑完整段（沒有距離上限，需要 supervised_manifest.py enable-full-leg）：
#       start_supervised_drive.sh A_D full
#
# "full" 必須明打出來，不能用「不給距離」來表示 —— 少打一個參數不該等於
# 解除上限。
set -eo pipefail   # 不用 -u：ROS 的 setup.bash 讀未設定的 ROS_DISTRO

BOOT_LEG="${1:-}"
LIMIT_M="${2:-}"
if [ -z "$BOOT_LEG" ] || [ -z "$LIMIT_M" ]; then
  echo "用法: $0 <boot_leg> <距離公尺|full>   例: $0 A_D 20" >&2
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
export GBM_BOOT_LEG="$BOOT_LEG"

# ★ 真的 /cmd_vel —— 底盤驅動訂閱的就是這一個。
export CMD_VEL_TOPIC=/cmd_vel
if [ "$LIMIT_M" = "full" ]; then
  # 整段：沒有距離上限。授權來自 legs.json 的 mappingStatus，不是這裡 ——
  # 沒開那一道的話 bridge 會回 PHYSICAL_MAPPING_UNAPPROVED 而不是偷偷跑。
  echo "★★ 整段模式：沒有距離上限。車會一路開到終點站。"
  echo "   停車只能用網站取消（約 2 秒到車）或實體急停 —— 不要用關掉程序的方式，"
  echo "   底盤的 /cmd_vel 沒有逾時看門狗，程序一死它會保持最後的速度繼續走。"
else
  export GBM_SUPERVISED_ACK=i-am-beside-the-vehicle
  export GBM_SUPERVISED_TEST_M="$LIMIT_M"
fi

if pgrep -f "ros_bridge/bridge.py" > /dev/null; then
  echo "已經有 bridge 在跑。先停掉它再跑這一支 —— 不然你不知道現在生效的是" >&2
  echo "哪一組設定（會不會驅動底盤、上限是多少）。" >&2
  exit 1
fi

echo "=== supervised drive $(date -Is) boot_leg=$BOOT_LEG limit=${LIMIT_M}m ===" >> "$BRIDGE_LOG"
nohup python3 -u ros_bridge/bridge.py >> "$BRIDGE_LOG" 2>&1 &
BRIDGE_PID=$!            # 在這裡取，不要隔幾行才取 —— $! 會被後續的背景指令蓋掉
echo "bridge pid $BRIDGE_PID"

# 測「連得上」而不是「檔案在」：kill 之後 socket 檔案會留下來。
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

if pgrep -f "agent/agent.py" > /dev/null; then
  echo "agent 已經在跑；不重複啟動。"
  exit 0
fi
echo "=== agent start $(date -Is) ===" >> "$AGENT_LOG"
nohup "$PY312" -u agent/agent.py >> "$AGENT_LOG" 2>&1 &
echo "agent pid $!"
