#!/usr/bin/env bash
# pc_view.sh — show straight_bypass's autopilot (bird's-eye) view on THIS PC.
#
# The control program runs on the Jetson; it only sends small snapshots on the
# Jetson's 127.0.0.1:8767. This script opens an ssh tunnel to that port
# (outbound only — fine under WSL NAT) and draws the view here, on the right
# half of the screen. SPACE / q typed in the window go back to the car.
#
#   bash pc_view.sh                          # view only; leave it open, it
#                                            # (re)connects whenever straight_bypass
#                                            # runs on the Jetson (started over ssh)
#   bash pc_view.sh --length 10 --speed 0.6  # also start straight_bypass on the
#                                            # Jetson, in this terminal
#
# Env: ROBOT (default wheeltec@10.0.11.2), VIEW_PORT (default 8767),
#      VIEW_SIDE (right|left).
set -u
ROBOT=${ROBOT:-wheeltec@10.0.11.2}
PORT=${VIEW_PORT:-8767}
SIDE=${VIEW_SIDE:-right}
HERE=$(cd "$(dirname "$0")" && pwd)

if [ -z "${DISPLAY:-}" ]; then
    echo "沒有 DISPLAY —— 這台 PC 開不了視窗（WSL 需要 WSLg）" >&2
    exit 1
fi

pids=()
cleanup() { for p in "${pids[@]}"; do pkill -P "$p" 2>/dev/null; kill "$p" 2>/dev/null; done; }
trap cleanup EXIT INT TERM

# Tunnel, restarted if it drops (robot rebooted, Wi-Fi blip, ...).
(
    while true; do
        ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
            -o ServerAliveCountMax=2 -o ConnectTimeout=5 \
            -L "$PORT:127.0.0.1:$PORT" "$ROBOT" 2>/dev/null
        sleep 2
    done
) &
pids+=($!)

python3 "$HERE/bev_view.py" --connect "127.0.0.1:$PORT" --side "$SIDE" &
VPID=$!
pids+=($VPID)

if [ $# -gt 0 ]; then
    # Run the car in this terminal. ssh -t gives it a tty for SPACE / q; it
    # sees SSH_CONNECTION and so sends its view here instead of the Jetson desktop.
    ssh -t "$ROBOT" "source /opt/ros/noetic/setup.bash; \
        cd ~/Go_by_my_self/Detect/new_detect/avoid && \
        python3 straight_bypass.py --view pc $(printf '%q ' "$@")"
else
    echo "俯瞰視窗已開（PC 右半邊）。在 Jetson 上跑 straight_bypass.py 就會接上；Ctrl-C 關閉"
    wait "$VPID"          # closing the window ends the script (and the tunnel)
fi
