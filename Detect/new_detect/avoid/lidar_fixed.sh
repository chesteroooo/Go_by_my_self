#!/usr/bin/env bash
# =============================================================================
# lidar_fixed.sh — start the LSLIDAR M10P with its left/right handedness fixed.
#
# Use this INSTEAD OF:
#     roslaunch turn_on_wheeltec_robot wheeltec_lidar.launch rplidar_mode:=ls_M10P_uart
#
# The vendor driver publishes LaserScan angles clockwise while the message
# definition says counter-clockwise, so its /scan is mirrored about the forward
# axis: obstacles on the left come out on the right, with nothing to warn you.
# Measured against the Aurora depth camera 2026-12-01 — see scan_fix.py for the
# numbers, and for why TF cannot fix it (a mirror is not a rigid transform).
#
#     lslidar_driver_node --/scan_raw--> [scan_fix.py] --/scan--> everything
#
# Downstream (costmap_2d, move_base, the lidar perception layer) is untouched
# and reads a correct /scan.
#
# `scan_topic` is a private param of the driver node, so it cannot be overridden
# from a <include>; the node is therefore started here with the same settings as
# lsx10/lslidar_driver/launch/lslidar_serial.launch, changing only that one
# value. Keep in step if the vendor launch ever changes.
#
# !! 2026-12-09: the mirror turned out to be wrong (see scan_fix.py); scan_fix
# !! now passes the scan through by default. --raw is kept for compatibility.
#
# Usage:  ./lidar_fixed.sh            start
#         ./lidar_fixed.sh --raw      start WITHOUT the mirror, to re-test
# =============================================================================
# No `set -u`: ROS's own setup.bash dereferences unset vars (ROS_DISTRO) and
# would abort the script before the driver ever starts.
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MIRROR_ARG=""
[ "${1:-}" = "--raw" ] && MIRROR_ARG="--no-mirror" && echo "!! mirror DISABLED (--raw)"

source /opt/ros/noetic/setup.bash
source "$HOME/wheeltec_robot/devel/setup.bash"

rosrun lslidar_driver lslidar_driver_node \
    __name:=lslidar_driver_node \
    _lidar_name:=M10_P \
    _serial_port:=/dev/wheeltec_lidar \
    _interface_selection:=serial \
    _frame_id:=laser \
    _scan_topic:=scan_raw \
    _min_range:=0.15 _max_range:=100.0 \
    _use_gps_ts:=false _compensation:=false \
    _pubScan:=true _pubPointCloud2:=false _high_reflection:=false &
DRIVER=$!
sleep 3
python3 "$HERE/scan_fix.py" $MIRROR_ARG &
FIX=$!
echo "driver pid $DRIVER, scan_fix pid $FIX  —  /scan_raw -> /scan"
trap 'kill $DRIVER $FIX 2>/dev/null || true' INT TERM
wait
