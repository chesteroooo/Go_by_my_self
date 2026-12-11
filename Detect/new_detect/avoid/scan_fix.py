#!/usr/bin/env python3
# =============================================================================
# scan_fix.py — republish the M10P scan with its left/right handedness fixed.
#
# !! CORRECTION 2026-12-09: the mirror below was WRONG and is now OFF by
# !! default. The Aurora reference it was checked against (Tier 1's lateral)
# !! was itself mirrored. Against the raw Aurora cloud and a physical object at
# !! the car's front-left, the raw /scan_raw is the correct one. The original
# !! analysis is kept below for the record.
#
# WHY (original, superseded)
#   sensor_msgs/LaserScan defines angle as increasing COUNTER-clockwise, and
#   the lslidar driver for this M10P publishes it clockwise. The result is a
#   scan mirrored about the forward axis: obstacles on the left are reported on
#   the right. Nothing warns you — the data looks perfectly plausible.
#
#   Measured 2026-12-01 by cross-checking against the Aurora depth camera, which
#   has an independent view of the same scene. Nearest return per 10-degree
#   bearing bin, in base_footprint:
#
#         bearing     -30..-20  -20..-10  -10..0   0..10   10..20  20..30   RMS
#     Aurora            1.23      2.09     1.96    1.94     1.96    1.89      -
#     scan as-is        1.77      2.21     2.29    2.29     2.33    1.24    0.426
#     scan mirrored     1.24      2.33     2.29    2.29     2.21    1.77    0.243
#
#   The Aurora sees a near object at -30..-20 (left) at 1.23 m. Mirrored, the
#   lidar puts it in the same bin at 1.24 m; as-is, it puts it on the opposite
#   side. (The residual 0.24 m is expected: the lidar slices at 0.36 m while
#   these Aurora points are above 0.40 m, so they cut furniture at different
#   heights. The diagnostic signal is WHICH BIN the near object lands in, and
#   that is unambiguous.)
#
# THIS CANNOT BE FIXED IN TF. A mirror is not a rigid transform — no rotation
# or translation produces one — so a static_transform_publisher can never undo
# it. It has to be corrected in the data, which is what this node does.
#
# The driver's launch has no angle-direction option (checked), so the wiring is:
#     lslidar_driver_node  --/scan_raw-->  [scan_fix]  --/scan-->  everything
# which leaves every downstream consumer (costmap_2d, move_base, the lidar
# perception layer) untouched and reading a correct /scan. Use
# avoid/lidar_fixed.launch, which starts both halves wired this way.
#
# For a full symmetric sweep (this lidar: -180..+180, 1667 points, 0.216 deg)
# mirroring is exactly a reversal of the ranges array — the i-th angle of the
# reversed scan equals the negated angle of the original's (n-1-i)-th. The node
# checks that symmetry and refuses to pretend otherwise if it does not hold.
#
# Usage:
#   roslaunch Detect/new_detect/avoid/lidar_fixed.launch
#   # or standalone, against a driver already publishing /scan_raw:
#   python3 Detect/new_detect/avoid/scan_fix.py
#   python3 Detect/new_detect/avoid/scan_fix.py --no-mirror   # passthrough
# =============================================================================
import argparse
import sys

try:
    import rospy
    from sensor_msgs.msg import LaserScan
except ModuleNotFoundError:
    sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")


class ScanFix(object):
    def __init__(self, args):
        self.args = args
        self.warned = False
        self.n = 0
        self.pub = rospy.Publisher(args.out, LaserScan, queue_size=1)
        rospy.Subscriber(args.src, LaserScan, self.on_scan, queue_size=1)

    def on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        if self.args.mirror:
            # Reversal is an exact mirror only when the sweep is symmetric about
            # zero. Check rather than assume: a truncated or offset sweep would
            # need the angles rebuilt, and silently reversing it would introduce
            # a bearing error instead of removing one.
            if abs(msg.angle_min + msg.angle_max) > abs(msg.angle_increment):
                if not self.warned:
                    rospy.logerr("sweep is not symmetric (%.3f..%.3f rad) — "
                                 "reversal would NOT be a true mirror. Passing "
                                 "through unchanged.", msg.angle_min, msg.angle_max)
                    self.warned = True
                out.ranges = msg.ranges
                out.intensities = msg.intensities
            else:
                out.ranges = list(msg.ranges)[::-1]
                out.intensities = list(msg.intensities)[::-1] if msg.intensities else []
        else:
            out.ranges = msg.ranges
            out.intensities = msg.intensities

        self.pub.publish(out)
        self.n += 1
        if self.n == 1:
            rospy.loginfo("%s -> %s, %d points, %.1f..%.1f deg, mirror=%s",
                          self.args.src, self.args.out, len(msg.ranges),
                          msg.angle_min * 57.2958, msg.angle_max * 57.2958,
                          self.args.mirror)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default="/scan_raw", help="input (default %(default)s)")
    ap.add_argument("--out", default="/scan", help="output (default %(default)s)")
    # Default is now PASSTHROUGH. The 2026-12-01 "mirror" finding was made
    # against Tier 1, whose lateral axis was itself mirrored (see
    # tier1_geometry.ground_frame). Re-checked 2026-12-09 against the RAW
    # Aurora cloud with an object at the car's front-left: the mirrored scan
    # put it on the right, the raw scan is correct. --mirror restores the old
    # behaviour.
    ap.add_argument("--mirror", dest="mirror", action="store_true", default=False,
                    help="reverse the scan (the old, wrong default)")
    ap.add_argument("--no-mirror", dest="mirror", action="store_false",
                    help="pass through unchanged (default)")
    args, _ = ap.parse_known_args()

    rospy.init_node("scan_fix")
    ScanFix(args)
    rospy.spin()


if __name__ == "__main__":
    main()
