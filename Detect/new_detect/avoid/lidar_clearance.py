#!/usr/bin/env python3
# =============================================================================
# lidar_clearance.py — the 360-degree half of the obstacle layer.
#
# Tier 1 (tier1_geometry.py) answers "is there something in my forward path and
# how tall is it" from the Aurora. It covers the central ±30° only, so the
# moment the car turns it is steering into unseen ground. This node is the other
# half: the M10P sees all the way round, 12 Hz, 0.216° resolution.
#
# WHAT EACH SENSOR CANNOT DO — this is not redundancy, the two are blind along
# orthogonal axes and both are needed:
#
#   Aurora  : a dense volume, so it knows HEIGHT -> can tell "drive over it"
#             (< 6 cm) from "stop". Covers ±30° forward. Blind to the sides and
#             rear entirely.
#   M10P    : one horizontal SLICE at 0.36 m, so it has no height at all.
#             Covers 360°. Blind to anything that does not cross 0.36 m.
#
#   Demonstrated on this robot 2026-12-01: a 0.33 m box directly ahead at
#   0.51 m. The Aurora reported it (STOP, h 0.33 m, 354 pts). The lidar's
#   nearest forward return was 2.337 m — the slice passes clean over the box.
#
# THEREFORE, and this is the rule the consumer must follow:
#   * The lidar may only ever make the decision MORE conservative. Take the
#     nearer of the two.
#   * "The lidar sees nothing" is NOT clearance. It cannot see low objects, so
#     it can never be the thing that authorises motion.
#   * position.z here is 0.0 because the lidar HAS NO HEIGHT INFORMATION. Do not
#     read that as "flat, drive over it" — that is exactly the silent failure
#     this whole layer exists to avoid.
#
# INPUT   /scan  — must be the CORRECTED scan. Start the lidar with
#                  avoid/lidar_fixed.sh, not the vendor launch, or left and
#                  right are swapped (see scan_fix.py).
#         TF base_footprint -> laser (measured here: x -0.05, z 0.36, yaw 180°).
#
# OUTPUT  /lidar_obstacle  geometry_msgs/Pose, same repurposed convention as
#                          /obstacle_info so the gate can fuse them trivially:
#           orientation.w : 1.0 valid, 0.0 UNKNOWN (no scan / stale)
#           orientation.x : 1.0 = something in the forward brake corridor
#           orientation.y : fraction of the scan that returned a valid range
#           orientation.z : 0.0 (unused)
#           position.x    : distance ahead to the nearest corridor obstacle, m,
#                           measured from the Aurora (base_footprint + 0.15 m)
#                           like Tier 1; only returns ahead of the nose count
#           position.y    : its lateral offset, left −, right + , m
#           position.z    : 0.0 — NO HEIGHT. See above.
#
#         /clearance       std_msgs/Float32MultiArray — nearest range per
#                          sector, all the way round, for turning decisions.
#                          data[i] covers bearing [-180 + i*SECTOR_DEG,
#                          -180 + (i+1)*SECTOR_DEG) in base_footprint, 0 = front,
#                          + = left. inf where nothing returned.
#
#         /lidar_points    std_msgs/Float32MultiArray, flat [x0, y0, x1, y1, ...]
#                          — every valid return in base_footprint (+ = left).
#                          bypass_policy.py checks the lane it would swing
#                          into against these; sector minima cannot, because
#                          the obstacle itself is always the nearest return
#                          straight ahead.
#
#         /lidar_debug     std_msgs/String, one readable line.
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   python3 Detect/new_detect/avoid/lidar_clearance.py
# =============================================================================
import argparse
import math
import os
import sys

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
           "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arc_corridor import CurvatureSource, arc_corridor  # noqa: E402

try:
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Pose, Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, Float32MultiArray, MultiArrayDimension, String
except ModuleNotFoundError as e:
    sys.exit("%s — source ROS first:\n  source /opt/ros/noetic/setup.bash" % e)

CAR_WIDTH_M = 0.65
SIDE_MARGIN_M = 0.05       # matches tier1_geometry's --margin default in use
MAX_RANGE_M = 6.0          # beyond this the reading is not actionable
MIN_RANGE_M = 0.20         # below the declared 0.15 m, with margin
SECTOR_DEG = 10.0          # /clearance resolution
MIN_PTS = 3                # a corridor hit needs this many returns, not one
# The forward brake corridor starts at the NOSE, not at base_footprint: returns
# beside the bodywork are not ahead of the car, and driving forward does not
# bring them closer. Counting them made the gate crawl whenever the car ran
# alongside an obstacle with a 0.15 m gap (2026-12-09, "obstacle 0.56 m" held
# constant while passing). 0.40 m = half the ASSUMED 0.9 m chassis, minus a bit.
NOSE_X_M = 0.40
# The gate's braking envelope (safety_gate.py) was sized against Tier 1, whose
# distances are measured from the Aurora, 0.15 m ahead of base_footprint.
# Report the lidar distance from the same reference so the two are comparable.
CAM_FWD_M = 0.15

# Fallback only; the live TF is preferred. Measured: the lidar faces backwards.
FALLBACK_TF = (-0.05, math.pi)


class LidarClearance(object):
    def __init__(self, args, offx, yaw):
        self.args = args
        self.offx, self.yaw = offx, yaw
        self.half_w = CAR_WIDTH_M / 2.0 + args.margin
        self.n_sectors = int(round(360.0 / SECTOR_DEG))
        self.pub = rospy.Publisher("/lidar_obstacle", Pose, queue_size=1)
        self.pub_clear = rospy.Publisher("/clearance", Float32MultiArray, queue_size=1)
        self.pub_pts = rospy.Publisher("/lidar_points", Float32MultiArray, queue_size=1)
        self.pub_dbg = rospy.Publisher("/lidar_debug", String, queue_size=1)
        self.last = ""
        # Bend the forward brake corridor along the requested arc (arc_corridor.py)
        self.curv = CurvatureSource()
        rospy.Subscriber("/cmd_vel_raw", Twist, self.curv.on_twist, queue_size=1)
        rospy.Subscriber("/planned_curvature", Float32, self.curv.on_planned, queue_size=1)
        rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=1)

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, np.float32)
        n = len(r)
        if n == 0:
            return
        a = msg.angle_min + np.arange(n) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, MIN_RANGE_M)) & (r < MAX_RANGE_M)
        valid_frac = float(ok.mean())

        out = Pose()
        if ok.sum() < MIN_PTS:
            out.orientation.w = 0.0
            out.orientation.x = 1.0          # fail-closed, like Tier 1
            self.pub.publish(out)
            self._say("UNKNOWN: only %d valid returns" % int(ok.sum()))
            return

        # laser frame -> base_footprint. A rigid transform only; the scan's
        # handedness must already be correct (scan_fix.py), because no rotation
        # here can undo a mirror.
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        bx = lx * math.cos(self.yaw) - ly * math.sin(self.yaw) + self.offx
        by = lx * math.sin(self.yaw) + ly * math.cos(self.yaw)
        pm = Float32MultiArray()
        pm.data = np.stack([bx, by], axis=1).astype(np.float32).ravel().tolist()
        self.pub_pts.publish(pm)
        bearing = np.degrees(np.arctan2(by, bx))
        rng = np.hypot(bx, by)

        # --- 360-degree sector clearance, for turning decisions ---
        idx = np.clip(((bearing + 180.0) / SECTOR_DEG).astype(int), 0, self.n_sectors - 1)
        sect = np.full(self.n_sectors, np.inf, np.float32)
        np.minimum.at(sect, idx, rng)
        cm = Float32MultiArray()
        dim = MultiArrayDimension()
        dim.label = "bearing_sectors_%ddeg_from_-180" % int(SECTOR_DEG)
        dim.size = self.n_sectors
        dim.stride = self.n_sectors
        cm.layout.dim = [dim]
        cm.data = sect.tolist()
        self.pub_clear.publish(cm)

        # --- forward brake corridor ---
        kappa = self.curv.kappa()
        arc_mask, s_arc = arc_corridor(bx, -by, kappa, self.half_w)
        in_corridor = arc_mask & (bx > NOSE_X_M)
        out.orientation.w = 1.0
        out.orientation.y = valid_frac
        if int(in_corridor.sum()) >= MIN_PTS:
            d = s_arc[in_corridor]
            # Same rule as Tier 1: the MIN_PTS-th nearest, so a single stray
            # return cannot brake the car, and the answer stays pessimistic.
            k = np.argpartition(d, MIN_PTS - 1)[:MIN_PTS]
            j = k[d[k].argmax()]
            sel = np.where(in_corridor)[0][j]
            out.orientation.x = 1.0
            out.position.x = float(s_arc[sel]) - CAM_FWD_M   # along the arc, Aurora ref
            out.position.y = float(-by[sel])     # by is +left; convention is +right
            txt = "corridor %.2f m  lat %+.2f m  (%d pts in corridor)" % (
                out.position.x, out.position.y, int(in_corridor.sum()))
        else:
            out.orientation.x = 0.0
            out.position.x = MAX_RANGE_M
            txt = "corridor clear (>%.1f m)" % MAX_RANGE_M
        out.position.z = 0.0                      # no height, ever
        self.pub.publish(out)

        # left / right / rear summary, the part Tier 1 structurally cannot give
        def arc(lo, hi):
            s = (bearing >= lo) & (bearing < hi)
            return float(rng[s].min()) if s.any() else float("inf")
        txt += "  | L %.2f  R %.2f  rear %.2f  valid %.0f%%" % (
            arc(60, 120), arc(-120, -60), min(arc(150, 180), arc(-180, -150)),
            100 * valid_frac)
        self._say(txt)

    def _say(self, txt):
        self.pub_dbg.publish(String(txt))
        key = txt.split(":")[0].split("  |")[0][:14]
        if key != self.last:
            rospy.loginfo(txt)
            self.last = key


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--margin", type=float, default=SIDE_MARGIN_M,
                    help="clearance each side of the bodywork, m (default %(default)s)")
    ap.add_argument("--laser-yaw", type=float, default=None,
                    help="override base->laser yaw in degrees (default: read TF)")
    args, _ = ap.parse_known_args()

    rospy.init_node("lidar_clearance")
    offx, yaw = FALLBACK_TF
    if args.laser_yaw is not None:
        yaw = math.radians(args.laser_yaw)
        rospy.loginfo("laser yaw forced to %.0f deg", args.laser_yaw)
    else:
        try:
            buf = tf2_ros.Buffer()
            tf2_ros.TransformListener(buf)
            tr = buf.lookup_transform("base_footprint", "laser", rospy.Time(0),
                                      rospy.Duration(5.0))
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            offx = tr.transform.translation.x
            rospy.loginfo("laser TF: x=%.3f yaw=%.0f deg", offx, math.degrees(yaw))
        except Exception as e:
            rospy.logwarn("no base_footprint->laser TF (%s); fallback x=%.2f yaw=%.0f",
                          e, offx, math.degrees(yaw))
    rospy.logwarn("the lidar has NO height information — it must never be the "
                  "reason the car decides it is clear to move")
    LidarClearance(args, offx, yaw)
    rospy.spin()


if __name__ == "__main__":
    main()
