#!/usr/bin/env python3
# =============================================================================
# bypass_policy.py — decide L0 pass / L1 bypass / L2 stop-and-report, and which
# side to go round. Decision only: it publishes a verdict and never touches
# /cmd_vel. safety_gate.py remains the only publisher of velocity.
#
# TWO MODES, and the difference between them is the whole point of this file.
#
#   MODE_BLIND  — geometry + lidar only, no road segmentation.
#   MODE_SEG    — segmentation available, so the road edge is known.
#   MODE_OPEN   — --open-road: the operator declares there is no verge to fall
#                 off (open paved area). The blind cap is replaced by
#                 --max-offset and the lidar alone decides whether the side
#                 lane is free. Only use it where that declaration is true.
#
# Why they cannot share one rule set:
#
#   The lidar is a 0.36 m slice. GRASS AND TARMAC LOOK IDENTICAL TO IT — both
#   are "nothing at that height". So "the lidar says that direction is clear"
#   means "nothing will hit you there", NOT "you can drive there". In an open
#   field this is at its most dangerous: both sides read wide open, and a
#   clearance-only rule will happily steer onto the verge.
#
#   Geometry has the same hole. The per-frame ground-plane fit includes the
#   grass, because grass IS flat ground. Nothing in the geometric layer can
#   separate the path from what is beside it.
#
#   So without segmentation NOTHING in the system knows where the road ends,
#   and the only honest safeguard is a hard cap on how far the car may move
#   sideways — a number derived from a surveyed path width, trusted blindly.
#   MODE_BLIND is therefore strictly more conservative, and refuses (L2) any
#   obstacle that would need more room than that cap. It is a fallback, not an
#   equivalent.
#
#   The old ros_test_bypass.py worked exactly this way and said so:
#       "「不出路面」的保證（現階段）：DODGE_OFFSET 上限由幾何決定 ...
#        之後 YOLO 路面模型訓練好，應改用 mask 邊界做即時檢查"
#   Note its arithmetic assumed a 0.35 m car. The real one is 0.65 m, so its
#   0.45 m cap was about twice as bold as intended. Recomputed below.
#
# The mode is never inferred silently: it is reported in every verdict, and a
# stale /road_bounds demotes MODE_SEG to MODE_BLIND with the cap reimposed,
# rather than carrying on with the last known road edge.
#
# INPUTS
#   /obstacle_extent  Float32MultiArray from tier1_geometry.py
#                     [dist, lat, lat_min, lat_max, height, n_pts, valid]
#   /clearance        Float32MultiArray from lidar_clearance.py
#                     36 sectors x 10 deg from -180, base_footprint, + = left
#                     (used for the rear check)
#   /lidar_points     Float32MultiArray from lidar_clearance.py, flat
#                     [x0, y0, x1, y1, ...] in base_footprint, + = left. Used to
#                     check that the lane the car would swing into is free.
#                     Sector minima cannot do that: the obstacle itself is the
#                     nearest return straight ahead, so a sector check vetoes
#                     every bypass of anything taller than the 0.36 m slice.
#   /road_bounds      Float32MultiArray — MODE_SEG only. NO PRODUCER EXISTS YET.
#                     [valid, lat_left, lat_right, lookahead_m, coverage]
#                     lat_left negative, lat_right positive, metres in
#                     base_footprint at `lookahead_m` ahead.
#                     ros_detect_dual.py does NOT provide this: its /floor_info
#                     carries a normalised lane-centring error, not a boundary
#                     in metres, and it opens the D435i directly, which is no
#                     longer fitted. Feeding MODE_SEG means running
#                     best_field_jetson.pt on /aurora/rect/image_raw and
#                     publishing the road edge in metres.
#
# OUTPUT
#   /bypass_decision  Float32MultiArray
#                     [level, side, offset_m, mode, reason_code]
#                     level 0=L0 pass, 1=L1 bypass, 2=L2 stop and report
#                     side  -1 left, 0 none, +1 right
#                     mode  0 BLIND, 1 SEG, 2 OPEN
#   /bypass_debug     String, one readable line.
#
# Usage:
#   python3 Detect/new_detect/avoid/bypass_policy.py              # auto mode
#   python3 Detect/new_detect/avoid/bypass_policy.py --force-blind
#   python3 Detect/new_detect/avoid/bypass_policy.py --open-road  # no verge
# =============================================================================
import argparse
import math
import os
import sys
import time

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np

# rospy is imported lazily so the decision core below can be imported by the
# offline simulator (straight_bypass.py --sim) on a machine without ROS.
try:
    import rospy
    from std_msgs.msg import Float32MultiArray, String
except ModuleNotFoundError:
    rospy = None

CAR_WIDTH_M = 0.65
HALF_W = CAR_WIDTH_M / 2.0
PASS_MARGIN_M = 0.10       # clearance to leave between bodywork and the obstacle.
                           # 0.10 -> 0.25 -> 0.15 -> 0.10 (operator's choice 2026-12-09).
                           # Odometry drift and depth error eat into this. --margin
H_PASS_M = 0.06            # at or below this, drive over it (L0)

# ---- MODE_BLIND cap -------------------------------------------------------
# Surveyed path width (CLAUDE.md, measured 2026-08-04): 1.84 m at 2 m ahead.
# Centred, the room each side is (1.84 - 0.65)/2 = 0.595 m. The car does not
# track perfectly centred, so reserve 0.15 m for that error and 0.09 m of plain
# safety. 0.595 - 0.15 - 0.09 = 0.355 -> 0.35 m. Anything needing more than
# this is refused as L2 in blind mode, because nothing can see the verge.
MAX_BLIND_OFFSET_M = 0.35

# ---- MODE_OPEN cap ---------------------------------------------------------
# With no verge to fall off, the limit is only how far it is reasonable to
# swing out for one obstacle. The lidar lane check below is what actually
# decides whether that side is free.
OPEN_MAX_OFFSET_M = 1.50

# ---- lidar checks ---------------------------------------------------------
SECTOR_DEG = 10.0
REAR_CLEAR_M = 0.6         # something on the rear quarter nearer than this blocks a
                           # pull-out. Was 2.0 m over 120-180 deg, i.e. including
                           # dead astern — the operator standing behind the car
                           # vetoed every bypass in the first field test (2026-12-09,
                           # "something behind at 1.36 m" on every frame). Someone
                           # directly behind is not in the way of a sideways swing.
CLOSING_MPS = 0.50         # ...or anything closing faster than this
REAR_ARC_DEG = (100.0, 160.0)  # rear-quarter arc checked, |bearing|
STALE_S = 0.6
# Aurora sits 0.15 m ahead of base_link (CLAUDE.md); Tier 1 distances are from
# the camera, lidar points are in base_footprint.
CAM_FWD_M = 0.15
# Lane the car will occupy while passing, as seen by the lidar: bodywork plus a
# little. Narrower than PASS_MARGIN on purpose — the Aurora-measured obstacle
# span is already PASS_MARGIN away from this lane, and the lidar seeing the same
# obstacle a few cm off must not veto its own bypass.
LANE_HALF_W = HALF_W + 0.05
# Tier 1 crops to ±30° azimuth. An extent edge sitting at that boundary is where
# the CROP ends, not where the obstacle ends — a wide thing seen up close looks
# narrow. Planning a swerve from it would aim straight into the hidden part.
FOV_HALF_DEG = 30.0
FOV_EDGE_TOL_M = 0.0
# ...unless the obstacle is tall enough for the lidar slice (0.36 m) to see it:
# then the lidar lane check sees its true extent and is the authority.
LIDAR_SEES_H_M = 0.40
# An obstacle the bodywork already clears by at least min(margin, this) is not
# in the way: L0, not a bypass and certainly not an L2. The first field test
# spent most of its time issuing L2 for a box 0.57 m to the RIGHT of the path.
# (Was a fixed 0.15 m tolerance on the NEEDED offset, which with a 0.10 m
# margin would have called a box 5 cm INSIDE the bodywork "beside the path".)
BESIDE_CLEAR_M = 0.10
# Along-track tolerance on the obstacle's front face, and how far past it the
# side lane must be free (unknown obstacle depth + half the car).
OBS_FRONT_TOL_M = 0.30
PASS_AFTER_M = 1.20
MIN_LANE_PTS = 3           # returns needed in the lane to call it blocked
OBS_SPAN_TOL_M = 0.08      # lidar returns this close to Tier 1's span are the obstacle itself

# reason codes, for the numeric topic
R_OK, R_LOW, R_NO_DATA, R_TOO_WIDE, R_OFF_ROAD, R_LIDAR, R_REAR = 0, 1, 2, 3, 4, 5, 6
MODE_BLIND, MODE_SEG, MODE_OPEN = 0, 1, 2
MODE_NAMES = {MODE_BLIND: "BLIND", MODE_SEG: "SEG", MODE_OPEN: "OPEN"}


# =============================================================================
# Decision core — pure functions, no ROS. The live node and the offline
# simulator both call these, so what is simulated is what runs.
# =============================================================================
def lane_is_clear(pts, x_obs, offset, span=None, margin=None):
    """Is the lane the car swings into free, per the lidar?

    pts    : Nx2 lidar points in base_footprint (x forward, y LEFT), or None.
    x_obs  : obstacle front face, metres ahead of base_footprint.
    offset : where the car centre goes, metres, + = right.

    Two zones:
      approach — before the obstacle, the whole band the car sweeps while
                 moving from 0 to `offset` must be empty;
      passing  — from the obstacle's front face to PASS_AFTER_M beyond it, the
                 displaced lane must be empty.
    The obstacle itself lies outside both by construction, which is exactly
    what the old sector-minimum check got wrong.

    span   : (lat_min, lat_max) of the obstacle from Tier 1. Its own returns are
             excluded, and then EVERYTHING ELSE must keep `margin` from the
             bodywork, like the obstacle does — walls included. Without this
             the lane only needed body + 5 cm, and a 2.1 m corridor was passed
             with 1 cm to the wall in simulation (2026-12-09).
             Without span, the old body + 5 cm lane is used.
    """
    if pts is None:
        return False, "no /lidar_points (restart lidar_clearance.py)"
    if len(pts) == 0:
        return True, ""
    x, yr = pts[:, 0], -pts[:, 1]
    half = LANE_HALF_W
    own = np.zeros(len(x), bool)
    if span is not None:
        half = HALF_W + (PASS_MARGIN_M if margin is None else margin)
        own = ((x >= x_obs - OBS_FRONT_TOL_M) & (x <= x_obs + PASS_AFTER_M)
               & (yr >= span[0] - OBS_SPAN_TOL_M) & (yr <= span[1] + OBS_SPAN_TOL_M))
    lo = min(0.0, offset) - half
    hi = max(0.0, offset) + half
    approach = (x > 0.2) & (x < x_obs - OBS_FRONT_TOL_M) & (yr > lo) & (yr < hi)
    passing = ((x >= x_obs - OBS_FRONT_TOL_M) & (x <= x_obs + PASS_AFTER_M)
               & (np.abs(yr - offset) < half))
    hit = (approach | passing) & ~own
    if int(hit.sum()) >= MIN_LANE_PTS:
        k = np.where(hit)[0]
        j = k[np.argmin(np.hypot(x[k], yr[k]))]
        return False, "lidar: lane blocked at %.2f m ahead, lat %+.2f m" % (x[j], yr[j])
    return True, ""


def side_room(pts, x_obs, side, edge):
    """Free lateral room on one side, per the lidar: distance from the path
    centre to the nearest return beyond the obstacle's edge on that side,
    between the car and PASS_AFTER_M past the obstacle. inf if nothing."""
    if pts is None or len(pts) == 0:
        return float("inf")
    x, yr = pts[:, 0], -pts[:, 1]
    k = ((x > 0.2) & (x < x_obs + PASS_AFTER_M)
         & (yr * side > max(edge * side, 0.0) + 0.20))
    return float(np.min(yr[k] * side)) if k.any() else float("inf")


def decide_core(ext, mode, cap, road=None, lane_check=None, rear_check=None,
                prefer_right=False, margin=PASS_MARGIN_M, room_fn=None):
    """Returns (level, side, offset, mode, reason_code, text).

    ext        : [dist, lat, lat_min, lat_max, height, n_pts, valid] (Tier 1)
    mode       : MODE_BLIND / MODE_SEG / MODE_OPEN
    cap        : max |offset| for BLIND / OPEN
    road       : [valid, lat_left, lat_right, ...] for MODE_SEG
    lane_check : f(offset, dist) -> (ok, why)
    rear_check : f(side) -> (ok, why)
    """
    if ext is None or len(ext) < 7 or ext[6] < 0.5:
        return 2, 0, 0.0, mode, R_NO_DATA, "L2 STOP: no valid obstacle data"
    dist, _lat, lat_min, lat_max, height = ext[:5]
    mname = MODE_NAMES[mode]

    if height <= H_PASS_M:
        return 0, 0, 0.0, mode, R_LOW, ("L0 pass: %.2f m high, drive over it [%s]"
                                        % (height, mname))

    need_r = lat_max + HALF_W + margin     # our centre must be right of this
    need_l = lat_min - HALF_W - margin
    fov_lat = max(dist, 0.0) * math.tan(math.radians(FOV_HALF_DEG)) - FOV_EDGE_TOL_M
    # The obstacle may already be entirely to one side of the car (Tier 1
    # reports the wider WATCH corridor too). Then there is nothing to dodge, and
    # "bypass left by +0.17 m" — a move to the RIGHT — must not be emitted.
    beside = min(margin, BESIDE_CLEAR_M)
    if (lat_min - HALF_W >= beside) or (-lat_max - HALF_W >= beside):
        return 0, 0, 0.0, mode, R_LOW, ("L0 pass: obstacle %.2f m is beside the "
                                        "path (span %+.2f..%+.2f) [%s]"
                                        % (dist, lat_min, lat_max, mname))
    order = [(+1, need_r), (-1, need_l)]
    if not prefer_right:
        if room_fn is not None:
            # Go round on the side with more space (2026-12-09: the car kept
            # choosing the narrow side of a corridor). Ties -> smaller swerve.
            rooms = {+1: room_fn(+1, lat_max), -1: room_fn(-1, lat_min)}
            order.sort(key=lambda s: (-min(rooms[s[0]], 50.0), abs(s[1])))
        else:
            order.sort(key=lambda s: abs(s[1]))

    notes = []
    for side, offset in order:
        name = "right" if side > 0 else "left"
        edge = lat_max if side > 0 else lat_min
        if abs(edge) >= fov_lat and height < LIDAR_SEES_H_M:
            notes.append("%s edge %+.2f m is at the camera's ±%.0f° limit — true "
                         "width unknown" % (name, edge, FOV_HALF_DEG))
            continue
        if mode == MODE_SEG:
            lat_left, lat_right = road[1], road[2]
            limit = (lat_right - HALF_W) if side > 0 else (lat_left + HALF_W)
            ok = (offset <= limit) if side > 0 else (offset >= limit)
            if not ok:
                notes.append("%s needs %+.2f m, road edge allows %+.2f" %
                             (name, offset, limit))
                continue
        elif abs(offset) > cap:
            notes.append("%s needs %+.2f m, %s cap is %.2f" %
                         (name, offset, mname.lower(), cap))
            continue
        if lane_check is not None:
            ok, why = lane_check(offset, dist)
            if not ok:
                notes.append("%s: %s" % (name, why))
                continue
        if rear_check is not None:
            ok, why = rear_check(side)
            if not ok:
                notes.append("%s: %s" % (name, why))
                continue
        return (1, side, offset, mode, R_OK,
                "L1 bypass %s by %+.2f m [%s]: obstacle %.2f m, span %+.2f..%+.2f, "
                "h %.2f m" % (name, offset, mname, dist, lat_min, lat_max, height))

    code = R_OFF_ROAD if mode == MODE_SEG else R_TOO_WIDE
    if any("lidar" in n for n in notes):
        code = R_LIDAR
    if any("behind" in n for n in notes):
        code = R_REAR
    return (2, 0, 0.0, mode, code,
            "L2 STOP and report [%s]: obstacle %.2f m span %+.2f..%+.2f h %.2f m — %s"
            % (mname, dist, lat_min, lat_max, height, "; ".join(notes) or "no route"))


# =============================================================================
# ROS node
# =============================================================================
class Policy(object):
    def __init__(self, args):
        self.args = args
        self.ext = self.ext_t = None
        self.clr = self.clr_t = None
        self.prev_clr = None
        self.prev_clr_t = None
        self.pts = self.pts_t = None
        self.road = self.road_t = None
        self.last = ""
        self.pub = rospy.Publisher("/bypass_decision", Float32MultiArray, queue_size=1)
        self.pub_dbg = rospy.Publisher("/bypass_debug", String, queue_size=1)
        rospy.Subscriber("/obstacle_extent", Float32MultiArray, self.on_ext, queue_size=1)
        rospy.Subscriber("/clearance", Float32MultiArray, self.on_clr, queue_size=1)
        rospy.Subscriber("/lidar_points", Float32MultiArray, self.on_pts, queue_size=1)
        rospy.Subscriber("/road_bounds", Float32MultiArray, self.on_road, queue_size=1)

    def on_ext(self, m):
        self.ext, self.ext_t = list(m.data), time.time()

    def on_clr(self, m):
        now = time.time()
        if self.clr is not None:
            self.prev_clr, self.prev_clr_t = self.clr, self.clr_t
        self.clr, self.clr_t = np.asarray(m.data, np.float32), now

    def on_pts(self, m):
        self.pts = np.asarray(m.data, np.float32).reshape(-1, 2)
        self.pts_t = time.time()

    def on_road(self, m):
        self.road, self.road_t = list(m.data), time.time()

    def fresh(self, t):
        return t is not None and time.time() - t < STALE_S

    def sector_of(self, bearing_deg):
        return int(np.clip((bearing_deg + 180.0) / SECTOR_DEG, 0, len(self.clr) - 1))

    def room(self, side, edge):
        if not self.fresh(self.pts_t) or self.ext is None:
            return float("inf")
        return side_room(self.pts, self.ext[0] + CAM_FWD_M, side, edge)

    def lane_check(self, offset, dist):
        if not self.fresh(self.pts_t):
            return False, "lidar: no fresh /lidar_points (restart lidar_clearance.py)"
        return lane_is_clear(self.pts, dist + CAM_FWD_M, offset,
                             span=(self.ext[2], self.ext[3]), margin=self.args.margin)

    def rear_is_clear(self, side):
        """Nothing behind on the side we are about to swing into.

        Checks distance and, by differencing successive scans, whether it is
        closing. The lidar cannot tell a person from a post, and for this
        decision it does not need to: anything approaching from behind is a
        reason not to pull out. This is the check the old ros_test_bypass.py
        called 防後方自行車.
        """
        if not self.fresh(self.clr_t):
            return False, "lidar stale"
        a0, a1 = REAR_ARC_DEG
        lo, hi = (a0, a1) if side < 0 else (-a1, -a0)
        idx = [self.sector_of(b) for b in np.arange(lo, hi, SECTOR_DEG)]
        near = float(np.min(self.clr[idx]))
        if near < self.args.rear_clear:
            return False, "something behind at %.2f m" % near
        if self.prev_clr is not None and self.prev_clr_t is not None:
            dt = self.clr_t - self.prev_clr_t
            if dt > 1e-3:
                prev = float(np.min(self.prev_clr[idx]))
                if np.isfinite(prev) and np.isfinite(near):
                    closing = (prev - near) / dt
                    if closing > CLOSING_MPS:
                        return False, "something closing behind at %.2f m/s" % closing
        return True, ""

    def decide(self):
        if not self.fresh(self.ext_t):
            return 2, 0, 0.0, MODE_BLIND, R_NO_DATA, "L2 STOP: no valid obstacle data"
        seg = (not self.args.force_blind and not self.args.open_road
               and self.fresh(self.road_t) and self.road and self.road[0] > 0.5)
        if seg:
            mode, cap = MODE_SEG, 0.0
        elif self.args.open_road:
            mode, cap = MODE_OPEN, self.args.max_offset
        else:
            mode, cap = MODE_BLIND, MAX_BLIND_OFFSET_M
        return decide_core(self.ext, mode, cap, road=self.road,
                           lane_check=self.lane_check,
                           rear_check=None if self.args.no_rear else self.rear_is_clear,
                           prefer_right=self.args.prefer_right,
                           margin=self.args.margin,
                           room_fn=self.room)

    def spin(self):
        rate = rospy.Rate(10.0)
        while not rospy.is_shutdown():
            level, side, offset, mode, code, txt = self.decide()
            m = Float32MultiArray()
            m.data = [float(level), float(side), float(offset), float(mode), float(code)]
            self.pub.publish(m)
            self.pub_dbg.publish(String(txt))
            key = txt.split(":")[0]
            if key != self.last:
                (rospy.logwarn if level == 2 else rospy.loginfo)(txt)
                self.last = key
            rate.sleep()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--force-blind", action="store_true",
                    help="ignore /road_bounds even when fresh — for testing the "
                         "fallback, and for running before the segmentation node "
                         "exists")
    ap.add_argument("--open-road", action="store_true",
                    help="MODE_OPEN: no verge to fall off; cap the swing-out at "
                         "--max-offset and let the lidar decide the side lane")
    ap.add_argument("--max-offset", type=float, default=OPEN_MAX_OFFSET_M,
                    help="MODE_OPEN swing-out cap, m (default %(default)s)")
    ap.add_argument("--margin", type=float, default=PASS_MARGIN_M,
                    help="clearance between bodywork and obstacle when passing, m "
                         "(default %(default)s; straight_bypass.py --margin must match)")
    ap.add_argument("--rear-clear", type=float, default=REAR_CLEAR_M,
                    help="something behind nearer than this blocks a pull-out, m "
                         "(default %(default)s)")
    ap.add_argument("--no-rear", action="store_true",
                    help="skip the rear-quarter check entirely (test runs with "
                         "people around the car)")
    ap.add_argument("--prefer-right", action="store_true",
                    help="always try right first instead of the cheaper side. "
                         "Predictable for people sharing the path; the old "
                         "ros_test_bypass.py behaved this way")
    args, _ = ap.parse_known_args()
    if rospy is None:
        sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")

    rospy.init_node("bypass_policy")
    mode = ("OPEN cap %.2f m" % args.max_offset if args.open_road
            else "blind cap %.2f m" % MAX_BLIND_OFFSET_M)
    rospy.loginfo("car %.2f m, pass margin %.2f m, %s, rear clear %.1f m",
                  CAR_WIDTH_M, args.margin, mode, args.rear_clear)
    if args.force_blind:
        rospy.logwarn("FORCED BLIND — /road_bounds ignored")
    if args.open_road:
        rospy.logwarn("OPEN ROAD — no verge check; only valid where there is no verge")
    rospy.logwarn("decision only: this node never publishes /cmd_vel")
    Policy(args).spin()


if __name__ == "__main__":
    main()
