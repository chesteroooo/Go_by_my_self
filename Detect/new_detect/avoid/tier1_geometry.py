#!/usr/bin/env python3
# =============================================================================
# tier1_geometry.py — the GEOMETRIC obstacle layer. This is the layer that is
# allowed to decide "brake".
#
# It answers exactly one question, every frame, with no neural network:
#   "On the ground I am about to drive over, is there anything sticking up,
#    how far ahead, and how tall?"
#
# WHY NOT JUST RECOGNISE THINGS
#   The Aurora's on-board segmentation is `coco80` — and class 0 is literally
#   named `(null)`. Those 81 classes contain person/bicycle/car/dog but NOT
#   cardboard box, traffic cone, kerb, puddle, fallen branch, extension cord or
#   site fencing. To a recogniser those are not "uncertain", they are
#   "nothing there" — it fails silently and you drive into them. That is the
#   whole thesis of paper/PLAN.md. Geometry does not care what an object is:
#   anything above the ground plane is an obstacle.
#   Recognition belongs in Tier 2, where it refines the RESPONSE (stop vs steer
#   around vs ignore). Tier 2 must never be able to cancel a Tier 1 detection.
#
# WHY FIT THE GROUND EVERY FRAME INSTEAD OF USING FIXED EXTRINSICS
#   A 2° pose error becomes a 10.5 cm height error at 3 m (3·tan2°), and the
#   "can drive over it" threshold here is 6 cm — so a 2° error either turns the
#   whole road into obstacles or hides real ones. Mounts get knocked, masts
#   loosen, tyre pressure changes, and real ground has camber and slope.
#   This is not hypothetical on this robot: the `base_to_camera` static TF says
#   0.31 m / 0° pitch while the mount measures 0.73 m / 2.7°. Per-frame fitting
#   is immune to all of it, and to the missing `camera_depth_optical_frame`
#   transform as well.
#
# INPUT  /aurora/rect/points  (from aurora_sensor_bridge.py)
#   Organised PointCloud2, metric XYZ per pixel, camera optical frame
#   (X right, Y down, Z forward). Already metric, so NO intrinsics are needed —
#   which matters because the Aurora's 416x224 depth is a wide-angle projection
#   (133° x 100°), not a pinhole, and must never be reprojected by hand.
#
# OUTPUT /obstacle_info (geometry_msgs/Pose, repurposed — same convention as
#        /floor_info and /target_info elsewhere in this repo)
#   orientation.w : 1.0 = reading valid; 0.0 = UNKNOWN. **0.0 means STOP**, not
#                   "clear" — see the fail-closed note below.
#   orientation.x : 1.0 = STOP — obstacle inside the brake corridor AND closer
#                   than STOP_DISTANCE_M. position.x always carries the true
#                   distance, so a consumer can apply its own speed-dependent
#                   threshold instead.
#   orientation.y : ground-plane inlier ratio (fit quality, 0..1)
#   orientation.z : fitted camera height above ground (m) — sanity/diagnostic
#   position.x    : distance ahead to the nearest brake-corridor obstacle (m);
#                   MAX_RANGE_M when the corridor is clear
#   position.y    : its lateral offset (left −, right +) (m)
#   position.z    : its height above the ground plane (m)
#
# OUTPUT /obstacle_debug (std_msgs/String) — one human-readable line per frame,
#        including the wider WATCH corridor, for tuning and for the log.
#
# FAIL-CLOSED
#   If the ground plane cannot be fitted — too few points, the dominant plane is
#   a wall rather than the floor, implausible camera height — this node does NOT
#   report "clear". It publishes orientation.w = 0.0 (UNKNOWN), and whatever
#   consumes this must treat UNKNOWN exactly like an obstacle. A perception
#   layer that reports "nothing there" when it actually cannot see is the single
#   most dangerous failure mode available to it.
#
# This node is deliberately PER-FRAME and stateless about obstacles: no N-of-M
# smoothing, no hysteresis. Temporal confirmation is a policy decision and
# belongs in the gate node that owns /cmd_vel, not in the sensor.
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   python3 Detect/new_detect/aurora/aurora_sensor_bridge.py &   # must be running
#   python3 Detect/new_detect/avoid/tier1_geometry.py
#   python3 Detect/new_detect/avoid/tier1_geometry.py --quiet    # no per-frame print
# =============================================================================
import argparse
import math
import os
import sys
import time

# MUST be set before numpy is imported. numpy's OpenBLAS starts one thread per
# core and BUSY-WAITS between calls, so the per-frame SVD in the plane fit —
# microseconds of actual work on a 1400x3 matrix — pins every core on this
# 6-core, 10 W board. Measured: 441% CPU (4.4 cores, all six at 79-100% @ max
# clock) before, 17.9% after, and the output rate went UP from 13.2 to 13.9 Hz
# because the threads had been fighting each other. Leaving this to the caller's
# environment is not good enough: a safety node must not depend on being
# launched with the right env.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
           "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arc_corridor import CurvatureSource, arc_corridor  # noqa: E402

try:
    import rospy
    from geometry_msgs.msg import Pose, Twist
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Float32, Float32MultiArray, String
except ModuleNotFoundError:
    sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")

POINTS_TOPIC = "/aurora/rect/points"

# ---- vehicle geometry (measured; see CLAUDE.md "Aurora mount & depth FOV") ----
CAR_WIDTH_M = 0.65        # measured chassis width
SIDE_MARGIN_M = 0.10      # clearance each side — tune with --margin
# BRAKE corridor = what the car will actually sweep. This is the one that stops
# the car, so it is the narrow one.
#
# HARD FLOOR: CAR_WIDTH_M / 2 = 0.325 m. Anything inside that WILL be hit, so a
# half-width below it is not "less twitchy", it is blind to real collisions.
# The whole tunable range is therefore 0.325 .. 0.325 + margin, and --margin is
# the only honest knob. Measured indoors: detections cluster at |lat| 0.39-0.41,
# i.e. 6-8 cm clear of the bodywork — real objects, genuinely not on a collision
# course, which is exactly what the margin is there to catch and exactly what
# makes it feel twitchy in a cluttered room.
BRAKE_HALF_W = CAR_WIDTH_M / 2.0 + SIDE_MARGIN_M          # 0.425 m
# WATCH corridor = the drivable road width (measured 2026-08-04: 184 cm at 2 m,
# 204 cm at 3 m). Reported but never used to brake. paper/b1_geometry.py uses
# this wider figure because its question is "which objects need handling at
# all"; braking asks the narrower "will I hit it", so the two differ on purpose.
WATCH_HALF_W = 0.90

# Distance at which an obstacle in the brake corridor raises the stop flag.
# Cruise is 0.85 m/s (ros_move_follow_route.py), so ~0.7 s of reaction plus
# deceleration is around 0.9 m; 1.2 m leaves margin and stays far away from the
# 0.296 m depth blind spot. Below this is "stop", not "there exists an object
# somewhere ahead" — in a room with walls 3 m away the latter is always true and
# therefore useless. The true distance is always published in position.x
# regardless, so a consumer that wants a speed-dependent threshold can compute
# its own and ignore this flag.
STOP_DISTANCE_M = 1.2

H_PASS_M = 0.06           # drive-over limit = chassis clearance 0.12 m x 0.5
H_NOISE_M = 0.03          # below this is ground noise (RANSAC tol 2 cm + margin)
# Anything taller than the vehicle passes overhead and is not an obstacle.
# 0.73 m is the Aurora mast, the tallest point MEASURED so far — re-measure the
# true maximum (antenna, handle, load) before relying on this to drive under
# anything. It is deliberately set above the known value, not at it.
H_MAX_M = 1.00

# ---- sampling / validity --------------------------------------------------
MIN_RANGE_M = 0.35        # Aurora depth min is 0.296 m; ground appears at 0.44 m
MAX_RANGE_M = 4.0         # NOTE: only ever validated to ~1.8 m (indoor walls).
                          # The real outdoor usable range is UNTESTED.
# The depth is a 133° x 100° wide-angle projection and its edge pixels are
# geometrically untrustworthy — the centre row's azimuth runs
# -45 -62 -52 -35 -7 +25 +46 +58 +66 left to right, i.e. NON-MONOTONIC at the
# left edge. Everything outside this half-angle is discarded before any fitting.
AZIMUTH_LIMIT_DEG = 30.0

# ---- ground plane RANSAC (same approach as paper/b1_geometry.py) -----------
# Measured: the floor occupies the lower 46% of the frame, so fitting from
# rows >= 0.50*H keeps the floor the dominant plane in the sample. Taking more
# of the frame (b1_geometry uses 0.40, written for a 13°-down-tilted D435i)
# drags in wall and makes the floor a minority — measured here as a 62% UNKNOWN
# rate with the plane jumping between +2° and +62° pitch.
ROI_TOP_RATIO = 0.50
RANSAC_ITERS = 500
RANSAC_THRESH_M = 0.02
# Measured with a clear view: the ±30°-azimuth, lower-half, in-range crop holds
# ~1600 points (the bridge decimates the 416x224 grid by 2). 400 was rejecting
# otherwise-good frames at 383–393. 250 still leaves ~10x what a plane needs,
# and MIN_INLIER_RATIO plus the orientation and height gates do the real
# guarding — this threshold only asks "is there enough to fit at all".
MIN_PLANE_PTS = 250
MIN_INLIER_RATIO = 0.25
# Camera height sanity window. Measured 0.73 m; a fit landing outside this is a
# wall, a table top or a lorry side, not the floor.
PLAUSIBLE_HEIGHT_M = (0.55, 0.95)
# Orientation gate for a plane to be accepted as "the ground". The Aurora mount
# measures pitch +2.7° / roll −2.0°, and even a 20% road grade is only 11°, so
# ±20° is already generous. b1_geometry allows pitch up to +60° because it was
# written for a D435i tilted 13° down; reusing that figure here lets box tops
# and sloped surfaces out-vote the floor, which is exactly what went wrong on
# the first run.
MAX_PITCH_DEG = 20.0
MAX_ROLL_DEG = 20.0
# An object must contribute at least this many points to count. This sets the
# SMALLEST THING THE NODE CAN SEE, and that limit shrinks with distance.
# With the bridge decimating to 208x112 over a 100° vertical FOV, one row
# subtends ~0.9°, so one row is ~d·tan(0.9°) tall:
#     at 1.2 m (the stop line): ~1.9 cm/row  -> 20 points ≈ a 9 x 9 cm object
#     at 2.0 m                : ~3.1 cm/row  -> 20 points ≈ a 14 x 14 cm object
#     at 3.0 m                : ~4.7 cm/row  -> 20 points ≈ a 21 x 21 cm object
# So something cone-sized is seen comfortably by the stop line but is marginal
# at 3 m — which is acceptable, because at 3 m there is no need to brake yet and
# it gets picked up on approach. Running the bridge with --decimate 1 quadruples
# the point count and roughly halves each figure, at 4x the cloud bandwidth.
MIN_OBS_PTS = 20
# Lateral gap that separates two objects when measuring an obstacle's span.
# Wider than the point spacing on one surface, narrower than the space a robot
# could pass through.
LAT_GAP_M = 0.15
# The Aurora sits this far ahead of base_footprint, the car's rotation centre.
# Needed to bend the brake corridor along the commanded arc (arc_corridor.py).
CAM_FWD_M = 0.15


def plane_to_pose(n_up):
    """Upward plane normal -> (pitch, roll) in degrees. Camera frame: x right, y down, z fwd."""
    pitch = math.degrees(math.atan2(-n_up[2], -n_up[1]))
    roll = math.degrees(math.atan2(-n_up[0], -n_up[1]))
    return pitch, roll


def fit_ground_plane(pts, rng):
    """RANSAC ground plane. Returns (normal_up, d, inlier_ratio); plane is n.p + d = 0.

    Only near-horizontal candidates are accepted. With a wall or a large box
    straight ahead the biggest plane in view is NOT the floor, and silently
    fitting it would put the "ground" vertical and classify the real floor as a
    two-metre obstacle.
    """
    n = len(pts)
    best_mask, best_count = None, 0
    for _ in range(RANSAC_ITERS):
        idx = rng.choice(n, 3, replace=False)
        p0, p1, p2 = pts[idx]
        nv = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(nv)
        if norm < 1e-6:
            continue
        nv = nv / norm
        n_up = -nv if nv[1] > 0 else nv
        pitch, roll = plane_to_pose(n_up)
        if abs(pitch) > MAX_PITCH_DEG or abs(roll) > MAX_ROLL_DEG:
            continue
        mask = np.abs(pts @ nv - nv @ p0) < RANSAC_THRESH_M
        c = int(mask.sum())
        if c > best_count:
            best_count, best_mask = c, mask
    if best_mask is None:
        return None, None, 0.0

    inl = pts[best_mask]
    centroid = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centroid, full_matrices=False)
    nrm = vt[-1] / np.linalg.norm(vt[-1])
    d = -float(nrm @ centroid)
    if nrm[1] > 0:                      # make the normal point up (camera y is down)
        nrm, d = -nrm, -d
    return nrm, d, float(best_mask.mean())


def refine_plane(pts, n_up, d):
    """Re-fit a plane to the points already close to (n_up, d). Returns the same
    triple, or None if the refined plane drifts outside the orientation gate.

    This is the fast path: the mount does not move between frames, so last
    frame's plane is nearly always a valid hypothesis for this one. Testing it
    first costs one dot product over the sample instead of RANSAC_ITERS of them,
    and — more importantly — it stops the fit flickering between the floor and
    whatever else happens to be large in view this instant.
    """
    mask = np.abs(pts @ n_up + d) < RANSAC_THRESH_M
    if int(mask.sum()) < MIN_PLANE_PTS:
        return None
    inl = pts[mask]
    centroid = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centroid, full_matrices=False)
    nrm = vt[-1] / np.linalg.norm(vt[-1])
    dd = -float(nrm @ centroid)
    if nrm[1] > 0:
        nrm, dd = -nrm, -dd
    pitch, roll = plane_to_pose(nrm)
    if abs(pitch) > MAX_PITCH_DEG or abs(roll) > MAX_ROLL_DEG:
        return None
    return nrm, dd, float(mask.mean())


def ground_frame(n_up):
    """Build a vehicle frame from the ground normal: lat (right), up, fwd.

    Forward = the optical axis projected onto the ground plane. Pitch and roll
    are absorbed by construction, so no fixed extrinsics are involved anywhere.
    """
    z = np.array([0.0, 0.0, 1.0])
    fwd = z - np.dot(z, n_up) * n_up
    fwd /= np.linalg.norm(fwd)
    # cross(fwd, up), NOT cross(up, fwd). Camera optical frame is X right,
    # Y down, Z forward; with up ~ -Y this gives lat ~ +X = right, matching the
    # documented "left -, right +". The previous cross(up, fwd) gave -X, so
    # every lateral was mirrored — confirmed 2026-12-09 with an object placed
    # at the car's front-left: raw X -0.44 (image left), Tier 1 said +0.3.
    lat = np.cross(fwd, n_up)
    lat /= np.linalg.norm(lat)
    return lat, n_up, fwd


class Tier1(object):
    def __init__(self, args):
        self.args = args
        self.rng = np.random.default_rng(0)
        self.prior = None          # last accepted (n_up, d) — see refine_plane
        self.pub = rospy.Publisher("/obstacle_info", Pose, queue_size=1)
        self.pub_dbg = rospy.Publisher("/obstacle_debug", String, queue_size=1)
        # /obstacle_info is a Pose and every field is already spoken for, so the
        # geometry a bypass needs goes on its own topic rather than overloading
        # one of them. Layout, all metres, lateral left - / right +:
        #   [0] dist   [1] lat of nearest point   [2] lat_min   [3] lat_max
        #   [4] height [5] points in the object   [6] 1.0 valid / 0.0 unknown
        self.pub_ext = rospy.Publisher("/obstacle_extent", Float32MultiArray,
                                       queue_size=1)
        self.n_frames = 0
        self.n_unknown = 0
        self.consec_unknown = 0
        self.t_report = time.time()
        # Requested curvature, to bend the BRAKE corridor (/obstacle_info) along
        # the arc being driven. /obstacle_extent stays straight: it describes
        # the obstacle on the path ahead for bypass planning.
        self.curv = CurvatureSource()
        rospy.Subscriber("/cmd_vel_raw", Twist, self.curv.on_twist, queue_size=1)
        rospy.Subscriber("/planned_curvature", Float32, self.curv.on_planned, queue_size=1)
        rospy.Subscriber(POINTS_TOPIC, PointCloud2, self.on_points, queue_size=1,
                         buff_size=2 ** 24)

    # -- fail-closed publication -------------------------------------------
    def publish_unknown(self, why):
        self.consec_unknown += 1
        self.n_unknown += 1
        m = Pose()
        m.orientation.w = 0.0          # UNKNOWN -> consumer must treat as STOP
        m.orientation.x = 1.0          # and as if an obstacle were present
        m.position.x = 0.0
        self.pub.publish(m)
        ext = Float32MultiArray()
        ext.data = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]      # [6]=0 -> unknown
        self.pub_ext.publish(ext)
        self.pub_dbg.publish(String(
            "UNKNOWN (%s) consecutive=%d" % (why, self.consec_unknown)))
        if not self.args.quiet:
            rospy.logwarn_throttle(2.0, "UNKNOWN: %s (consecutive=%d)",
                                   why, self.consec_unknown)

    def on_points(self, msg):
        self.n_frames += 1
        p = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width, 3)
        H = msg.height

        finite = np.isfinite(p).all(axis=2)
        X, Y, Z = p[..., 0], p[..., 1], p[..., 2]
        with np.errstate(invalid="ignore"):
            az = np.degrees(np.arctan2(X, Z))
            in_az = np.abs(az) <= AZIMUTH_LIMIT_DEG
            in_rng = (Z > MIN_RANGE_M) & (Z < MAX_RANGE_M)
        keep = finite & in_az & in_rng
        if keep.sum() < MIN_PLANE_PTS:
            return self.publish_unknown("too few valid points (%d)" % int(keep.sum()))

        rows = np.repeat(np.arange(H)[:, None], msg.width, axis=1)
        pts = p[keep]
        pt_rows = rows[keep]

        # Fit using only the lower part of the frame: above it is wall, sky,
        # buildings and tree canopy, none of which is the ground.
        low = pt_rows >= ROI_TOP_RATIO * H
        if low.sum() < MIN_PLANE_PTS:
            return self.publish_unknown("too few lower-frame points (%d)" % int(low.sum()))

        ground_pts = pts[low].astype(np.float64)

        # Try last frame's plane first; only pay for RANSAC when it no longer fits.
        got = None
        if self.prior is not None:
            got = refine_plane(ground_pts, self.prior[0], self.prior[1])
            if got is not None and got[2] < MIN_INLIER_RATIO:
                got = None
        if got is None:
            n_up, d, ratio = fit_ground_plane(ground_pts, self.rng)
            if n_up is None or ratio < MIN_INLIER_RATIO:
                self.prior = None
                return self.publish_unknown("plane fit failed (inlier %.2f)" % ratio)
            got = (n_up, d, ratio)
        n_up, d, ratio = got

        cam_h = abs(d)
        if not (PLAUSIBLE_HEIGHT_M[0] <= cam_h <= PLAUSIBLE_HEIGHT_M[1]):
            self.prior = None
            return self.publish_unknown("implausible camera height %.2f m "
                                        "(fitted a wall?)" % cam_h)
        self.prior = (n_up, d)

        # -- into the vehicle frame ----------------------------------------
        lat_ax, up_ax, fwd_ax = ground_frame(n_up)
        height = pts @ n_up + d            # above the fitted ground, metres
        lateral = pts @ lat_ax             # left −, right +
        forward = pts @ fwd_ax             # distance ahead

        self.consec_unknown = 0
        pitch, roll = plane_to_pose(n_up)

        def scan(half_w):
            """Nearest thing standing up inside a corridor of this half-width."""
            sel = ((np.abs(lateral) <= half_w) & (forward > MIN_RANGE_M)
                   & (height > H_NOISE_M) & (height < H_MAX_M))
            if int(sel.sum()) < MIN_OBS_PTS:
                return None
            h_sel, f_sel, l_sel = height[sel], forward[sel], lateral[sel]
            # Only things actually too tall to drive over count. Checked AFTER
            # the point count so that a scatter of noise just above H_NOISE
            # cannot by itself raise an obstacle.
            tall = h_sel > H_PASS_M
            if int(tall.sum()) < MIN_OBS_PTS:
                return None
            h_sel, f_sel, l_sel = h_sel[tall], f_sel[tall], l_sel[tall]
            # "Nearest" = the distance at which MIN_OBS_PTS points have been
            # counted — a fixed COUNT, not a percentile. With two objects in the
            # corridor a percentile slides between them as their pixel shares
            # change (measured: the reported distance flickering between 1.52 m
            # and 2.8 m for a stationary scene), while a count reports the
            # nearer one as soon as it is backed by real points. It is also
            # pessimistic by construction, which is the right bias here.
            idx = np.argpartition(f_sel, MIN_OBS_PTS - 1)[:MIN_OBS_PTS]
            k = idx[f_sel[idx].argmax()]
            near = float(f_sel[k])
            # Height of THAT object, not of everything in the corridor: only
            # points within 0.3 m of it, else a far wall inflates the height of
            # a near kerb.
            same = np.abs(f_sel - near) < 0.30
            out = {"dist": near, "lat": float(l_sel[k]),
                   "height": float(np.percentile(h_sel[same], 95)),
                   "n": int(same.sum())}
            out.update(extent(near, float(l_sel[k])))
            return out

        def extent(near, seed_lat):
            """Lateral span of the object at `near`, measured OUTSIDE the corridor.

            Braking only needs "something is at X metres". Steering around it
            needs to know where it ENDS, and the corridor masks above clip
            exactly that away — an object poking into the corridor from the left
            looks, to them, like it stops at the corridor edge. So this searches
            the full azimuth crop, not the corridor.

            Points at a similar distance can belong to different things (a wall
            at the same range off to one side), so the span is grown outward
            from the nearest point only while the points stay laterally
            contiguous: a gap wider than LAT_GAP_M ends the object. Without that
            a distant wall merges with a near cone and the bypass offset comes
            out far too large.
            """
            band = ((np.abs(forward - near) < 0.30) & (height > H_PASS_M)
                    & (height < H_MAX_M))
            if not band.any():
                return {"lat_min": seed_lat, "lat_max": seed_lat, "n_extent": 0}
            ls = np.sort(lateral[band])
            i = int(np.abs(ls - seed_lat).argmin())
            lo = hi = i
            while lo > 0 and ls[lo] - ls[lo - 1] < LAT_GAP_M:
                lo -= 1
            while hi < len(ls) - 1 and ls[hi + 1] - ls[hi] < LAT_GAP_M:
                hi += 1
            return {"lat_min": float(ls[lo]), "lat_max": float(ls[hi]),
                    "n_extent": int(hi - lo + 1)}

        def scan_arc(half_w, kappa):
            """Nearest tall thing in the corridor swept along the commanded arc."""
            mask, s_arc = arc_corridor(forward + CAM_FWD_M, lateral, kappa, half_w)
            sel = (mask & (forward > MIN_RANGE_M) & (height > H_PASS_M)
                   & (height < H_MAX_M))
            if int(sel.sum()) < MIN_OBS_PTS:
                return None
            d = s_arc[sel] - CAM_FWD_M          # Aurora reference, like the rest
            h_sel, l_sel = height[sel], lateral[sel]
            idx = np.argpartition(d, MIN_OBS_PTS - 1)[:MIN_OBS_PTS]
            k = idx[d[idx].argmax()]
            near = float(d[k])
            same = np.abs(d - near) < 0.30
            return {"dist": near, "lat": float(l_sel[k]),
                    "height": float(np.percentile(h_sel[same], 95)),
                    "n": int(same.sum()), "lat_min": float(l_sel[k]),
                    "lat_max": float(l_sel[k])}

        brake = scan(self.args.brake_half_w)
        watch = scan(self.args.watch)
        kappa = self.curv.kappa()
        gate = scan_arc(self.args.brake_half_w, kappa) if abs(kappa) > 1e-3 else brake

        stop = bool(gate) and gate["dist"] < STOP_DISTANCE_M

        m = Pose()
        m.orientation.w = 1.0
        m.orientation.x = 1.0 if stop else 0.0
        m.orientation.y = ratio
        m.orientation.z = cam_h
        if gate:
            m.position.x, m.position.y, m.position.z = (
                gate["dist"], gate["lat"], gate["height"])
        else:
            m.position.x = MAX_RANGE_M
        self.pub.publish(m)

        ext = Float32MultiArray()
        if brake:
            ext.data = [brake["dist"], brake["lat"], brake["lat_min"],
                        brake["lat_max"], brake["height"], float(brake["n"]), 1.0]
        elif watch:
            ext.data = [watch["dist"], watch["lat"], watch["lat_min"],
                        watch["lat_max"], watch["height"], float(watch["n"]), 1.0]
        else:
            ext.data = [MAX_RANGE_M, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        self.pub_ext.publish(ext)

        def describe(o):
            # Flag a height sitting on H_MAX_M: the object is taller than the
            # vehicle and only the part below the cap was measured.
            cap = " (>=H_MAX, taller than vehicle)" if o["height"] >= H_MAX_M - 0.05 else ""
            return "%.2f m  lat %+.2f m  span %+.2f..%+.2f  h %.2f m%s  (%d pts)" % (
                o["dist"], o["lat"], o["lat_min"], o["lat_max"], o["height"],
                cap, o["n"])

        if stop:
            txt = "STOP   " + describe(gate)
        elif gate:
            txt = "ahead  " + describe(gate) + "  [beyond %.1f m stop line]" % STOP_DISTANCE_M
        elif watch:
            txt = "watch  " + describe(watch) + "  [outside brake corridor]"
        else:
            txt = "clear"
        if abs(kappa) > 1e-3:
            txt += "  [arc R %+.2f m]" % (1.0 / kappa)
        txt += ("  | ground: h=%.2f m pitch=%+.1f° roll=%+.1f° inlier=%.0f%%"
                % (cam_h, pitch, roll, 100 * ratio))
        self.pub_dbg.publish(String(txt))
        if not self.args.quiet:
            rospy.loginfo_throttle(self.args.print_every, txt)

        if time.time() - self.t_report >= 10.0:
            rospy.loginfo("%d frames, %d UNKNOWN (%.1f%%)", self.n_frames,
                          self.n_unknown, 100.0 * self.n_unknown / max(1, self.n_frames))
            self.n_frames = self.n_unknown = 0
            self.t_report = time.time()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quiet", action="store_true", help="no per-frame logging")
    ap.add_argument("--print-every", type=float, default=0.5,
                    help="seconds between per-frame log lines (default %(default)s)")
    # f-string, not %-formatting: argparse does its own %-expansion of help text
    # for %(default)s, so formatting this string with % here blows up first.
    ap.add_argument("--margin", type=float, default=SIDE_MARGIN_M,
                    help="clearance each side of the bodywork, m (default %(default)s). "
                         "The brake corridor is CAR_WIDTH/2 + this; the half-width can "
                         f"never go below {CAR_WIDTH_M / 2.0:.3f} m without ignoring "
                         "real collisions")
    ap.add_argument("--watch", type=float, default=WATCH_HALF_W,
                    help="watch-corridor half width, m (reported only, never brakes)")
    args, _ = ap.parse_known_args()
    args.brake_half_w = CAR_WIDTH_M / 2.0 + max(0.0, args.margin)

    rospy.init_node("tier1_geometry")
    rospy.loginfo("car %.2f m wide -> brake corridor ±%.3f m (half-width %.3f + margin "
                  "%.3f), watch ±%.2f m, drive-over limit %.2f m",
                  CAR_WIDTH_M, args.brake_half_w, CAR_WIDTH_M / 2.0, args.margin,
                  args.watch, H_PASS_M)
    if args.margin < 0.03:
        rospy.logwarn("margin %.3f m leaves almost nothing for pose error or for the "
                      "car not tracking perfectly straight", args.margin)
    rospy.loginfo("waiting for %s (run aurora_sensor_bridge.py)", POINTS_TOPIC)
    Tier1(args)
    rospy.spin()


if __name__ == "__main__":
    main()
