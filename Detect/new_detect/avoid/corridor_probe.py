#!/usr/bin/env python3
# =============================================================================
# corridor_probe.py — live readout for placing a test object, and for checking
# whether the camera's forward axis really is the chassis centreline.
#
# tier1_geometry.py only reports what is INSIDE the brake corridor, so when an
# object is not where you think it is, it tells you nothing at all — which is
# exactly the case where you need to know. This prints every object-sized thing
# in view with its lateral offset, so you can walk a box into position and watch
# `lat` go to zero.
#
# Uses the same per-frame ground fit as tier1_geometry (imported from it), so
# the numbers here are the numbers Tier 1 sees — not a second approximation.
#
#   lat < 0  = left of the camera's forward axis
#   lat > 0  = right
#
# CALIBRATION CHECK: put a box on the chassis centreline, measured with a tape
# from the bodywork, not by eye down the camera image — using the image to
# position it and then reading lat from the image is circular. 1.5 m out, then
# read `lat` here. More than ~5 cm means the Aurora is mounted with a yaw
# offset, and the fix is the mount or the TF, not the corridor margin.
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   python3 Detect/new_detect/avoid/corridor_probe.py
#   python3 Detect/new_detect/avoid/corridor_probe.py --min-h 0.10
# =============================================================================
import argparse
import os
import sys

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
           "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import rospy
    from sensor_msgs.msg import PointCloud2
    import tier1_geometry as T
except ModuleNotFoundError as e:
    sys.exit("%s — source ROS first:\n  source /opt/ros/noetic/setup.bash" % e)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--min-h", type=float, default=0.06,
                    help="ignore anything shorter than this, m (default %(default)s)")
    ap.add_argument("--max-h", type=float, default=0.80,
                    help="ignore anything taller, m — keeps walls out (default %(default)s)")
    ap.add_argument("--max-d", type=float, default=3.0, help="max distance, m")
    ap.add_argument("--gap", type=float, default=0.30,
                    help="split objects more than this far apart, m (default %(default)s)")
    args, _ = ap.parse_known_args()

    rospy.init_node("corridor_probe", anonymous=True)
    rng = np.random.default_rng(0)
    half = T.CAR_WIDTH_M / 2.0
    rospy.loginfo("corridor ±%.3f m is the bodywork; objects %.2f-%.2f m tall, "
                  "out to %.1f m", half, args.min_h, args.max_h, args.max_d)

    def cb(msg):
        p = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width, 3)
        H = msg.height
        fin = np.isfinite(p).all(axis=2)
        X, Z = p[..., 0], p[..., 2]
        with np.errstate(invalid="ignore"):
            az = np.degrees(np.arctan2(X, Z))
            keep = (fin & (np.abs(az) <= T.AZIMUTH_LIMIT_DEG)
                    & (Z > T.MIN_RANGE_M) & (Z < T.MAX_RANGE_M))
        if keep.sum() < T.MIN_PLANE_PTS:
            print("  (too few points)")
            return
        rows = np.repeat(np.arange(H)[:, None], msg.width, axis=1)
        pts = p[keep]
        low = rows[keep] >= T.ROI_TOP_RATIO * H
        if low.sum() < T.MIN_PLANE_PTS:
            print("  (ground not visible)")
            return
        n_up, d, ratio = T.fit_ground_plane(pts[low].astype(np.float64), rng)
        if n_up is None or ratio < T.MIN_INLIER_RATIO:
            print("  (ground fit failed)")
            return
        lat_ax, _, fwd_ax = T.ground_frame(n_up)
        h = pts @ n_up + d
        lat = pts @ lat_ax
        fwd = pts @ fwd_ax

        sel = (h > args.min_h) & (h < args.max_h) & (fwd > 0.4) & (fwd < args.max_d)
        if sel.sum() < T.MIN_OBS_PTS:
            print("  nothing %.2f-%.2f m tall within %.1f m   [ground %.2f m, %.0f%%]"
                  % (args.min_h, args.max_h, args.max_d, abs(d), 100 * ratio))
            return

        f, l, hh = fwd[sel], lat[sel], h[sel]
        order = np.argsort(f)
        f, l, hh = f[order], l[order], hh[order]
        # Split into objects wherever there is a gap in distance. Crude, but it
        # separates "a box at 1.5 m" from "the cabinet at 2.6 m", which a single
        # median over everything would blend into one meaningless number.
        cuts = np.where(np.diff(f) > args.gap)[0] + 1
        print("  [ground %.2f m, %.0f%%]  %d object(s):"
              % (abs(d), 100 * ratio, len(cuts) + 1))
        for grp in np.split(np.arange(len(f)), cuts):
            if len(grp) < T.MIN_OBS_PTS:
                continue
            lm = float(np.median(l[grp]))
            inside = abs(lm) <= half
            print("    %5.2f m  lat %+.3f m  h %.2f m  %4d pts   %s"
                  % (np.median(f[grp]), lm, np.percentile(hh[grp], 95), len(grp),
                     "IN PATH" if inside else "clear of bodywork"))

    rospy.Subscriber("/aurora/rect/points", PointCloud2, cb, queue_size=1,
                     buff_size=2 ** 24)
    rospy.spin()


if __name__ == "__main__":
    main()
