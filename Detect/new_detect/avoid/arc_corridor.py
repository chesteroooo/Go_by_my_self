#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# arc_corridor.py — the brake corridor bent along the arc the car is driving.
#
# A straight-ahead corridor is wrong while turning. Swerving 17° in a 2.4 m
# corridor, the straight corridor runs into the wall 1.1 m ahead and the gate
# crawls the car, although the commanded arc straightens out parallel to that
# wall (simulated 2026-12-09; the field symptom was "very slow beside the
# obstacle on a narrow path"). Bending the corridor along the commanded
# curvature checks where the car will actually go.
#
# Curvature, in order of preference:
#   1. /planned_curvature (std_msgs/Float32) from a driver that knows where it
#      is going (straight_bypass.py): the arc to a point ~1.5 m ahead on its
#      planned path. Needed because mid-swerve the instantaneous command is
#      nearly straight — the car is ALREADY angled 15° toward the wall — and
#      would only curve back later; a 1-tick arc still runs into the wall and
#      the gate crawls (simulated: 35.7 s vs 25.2 s on open ground).
#   2. the REQUESTED command (/cmd_vel_raw: w / v). The gate
# passes w through and may only lower v, which makes the real turn TIGHTER than
# requested — so the requested arc is the less-turned, more conservative one.
#
# Shared by tier1_geometry.py, lidar_clearance.py and straight_bypass.py --sim.
# =============================================================================
import math
import time

import numpy as np

MAX_KAPPA = 2.0            # 1/m — never bend tighter than a 0.5 m radius
MIN_V_FOR_ARC = 0.05       # below this the command is a pivot/stop -> straight
CMD_STALE_S = 0.5
PLANNED_STALE_S = 0.3


def arc_corridor(fwd, lat, kappa, half_w):
    """Which points lie in the corridor swept along a constant-curvature arc.

    fwd, lat : arrays relative to the car's rotation centre (base_footprint),
               fwd forward, lat RIGHT +.
    kappa    : curvature, 1/m, + = turning LEFT (ROS angular.z > 0).
    Returns (mask, arc_len): points within half_w of the arc over its first
    quarter turn, and the distance along the arc to each.
    """
    fwd = np.asarray(fwd, float)
    lat = np.asarray(lat, float)
    kappa = float(np.clip(kappa, -MAX_KAPPA, MAX_KAPPA))
    if abs(kappa) < 1e-3:
        return (np.abs(lat) <= half_w) & (fwd > 0.0), fwd
    R = 1.0 / kappa                      # + = centre to the LEFT, at lat = -R
    cy = lat + R
    off = np.abs(np.hypot(fwd, cy) - abs(R))
    theta = np.arctan2(fwd, np.sign(R) * cy)
    mask = (off <= half_w) & (theta > 0.0) & (theta < math.pi / 2.0)
    return mask, abs(R) * theta


def planned_curvature(path, s_car, pose, offset_fn, reach=1.5):
    """Curvature of the arc from the car to the point `reach` ahead on the
    (offset) planned path — the pure-pursuit arc with a long lookahead."""
    x, y, yaw = pose
    s_t = min(s_car + reach, path.length)
    tgt = path.point(s_t) + path.right(s_t) * offset_fn(s_t)
    dx, dy = tgt[0] - x, tgt[1] - y
    L = math.hypot(dx, dy)
    if L < 0.2:
        return 0.0
    alpha = math.atan2(dy, dx) - yaw
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    return float(np.clip(2.0 * math.sin(alpha) / L, -MAX_KAPPA, MAX_KAPPA))


class CurvatureSource(object):
    """Curvature to bend the corridor by: planned if fresh, else requested."""

    def __init__(self):
        self.k = 0.0
        self.t = 0.0
        self.kp = 0.0
        self.tp = 0.0
        self.v = 0.0

    def on_planned(self, msg):
        self.kp = float(msg.data)
        self.tp = time.time()

    def on_twist(self, msg):
        v, w = msg.linear.x, msg.angular.z
        self.v = v
        self.k = (w / v) if v > MIN_V_FOR_ARC else 0.0
        self.t = time.time()

    def kappa(self):
        now = time.time()
        moving = self.k != 0.0 or self.v > MIN_V_FOR_ARC
        if (now - self.tp < PLANNED_STALE_S and now - self.t < CMD_STALE_S
                and moving):
            return float(np.clip(self.kp, -MAX_KAPPA, MAX_KAPPA))
        if now - self.t > CMD_STALE_S:
            return 0.0
        return float(np.clip(self.k, -MAX_KAPPA, MAX_KAPPA))
