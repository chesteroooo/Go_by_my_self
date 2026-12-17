#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# bypass_executor.py — turn an L1 verdict into an actual swerve. PURE LOGIC.
#
# bypass_policy.py decides L0 / L1 / L2 and which side. Nothing used to act on
# it. This module is the part that does: it latches one L1 verdict, turns it
# into a lateral-offset profile along the path, and lets a pure-pursuit
# follower track the shifted path.
#
#   offset (+ = right of the path)
#     ^
#  off|          ______________
#     |         /              \
#   0 |________/                \________
#     +-------+-----+-----------+----+-----> arclength s
#            s0   s_full      s_hold  s_end
#             (ramp out)  obstacle    (ramp back)
#
#   s0      where the car was when it committed
#   s_full  full offset reached FULL_BEFORE_M before the obstacle's front face
#   s_hold  PASS_AFTER_M past the front face (unknown depth + half the car).
#           If the lidar still sees something on the return side here, s_hold
#           slides forward with the car until that side is clear — so a long
#           obstacle (a parked bike lengthwise) is passed in full.
#   s_end   back on the path, RETURN_LEN_M later
#
# The plan is computed ONCE, at commit time, from the Tier-1 extent. After
# that the car turns, the obstacle drifts out of the Aurora's ±30°, and every
# further verdict describes a different geometry — so they are ignored until
# the bypass completes. safety_gate.py still owns the brake throughout: if a
# second obstacle appears in the displaced lane, the gate stops the car.
#
# No ROS in here, so straight_bypass.py --sim runs exactly this code offline.
# =============================================================================
import math
from collections import deque

import numpy as np

CAR_WIDTH_M = 0.65
HALF_W = CAR_WIDTH_M / 2.0
CAR_LEN_M = 0.90          # ASSUMED, not measured — re-measure the chassis
PASS_MARGIN_M = 0.10      # must match bypass_policy --margin
CAM_FWD_M = 0.15          # Aurora is 0.15 m ahead of base_link (CLAUDE.md)

TRIGGER_DIST_M = 3.8      # commit when the obstacle is this close (camera dist).
                          # Tier 1 reports to 4.0 m.
                          # Early commit = the swerve is spread over the whole approach,
                          # steering while moving instead of pivoting at the end.
CONFIRM_N = 3             # window of recent verdicts...
CONFIRM_K = 2             # ...of which this many must be L1, all the same side
DECISION_STALE_S = 0.6
FULL_BEFORE_M = 0.40      # full offset at least this far before the front face

MIN_RAMP_M = 0.50         # never ramp out over less than this
PASS_AFTER_M = 1.00       # hold offset this far past the front face, at least
                          # (the lidar return check extends it for longer obstacles)
RETURN_LEN_M = 1.50       # ramp back over this
MAX_HOLD_EXTRA_M = 3.0    # the lidar may postpone the merge-back by at most this;
                          # then merge regardless (safety_gate still brakes). A
                          # wall beside the car must not keep it off the path forever.
V_MIN_BYPASS = 0.12       # never slow below this while swinging out (m/s)
TURN_USE = 0.7            # use this fraction of max_w when sizing the swerve,
                          # leaving pure pursuit some authority to correct
MAX_OFFSET_M = 1.50       # refuse anything wider (bypass_policy --max-offset)
COOLDOWN_M = 0.0          # re-arm immediately: Tier 1 only looks ahead, so the obstacle
                          # just passed cannot re-trigger. A 0.5 m cooldown deadlocked a
                          # second obstacle the gate had already stopped the car for.
LOOKAHEAD_M = 0.80        # must match pursuit(lookahead=...). The follower aims
                          # this far ahead, so it starts merging back this much
                          # BEFORE s_hold; the return check has to run that early
                          # too, or a long obstacle is cut into from the side.


def _blend(u):
    """Smooth 0->1 (cosine), clamped."""
    u = min(max(u, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * u)


class Path(object):
    """Polyline with arclength. Lateral convention: + = right."""

    def __init__(self, wp):
        self.wp = np.asarray(wp, float)
        seg = np.linalg.norm(np.diff(self.wp, axis=0), axis=1)
        self.cum = np.concatenate([[0.0], np.cumsum(seg)])
        self.length = float(self.cum[-1])

    @classmethod
    def straight(cls, x0, y0, yaw, length, step=0.10):
        k = np.arange(0.0, length + 1e-9, step)
        return cls(np.stack([x0 + k * math.cos(yaw), y0 + k * math.sin(yaw)], 1))

    def _seg(self, s):
        s = min(max(s, 0.0), self.length)
        # 純量整數夾限用 min/max：np.clip 對單一值很慢，而 _seg 每個控制週期被叫好幾次
        i = min(max(int(np.searchsorted(self.cum, s, side="right")) - 1, 0), len(self.wp) - 2)
        return i, s

    def point(self, s):
        i, s = self._seg(s)
        L = self.cum[i + 1] - self.cum[i]
        u = 0.0 if L < 1e-9 else (s - self.cum[i]) / L
        p = self.wp[i] + u * (self.wp[i + 1] - self.wp[i])
        if s >= self.length:      # extend beyond the end along the last segment
            pass
        return p

    def tangent(self, s):
        i, _ = self._seg(s)
        t = self.wp[i + 1] - self.wp[i]
        return t / max(np.linalg.norm(t), 1e-9)

    def right(self, s):
        t = self.tangent(s)
        return np.array([t[1], -t[0]])

    def project(self, xy, s_lo=0.0, s_hi=None):
        """(s, lateral_right) of the nearest point on the path within [s_lo, s_hi].

        Vectorised over the segments (was a Python loop: 10 s of a 45 s sim run,
        and it runs every control tick on the car). Same rule as before: the
        first segment with the smallest distance wins.
        """
        s_hi = self.length if s_hi is None else s_hi
        i0, _ = self._seg(s_lo)
        i1, _ = self._seg(s_hi)
        if i1 < i0:                                   # 空區間：與舊版迴圈相同的回傳
            return 0.0, 0.0
        x, y = float(xy[0]), float(xy[1])
        a = self.wp[i0:i1 + 1]
        ab = self.wp[i0 + 1:i1 + 2] - a
        abx, aby = ab[:, 0], ab[:, 1]
        L2 = abx * abx + aby * aby
        dx, dy = x - a[:, 0], y - a[:, 1]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.where(L2 < 1e-12, 0.0, np.clip((dx * abx + dy * aby) / L2, 0.0, 1.0))
        # 與舊版同一個運算順序 xy - (a + u·ab)：頂點上兩段距離相等時，誰「先」贏
        # 取決於最後一位元，順序不同會挑到另一段、橫向偏差就用了另一段的切線。
        ex, ey = x - (a[:, 0] + u * abx), y - (a[:, 1] + u * aby)
        d = np.sqrt(ex * ex + ey * ey)
        k = int(np.argmin(d))
        L = math.sqrt(float(L2[k]))
        tx, ty = float(abx[k]) / max(L, 1e-9), float(aby[k]) / max(L, 1e-9)
        lat = float(ex[k]) * ty - float(ey[k]) * tx
        return self.cum[i0 + k] + float(u[k]) * L, lat


class BypassExecutor(object):
    """State machine: idle -> out -> (hold) -> back -> idle."""

    def __init__(self, path, trigger=TRIGGER_DIST_M, max_offset=MAX_OFFSET_M,
                 margin=PASS_MARGIN_M, cruise=0.4, log=print):
        self.path = path
        self.margin = margin
        self.full_before = FULL_BEFORE_M
        self.trigger = trigger
        self.max_offset = max_offset
        self.log = log
        self.state = "idle"
        self.hist = deque(maxlen=CONFIRM_N)
        self.s0 = self.s_full = self.s_hold = self.s_end = 0.0
        self.s_hold0 = 0.0
        self.s_obs = 0.0
        self.off = 0.0
        self.off0 = 0.0           # offset at commit (non-zero when chaining)
        self.rearm_at = 0.0
        self.returning = False
        self.n_bypass = 0
        self.rev_used, self.rev_last, self.pivot_dir, self.rev_k = 0.0, None, None, None
        self.last_refusal = ""

    # -- offset profile ------------------------------------------------------
    def offset_at(self, s):
        if self.state == "idle":
            return 0.0
        if s <= self.s0:
            return self.off0
        if s < self.s_full:
            u = _blend((s - self.s0) / (self.s_full - self.s0))
            return self.off0 + (self.off - self.off0) * u
        if s <= self.s_hold:
            return self.off
        if s < self.s_end:
            return self.off * (1.0 - _blend((s - self.s_hold) / (self.s_end - self.s_hold)))
        return 0.0

    # -- inputs --------------------------------------------------------------
    def on_decision(self, t, level, side):
        self.hist.append((t, int(round(level)), int(round(side))))

    def _confirmed(self, now):
        if len(self.hist) < CONFIRM_N:
            return 0
        if now - self.hist[-1][0] > DECISION_STALE_S:
            return 0
        l1 = [h[2] for h in self.hist if h[1] == 1 and h[2] != 0]
        if len(l1) >= CONFIRM_K and len(set(l1)) == 1:
            return l1[0]
        return 0

    def _refuse(self, why):
        if why != self.last_refusal:
            self.log("[bypass] not committing: " + why)
            self.last_refusal = why

    # -- main step -----------------------------------------------------------
    def update(self, now, pose, s_car, ext, lidar_pts=None):
        """Advance the state machine. Returns a status string.

        pose      : (x, y, yaw) of base_footprint in the path frame
        s_car     : car arclength on the path
        ext       : Tier-1 extent [dist, lat, lat_min, lat_max, h, n, valid] or None
        lidar_pts : Nx2 base_footprint (x fwd, y LEFT) or None
        """
        if self.state == "idle":
            side = self._confirmed(now)
            if (side and s_car >= self.rearm_at and ext is not None
                    and len(ext) >= 7 and ext[6] > 0.5 and ext[0] <= self.trigger):
                self._commit(pose, s_car, ext, side)
            return self.status(s_car)

        # active. While merging back, a NEW obstacle ahead may start a new bypass,
        # continuing from the current offset rather than snapping to the path.
        if self.returning:
            side = self._confirmed(now)
            if (side and ext is not None and len(ext) >= 7 and ext[6] > 0.5
                    and ext[0] <= self.trigger):
                if self._commit(pose, s_car, ext, side):
                    return self.status(s_car)
        lead = LOOKAHEAD_M + 0.20
        if s_car >= self.s_hold - lead and not self.returning:
            blocked = self._return_blocked(lidar_pts)
            if blocked and s_car > self.s_hold0 + MAX_HOLD_EXTRA_M - lead:
                self.log("[bypass] return side still not clear (%s) after %.1f m "
                         "extra — merging back anyway" % (blocked, MAX_HOLD_EXTRA_M))
                blocked = ""
            if blocked:
                # Keep the offset and slide the return point forward, staying
                # ahead of where the follower is aiming.
                self.s_hold = max(self.s_hold, s_car + lead)
                self.s_end = self.s_hold + RETURN_LEN_M
                if self.s_end > self.path.length:
                    self.s_end = self.path.length
                return "HOLD: return side not clear (%s)" % blocked
            self.returning = True
            self.log("[bypass] return side clear at s=%.2f m, merging back" % s_car)
        if s_car >= self.s_end:
            self.log("[bypass] #%d done at s=%.2f m" % (self.n_bypass, s_car))
            self.state = "idle"
            self.hist.clear()
            self.rearm_at = s_car + COOLDOWN_M
        return self.status(s_car)

    def _commit(self, pose, s_car, ext, side):
        x, y, yaw = pose
        dist, _lat, lat_min, lat_max = ext[0], ext[1], ext[2], ext[3]
        f = np.array([math.cos(yaw), math.sin(yaw)])
        r = np.array([math.sin(yaw), -math.cos(yaw)])
        cam = np.array([x, y]) + CAM_FWD_M * f
        # Obstacle span endpoints in the world, then in path coordinates — the
        # car may be off-centre or angled, and the offset belongs to the path.
        ends = [cam + dist * f + l * r for l in (lat_min, lat_max)]
        lo, hi = s_car, s_car + dist + CAM_FWD_M + 3.0
        proj = [self.path.project(e, lo, hi) for e in ends]
        s_obs = min(p[0] for p in proj)
        lats = [p[1] for p in proj]
        if side > 0:
            off = max(lats) + HALF_W + self.margin
            if off <= 0.0:
                return self._refuse("obstacle already left of the path")
        else:
            off = min(lats) - HALF_W - self.margin
            if off >= 0.0:
                return self._refuse("obstacle already right of the path")
        off_now = self.offset_at(s_car) if self.state != "idle" else 0.0
        if abs(off) > self.max_offset + 0.15:
            return self._refuse("needs %+.2f m in path frame, cap %.2f" % (off, self.max_offset))
        s_full = max(s_obs - self.full_before, s_car + MIN_RAMP_M)
        s_hold = s_obs + PASS_AFTER_M
        s_end = s_hold + RETURN_LEN_M
        if s_end > self.path.length - 0.3:
            return self._refuse("too close to the end of the path to merge back "
                                "(needs %.1f m, %.1f m left)"
                                % (s_end - s_car, self.path.length - s_car))
        self.off0 = off_now
        self.s0, self.s_full, self.s_hold, self.s_end = s_car, s_full, s_hold, s_end
        self.s_hold0 = s_hold
        self.s_obs = s_obs
        self.off = off
        self.state = "out"
        self.returning = False
        self.n_bypass += 1
        self.rev_used, self.rev_last, self.pivot_dir, self.rev_k = 0.0, None, None, None
        self.last_refusal = ""
        self.hist.clear()
        self.log("[bypass] #%d COMMIT %s by %+.2f m: obstacle %.2f m ahead "
                 "(path s=%.2f, lat %+.2f..%+.2f); full by s=%.2f, hold to %.2f, "
                 "back by %.2f"
                 % (self.n_bypass, "right" if off > 0 else "left", off, dist,
                    s_obs, min(lats), max(lats), s_full, s_hold, s_end))
        return True

    def _return_blocked(self, pts):
        """Something between the car and the path, beside or just ahead?"""
        if pts is None or len(pts) == 0:
            return ""      # no lidar -> fixed schedule (policy required lidar to commit)
        sgn = 1.0 if self.off > 0 else -1.0     # off right -> path is to our LEFT
        x = pts[:, 0]
        yd = pts[:, 1] * sgn                     # + = toward the path
        far = abs(self.off) + HALF_W + 0.05
        front = CAR_LEN_M / 2.0
        beside = (x > -front - 0.15) & (x <= front) & (yd > HALF_W - 0.02) & (yd < far)
        ahead = (x > front) & (x < front + 1.0) & (yd > 0.0) & (yd < far)
        hit = beside | ahead
        if int(hit.sum()) >= 3:
            k = np.where(hit)[0]
            j = k[np.argmin(np.abs(x[k]))]
            return "x %+.2f m, %.2f m toward path" % (x[j], yd[j])
        return ""

    def speed_cap(self, s_car, lat_now, v_max, max_w=0.6):
        """Speed to swing out at, or None for cruise.

        A differential base turns at most max_w, so its tightest radius is
        v / max_w: 0.67 m at 0.4 m/s. An S-curve shifting d sideways over L
        needs a radius of (L^2 + d^2) / 4d. When the obstacle was seen late and
        the remaining L is short, slow down until that radius is reachable —
        steer while moving, tighter because slower — instead of pivoting in
        place. Simulated: commit at 1.0 m without this = collision.
        """
        if self.state == "idle" or self.returning:
            return None
        # Only while the NOSE has yet to reach the obstacle. Once alongside,
        # driving forward does not bring the car closer to it, and slowing
        # there only crawls past it (2026-12-09: parallel to the obstacle in a
        # narrow corridor the old L = s_full - s_car collapsed to ~0 and pinned
        # the car at V_MIN_BYPASS).
        L = (self.s_obs - 0.10) - (s_car + CAR_LEN_M / 2.0)
        if L <= 0.0:
            return None
        sgn = 1.0 if self.off > 0 else -1.0
        # lateral still needed to clear the obstacle (allowing 0.10 m of the
        # margin to be made up alongside), not to reach the full offset
        d = abs(self.off) - 0.10 - lat_now * sgn
        if d < 0.05:
            return None
        R = (L * L + d * d) / (4.0 * d)
        v = R * max_w * TURN_USE
        return None if v >= v_max else max(V_MIN_BYPASS, v)

    def status(self, s_car):
        if self.state == "idle":
            return "idle"
        o = self.offset_at(s_car)
        if s_car < self.s_full:
            ph = "OUT"
        elif s_car <= self.s_hold:
            ph = "PASS"
        else:
            ph = "BACK"
        return "%s off %+.2f/%+.2f m" % (ph, o, self.off)


# --- steering out of a gate stop ---------------------------------------------
ESC_GATE_MIN_M = 0.35      # safety_gate MIN_STOP_M (stop_at = this + 1.0 s * v)
ESC_BUFFER_M = 0.05        # keep this much beyond the gate's stop line
ESC_NOSE_X_M = 0.40        # lidar_clearance NOSE_X_M
ESC_HALF_W = HALF_W + 0.05  # lidar_clearance half width (CAR_WIDTH/2 + 0.05)
ESC_V_MIN = 0.08           # safety_gate MIN_MOVE_MPS
ESC_PIVOT_W = 0.40
ESC_MAX_YAW_DEG = 80.0     # never pivot further than this off the path heading
SWEEP_CLEAR_M = 0.08       # whole body must keep this from every lidar return
SWEEP_LEN_M = 0.60         # ... over this much of the arc
SWEEP_PIVOT_RAD = math.radians(25.0)  # room needed to START a pivot that way
SWEEP_STEP_RAD = math.radians(6.0)    # room needed to CONTINUE it
ESC_REV_V = -0.10          # back-up speed when nothing forward or in place is clear
ESC_REV_MAX_M = 0.60       # at most this much reverse per bypass (gate does not watch behind)
ESC_REV_MIN_M = 0.15       # once backing up, back at least this far before trying forward
ESC_REV_PLAN_M = 0.30      # each reverse arc is judged by where 0.3 m of it leaves the car
ESC_REV_KAPPAS = (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)


SWEEP_FLOOR_M = 0.03       # ... and never closer than this, whatever


def _body_clearance(x, y, tx, ty, th):
    """Smallest distance from the points to the footprint at pose (tx, ty, th)."""
    c, sn = math.cos(th), math.sin(th)
    dx, dy = x - tx, y - ty
    qx, qy = c * dx + sn * dy, -sn * dx + c * dy
    ex_ = np.maximum(np.abs(qx) - CAR_LEN_M / 2.0, 0.0)
    ey_ = np.maximum(np.abs(qy) - HALF_W, 0.0)
    return float(np.hypot(ex_, ey_).min())


def body_sweep_clear(x, y, k, length=SWEEP_LEN_M, pivot=0.0, clear=SWEEP_CLEAR_M):
    """True if the whole footprint keeps `clear` off every point (base frame,
    x fwd, y LEFT) while driving `length` along curvature k (+ = left; negative
    length = backwards) or, with pivot != 0, turning in place by that angle —
    or, when it is already closer than that, at least gets no closer (never
    below SWEEP_FLOOR_M). The gate only looks ahead of the nose; this catches
    the flank swinging into something already beside the car."""
    if x.size == 0:
        return True
    # returns already inside the footprint are not something a turn can fix
    keep = ~((np.abs(x) <= CAR_LEN_M / 2.0) & (np.abs(y) <= HALF_W))
    x, y = x[keep], y[keep]
    if x.size == 0:
        return True
    if pivot:
        steps = [(0.0, 0.0, a) for a in np.linspace(0.0, pivot, 6)[1:]]
    else:
        steps = []
        sg = 1.0 if length >= 0 else -1.0
        for sa in sg * np.arange(0.1, abs(length) + 1e-6, 0.1):
            if abs(k) < 1e-3:
                steps.append((sa, 0.0, 0.0))
            else:
                steps.append((math.sin(k * sa) / k, (1.0 - math.cos(k * sa)) / k, k * sa))
    now = _body_clearance(x, y, 0.0, 0.0, 0.0)
    need = max(SWEEP_FLOOR_M, min(clear, now - 1e-3))
    return all(_body_clearance(x, y, *p) >= need for p in steps)


def gate_passes(v, d):
    """Speed safety_gate.py lets through for a request v with an obstacle d
    ahead (stop_at = 0.35 + 1.0 s * v, linear ramp to 2x, creep floor)."""
    stop_at = ESC_GATE_MIN_M + v
    if d <= stop_at:
        return 0.0
    if d < 2.0 * stop_at:
        return max(v * (d - stop_at) / stop_at, ESC_V_MIN)
    return v


def best_request(d, v_cap):
    """The request that the gate passes fastest. Asking for more than this
    makes the gate's stop line (which grows with the REQUESTED speed) reach the
    obstacle, so a fast request near a wall gets 0 where a slow one moves."""
    d = d - ESC_BUFFER_M
    best_v, best_out = 0.0, 0.0
    for v in np.linspace(ESC_V_MIN, max(v_cap, ESC_V_MIN), 24):
        out = gate_passes(v, d)
        if out > best_out + 1e-6:
            best_v, best_out = float(v), out
    return best_v, best_out


BLIND_PERSIST_S = 0.7      # Tier 1 UNKNOWN must last this long to count as blind
ESC_REV_MAX_YAW_DEG = 50.0  # a reverse arc may not leave the car further off the path heading
IDLE_BLOCK_S = 1.0         # not bypassing and held this long -> back off
IDLE_REV_MAX_M = 0.40      # at most this much back-off outside a bypass ...
IDLE_REV_RESET_M = 1.0     # ... re-armed after this much forward progress


def steer_clear(ex, path, s_car, pose, v, w, kappa, pts, gate_d=None, max_w=0.6,
                fwd_ok=True, now=None):
    """Turn a command the safety gate would stop into one it lets through.

    2026-12-09: with an obstacle 0.6-1.0 m ahead the car got stuck even on an
    open road. Pure pursuit's target lay back across the obstacle, so the arc
    it asked for ran into the box; the gate stopped the car, the target never
    moved, and the turn rate decayed to zero. Inside a corridor a second
    deadlock: the gate's stop line grows with the REQUESTED speed, so asking
    0.45 m/s with a wall 0.79 m ahead was a stop where 0.1 m/s would move.

    While a bypass is active:
      1. pursuit's arc, at the speed the gate passes best (lidar arc distance
         + gate_d, the distance the gate itself is using), if the whole body
         also clears along it;
      2. else the arc (any curvature, either side) with the best gate speed,
         preferring the one closest to pursuit's;
      3. else pivot (toward the bypass side first, never > 80 deg off path)
         if the body can swing;
      3'. (tried before 3) back up along the reverse arc that leaves the best
         forward way out — a three-point turn — at most 0.60 m per bypass;
    fwd_ok=False means the gate will refuse ANY forward motion (Tier 1
    UNKNOWN — the camera cannot see the ground, typically because a person or
    wall fills the view). Forward options are skipped; reversing along an arc
    is what gives the camera its view back.

    Not bypassing (idle) and held for IDLE_BLOCK_S: back off along the best
    reverse arc, at most IDLE_REV_MAX_M (re-armed after 1 m of progress), so
    the policy sees the obstacle from further away and can commit a bypass.
    The path is unchanged, so pursuit brings the car back onto it afterwards.

    Returns (v, w, kappa, note); note is None when pursuit's command is kept.
    """
    from arc_corridor import arc_corridor, MAX_KAPPA
    import time as _time
    now = _time.time() if now is None else now
    if v <= 0.0:
        return v, w, kappa, None
    if pts is None or len(pts) == 0:
        pts = np.zeros((0, 2))
    x, y = pts[:, 0].astype(float), pts[:, 1].astype(float)
    gd = float("inf") if gate_d is None else float(gate_d)
    idle = ex.state == "idle"
    # Tier 1 flickers UNKNOWN on 30-50 % of frames near a person. Field
    # 2026-12-09: every single UNKNOWN frame started a >= 0.15 m back-up, so
    # 2-3 s of progress was undone again and again, and the k=-2 back-ups
    # turned the car parallel to the person. Only a persistent UNKNOWN is
    # "blind"; a short one just holds (the gate blocks forward anyway).
    if fwd_ok:
        ex.unk_since = None
    else:
        if getattr(ex, "unk_since", None) is None:
            ex.unk_since = now
        if now - ex.unk_since < BLIND_PERSIST_S and getattr(ex, "rev_k", None) is None:
            ang = math.copysign(max(abs(w) * 0.5, SWEEP_STEP_RAD), w) if abs(w) > 1e-3 else 0.0
            if ang and not body_sweep_clear(x, y, 0.0, pivot=ang):
                return 0.0, 0.0, kappa, "camera blink, hold"
            return 0.0, w, kappa, "camera blink, hold"

    def dist(k, xx=x, yy=y):
        if xx.size < 3:
            return float("inf")
        m, s_arc = arc_corridor(xx, -yy, k, ESC_HALF_W)
        m &= xx > ESC_NOSE_X_M
        return float(s_arc[m].min()) - CAM_FWD_M if int(m.sum()) >= 3 else float("inf")

    def best_forward(xx, yy):
        """Fastest gate-passed speed over all forward arcs from this frame."""
        top = 0.0
        for k in np.linspace(-MAX_KAPPA, MAX_KAPPA, 13):
            k = float(k)
            cap = min(v, max_w / abs(k)) if abs(k) > 1e-3 else v
            _vq, out = best_request(dist(k, xx, yy), cap)
            if out > top + 1e-6 and body_sweep_clear(xx, yy, k):
                top = out
        return top

    # reverse bookkeeping (distance backed this bypass / this back-up)
    last = getattr(ex, "rev_last", None)
    if last is not None:
        step = math.hypot(pose[0] - last[0], pose[1] - last[1])
        ex.rev_used = getattr(ex, "rev_used", 0.0) + step
        ex.rev_ep = getattr(ex, "rev_ep", 0.0) + step

    if idle:
        # forward progress re-arms the idle back-off
        fl = getattr(ex, "fwd_last", None)
        if fl is not None and last is None:
            ex.fwd_run = getattr(ex, "fwd_run", 0.0) + math.hypot(pose[0] - fl[0],
                                                                 pose[1] - fl[1])
            if ex.fwd_run >= IDLE_REV_RESET_M:
                ex.rev_used, ex.fwd_run = 0.0, 0.0
        ex.fwd_last = (pose[0], pose[1])
        vq_i, out_i = best_request(min(dist(kappa), gd), v)
        blocked = (not fwd_ok) or out_i < ESC_V_MIN

        def gate_speed():
            # Ask for the speed the gate passes, not pursuit's: field
            # 2026-12-09, idle with a person 0.5 m ahead, "creep 0.08 would
            # pass" counted as not blocked, but 0.5 m/s was sent, the gate's
            # stop line (0.35 + v) reached 0.85 m and held the car for 45 s
            # without the back-off ever starting.
            if out_i >= v - 1e-6:
                return v, w, kappa, None
            return vq_i, w * vq_i / v, kappa, "slow %.2f" % vq_i
        if not blocked and getattr(ex, "rev_k", None) is None:
            ex.idle_blk_t = None
            ex.rev_last = None
            return gate_speed()
        if blocked and getattr(ex, "idle_blk_t", None) is None:
            ex.idle_blk_t = now
        if getattr(ex, "rev_k", None) is None and now - ex.idle_blk_t < IDLE_BLOCK_S:
            ex.rev_last = None
            # The gate will hold v at 0 but pass the turn: pursuit then spins
            # the car in place, and its flank swept into an obstacle beside it
            # (simulated, start 30 deg off). Turn only if the body can.
            ang = math.copysign(max(abs(w) * 0.5, SWEEP_STEP_RAD), w) if abs(w) > 1e-3 else 0.0
            if ang and not body_sweep_clear(x, y, 0.0, pivot=ang):
                return 0.0, 0.0, kappa, "hold, no turn"
            return 0.0, w, kappa, "hold %.1f s" % (now - ex.idle_blk_t)
        rev_cap = IDLE_REV_MAX_M
    else:
        rev_cap = ESC_REV_MAX_M
    # Commit to a back-up: one tick back, a few cm forward, blocked, one tick
    # back ... chattered in place for seconds (simulated, 2.6 m corridor).
    kr = getattr(ex, "rev_k", None)
    if (kr is not None and getattr(ex, "rev_ep", 0.0) < ESC_REV_MIN_M
            and ex.rev_used < rev_cap
            and body_sweep_clear(x, y, kr, length=-0.15)):
        ex.rev_last = (pose[0], pose[1])
        return (ESC_REV_V, ESC_REV_V * kr, kr,
                "reverse k%+.1f %.2f m" % (kr, ex.rev_used))

    if idle:
        ex.rev_k = None if fwd_ok and not blocked else ex.rev_k
        if fwd_ok and not blocked:
            ex.rev_last = None
            return gate_speed()
    own = None
    if fwd_ok and not idle and body_sweep_clear(x, y, kappa):
        vq, out = best_request(min(dist(kappa), gd), v)
        if out >= v - 1e-6:
            ex.rev_last = ex.rev_k = None
            return v, w, kappa, None
        if out >= ESC_V_MIN:
            own = (out, vq, kappa)
    if idle:
        # toward the side with more room: away from the nearer returns ahead
        near = (x > 0.0) & (x < 2.0) & (np.abs(y) < 1.5)
        away = -1.0 if (near.any() and float(np.mean(y[near])) > 0.0) else 1.0
    else:
        away = -1.0 if ex.off > 0 else 1.0      # kappa sign that bends toward the bypass side
    # Pursuit's arc would be slowed or stopped. Look at the others too:
    # alongside a long obstacle the planned arc already bends back toward the
    # path for the coming return and clips it, while straight on passes at
    # full speed (simulated: 0.23 m/s crawl the whole length of a 2.5 m box).
    cands = [own] if own else []
    for k in (np.linspace(-MAX_KAPPA, MAX_KAPPA, 25) if fwd_ok and not idle else []):
        k = float(k)
        d = dist(k)
        if abs(k - kappa) < 0.3:
            d = min(d, gd)                      # the camera only measured this arc
        cap = min(v, max_w / abs(k)) if abs(k) > 1e-3 else v
        vq, out = best_request(d, cap)
        if out >= ESC_V_MIN and body_sweep_clear(x, y, k):
            cands.append((out, vq, k))
    if cands:
        top = max(c[0] for c in cands)
        good = [c for c in cands if c[0] >= 0.7 * top]
        _o, vq, k = min(good, key=lambda c: (abs(c[2] - kappa), -c[2] * away))
        ex.rev_last = ex.rev_k = None
        if own and k == kappa:
            return vq, vq * k, k, "slow %.2f" % vq
        return vq, vq * k, k, "steer k%+.1f" % k
    # Too close to swing out: back up — along an ARC, so the nose comes round
    # while it backs off (a three-point turn), not straight. Each candidate
    # reverse arc is judged by how fast the car could drive forward from where
    # 0.3 m of it would leave it; the winner is kept for the whole back-up so
    # it does not wobble, and re-chosen only if its own sweep gets blocked.
    # Straight back (the first version) opens room at the nose but keeps the
    # heading, so near a wall it had to pivot afterwards.
    ex.rev_last = (pose[0], pose[1])
    t = path.tangent(s_car)
    h = math.atan2(t[1], t[0])
    rel = math.atan2(math.sin(pose[2] - h), math.cos(pose[2] - h))
    if getattr(ex, "rev_used", 0.0) < rev_cap:
        kr = getattr(ex, "rev_k", None)
        if kr is None or not body_sweep_clear(x, y, kr, length=-0.15):
            kr, best = None, None
            for k in ESC_REV_KAPPAS:
                if not body_sweep_clear(x, y, k, length=-ESC_REV_PLAN_M):
                    continue
                sa = -ESC_REV_PLAN_M
                th = k * sa
                if abs(k) < 1e-3:
                    tx, ty = sa, 0.0
                else:
                    tx, ty = math.sin(th) / k, (1.0 - math.cos(th)) / k
                if (math.degrees(abs(rel + th)) > ESC_REV_MAX_YAW_DEG
                        and abs(rel + th) > abs(rel)):
                    continue        # never swing further than 50 deg off the path
                c, sn = math.cos(th), math.sin(th)
                qx = c * (x - tx) + sn * (y - ty)
                qy = -sn * (x - tx) + c * (y - ty)
                # fastest way forward afterwards; ties -> the gentler arc
                score = (round(best_forward(qx, qy), 2), -abs(k), round(th * away, 2))
                if best is None or score > best:
                    best, kr = score, k
            ex.rev_k, ex.rev_ep = kr, 0.0
            if kr is not None:
                ex.log("[escape] reverse arc k%+.1f (forward after: %.2f m/s), "
                       "heading %+.0f deg, %s" % (kr, best[0], math.degrees(rel),
                                                 "camera blind" if not fwd_ok else
                                                 "no forward arc clear"))
        if kr is not None:
            return (ESC_REV_V, ESC_REV_V * kr, kr,
                    "reverse k%+.1f %.2f m" % (kr, ex.rev_used))
    if idle:
        return 0.0, 0.0, 0.0, "held (back-off used %.2f m)" % getattr(ex, "rev_used", 0.0)
    # Last resort: pivot, ONE direction per bypass (re-choosing flip-flopped),
    # never further than 80 deg off the path, only while the body can swing.
    pd = getattr(ex, "pivot_dir", None)
    if pd is None:
        for sg in (away, -away):
            if body_sweep_clear(x, y, 0.0, pivot=sg * SWEEP_PIVOT_RAD):
                pd = ex.pivot_dir = sg
                break
    if (pd is not None and math.degrees(abs(rel + pd * SWEEP_STEP_RAD)) < ESC_MAX_YAW_DEG
            and body_sweep_clear(x, y, 0.0, pivot=pd * SWEEP_STEP_RAD)):
        return 0.0, pd * ESC_PIVOT_W, 0.0, "pivot"
    return 0.0, 0.0, 0.0, "blocked"


def lookahead_for(v):
    """Shorter lookahead at low speed so a tight swerve is actually tracked."""
    return min(LOOKAHEAD_M, max(0.35, 2.0 * v))


def pursuit(path, s_near, pose, offset_fn, v_max, lookahead=0.8, max_w=0.6):
    """Pure pursuit on the path shifted by offset_fn(s). Returns (v, w, alpha)."""
    x, y, yaw = pose
    s_t = min(s_near + lookahead, path.length)
    tgt = path.point(s_t) + path.right(s_t) * offset_fn(s_t)
    alpha = math.atan2(tgt[1] - y, tgt[0] - x) - yaw
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    Ld = max(math.hypot(tgt[0] - x, tgt[1] - y), 0.15)
    w = max(-max_w, min(max_w, 2.0 * v_max * math.sin(alpha) / Ld))
    # Slow for large heading errors, but less than the route follower does:
    # 30 deg off -> 75 % (was 67 %), so a swerve does not crawl.
    v = v_max * max(0.25, 1.0 - abs(alpha) / math.radians(120))
    return v, w, alpha
