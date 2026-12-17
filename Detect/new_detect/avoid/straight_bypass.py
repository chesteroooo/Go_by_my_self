#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# straight_bypass.py — 直線行駛＋繞開障礙物（不需要 SLAM / 地圖 / 路線）
#
# 出發瞬間記下 /odom 的位置與車頭方向，把「正前方 --length 公尺的直線」當成路徑，
# 沿線 pure pursuit。遇到障礙物時 bypass_policy.py 判 L1 → 本節點把路徑往旁邊
# 平移、過了障礙物再切回原直線。判 L2 或來不及繞 → 由 safety_gate.py 煞停。
#
#   tier1_geometry ──/obstacle_extent──┐
#   lidar_clearance ─/lidar_points/clearance─┤
#                                      ├─> bypass_policy --open-road ──/bypass_decision──┐
#   /odom ─────────────────────────────────────────────────────────────────────────┤
#                                                     straight_bypass ──/cmd_vel_raw──> safety_gate ──/cmd_vel──> 車
#
# 定位只靠輪速里程計：短距離（十幾公尺）直線夠用，但它會隨距離漂移，
# 所以「直線」是相對出發時的車頭方向，不是地圖上的某條線。
#
# 安全：
#   - 速度一律經過 safety_gate.py（預設發 /cmd_vel_raw；沒人訂閱就拒絕啟動）
#   - 空白鍵 = 緊急停止/解除，q = 停車結束
#   - /odom 0.5 s 沒更新 → 停車
#   - 實際位置偏離「應該在的位置（含繞行平移）」> 1.0 m 持續 1 s → 停車結束
#
# 實車（Jetson）：
#   python3 avoid/lidar_clearance.py &                       # 需新版（有 /lidar_points）
#   python3 avoid/bypass_policy.py --open-road &
#   python3 avoid/safety_gate.py --allow-turn &
#   python3 avoid/straight_bypass.py --length 12 --speed 0.4
#
# 離線模擬（不需 ROS）：
#   python3 avoid/straight_bypass.py --sim --obstacle 6:0:0.5:0.4 --render /tmp/sim.png
#   --obstacle S:LAT:WIDTH:DEPTH[:HEIGHT]  障礙物中心在直線上 S 公尺、偏右 LAT 公尺
# =============================================================================
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np  # noqa: E402

import arc_corridor as ac  # noqa: E402
import bypass_executor as bx  # noqa: E402
import bypass_policy as bp  # noqa: E402

SPEED_MPS = 0.40
LENGTH_M = 12.0
RATE_HZ = 20
ODOM_TIMEOUT_S = 0.5
EXT_STALE_S = 0.5
MAX_DEVIATION_M = 1.0
DEVIATION_HOLD_S = 1.0
GOAL_TOL_M = 0.20


# =============================================================================
# Offline simulation — a fake world, fake Tier 1 / lidar / gate, REAL policy
# core and REAL executor.
# =============================================================================
class Box(object):
    def __init__(self, path, s, lat, width, depth, height=0.5):
        c = path.point(s) + path.right(s) * lat
        t, r = path.tangent(s), path.right(s)
        self.corners = np.array([c + a * t * depth / 2 + b * r * width / 2
                                 for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
        self.height = height
        per = []
        for i in range(4):
            a, b = self.corners[i], self.corners[(i + 1) % 4]
            n = max(int(np.linalg.norm(b - a) / 0.02), 1)
            per.append(a + np.outer(np.linspace(0, 1, n, endpoint=False), b - a))
        self.perim = np.concatenate(per)
        self.desc = "s=%.1f lat=%+.2f %.2fx%.2f h=%.2f" % (s, lat, width, depth, height)


def to_car(pts, pose, fwd_off=0.0):
    """World -> car frame (x forward, y RIGHT), origin fwd_off ahead of pose."""
    x, y, yaw = pose
    d = pts - np.array([x + fwd_off * math.cos(yaw), y + fwd_off * math.sin(yaw)])
    return np.stack([d[:, 0] * math.cos(yaw) + d[:, 1] * math.sin(yaw),
                     d[:, 0] * math.sin(yaw) - d[:, 1] * math.cos(yaw)], 1)


def sim_tier1(boxes, pose, brake_half=0.375, watch_half=0.90, kappa=0.0):
    """Tier-1-like extent from the Aurora's view (±30°, 0.35–4 m). The brake
    distance (2nd return) follows the commanded arc, like tier1_geometry.py."""
    pts, hs = [], []
    for b in boxes:
        if b.height <= 0.03:
            continue
        p = to_car(b.perim, pose, bx.CAM_FWD_M)
        az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
        k = (p[:, 0] > 0.35) & (p[:, 0] < 4.0) & (np.abs(az) <= 30.0)
        pts.append(p[k])
        hs.append(np.full(int(k.sum()), b.height))
    if not pts or sum(len(p) for p in pts) == 0:
        return [4.0, 0, 0, 0, 0, 0, 1.0], None
    p, h = np.concatenate(pts), np.concatenate(hs)
    tall = h > bp.H_PASS_M
    arc_d = None
    if abs(kappa) > 1e-3:
        m, s_arc = ac.arc_corridor(p[:, 0] + bx.CAM_FWD_M, p[:, 1], kappa, brake_half)
        m &= h > bp.H_PASS_M
        arc_d = float(s_arc[m].min()) - bx.CAM_FWD_M if m.any() else None
    for half in (brake_half, watch_half):
        sel = (np.abs(p[:, 1]) <= half) & tall
        if sel.any():
            j = np.where(sel)[0][np.argmin(p[sel, 0])]
            near, seed = p[j, 0], p[j, 1]
            band = (np.abs(p[:, 0] - near) < 0.30) & tall
            ls = np.sort(p[band, 1])
            i = int(np.abs(ls - seed).argmin())
            lo = hi = i
            while lo > 0 and ls[lo] - ls[lo - 1] < 0.15:
                lo -= 1
            while hi < len(ls) - 1 and ls[hi + 1] - ls[hi] < 0.15:
                hi += 1
            hh = float(h[band].max())
            ext = [float(near), float(seed), float(ls[lo]), float(ls[hi]), hh, 50, 1.0]
            if abs(kappa) > 1e-3:
                return ext, arc_d
            return ext, (float(near) if half == brake_half else None)
    # only low things in view
    sel = np.abs(p[:, 1]) <= brake_half
    if sel.any():
        j = np.where(sel)[0][np.argmin(p[sel, 0])]
        return [float(p[j, 0]), float(p[j, 1]), float(p[j, 1]), float(p[j, 1]),
                float(h[j]), 50, 1.0], None
    return [4.0, 0, 0, 0, 0, 0, 1.0], arc_d


def sim_blind(boxes, pose, near):
    """Tier 1 goes UNKNOWN when something tall (a person, a wall) fills the
    camera's lower view: modelled as >= 0.30 m of a >= 0.6 m tall object
    closer than `near` inside +-30 deg."""
    for b in boxes:
        if b.height < 0.6:
            continue
        p = to_car(b.perim, pose, bx.CAM_FWD_M)
        az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
        k = (p[:, 0] > 0.0) & (np.hypot(p[:, 0], p[:, 1]) < near) & (np.abs(az) <= 30.0)
        if k.any() and np.ptp(p[k, 1]) >= 0.30:
            return True
    return False


def sim_lidar(boxes, pose):
    """Lidar points base_footprint (x fwd, y LEFT) for boxes taller than the slice."""
    out = []
    for b in boxes:
        if b.height < 0.36:
            continue
        p = to_car(b.perim, pose)
        r = np.hypot(p[:, 0], p[:, 1])
        k = (r > 0.2) & (r < 6.0)
        out.append(np.stack([p[k, 0], -p[k, 1]], 1))
    return np.concatenate(out) if out else np.zeros((0, 2))


def lidar_corridor(pts, half=0.375, kappa=0.0):
    """Mirror of lidar_clearance.py: ahead of the nose, along the arc, Aurora ref."""
    m, s_arc = ac.arc_corridor(pts[:, 0], -pts[:, 1], kappa, half)
    k = m & (pts[:, 0] > 0.40)
    return float(s_arc[k].min()) - bx.CAM_FWD_M if int(k.sum()) >= 3 else None


def car_poly(pose):
    x, y, yaw = pose
    f = np.array([math.cos(yaw), math.sin(yaw)])
    r = np.array([math.sin(yaw), -math.cos(yaw)])
    c = np.array([x, y])
    L, W = bx.CAR_LEN_M / 2, bx.HALF_W
    return np.array([c + a * L * f + b * W * r for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


CAR_RADIUS_M = math.hypot(bx.CAR_LEN_M / 2, bx.HALF_W)   # car_poly 的外接圓（中心 = 位姿）


def poly_dist(a, b):
    """Min distance between two convex quads (0 if overlapping).

    Plain floats on purpose: the sim calls this every tick, and per-point numpy
    (np.cross / np.clip on 2-vectors) made it 2/3 of the whole simulation time.
    """
    a = [(float(p[0]), float(p[1])) for p in a]
    b = [(float(p[0]), float(p[1])) for p in b]

    def inside(p, q):
        s = [(q[(i + 1) % 4][0] - q[i][0]) * (p[1] - q[i][1])
             - (q[(i + 1) % 4][1] - q[i][1]) * (p[0] - q[i][0]) for i in range(4)]
        return all(v >= 0 for v in s) or all(v <= 0 for v in s)
    if any(inside(p, b) for p in a) or any(inside(p, a) for p in b):
        return 0.0

    def seg_pt(p, s0, s1):
        dx, dy = s1[0] - s0[0], s1[1] - s0[1]
        u = ((p[0] - s0[0]) * dx + (p[1] - s0[1]) * dy) / max(dx * dx + dy * dy, 1e-12)
        u = min(max(u, 0.0), 1.0)
        ex, ey = p[0] - (s0[0] + u * dx), p[1] - (s0[1] + u * dy)
        return math.sqrt(ex * ex + ey * ey)
    best = float("inf")
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(4):
                best = min(best, seg_pt(p, Q[i], Q[(i + 1) % 4]))
    return best


def _centre_radius(quad):
    c = np.mean(quad, axis=0)
    return float(c[0]), float(c[1]), float(max(np.hypot(*(np.asarray(quad) - c).T)))


def make_snapshot(path, ex, pose, s_car, lat, v, w, phase, esc, gate, cam, kappa,
                  pts, ext, dec, dtxt, estop, gate_d=None, done=False):
    """Everything bev_view.render() draws, as plain data (picklable)."""
    p0, t0 = path.point(0.0), path.tangent(0.0)
    tg = path.tangent(min(max(s_car, 0.0), path.length))
    hdg = math.degrees(math.atan2(math.sin(pose[2] - math.atan2(tg[1], tg[0])),
                                  math.cos(pose[2] - math.atan2(tg[1], tg[0]))))
    sg = np.arange(max(0.0, s_car - 0.5), min(path.length, s_car + 9.0), 0.1)
    return {
        "path": (float(p0[0]), float(p0[1]), math.atan2(t0[1], t0[0]), path.length),
        "pose": tuple(float(a) for a in pose), "s": float(s_car), "lat": float(lat),
        "want": float(ex.offset_at(s_car)), "hdg": hdg, "v": float(v), "w": float(w),
        "phase": phase or "", "esc": esc or "", "gate": gate or "", "cam": cam,
        "kappa": float(kappa), "gate_d": gate_d,
        "pts": None if pts is None else np.asarray(pts, np.float32)[::2],
        "ext": None if ext is None else [float(a) for a in ext],
        "dec": dec, "dtxt": dtxt or "", "estop": bool(estop), "done": done,
        "state": ex.state, "off": float(ex.off), "returning": bool(ex.returning),
        "rev_k": getattr(ex, "rev_k", None),
        "plan_s": sg, "plan_off": np.array([ex.offset_at(a) for a in sg]),
    }


def run_sim(args):
    path = bx.Path.straight(0.0, 0.0, 0.0, args.length)
    boxes = []
    for spec in args.obstacle or []:
        v = [float(t) for t in spec.split(":")]
        boxes.append(Box(path, *v))
    logs = []
    ex = bx.BypassExecutor(path, trigger=args.trigger, max_offset=args.max_offset, margin=args.margin, cruise=args.speed,
                           log=lambda m: logs.append(m) or print("  " + m))
    x, y, yaw = 0.0, args.start_lat * -1.0, math.radians(args.start_yaw)
    dt = 1.0 / RATE_HZ
    traj, min_clear, gate_stops, t = [], float("inf"), 0, 0.0
    circles = {}                      # 障礙物不會動：外接圓算一次就好
    stuck = 0
    rng = np.random.default_rng(args.seed)
    if args.bev_dump:
        import bev_view
        os.makedirs(args.bev_dump, exist_ok=True)
        bev_trail, bev_next = [], 0.0
    kappa = 0.0      # requested curvature of the previous tick (/cmd_vel_raw)
    for step in range(int(args.length / args.speed * 6 * RATE_HZ)):
        t = step * dt
        pose = (x, y, yaw)
        s_car, lat = path.project((x, y))
        ext, brake_d = sim_tier1(boxes, pose, kappa=kappa)
        blind = args.blind_dist > 0 and sim_blind(boxes, pose, args.blind_dist)
        if (not blind and args.blind_flicker > 0 and sim_blind(boxes, pose, 2.5)
                and rng.random() < args.blind_flicker):
            blind = True                        # field: 30-50 % UNKNOWN frames near a person
        if blind:                               # Tier 1 UNKNOWN: camera cannot see the ground
            ext, brake_d = [0.0, 0, 0, 0, 0, 0, 0.0], None
        lpts = sim_lidar(boxes, pose)
        lane = lambda off, d: bp.lane_is_clear(  # noqa: E731
            lpts, d + bp.CAM_FWD_M, off, span=(ext[2], ext[3]), margin=args.margin)
        lvl, side, _o, _m, _c, txt = bp.decide_core(
            ext, bp.MODE_OPEN, args.max_offset, lane_check=lane,
            rear_check=lambda s: (True, ""), margin=args.margin,
            room_fn=lambda sd, edge: bp.side_room(lpts, ext[0] + bp.CAM_FWD_M, sd, edge))
        ex.on_decision(t, lvl, side)
        st = ex.update(t, pose, s_car, ext, lpts)
        if s_car >= path.length - GOAL_TOL_M:
            print("到達終點：%.1f s" % t)
            break
        vmax = ex.speed_cap(s_car, lat, args.speed) or args.speed
        v, w, _a = bx.pursuit(path, s_car, pose, ex.offset_at, vmax,
                              lookahead=bx.lookahead_for(vmax))
        if path.length - s_car < 1.0:
            v *= max(path.length - s_car, 0.25)
        kappa = (ac.planned_curvature(path, s_car, pose, ex.offset_at)
                 if v > ac.MIN_V_FOR_ARC else 0.0)
        v, w, kappa, _esc = bx.steer_clear(ex, path, s_car, pose, v, w, kappa, lpts,
                                           gate_d=brake_d, fwd_ok=not blind, now=t)
        # safety_gate model
        dists = [d for d in (brake_d, lidar_corridor(lpts, kappa=kappa)) if d is not None]
        d = min(dists) if dists else None
        stop_at = 0.35 + 1.0 * v
        if blind and v > 0:                     # gate: UNKNOWN blocks forward only
            v = 0.0
            gate_stops += 1
        elif d is not None and v > 0:
            if d <= stop_at:
                v = 0.0
                gate_stops += 1
                if not args.allow_turn:
                    w = 0.0
            elif d < 2 * stop_at:
                v = max(v * (d - stop_at) / stop_at, 0.08)
        if args.bev_dump:
            bev_trail.append((x, y))
            if t >= bev_next:
                bev_next = t + args.bev_every
                gtxt = ("STOP: sim gate" if (blind and v <= 0) or (d is not None and v <= 0)
                        else "SLOW sim" if d is not None and d < 2 * stop_at else "clear (sim)")
                sn = make_snapshot(path, ex, pose, s_car, lat, v, w, st, _esc, gtxt,
                                   not blind, kappa, lpts, ext, (lvl, side), txt, False,
                                   gate_d=brake_d)
                sn["events"] = logs[-3:]
                img = bev_view.render(sn, 960, 1040, trail=bev_trail)
                import cv2 as _cv2
                _cv2.imwrite(os.path.join(args.bev_dump, "f%05.1f.png" % t), img)
        stuck = stuck + 1 if abs(v) < 1e-6 and abs(w) < 1e-6 else 0
        if stuck > 5 * RATE_HZ:
            print("!! 卡住 5 s（煞停且不能轉）於 s=%.2f：%s" % (s_car, txt))
            break
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        cp = car_poly((x, y, yaw))
        for b in boxes:
            if b.height > bp.H_PASS_M:          # drive-over objects do not count
                # 外接圓下界已經比目前最小距離大 → 這一格不可能更新最小值，跳過精算
                if id(b) not in circles:
                    circles[id(b)] = _centre_radius(b.corners)
                bx_, by_, br_ = circles[id(b)]
                if math.hypot(x - bx_, y - by_) - br_ - CAR_RADIUS_M > min_clear:
                    continue
                min_clear = min(min_clear, poly_dist(cp, b.corners))
        traj.append((x, y, s_car, ex.offset_at(s_car), st))
    traj_a = np.array([(p[0], p[1]) for p in traj])
    print("障礙物：%s" % ("; ".join(b.desc for b in boxes) or "無"))
    print("繞行次數 %d，煞停 tick %d（%.1f s），車身與障礙物最小距離 %s"
          % (ex.n_bypass, gate_stops, gate_stops * dt,
             "%.2f m" % min_clear if boxes else "-"))
    if boxes and min_clear <= 0.0:
        print("!! 撞到了")
    final_lat = path.project((x, y))[1]
    print("終點橫向誤差 %+.2f m" % final_lat)
    if args.render:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(12, 4.5))
        ax.set_aspect("equal")
        ax.grid(True, color="#e1e0d9", lw=0.6)
        ax.plot(path.wp[:, 0], path.wp[:, 1], color="#c3c2b7", lw=3, label="straight path")
        for b in boxes:
            c = np.vstack([b.corners, b.corners[:1]])
            ax.fill(c[:, 0], c[:, 1], color="#e34948", alpha=0.6)
        ax.plot(traj_a[:, 0], traj_a[:, 1], color="#2a78d6", lw=1.4, label="car centre")
        for i in range(0, len(traj), RATE_HZ):
            c = car_poly((traj[i][0], traj[i][1], 0.0 if i == 0 else math.atan2(
                traj[i][1] - traj[i - 1][1], traj[i][0] - traj[i - 1][0])))
            c = np.vstack([c, c[:1]])
            ax.plot(c[:, 0], c[:, 1], color="#2a78d6", lw=0.4, alpha=0.5)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)  [+ = left]")
        ax.legend(loc="upper left", fontsize=8)
        ax.set_title("straight_bypass sim  min clearance %.2f m" % min_clear, loc="left")
        fig.tight_layout()
        fig.savefig(args.render, dpi=120)
        print("寫入 %s" % args.render)
    return min_clear, ex.n_bypass, final_lat


# =============================================================================
# Live ROS node
# =============================================================================
RUN_LOG = "/tmp/straight_bypass.log"


def _tee_print(*a, **k):
    """print() that also appends to RUN_LOG — the field terminal is gone by the
    time anyone asks why the car stopped. The \r status line is written at 5 Hz."""
    import builtins
    builtins.print(*a, **k)
    text = k.get("sep", " ").join(str(x) for x in a)
    now = time.time()
    if text.startswith("\r"):
        if now - getattr(_tee_print, "t", 0.0) < 0.2:
            return
        _tee_print.t = now
    try:
        with open(RUN_LOG, "a") as f:
            f.write("%s %s\n" % (time.strftime("%H:%M:%S", time.localtime(now))
                                  + ".%d" % int((now % 1) * 10), text.strip("\r\n")))
    except OSError:
        pass


def run_ros(args):
    print = _tee_print  # noqa: A001  (log everything this node says to RUN_LOG)
    print("=== straight_bypass start: %s" % " ".join(sys.argv[1:]))
    import select
    import termios
    import tty

    import rospy
    from geometry_msgs.msg import Pose, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32, Float32MultiArray, String

    st = {"odom": None, "odom_t": 0.0, "ext": None, "ext_t": 0.0,
          "pts": None, "pts_t": 0.0, "dec": [], "gate": "", "obs": None, "obs_ok": False, "dtxt": "",
          "obs_t": 0.0}

    def on_odom(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st["odom"] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        st["odom_t"] = time.time()

    def on_ext(m):
        st["ext"], st["ext_t"] = list(m.data), time.time()

    def on_pts(m):
        st["pts"] = np.asarray(m.data, np.float32).reshape(-1, 2)
        st["pts_t"] = time.time()

    def on_dec(m):
        if len(m.data) >= 2:
            st["dec"].append((time.time(), m.data[0], m.data[1]))

    def on_obs(m):
        # what safety_gate.py brakes on (Tier 1, along our planned arc)
        st["obs"] = m.position.x if m.orientation.w > 0.5 else None
        st["obs_ok"] = m.orientation.w > 0.5
        st["obs_t"] = time.time()

    def on_gate(m):
        st["gate"] = m.data

    def on_dbg(m):
        st["dtxt"] = m.data

    rospy.init_node("straight_bypass")
    rospy.Subscriber(args.odom_topic, Odometry, on_odom, queue_size=1)
    rospy.Subscriber("/obstacle_extent", Float32MultiArray, on_ext, queue_size=1)
    rospy.Subscriber("/lidar_points", Float32MultiArray, on_pts, queue_size=1)
    rospy.Subscriber("/bypass_decision", Float32MultiArray, on_dec, queue_size=5)
    rospy.Subscriber("/safety_gate_status", String, on_gate, queue_size=1)
    rospy.Subscriber("/obstacle_info", Pose, on_obs, queue_size=1)
    rospy.Subscriber("/bypass_debug", String, on_dbg, queue_size=1)
    pub = rospy.Publisher(args.out, Twist, queue_size=1)
    # Where we are going, so tier1_geometry / lidar_clearance bend the brake
    # corridor along the planned swerve instead of straight ahead.
    pub_k = rospy.Publisher("/planned_curvature", Float32, queue_size=1)

    # Refuse to drive without the gate in between.
    time.sleep(1.5)
    if args.out == "/cmd_vel_raw" and pub.get_num_connections() == 0:
        sys.exit("沒有人訂閱 /cmd_vel_raw —— safety_gate.py 沒在跑。"
                 "先開：python3 avoid/safety_gate.py --allow-turn")
    if not args.no_avoid:
        t0 = time.time()
        while not st["dec"] and time.time() - t0 < 3.0:
            time.sleep(0.1)
        if not st["dec"]:
            sys.exit("收不到 /bypass_decision —— 先開：python3 avoid/bypass_policy.py --open-road"
                     "（或加 --no-avoid 只測直線＋煞停）")
        if st["pts"] is None:
            print("⚠ 收不到 /lidar_points —— lidar_clearance.py 是舊版？"
                  "bypass_policy 會因此一律判 L2（只停不繞）")

    print("等待 %s …" % args.odom_topic)
    while not rospy.is_shutdown() and st["odom"] is None:
        time.sleep(0.1)
    x0, y0, yaw0 = st["odom"]
    path = bx.Path.straight(x0, y0, yaw0, args.length)
    # Autopilot view: a separate process, so drawing never slows this loop and
    # a crash there cannot affect driving. Keys typed in it come back here.
    viewer = None
    if not args.no_view:
        mode = args.view
        if mode == "auto":
            mode = "pc" if os.environ.get("SSH_CONNECTION") else "jetson"
        try:
            import bev_view
            if mode == "pc":
                viewer = bev_view.NetViewer()
                print("俯瞰視窗：畫在 PC 上 —— PC 端執行 "
                      "bash Detect/new_detect/avoid/pc_view.sh（開著就好，會自動接上）。"
                      "視窗裡也能按 空白鍵 / q")
            else:
                disp = bev_view.ensure_display()
                if disp is None:
                    print("⚠ 找不到桌面（沒有 DISPLAY），不開俯瞰視窗。加 --no-view 可略過此訊息")
                else:
                    viewer = bev_view.Viewer(side=args.view_side)
                    print("俯瞰視窗：Jetson 桌面 DISPLAY=%s，螢幕%s半邊（視窗裡也能按 空白鍵 / q）"
                          % (disp, "右" if args.view_side == "right" else "左"))
        except Exception as e:                  # never let the view stop the car
            print("⚠ 俯瞰視窗開不起來：%s" % e)
            viewer = None

    def log_ev(m):
        print("\n" + m)
        if viewer is not None:
            viewer.event(m)

    ex = bx.BypassExecutor(path, trigger=args.trigger, max_offset=args.max_offset, margin=args.margin, cruise=args.speed,
                           log=log_ev)
    print("直線：起點 (%.2f, %.2f) 航向 %.0f°，長 %.1f m，速度 %.2f m/s，繞行 %s"
          % (x0, y0, math.degrees(yaw0), args.length, args.speed,
             "關" if args.no_avoid else "開（觸發 %.1f m）" % args.trigger))
    print("空白鍵 = 緊急停止/解除（啟動時是停止狀態，按空白鍵出發），q = 結束")

    class Keyboard(object):
        def __enter__(self):
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            return self

        def read(self):
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.read(1)
            return None

        def __exit__(self, *a):
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def snap(pose, v, w, phase, esc, kap, estop_now):
        now_ = time.time()
        s_c, lat_ = path.project(pose[:2])
        fresh = now_ - st["obs_t"] < EXT_STALE_S
        try:
            viewer.push(make_snapshot(
                path, ex, pose, s_c, lat_, v, w, phase, esc, st["gate"],
                (st["obs_ok"] if fresh else None), kap,
                st["pts"] if now_ - st["pts_t"] < EXT_STALE_S else None,
                st["ext"] if now_ - st["ext_t"] < EXT_STALE_S else None,
                tuple(st["dec"][-1][1:]) if st["dec"] else None, st["dtxt"],
                estop_now, gate_d=(st["obs"] if fresh else None)))
        except Exception as e:                  # the view must never stop the car
            print("\n⚠ 俯瞰畫面更新失敗：%s" % e)

    rate = rospy.Rate(RATE_HZ)
    estop = True
    n_dev = 0
    seen_dec = 0
    last_esc = None
    with Keyboard() as kb:
        while not rospy.is_shutdown():
            k = kb.read()
            if k is None and viewer is not None:
                k = viewer.key()
            if k == " ":
                estop = not estop
                print("\n[E-STOP]" if estop else "\n[出發/解除]")
            elif k == "q":
                break
            now = time.time()
            tw = Twist()
            if estop or now - st["odom_t"] > ODOM_TIMEOUT_S:
                pub.publish(tw)
                if viewer is not None and st["odom"] is not None:
                    snap(st["odom"], 0.0, 0.0, "", None, 0.0, estop)
                if not estop:
                    print("\r/odom 逾時，停車   ", end="")
                rate.sleep()
                continue
            pose = st["odom"]
            s_car, lat = path.project(pose[:2])
            if s_car >= path.length - GOAL_TOL_M:
                print("\n到達直線終點，停車。")
                break
            ext = st["ext"] if now - st["ext_t"] < EXT_STALE_S else None
            pts = st["pts"] if now - st["pts_t"] < EXT_STALE_S else None
            if not args.no_avoid:
                for d in st["dec"][seen_dec:]:
                    ex.on_decision(*d)
                seen_dec = len(st["dec"])
                if seen_dec > 1000:
                    st["dec"], seen_dec = st["dec"][-10:], 10
                phase = ex.update(now, pose, s_car, ext, pts)
            else:
                phase = "avoid off"
            want = ex.offset_at(s_car)
            # an escape (reverse arc / steer round) leaves the planned offset on
            # purpose; only judge deviation while pursuit is in charge
            if abs(lat - want) > MAX_DEVIATION_M and not last_esc:
                n_dev += 1
                if n_dev >= DEVIATION_HOLD_S * RATE_HZ:
                    print("\n!! 偏離應走位置 %.2f m 超過 %.0f s —— 停車結束"
                          % (lat - want, DEVIATION_HOLD_S))
                    break
            else:
                n_dev = 0
            vcap = None if args.no_avoid else ex.speed_cap(s_car, lat, args.speed)
            vmax = vcap or args.speed
            v, w, _a = bx.pursuit(path, s_car, pose, ex.offset_at, vmax,
                                  lookahead=bx.lookahead_for(vmax))
            if vcap:
                phase += " slow %.2f" % vcap
            remain = path.length - s_car
            if remain < 1.0:
                v *= max(remain, 0.25)
            kap = ac.planned_curvature(path, s_car, pose, ex.offset_at)
            if not args.no_avoid:
                fresh = now - st["obs_t"] < EXT_STALE_S
                gd = st["obs"] if fresh else None
                v, w, kap, esc = bx.steer_clear(ex, path, s_car, pose, v, w, kap, pts,
                                                gate_d=gd, fwd_ok=fresh and st["obs_ok"],
                                                now=now)
                last_esc = esc if esc and not esc.startswith("slow") else None
                if esc:
                    phase += " " + esc
            tw.linear.x, tw.angular.z = v, w
            pub_k.publish(Float32(kap))
            pub.publish(tw)
            if viewer is not None:
                snap(pose, v, w, phase, esc if not args.no_avoid else None, kap, False)
            tg = path.tangent(s_car)
            hdg = math.degrees(math.atan2(math.sin(pose[2] - math.atan2(tg[1], tg[0])),
                                          math.cos(pose[2] - math.atan2(tg[1], tg[0]))))
            print("\r%5.1f/%.0f m  lat %+.2f (want %+.2f)  hdg %+3.0f  v=%.2f w=%+.2f  [%s]  "
                  "cam %s  gate: %-40s"
                  % (s_car, path.length, lat, want, hdg, v, w, phase,
                     "ok" if st["obs_ok"] else "UNK", st["gate"][:40]), end="")
            rate.sleep()
    pub.publish(Twist())
    time.sleep(0.1)
    pub.publish(Twist())
    if viewer is not None:
        viewer.close()


def main():
    ap = argparse.ArgumentParser(description="直線行駛＋繞開障礙物（不需 SLAM）")
    ap.add_argument("--length", type=float, default=LENGTH_M, help="直線長度 m（預設 %(default)s）")
    ap.add_argument("--speed", type=float, default=SPEED_MPS, help="巡航 m/s（預設 %(default)s）")
    ap.add_argument("--trigger", type=float, default=bx.TRIGGER_DIST_M,
                    help="障礙物多近才決定繞 m（預設 %(default)s）")
    ap.add_argument("--max-offset", type=float, default=bp.OPEN_MAX_OFFSET_M,
                    help="最多往旁邊移多少 m（預設 %(default)s，要和 bypass_policy 一致）")
    ap.add_argument("--margin", type=float, default=bp.PASS_MARGIN_M,
                    help="繞過時車身離障礙物多遠 m（預設 %(default)s，要和 bypass_policy --margin 一致）")
    ap.add_argument("--no-avoid", action="store_true", help="不繞，只走直線（遇障由 gate 煞停）")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--out", default="/cmd_vel_raw",
                    help="速度輸出（預設 %(default)s，經 safety_gate）")
    ap.add_argument("--sim", action="store_true", help="離線模擬")
    ap.add_argument("--obstacle", action="append", metavar="S:LAT:W:D[:H]",
                    help="--sim 障礙物：直線上 S m、偏右 LAT m、寬 W、深 D、高 H(預設 0.5)")
    ap.add_argument("--start-lat", type=float, default=0.0, help="--sim 起點偏右 m")
    ap.add_argument("--start-yaw", type=float, default=0.0, help="--sim 起點航向偏差 deg")
    ap.add_argument("--allow-turn", action="store_true", default=True,
                    help="--sim 的 gate 模型：煞停時是否允許原地轉（預設是）")
    ap.add_argument("--blind-dist", type=float, default=0.0,
                    help="sim: Tier 1 UNKNOWN when a >=0.6 m tall object is "
                         "closer than this to the camera (0 = never)")
    ap.add_argument("--blind-flicker", type=float, default=0.0,
                    help="sim: probability per tick of a spurious Tier 1 UNKNOWN "
                         "while a tall object is within 2.5 m (field: 0.3-0.5)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--bev-dump", default="",
                    help="sim: write the autopilot view as PNGs into this directory")
    ap.add_argument("--bev-every", type=float, default=1.0,
                    help="sim: seconds between dumped frames")
    ap.add_argument("--no-view", action="store_true",
                    help="live: do not pop up the autopilot (bird's-eye) window")
    ap.add_argument("--view-side", choices=("right", "left"), default="right",
                    help="live: which half of the screen the view takes")
    ap.add_argument("--view", choices=("auto", "pc", "jetson"), default="auto",
                    help="live: where the view is drawn. pc = send snapshots to the PC "
                         "(run avoid/pc_view.sh there); jetson = window on the Jetson "
                         "desktop. auto = pc when started over ssh, else jetson")
    ap.add_argument("--gate-no-turn", dest="allow_turn", action="store_false")
    ap.add_argument("--render", default=None, help="--sim 輸出 PNG")
    args, _ = ap.parse_known_args()
    if args.sim:
        run_sim(args)
    else:
        try:
            run_ros(args)
        except BaseException as e:
            import traceback
            _tee_print("!! straight_bypass exited on %s:\n%s"
                       % (type(e).__name__, traceback.format_exc()))
            raise
        _tee_print("=== straight_bypass end")


if __name__ == "__main__":
    main()
