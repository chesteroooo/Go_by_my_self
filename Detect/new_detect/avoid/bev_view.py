#!/usr/bin/env python3
"""
bev_view.py — Tesla-style bird's-eye "autopilot view" for straight_bypass.py.

Shows, live, what the car is doing and why:
  * the road (the straight reference line) seen from behind and above, tilted
    so it runs off toward a horizon;
  * the planned path as a blue guide ribbon — it bends out round an obstacle
    during a bypass and back onto the line afterwards;
  * lidar returns as dots, the Tier-1 (camera) obstacle as a red box with its
    height and distance;
  * the brake corridor along the planned arc, green / amber / red with the
    safety gate's verdict;
  * an orange reverse ribbon while the car backs up to re-aim;
  * a HUD: speed, the current manoeuvre in words, the policy's decision and
    reason, the gate, the camera, progress, and the last few events.

Architecture: runs in its OWN PROCESS (multiprocessing "spawn"), fed snapshots
through a small queue. Drawing therefore never takes time from the control
loop, and a crash here cannot stop or steer the car. Keys pressed in this
window (SPACE = e-stop toggle, q = quit) are sent back, because once the
window pops up it has the focus and the terminal no longer gets them.

render(snapshot, W, H) is a pure function (numpy/cv2/PIL, no Tk, no ROS), so
the picture can be checked offline: straight_bypass.py --sim --bev-dump DIR.

Display: Tk + raw PPM into PhotoImage — the Jetson's python3-pil has no ImageTk
(same approach as ros_teleop_panel.py).
"""

import math
import os
import time
from collections import deque

import numpy as np

try:
    import cv2
except ImportError:          # pragma: no cover
    cv2 = None

CAR_W = 0.65
CAR_L = 0.90
CAM_FWD = 0.15
H_PASS = 0.12                # objects lower than this are driven over (Tier 1 H_PASS_M)

# top-down canvas: metres ahead / behind the car centre that it covers
FWD_M = 9.0
BACK_M = 2.2

# colours (BGR)
C_BG_TOP = (34, 26, 20)
C_BG_BOT = (24, 19, 15)
C_ROAD = (58, 52, 47)
C_ROAD_EDGE = (110, 102, 94)
C_LINE = (190, 184, 176)
C_PLAN = (255, 150, 62)          # Tesla blue
C_PLAN_CORE = (255, 205, 150)
C_BYPASS = (235, 200, 40)        # cyan-ish blue for the swerve
C_REV = (40, 150, 255)           # orange
C_OBS = (72, 84, 255)            # red
C_OBS_LOW = (190, 150, 110)
C_PTS = (205, 196, 186)
C_PTS_NEAR = (90, 110, 255)
C_EGO = (242, 238, 233)
C_GREEN = (120, 220, 120)
C_AMBER = (60, 200, 255)
C_RED = (80, 90, 255)
C_GREY = (160, 155, 150)

_FONT_DIRS = [d for d in (os.environ.get("BEV_FONT_DIR"),
                          "/usr/share/fonts/opentype/noto") if d]
_fonts = {}


def _font(size, bold=False):
    """Noto Sans CJK, Traditional Chinese face (index 3 in the .ttc collection:
    JP, KR, SC, TC, HK). BEV_FONT_DIR overrides where to look (offline render)."""
    key = (size, bold)
    if key in _fonts:
        return _fonts[key]
    from PIL import ImageFont
    names = (["NotoSansCJK-Bold.ttc"] if bold else []) + ["NotoSansCJK-Regular.ttc",
                                                         "NotoSerifCJK-Bold.ttc"]
    cands = [os.path.join(d, n) for n in names for d in _FONT_DIRS]
    cands.append("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf")
    # PC (WSL) side of the network viewer: Microsoft JhengHei, if installed
    for d in (os.path.expanduser("~/.local/share/fonts"), "/mnt/c/Windows/Fonts"):
        cands += [os.path.join(d, "msjhbd.ttc" if bold else "msjh.ttc"),
                  os.path.join(d, "msjh.ttc")]
    f = None
    for p in cands:
        if not os.path.exists(p):
            continue
        for idx in (3, 0):
            try:
                f = ImageFont.truetype(p, size, index=idx)
                break
            except (OSError, ValueError):
                continue
        if f is not None:
            break
    if f is None:
        f = ImageFont.load_default()
    _fonts[key] = f
    return f


def _rgb(bgr):
    return (bgr[2], bgr[1], bgr[0])


# =============================================================================
# geometry
# =============================================================================
class Frame(object):
    """Car-centric top-down canvas, heading up, then tilted into perspective."""

    def __init__(self, W, H):
        self.W, self.H = W, H
        self.ppm = W / 9.0                       # +-4.5 m across the bottom edge
        self.td_h = int((FWD_M + BACK_M) * self.ppm)
        self.u0 = W / 2.0
        self.v0 = FWD_M * self.ppm                # car centre row in the top-down canvas
        # perspective: the top-down canvas's top edge shrinks toward a horizon
        horizon = 0.16 * H
        top_w = 0.30 * W
        src = np.float32([[0, 0], [W, 0], [W, self.td_h], [0, self.td_h]])
        dst = np.float32([[W / 2 - top_w / 2, horizon], [W / 2 + top_w / 2, horizon],
                          [W * 1.18, H * 1.02], [-W * 0.18, H * 1.02]])
        self.M = cv2.getPerspectiveTransform(src, dst)
        self.horizon = horizon

    def td(self, fwd, left):
        """car frame (m, x fwd / y left) -> top-down canvas pixels"""
        return (self.u0 - np.asarray(left) * self.ppm, self.v0 - np.asarray(fwd) * self.ppm)

    def warp_pts(self, u, v):
        p = np.stack([np.atleast_1d(u), np.atleast_1d(v)], 1).astype(np.float32)[None]
        q = cv2.perspectiveTransform(p, self.M)[0]
        return q[:, 0], q[:, 1]


def _to_car(pose, X, Y):
    x, y, yaw = pose
    dx, dy = np.asarray(X) - x, np.asarray(Y) - y
    c, s = math.cos(yaw), math.sin(yaw)
    return dx * c + dy * s, -dx * s + dy * c


def _path_xy(path, s, off):
    """path = (x0, y0, heading, length); off = lateral offset, right +"""
    x0, y0, h, _L = path
    tx, ty = math.cos(h), math.sin(h)
    rx, ry = math.sin(h), -math.cos(h)
    s, off = np.asarray(s, float), np.asarray(off, float)
    return x0 + tx * s + rx * off, y0 + ty * s + ry * off


def _poly_band(fr, f, l, half):
    """Polygon of a band of half-width `half` (m) along a polyline in car frame."""
    f, l = np.asarray(f, float), np.asarray(l, float)
    if len(f) < 2:
        return None
    df, dl = np.gradient(f), np.gradient(l)
    n = np.hypot(df, dl) + 1e-9
    nf, nl = -dl / n, df / n                     # normal (pointing left of travel)
    lf, ll = f + nf * half, l + nl * half
    rf, rl = f - nf * half, l - nl * half
    pf = np.concatenate([lf, rf[::-1]])
    pl = np.concatenate([ll, rl[::-1]])
    u, v = fr.td(pf, pl)
    return np.stack([u, v], 1).astype(np.int32)


def _arc(kappa, length, step=0.05, back=False):
    """Points (fwd, left) of an arc of curvature kappa (+ left) from the car centre."""
    s = np.arange(0.0, length + 1e-6, step) * (-1.0 if back else 1.0)
    if abs(kappa) < 1e-3:
        return s, np.zeros_like(s)
    return np.sin(kappa * s) / kappa, (1.0 - np.cos(kappa * s)) / kappa


# =============================================================================
# the picture
# =============================================================================
def _phase_words(sn):
    """(label, sub-label, colour) for the current manoeuvre."""
    live = sn.get("live")
    if live:                                   # admin dashboard, no driver running
        return live["title"], live.get("sub", ""), {
            "amber": C_AMBER, "red": C_RED, "grey": C_GREY}.get(live.get("tone"), C_PLAN)
    esc = sn.get("esc") or ""
    st = sn.get("state", "idle")
    off = sn.get("off", 0.0)
    side = "左" if off < 0 else "右"
    arrow = "←" if off < 0 else "→"
    if sn.get("estop"):
        return "已停止", "按空白鍵出發", C_GREY
    if sn.get("done"):
        return "到達終點", "", C_GREEN
    if esc.startswith("reverse"):
        return "倒車調整角度", esc.replace("reverse", "倒車弧線"), C_REV
    if esc.startswith("pivot"):
        return "原地轉向", "車身不夠空間往前，先轉車頭", C_REV
    if esc.startswith("blocked") or esc.startswith("held") or esc.startswith("hold"):
        return "被擋住・等待", esc, C_RED
    if esc.startswith("camera"):
        return "相機暫時看不到地面", "暫停一下", C_AMBER
    phase = sn.get("phase", "")
    if st != "idle":
        if phase.startswith("HOLD"):
            return "等待回到原路線", "回程那一側還有東西", C_AMBER
        if sn.get("returning") or phase.startswith("BACK"):
            return "回到原路線", "", C_GREEN
        if phase.startswith("PASS"):
            return "通過障礙物 %s" % arrow, "保持 %s 偏 %.2f m" % (side, abs(off)), C_BYPASS
        return "繞行 %s %s %.2f m" % (arrow, side, abs(off)), "閃避障礙物", C_BYPASS
    dec = sn.get("dec")
    if dec and int(round(dec[0])) == 2:
        return "停車：前方過不去", "避障判斷 L2", C_RED
    if abs(sn.get("v", 0.0)) < 1e-3:
        return "停車", "", C_GREY
    if esc.startswith("slow") or "slow" in phase:
        return "巡航（減速）", "前方有東西，配合安全閘門", C_AMBER
    return "巡航", "沿原路線直行", C_PLAN


def _gate_colour(g):
    if g.startswith(("STOP", "quiet")):
        return C_RED if g.startswith("STOP") else C_GREY
    if g.startswith(("SLOW", "CREEP", "Tier-1 UNKNOWN")):
        return C_AMBER
    if g.startswith("clear"):
        return C_GREEN
    return C_GREY


TOP_H = 132                 # HUD top bar height (px, full resolution)
SCENE_SCALE = 0.5           # the 3-D scene is drawn at half size, then upscaled
_cache = {}


def _statics(Ws, Hs):
    """Per-size constants: perspective frame, background, fog — built once."""
    key = (Ws, Hs)
    if key not in _cache:
        fr = Frame(Ws, Hs)
        g = np.linspace(0, 1, Hs, dtype=np.float32)[:, None, None]
        bg = (np.array(C_BG_TOP, np.float32) * (1 - g)
              + np.array(C_BG_BOT, np.float32) * g)
        bg = np.repeat(bg, Ws, axis=1).astype(np.uint8)
        fog_h = int(fr.horizon + 0.10 * Hs)
        a = np.clip((fog_h - np.arange(fog_h)) / (0.10 * Hs), 0, 1).astype(np.float32)[:, None, None]
        _cache[key] = (fr, bg, fog_h, a, np.array(C_BG_TOP, np.float32) * a)
    return _cache[key]


def render(sn, W=960, H=1040, trail=None):
    """Snapshot -> BGR image (H, W, 3). Pure function.

    Cost matters: the Jetson is already busy driving. The scene is drawn at
    half size with cached backgrounds and cv2 integer blends, then upscaled;
    the HUD is opaque panels drawn on small images and pasted in. (First
    version: 640 ms/frame on the Jetson, from full-frame float blends.)
    """
    Ws, Hs = max(160, int(W * SCENE_SCALE)), max(160, int((H - TOP_H) * SCENE_SCALE))
    fr, bg, fog_h, fog_a, fog_c = _statics(Ws, Hs)
    sc = SCENE_SCALE

    def th(px):                                  # line thickness at scene scale
        return max(1, int(round(px * sc)))

    td = np.empty((fr.td_h, Ws, 3), np.uint8)
    td[:] = C_BG_BOT
    pose = sn["pose"]
    path = sn["path"]
    L = path[3]
    s_car = sn.get("s", 0.0)

    def line(f, l, col, t, closed=False):
        u, v = fr.td(f, l)
        cv2.polylines(td, [np.stack([u, v], 1).astype(np.int32)], closed, col, th(t),
                      cv2.LINE_AA)

    # ---- road: a band along the reference line, edges + dashed centre -----
    s_lo, s_hi = max(0.0, s_car - BACK_M - 1.0), min(L + 1.0, s_car + FWD_M + 2.0)
    sg = np.arange(s_lo, s_hi, 0.2)
    if len(sg) > 1:
        X, Y = _path_xy(path, sg, 0.0)
        f, l = _to_car(pose, X, Y)
        band = _poly_band(fr, f, l, 1.6)
        if band is not None:
            cv2.fillPoly(td, [band], C_ROAD, cv2.LINE_AA)
        for edge in (-1.6, 1.6):
            X, Y = _path_xy(path, sg, edge)
            line(*_to_car(pose, X, Y), C_ROAD_EDGE, 3)
        for a in np.arange(math.floor(s_lo), s_hi, 1.0):      # dashed = original route
            ss = np.linspace(a, min(a + 0.5, s_hi), 4)
            X, Y = _path_xy(path, ss, 0.0)
            line(*_to_car(pose, X, Y), C_LINE, 3)
    if s_lo <= L <= s_hi:                                     # finish line
        X, Y = _path_xy(path, [L, L], [-1.6, 1.6])
        u, v = fr.td(*_to_car(pose, X, Y))
        n = 12
        for i in range(n):
            a, b = i / n, (i + 1) / n
            p0 = (int(u[0] + (u[1] - u[0]) * a), int(v[0] + (v[1] - v[0]) * a))
            p1 = (int(u[0] + (u[1] - u[0]) * b), int(v[0] + (v[1] - v[0]) * b))
            cv2.line(td, p0, p1, (255, 255, 255) if i % 2 == 0 else (40, 40, 40), th(10))

    # ---- trail ----------------------------------------------------------
    if trail is not None and len(trail) > 2:
        tr = np.asarray(trail)[-300:]
        line(*_to_car(pose, tr[:, 0], tr[:, 1]), (120, 112, 104), 2)

    # ---- planned path ribbon / reverse ribbon (translucent) -------------
    sgrid, ogrid = sn.get("plan_s"), sn.get("plan_off")
    bypassing = sn.get("state", "idle") != "idle"
    plan_col = C_BYPASS if bypassing else C_PLAN
    esc = sn.get("esc") or ""
    ov = None
    if esc.startswith("reverse"):
        f, l = _arc(sn.get("rev_k") or 0.0, 0.6, back=True)
        band = _poly_band(fr, f, l, CAR_W / 2.0)
        if band is not None:
            ov = td.copy()
            cv2.fillPoly(ov, [band], C_REV, cv2.LINE_AA)
            u, v = fr.td(f, l)
            cv2.polylines(ov, [np.stack([u, v], 1).astype(np.int32)], False,
                          (150, 210, 255), th(4), cv2.LINE_AA)
    elif sgrid is not None and len(sgrid) > 1:
        k = np.asarray(sgrid) >= s_car
        if k.sum() > 1:
            X, Y = _path_xy(path, np.asarray(sgrid)[k], np.asarray(ogrid)[k])
            f, l = _to_car(pose, X, Y)
            f = np.concatenate([[0.0], f])               # start at the car itself
            l = np.concatenate([[0.0], l])
            band = _poly_band(fr, f, l, CAR_W / 2.0)
            if band is not None:
                ov = td.copy()
                cv2.fillPoly(ov, [band], plan_col, cv2.LINE_AA)
                u, v = fr.td(f, l)
                cv2.polylines(ov, [np.stack([u, v], 1).astype(np.int32)], False,
                              C_PLAN_CORE, th(4), cv2.LINE_AA)
    if ov is not None:
        cv2.addWeighted(ov, 0.5, td, 0.5, 0, dst=td)

    # ---- brake corridor along the planned arc ----------------------------
    gate = sn.get("gate", "") or ""
    gcol = _gate_colour(gate)
    if sn.get("v", 0.0) > 0.01:
        dist = sn.get("gate_d")
        reach = 2.5 if dist is None else max(0.3, min(2.5, dist + CAM_FWD - CAR_L / 2))
        f, l = _arc(sn.get("kappa", 0.0) or 0.0, reach + CAR_L / 2)
        sel = f >= CAR_L / 2 - 1e-6
        if sel.sum() > 1:
            band = _poly_band(fr, f[sel], l[sel], CAR_W / 2.0 + 0.05)
            if band is not None:
                cv2.polylines(td, [band], True, gcol, th(3), cv2.LINE_AA)

    # ---- lidar points ---------------------------------------------------
    pts = sn.get("pts")
    if pts is not None and len(pts):
        p = np.asarray(pts, np.float32)
        u, v = fr.td(p[:, 0], p[:, 1])
        near = (np.maximum(np.abs(p[:, 0]) - CAR_L / 2, 0) ** 2
                + np.maximum(np.abs(p[:, 1]) - CAR_W / 2, 0) ** 2) < 0.30 ** 2
        ok = (u >= 1) & (u < Ws - 1) & (v >= 1) & (v < fr.td_h - 1)
        for sel, col in ((ok & ~near, C_PTS), (ok & near, C_PTS_NEAR)):
            ui, vi = u[sel].astype(np.intp), v[sel].astype(np.intp)
            for du, dv in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
                td[vi + dv, ui + du] = col

    # ---- Tier-1 obstacle (camera) ---------------------------------------
    label = None
    ext = sn.get("ext")
    if ext is not None and len(ext) >= 7 and ext[6] > 0.5 and ext[5] > 0 and ext[0] < FWD_M:
        d, lmin, lmax, h = ext[0], ext[2], ext[3], ext[4]
        fwd0 = d + CAM_FWD
        col = C_OBS if h > H_PASS else C_OBS_LOW
        u, v = fr.td([fwd0, fwd0, fwd0 + 0.3, fwd0 + 0.3], [-lmin, -lmax, -lmax, -lmin])
        poly = np.stack([u, v], 1).astype(np.int32)
        cv2.fillPoly(td, [poly], col, cv2.LINE_AA)
        cv2.polylines(td, [poly], True, (200, 210, 255), th(2), cv2.LINE_AA)
        label = (float(np.mean(u)), float(np.min(v)),
                 "%.2f m 高・%.1f m" % (h, d) if h > H_PASS else "低矮 %.2f m，可壓過" % h, col)

    # ---- ego car ----------------------------------------------------------
    hl, hw = CAR_L / 2, CAR_W / 2

    def fill(f, l, col, du=0, dv=0):
        u, v = fr.td(f, l)
        cv2.fillPoly(td, [np.stack([u + du, v + dv], 1).astype(np.int32)], col, cv2.LINE_AA)
    body_f = [hl - 0.08, hl, hl, hl - 0.08, -hl + 0.05, -hl, -hl, -hl + 0.05]
    body_l = [hw, hw - 0.08, -hw + 0.08, -hw, -hw, -hw + 0.05, hw - 0.05, hw]
    fill(body_f, body_l, (12, 10, 8), th(6), th(8))
    fill(body_f, body_l, C_EGO)
    fill([hl - 0.12, hl - 0.12, hl - 0.30, hl - 0.30],
         [hw - 0.07, -hw + 0.07, -hw + 0.10, hw - 0.10], (70, 62, 55))
    fill([-hl + 0.10, -hl + 0.10, -hl + 0.22, -hl + 0.22],
         [hw - 0.08, -hw + 0.08, -hw + 0.10, hw - 0.10], (90, 82, 75))
    for side in (1, -1):
        u, v = fr.td([hl - 0.02], [side * (hw - 0.12)])
        cv2.circle(td, (int(u[0]), int(v[0])), th(6), (220, 245, 255), -1, cv2.LINE_AA)

    # ---- perspective, fog, upscale ----------------------------------------
    scene = bg.copy()
    cv2.warpPerspective(td, fr.M, (Ws, Hs), dst=scene, flags=cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_TRANSPARENT)
    top = scene[:fog_h].astype(np.float32)
    scene[:fog_h] = (top * (1 - fog_a) + fog_c).astype(np.uint8)
    img = np.empty((H, W, 3), np.uint8)
    img[TOP_H:] = cv2.resize(scene, (W, H - TOP_H), interpolation=cv2.INTER_LINEAR)

    # ---- HUD: opaque panels drawn small and pasted ------------------------
    from PIL import Image, ImageDraw

    def pane(w, h, colour=(18, 21, 26)):
        im = Image.new("RGB", (int(w), int(h)), colour)
        return im, ImageDraw.Draw(im)

    def text(dr, xy, s, size, col=(232, 234, 237), bold=False):
        dr.text(xy, s, font=_font(size, bold), fill=col)

    def paste(im, x, y):
        a = np.asarray(im)[:, :, ::-1]
        h, w = a.shape[:2]
        x, y = int(x), int(y)
        x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
        if x1 > x0 and y1 > y0:
            img[y0:y1, x0:x1] = a[y0 - y:y1 - y, x0 - x:x1 - x]

    # obstacle label, placed over the warped box
    if label is not None:
        lu, lv = fr.warp_pts([label[0]], [label[1]])
        x = int(lu[0] / sc)
        y = int(lv[0] / sc) + TOP_H - 40
        tw = _text_w(label[2], 20) + 20
        im, dr = pane(tw, 32, (20, 22, 30))
        text(dr, (10, 2), label[2], 20, _rgb(label[3]))
        paste(im, x - tw // 2, y)

    # top bar: speed + manoeuvre + e-stop
    im, dr = pane(W, TOP_H, (16, 19, 24))
    v = sn.get("v", 0.0)
    text(dr, (28, 8), "%.2f" % abs(v), 60, (255, 255, 255), True)
    text(dr, (30, 92), "m/s" + ("  倒車" if v < -1e-3 else ""), 20, (170, 176, 184))
    big, sub, col = _phase_words(sn)
    room = W - 210 - 170                      # up to the AUTO / E-STOP pill
    bs = 46
    while bs > 24 and _text_w(big, bs) > room:
        bs -= 2
    text(dr, (210, 16 + (46 - bs) // 2), big, bs, _rgb(col), True)
    if sub:
        text(dr, (212, 84), _clip(sub, max(8, room // 20)), 20, (190, 195, 202))
    est = sn.get("estop")
    live = sn.get("live")
    if live:
        dr.rectangle([W - 150, 22, W - 26, 66], fill=(60, 66, 76))
        text(dr, (W - 128, 24), "LIVE", 26, (255, 255, 255), True)
        text(dr, (W - 150, 76), "後台即時監看", 16, (170, 176, 184))
        text(dr, (W - 150, 98), "沒有在跑避障", 16, (170, 176, 184))
    else:
        dr.rectangle([W - 150, 22, W - 26, 66], fill=(198, 40, 40) if est else (43, 92, 171))
        text(dr, (W - 136, 24), "E-STOP" if est else "AUTO", 26, (255, 255, 255), True)
        text(dr, (W - 150, 76), "空白鍵 出發/停止", 16, (170, 176, 184))
        text(dr, (W - 150, 98), "q 結束", 16, (170, 176, 184))
    paste(im, 0, 0)

    # right info column
    rows = []
    dec = sn.get("dec")
    if dec:
        lv, sd = int(round(dec[0])), int(round(dec[1]))
        dtxt = {0: "L0 直行通過", 1: "L1 繞行%s" % ("左" if sd < 0 else "右" if sd > 0 else ""),
                2: "L2 停車回報"}.get(lv, "L%d" % lv)
        rows.append(("避障判斷", dtxt, C_RED if lv == 2 else C_BYPASS if lv == 1 else C_GREEN))
    else:
        rows.append(("避障判斷", "—", C_GREY))
    rows.append(("安全閘門", _gate_short(gate), _gate_colour(gate)))
    cam = sn.get("cam")
    rows.append(("相機地面", "正常" if cam else ("看不到" if cam is not None else "—"),
                 C_GREEN if cam else C_AMBER))
    rows.append(("偏離路線", "%+.2f m（目標 %+.2f）" % (sn.get("lat", 0.0), sn.get("want", 0.0)),
                 (220, 220, 220)))
    rows.append(("車頭角度", "%+.0f°" % sn.get("hdg", 0.0), (220, 220, 220)))
    # bottom bar: policy reason + events
    lines = []
    dt = (sn.get("dtxt") or "").strip()
    if dt:
        lines.append(("判斷", dt))
    for e in (sn.get("events") or [])[-3:]:
        lines.append(("事件", e))
    hh = 14 + 28 * len(lines) if lines else 0
    if lines:
        im, dr = pane(W, hh)
        for i, (k, s_) in enumerate(lines):
            yy = 8 + i * 28
            text(dr, (18, yy + 1), k, 16, (150, 156, 164))
            text(dr, (66, yy), _clip(s_, max(20, W // 11)), 17, (225, 228, 232))
        paste(im, 0, H - hh)

    # compact info panel, bottom-left just above the bottom bar
    rows[3] = ("偏離路線", "%+.2f m→%+.2f" % (sn.get("lat", 0.0), sn.get("want", 0.0)),
               rows[3][2])
    if live:                       # no route: route offset / heading mean nothing here
        rows = rows[:3] + [(k, v_, (220, 220, 220)) for k, v_ in live.get("rows", [])]
    pw, rh = 236, 24
    ph = 8 + len(rows) * rh + (0 if live else 26)
    im, dr = pane(pw, ph)
    for i, (k, val, c) in enumerate(rows):
        yy = 6 + i * rh
        text(dr, (10, yy + 2), k, 13, (150, 156, 164))
        text(dr, (76, yy), _clip(val, 17), 15, _rgb(c), True)
    yy = 8 + len(rows) * rh
    if not live:
        frac = max(0.0, min(1.0, s_car / max(L, 1e-6)))
        dr.rectangle([10, yy + 2, pw - 80, yy + 8], fill=(60, 64, 72))
        dr.rectangle([10, yy + 2, 10 + int((pw - 90) * frac), yy + 8], fill=(62, 150, 255))
        text(dr, (pw - 72, yy - 3), "%.1f/%.0f m" % (s_car, L), 13, (170, 176, 184))
    paste(im, 10, H - hh - ph - 10)
    return img


def _text_w(s, size):
    f = _font(size)
    if hasattr(f, "getlength"):                  # Pillow >= 8
        return int(f.getlength(s))
    return int(f.getsize(s)[0])                  # Jetson: Pillow 7.0


def _clip(s, n):
    return s if len(s) <= n else s[: n - 1] + "…"


def _gate_short(g):
    if not g:
        return "—"
    if g.startswith("clear"):
        return "通行"
    if g.startswith("SLOW"):
        return "減速"
    if g.startswith("CREEP"):
        return "慢爬"
    if g.startswith("Tier-1 UNKNOWN"):
        return "相機看不到：只放行轉向/倒車"
    if g.startswith("STOP"):
        return "停：" + _clip(g[5:].strip(), 18)
    if g.startswith("reverse"):
        return "倒車中"
    if g.startswith("held"):
        return "原地"
    if g.startswith("quiet"):
        return "待命"
    return _clip(g, 20)


# =============================================================================
# the window (child process)
# =============================================================================
def viewer_main(q_in, q_keys, side="right", fps=8.0):
    """Entry point of the viewer process."""
    import queue as _queue
    try:
        import tkinter as tk
    except Exception as e:                       # pragma: no cover
        print("[view] no tkinter: %s" % e)
        return
    try:
        root = tk.Tk()
    except Exception as e:
        print("[view] cannot open a window (DISPLAY=%s): %s" % (os.environ.get("DISPLAY"), e))
        return
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    W, H = sw // 2, sh - 70
    x = sw - W if side == "right" else 0
    root.title("Autopilot 俯瞰 — straight_bypass")
    root.geometry("%dx%d+%d+%d" % (W, H, x, 0))
    root.configure(bg="#14171c")
    lab = tk.Label(root, bg="#14171c", bd=0, highlightthickness=0)
    lab.pack(fill="both", expand=True)
    state = {"sn": None, "trail": deque(maxlen=600), "keep": None, "last": 0.0,
             "events": deque(maxlen=6), "path": None}

    def on_key(ev):
        k = ev.keysym.lower()
        if k == "space":
            q_keys.put(" ")
        elif k in ("q", "escape"):
            q_keys.put("q")
    root.bind("<KeyPress>", on_key)
    root.protocol("WM_DELETE_WINDOW", root.destroy)   # closing the view does not stop the car

    def poll():
        got = None
        try:
            while True:
                m = q_in.get_nowait()
                if m is None:
                    root.destroy()
                    return
                if m.get("_wait"):
                    state["sn"] = None
                    got = None
                    state["trail"].clear()
                    state["events"].clear()
                    lab.configure(image="", text=m["_wait"], fg="#9aa4b2",
                                  font=("Sans", 16))
                    continue
                got = m
                if m.get("events"):
                    state["events"].extend(m["events"])
                if m.get("pose") is not None:
                    p = m["pose"]
                    tr = state["trail"]
                    if not tr or math.hypot(p[0] - tr[-1][0], p[1] - tr[-1][1]) > 0.03:
                        tr.append((p[0], p[1]))
        except _queue.Empty:
            pass
        if got is not None:
            state["sn"] = got
        sn = state["sn"]
        if sn is not None:
            w, h = max(lab.winfo_width(), 200), max(lab.winfo_height(), 200)
            sn = dict(sn)
            sn["events"] = list(state["events"])
            try:
                img = render(sn, w, h, trail=state["trail"])
                rgb = img[:, :, ::-1]
                ph = tk.PhotoImage(data=b"P6\n%d %d\n255\n" % (w, h) + rgb.tobytes())
                state["keep"] = ph
                lab.configure(image=ph)
            except Exception as e:               # keep the window alive, say why
                lab.configure(image="", text="render error: %s" % e, fg="#ff9b9b")
        root.after(int(1000 / fps), poll)

    root.after(100, poll)
    root.mainloop()


class Viewer(object):
    """Parent-side handle: start the process, push snapshots, read keys."""

    def __init__(self, side="right", fps=8.0):
        import multiprocessing as mp
        ctx = mp.get_context("spawn")
        self.q = ctx.Queue(maxsize=2)
        self.keys = ctx.Queue()
        self.proc = ctx.Process(target=viewer_main, args=(self.q, self.keys, side, fps),
                                daemon=True)
        self.proc.start()
        self.pending_events = []
        self.t = 0.0
        self.period = 1.0 / fps

    def event(self, msg):
        self.pending_events.append(msg)

    def push(self, sn):
        now = time.time()
        if now - self.t < self.period and not self.pending_events:
            return
        self.t = now
        sn["events"] = self.pending_events
        try:
            self.q.put_nowait(sn)
            self.pending_events = []
        except Exception:                        # full: the viewer is behind; drop
            pass

    def key(self):
        try:
            return self.keys.get_nowait()
        except Exception:
            return None

    def alive(self):
        return self.proc.is_alive()

    def close(self):
        try:
            self.q.put_nowait(None)
        except Exception:
            pass
        self.proc.join(timeout=1.0)
        if self.proc.is_alive():
            self.proc.terminate()


def ensure_display():
    """SSH sessions carry no DISPLAY. Use the logged-in desktop (NoMachine
    mirrors it), as teleop_live.sh does. Returns the DISPLAY or None."""
    if os.environ.get("DISPLAY"):
        return os.environ["DISPLAY"]
    import re
    import subprocess
    try:
        out = subprocess.run(["who"], stdout=subprocess.PIPE, universal_newlines=True,
                             timeout=2).stdout
    except Exception:
        out = ""
    m = re.search(r"\(:(\d+)\)", out)
    if not m:
        return None
    os.environ["DISPLAY"] = ":" + m.group(1)
    xa = os.path.expanduser("~/.Xauthority")
    if not os.environ.get("XAUTHORITY") and os.path.exists(xa):
        os.environ["XAUTHORITY"] = xa
    return os.environ["DISPLAY"]


# ── Network mode: draw on the PC, not on the Jetson ─────────────────────────
# straight_bypass runs on the Jetson over ssh; the window belongs on the PC.
# The Jetson only SENDS snapshots (~10 kB pickles, 8 Hz) on 127.0.0.1:NET_PORT;
# the PC reaches that port through an `ssh -L` tunnel (outbound only, so WSL's
# NAT is no obstacle) and renders locally. Keys typed in the PC window go back
# up the same socket. pc_view.sh sets the whole thing up.

NET_PORT = 8767


def _send_msg(sock, obj):
    import pickle
    import struct
    data = pickle.dumps(obj, protocol=2)
    sock.sendall(struct.pack("!I", len(data)) + data)


def _recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("closed")
        buf += chunk
    return buf


class NetViewer(object):
    """Jetson side. Same interface as Viewer (push/event/key/alive/close), but
    serves the snapshots to a remote viewer instead of drawing them. A slow or
    absent PC can never block the control loop: push() only swaps the latest
    snapshot into a slot; a sender thread does the socket I/O."""

    def __init__(self, port=NET_PORT, fps=8.0):
        import queue
        import socket
        import threading
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))      # raises if another run holds it
        self.srv.listen(1)
        self.port = port
        self.keys = queue.Queue()
        self.cv = threading.Condition()
        self.slot = None
        self.conn = None
        self.closed = False
        self.pending_events = []
        self.t = 0.0
        self.period = 1.0 / fps
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._sender, daemon=True).start()

    def _accept(self):
        import socket
        import threading
        while not self.closed:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.cv:
                old, self.conn = self.conn, c       # newest viewer wins
                self.cv.notify()
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            threading.Thread(target=self._reader, args=(c,), daemon=True).start()

    def _reader(self, c):
        try:
            while True:
                b = c.recv(64)
                if not b:
                    break
                for ch in b.decode("ascii", "ignore"):
                    if ch in " q":
                        self.keys.put(ch)
        except OSError:
            pass

    def _sender(self):
        while True:
            with self.cv:
                while (self.slot is None or self.conn is None) and not self.closed:
                    self.cv.wait(0.5)
                if self.closed:
                    return
                sn, self.slot = self.slot, None
                c = self.conn
            try:
                _send_msg(c, sn)
            except OSError:
                with self.cv:
                    if self.conn is c:
                        self.conn = None

    def event(self, msg):
        self.pending_events.append(msg)

    def push(self, sn):
        now = time.time()
        if now - self.t < self.period and not self.pending_events:
            return
        self.t = now
        with self.cv:
            if self.slot is not None and self.slot.get("events"):
                # the previous one was never sent: keep its events
                self.pending_events = self.slot["events"] + self.pending_events
            sn["events"] = self.pending_events[-6:]
            self.pending_events = []
            self.slot = sn
            self.cv.notify()

    def key(self):
        try:
            return self.keys.get_nowait()
        except Exception:
            return None

    def alive(self):
        return not self.closed

    def connected(self):
        return self.conn is not None

    def close(self):
        with self.cv:
            c = self.conn
            if c is not None and self.slot is not None:
                sn, self.slot = self.slot, None
            else:
                sn = None
        if c is not None and sn is not None:
            try:
                _send_msg(c, sn)                 # let the PC see the final state
            except OSError:
                pass
        with self.cv:
            self.closed = True
            self.cv.notify_all()
        for s in (self.conn, self.srv):
            try:
                if s is not None:
                    s.close()
            except OSError:
                pass


def run_client(host="127.0.0.1", port=NET_PORT, side="right", fps=8.0):
    """PC side: draw whatever the Jetson sends; reconnect forever."""
    import queue
    import socket
    import struct
    import pickle
    import threading
    q_in, q_keys = queue.Queue(maxsize=4), queue.Queue()
    cur = {"sock": None}
    WAIT = "等待車上的 straight_bypass …\n（在 Jetson 上執行它，視窗就會出現畫面）"

    def put(m):
        while True:
            try:
                q_in.put_nowait(m)
                return
            except queue.Full:
                try:
                    q_in.get_nowait()            # drop the oldest frame
                except queue.Empty:
                    pass

    def net():
        put({"_wait": WAIT})
        while True:
            try:
                s = socket.create_connection((host, port), timeout=2.0)
                s.settimeout(5.0)
                n = struct.unpack("!I", _recv_exact(s, 4))[0]  # first frame proves the far end is up
                cur["sock"] = s
                put(pickle.loads(_recv_exact(s, n)))
                print("[view] connected")
                while True:
                    n = struct.unpack("!I", _recv_exact(s, 4))[0]
                    put(pickle.loads(_recv_exact(s, n)))
            except (OSError, ConnectionError, struct.error, EOFError):
                pass
            if cur["sock"] is not None:
                print("[view] disconnected — waiting for the next run")
                put({"_wait": WAIT})
                try:
                    cur["sock"].close()
                except OSError:
                    pass
                cur["sock"] = None
            time.sleep(1.0)

    def keys_up():
        while True:
            k = q_keys.get()
            s = cur["sock"]
            if s is not None:
                try:
                    s.sendall(k.encode())
                except OSError:
                    pass

    threading.Thread(target=net, daemon=True).start()
    threading.Thread(target=keys_up, daemon=True).start()
    viewer_main(q_in, q_keys, side, fps)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="PC-side autopilot view (see pc_view.sh)")
    ap.add_argument("--connect", default="127.0.0.1:%d" % NET_PORT, help="HOST:PORT")
    ap.add_argument("--side", choices=("right", "left"), default="right")
    a = ap.parse_args()
    h, _, p = a.connect.rpartition(":")
    run_client(h or "127.0.0.1", int(p), a.side)
