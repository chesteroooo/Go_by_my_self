#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# =============================================================================
# admin_dashboard.py — 後台管理頁：一頁看完車的現況，並可遙控。
#
#   魚眼影像   /aurora/preview/image_raw  (aurora_sensor_bridge.py --preview)
#   深度影像   /aurora/rect/depth         (aurora_sensor_bridge.py)
#   雷達畫面   /scan                      (avoid/lidar_fixed.sh)
#   俯視圖     避障時跳出的那張決策畫面（avoid/bev_view.render）：
#              straight_bypass 在跑 → 直接接它送給 pc_view.sh 的快照（127.0.0.1:8767），
#              畫面與避障時完全相同；沒在跑 → 用即時話題組一份快照，同一支 render 畫
#   地圖模式   俯視圖的另一個模式：校園整合路線圖（route/routes_site）＋車上目前載入的
#              SLAM 地圖（/…/map，依 transforms.yaml 轉進整合座標）＋位姿、軌跡、光達、
#              Tier-1、預測路徑
#   狀態欄     電池、速度、SLAM、閘門、各話題頻率、gbm-* 服務、Jetson 溫度
#   遙控       按住才動，0.6 s 沒心跳就停車（沿用 ros_teleop_panel.CmdState）
#
# 在車上跑，**預設只綁 127.0.0.1**：這頁能開車，所以只讓 ssh tunnel 進來
# （PC 上用 admin/pc_admin.sh）。同一個熱點上的其他人連不到。
#
# 遙控的安全規則：
#   * 要先在頁面上按「啟用遙控」才會註冊 publisher；停用時就取消註冊，閒置時
#     不會佔住 /cmd_vel（teleop_live.sh 會因為有別人在發 /cmd_vel 而拒絕啟動）。
#   * safety_gate.py 在跑 → 發 /cmd_vel_raw，經過閘門；沒在跑 → 直接發 /cmd_vel。
#     啟用中若這個判斷改變，立刻停用，不會跟閘門搶 /cmd_vel。
#   * 目標話題上已經有別的 publisher（循跡、straight_bypass、網站 bridge 的
#     駕駛模式…）→ 拒絕啟用。
#   * 頁面 3 s 沒心跳 → 自動停用；按鍵 0.6 s 沒心跳 → 停車。
#
# 用法（車上）：
#   python3 admin_dashboard.py                 # http://127.0.0.1:8780/
#   python3 admin_dashboard.py --max-speed 0.4
# 一般不用直接跑：admin_up.sh start 會把感測器和這支一起帶起來。
# =============================================================================
import argparse
import math
import os
import struct
import subprocess
import sys
import threading
import time
import json
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import cv2
import rospy
import rosgraph
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32, Float32MultiArray, String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from ros_teleop_panel import CmdState, V_DEFAULT, V_MIN, W_DEFAULT, W_MAX, W_MIN  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "avoid"))
import bev_view  # noqa: E402

PAGE = os.path.join(HERE, "admin_page.html")

DEPTH_MIN_M, DEPTH_MAX_M = 0.30, 6.0
LIDAR_MAX_POINTS = 720
ARM_LEASE_S = 3.0
PUB_RATE_HZ = 20.0
ZERO_TAIL_S = 1.0
SLAM = "/slamware_ros_sdk_server_node/"
FRESH_S = 2.0
CAM_FWD_M = 0.15              # Aurora 在 base_link 前方 0.15 m（robot_pose 是 Aurora 的位置）
MAP_EVERY_S = 5.0             # OccupancyGrid 最多每 5 秒處理一次
MAP_MAX_PX = 4096             # 底圖邊長上限，超過就縮小
POSE_TRAIL_STEP_M = 0.2
ROUTE_DIR = os.path.join(os.path.dirname(HERE), "route")
SITE_DIR = os.path.join(ROUTE_DIR, "routes_site")
LEGS_JSON = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(HERE))),
                         "robot_integration", "legs.json")
# 校園以外的路段（花創展場…）：legs.json 有登錄、plan 也已經產生的才畫。
# 它們沒有整合座標 —— 每段一張圖、各在自己的 SLAM 座標系，所以一次只畫目前那段。
OTHER_SITES = {"HC_": "花創"}
# agent 的 StopWatch：送件途中停車超過 30 秒會寫這個檔（同時回報網站 robot_faults）
ALERT_FILE = os.path.join(os.path.dirname(LEGS_JSON), "state", "alerts.json")
STOP_ALERT_S = 30.0
STILL_V, STILL_W = 0.05, 0.05
STATION_LABELS = {"MAIN": "大門", "SIDE": "側門"}

# base_footprint -> laser，啟動時從 TF 讀；讀不到用這組（與 aurora_viewer 相同的實測值）
LASER_TF = {"x": -0.05, "yaw": math.pi, "source": "fallback"}

LOCK = threading.Lock()
S = {
    "preview": None, "preview_seq": 0,
    "depth": None, "depth_seq": 0,
    "lidar": None,            # (base_xy Nx2, stamp)
    "odom": None,             # (x, y, yaw, v, w)
    "trail": deque(maxlen=300),
    "battery": None,
    "cmd_vel": None,          # (lin, ang, t)
    "gate": None, "tier1": None, "tier1_dbg": None,
    "slam_sys": None, "slam_reloc": None, "slam_state": None,
    "host": {}, "services": {}, "procs": {},
    "cmd_vel_pubs": [], "cmd_raw_pubs": [],
    "lidar_points": None,     # /lidar_points（lidar_clearance），沒有就用自己從 /scan 算的
    "ext": None, "dec": None, "dtxt": "",
    "bev": None, "bev_seq": 0, "bev_mode": None,
    "pose": None,             # (x, y, yaw) 車中心，在目前載入的那張地圖的座標
    "pose_trail": deque(maxlen=1500),
    "grid_png": None, "grid_extent": None, "grid_seq": 0, "grid_t": 0.0, "grid_info": None,
    "auto_stop_since": None,  # 自動行駛（底盤有收到指令、不是遙控）卻停著，從何時開始
}
ARRIVALS = {}               # topic -> deque of arrival times
TOPICS = {
    "fisheye": "/aurora/preview/image_raw",
    "depth": "/aurora/rect/depth",
    "lidar": "/scan",
    "odom": "/odom",
    "battery": "/PowerVoltage",
    "pose": SLAM + "robot_pose",
    "tier1": "/obstacle_info",
    "gate": "/safety_gate_status",
    "cmd_vel": "/cmd_vel",
    "extent": "/obstacle_extent",
    "decision": "/bypass_decision",
}


def mark(key):
    now = time.time()
    with LOCK:
        ARRIVALS.setdefault(key, deque(maxlen=60)).append(now)


def fresh(age):
    return age is not None and age < FRESH_S


def rate_and_age(key):
    q = ARRIVALS.get(key)
    if not q:
        return None, None
    now = time.time()
    recent = [t for t in q if now - t <= 3.0]
    hz = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) >= 2 and recent[-1] > recent[0] else 0.0
    return round(hz, 1), round(now - q[-1], 2)


def image_array(msg, channels, dtype=np.uint8):
    itemsize = np.dtype(dtype).itemsize
    row = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // itemsize)
    a = row[:, :msg.width * channels]
    return a.reshape(msg.height, msg.width, channels) if channels > 1 else a


# ---------------------------------------------------------------- 訂閱
def on_preview(msg):
    if msg.encoding not in ("bgr8", "rgb8"):
        return
    a = image_array(msg, 3).copy()
    if msg.encoding == "rgb8":
        a = a[:, :, ::-1]
    with LOCK:
        S["preview"] = a
        S["preview_seq"] += 1
    mark("fisheye")


def on_depth(msg):
    d = image_array(msg, 1, np.float32)
    valid = np.isfinite(d) & (d > 0)
    scaled = (np.where(valid, d, 0) - DEPTH_MIN_M) / (DEPTH_MAX_M - DEPTH_MIN_M)
    norm = np.clip(scaled * 255.0, 0, 255).astype(np.uint8)
    col = cv2.applyColorMap(255 - norm, cv2.COLORMAP_JET)   # 近 = 紅、遠 = 藍
    col[~valid] = (0, 0, 0)
    with LOCK:
        S["depth"] = col
        S["depth_seq"] += 1
    mark("depth")


def on_scan(msg):
    r = np.asarray(msg.ranges, np.float32)
    a = msg.angle_min + np.arange(len(r), dtype=np.float32) * msg.angle_increment
    ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 30.0))
    r, a = r[ok], a[ok]
    if len(r) > LIDAR_MAX_POINTS:
        idx = np.linspace(0, len(r) - 1, LIDAR_MAX_POINTS).astype(int)
        r, a = r[idx], a[idx]
    lx, ly = r * np.cos(a), r * np.sin(a)
    yaw, offx = LASER_TF["yaw"], LASER_TF["x"]
    bx = lx * math.cos(yaw) - ly * math.sin(yaw) + offx
    by = lx * math.sin(yaw) + ly * math.cos(yaw)
    with LOCK:
        S["lidar"] = np.stack([bx, by], axis=1)
    mark("lidar")


def on_odom(msg):
    p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    with LOCK:
        S["odom"] = (p.x, p.y, yaw, t.linear.x, t.angular.z)
        # 自動行駛中停車計時：底盤 1.5 s 內有收到 /cmd_vel、而且不是後台遙控在開，
        # 車卻沒在動。遙控時是人在開，停著是人的選擇，不算。
        now = time.time()
        cmd = S["cmd_vel"]
        driving = (cmd is not None and now - cmd[2] < 1.5
                   and not getattr(TELEOP, "armed", False))
        still = abs(t.linear.x) < STILL_V and abs(t.angular.z) < STILL_W
        if driving and still:
            if S["auto_stop_since"] is None:
                S["auto_stop_since"] = now
        else:
            S["auto_stop_since"] = None
        trail = S["trail"]
        if not trail or math.hypot(p.x - trail[-1][0], p.y - trail[-1][1]) > 0.1:
            trail.append((p.x, p.y))
    mark("odom")


def on_battery(msg):
    with LOCK:
        S["battery"] = float(msg.data)
    mark("battery")


def on_cmd_vel(msg):
    with LOCK:
        S["cmd_vel"] = (msg.linear.x, msg.angular.z, time.time())
    mark("cmd_vel")


def on_gate(msg):
    with LOCK:
        S["gate"] = msg.data
    mark("gate")


def on_tier1(msg):
    with LOCK:
        S["tier1"] = msg
    mark("tier1")


def on_tier1_dbg(msg):
    with LOCK:
        S["tier1_dbg"] = msg.data


def on_pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    if not (q.x or q.y or q.z or q.w):          # Aurora 掛掉時會送全 0 的四元數
        return
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    x, y = p.x - CAM_FWD_M * math.cos(yaw), p.y - CAM_FWD_M * math.sin(yaw)
    with LOCK:
        S["pose"] = (x, y, yaw)
        tr = S["pose_trail"]
        if tr and math.hypot(x - tr[-1][0], y - tr[-1][1]) > 5.0:
            tr.clear()                          # 換地圖或重定位跳點：舊軌跡在別的座標系
        if not tr or math.hypot(x - tr[-1][0], y - tr[-1][1]) > POSE_TRAIL_STEP_M:
            tr.append((x, y))
    mark("pose")


def parse_occupancy_grid(raw):
    """nav_msgs/OccupancyGrid 原始位元組 → (width, height, res, ox, oy, int8 陣列)。

    不用 rospy 解：它把 int8[] 解成 Python tuple，幾千萬格要好幾秒。"""
    off = 4 + 8                                  # header.seq, header.stamp
    (n,) = struct.unpack_from("<I", raw, off)
    off += 4 + n                                 # header.frame_id
    off += 8                                     # info.map_load_time
    res, width, height = struct.unpack_from("<fII", raw, off)
    off += 12
    ox, oy = struct.unpack_from("<dd", raw, off)
    off += 7 * 8                                 # origin: position xyz + orientation xyzw
    (count,) = struct.unpack_from("<I", raw, off)
    off += 4
    data = np.frombuffer(raw, np.int8, count, off)
    return width, height, res, ox, oy, data


def on_map(msg):
    now = time.time()
    with LOCK:
        if now - S["grid_t"] < MAP_EVERY_S:
            return
        S["grid_t"] = now
    try:
        w, h, res, ox, oy, data = parse_occupancy_grid(msg._buff)
        if w * h == 0 or len(data) != w * h:
            return
        grid = data.reshape(h, w)
        # 深色導航地圖的配色（BGRA）：未知 = 透明，路線圖看得到
        img = np.full((h, w, 4), 0, np.uint8)
        img[grid == 0] = (66, 60, 56, 210)                 # 可走 = 比底色亮一階
        img[grid > 0] = (205, 196, 188, 255)               # 占據 = 淺灰的牆
        img = cv2.flip(img, 0)                             # ROS 原點在左下 → 影像左上
        scale = min(1.0, float(MAP_MAX_PX) / max(w, h))
        if scale < 1.0:
            img = cv2.resize(img, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)
        ok, png = cv2.imencode(".png", img)
        if not ok:
            return
        with LOCK:
            S["grid_png"] = png.tobytes()
            S["grid_extent"] = [ox, oy, ox + w * res, oy + h * res]
            S["grid_info"] = {"w": w, "h": h, "res": res}
            S["grid_seq"] += 1
        mark("map")
    except Exception as e:
        rospy.logwarn_throttle(30, "地圖底圖處理失敗：%s" % e)


def load_site():
    """校園整合路線圖：八段路線、道路中心線、站點、各段地圖 → 整合座標的轉換。"""
    import yaml

    def csv_xy(path, step=1):
        rows = np.loadtxt(path, delimiter=",", comments="#", ndmin=2)
        return np.round(rows[::step, :2], 2).tolist()

    site = {"id": "campus", "name": "校園", "legs": {}, "spine": [], "stations": {},
            "transforms": {}, "backbone": None, "error": None}
    try:
        tf = yaml.safe_load(open(os.path.join(SITE_DIR, "transforms.yaml"), encoding="utf-8")) or {}
        site["backbone"] = tf.get("backbone")
        for leg, e in (tf.get("legs") or {}).items():
            site["transforms"][leg] = {"rot": math.radians(float(e["rot_deg"])),
                                       "tx": float(e["tx"]), "ty": float(e["ty"]),
                                       "fitMedian": e.get("fit_median_m")}
        st = yaml.safe_load(open(os.path.join(SITE_DIR, "stations.yaml"), encoding="utf-8")) or {}
        for name, c in (st.get("stations") or {}).items():
            site["stations"][name] = [float(c["x"]), float(c["y"])]
        site["spine"] = csv_xy(os.path.join(SITE_DIR, "pass_spine.csv"), 2)
        for leg in site["transforms"]:
            f = os.path.join(SITE_DIR, "leg_%s.csv" % leg)
            if os.path.exists(f):
                site["legs"][leg] = csv_xy(f, 2)
    except Exception as e:
        site["error"] = "讀不到整合路線圖（%s）：%s" % (SITE_DIR, e)
    site["legSite"] = {leg: "campus" for leg in site["legs"]}
    site["labels"] = {leg: leg.replace("_", " → ") for leg in site["legs"]}
    site["legStations"] = {}
    try:
        legs = json.load(open(LEGS_JSON, encoding="utf-8")).get("legs") or {}
    except Exception:
        legs = {}
    for leg, entry in sorted(legs.items()):
        prefix = next((p for p in OTHER_SITES if leg.startswith(p)), None)
        plan = os.path.join(ROUTE_DIR, entry.get("plan") or "")
        if prefix is None or not entry.get("plan") or not os.path.exists(plan):
            continue
        try:
            site["legs"][leg] = csv_xy(plan, 1)
            site["transforms"][leg] = {"rot": 0.0, "tx": 0.0, "ty": 0.0, "fitMedian": None}
            site["legSite"][leg] = prefix
            a, b = leg[len(prefix):].split("_")[-2:]
            names = [STATION_LABELS.get(a, a), STATION_LABELS.get(b, b)]
            site["labels"][leg] = "%s %s → %s" % (OTHER_SITES[prefix], names[0], names[1])
            st = os.path.join(os.path.dirname(plan), "stations.yaml")
            pts = site["legs"][leg]
            stations = {names[0]: pts[0], names[1]: pts[-1]}
            if os.path.exists(st):
                raw = (yaml.safe_load(open(st, encoding="utf-8")) or {}).get("stations") or {}
                for key, c in raw.items():
                    stations[STATION_LABELS.get(key, key)] = [float(c["x"]), float(c["y"])]
            site["legStations"][leg] = stations
        except Exception as e:
            rospy.logwarn("讀不到 %s 的路線 %s：%s" % (leg, plan, e))
    return site


SITE = None


def on_lidar_points(msg):
    with LOCK:
        S["lidar_points"] = np.asarray(msg.data, np.float32).reshape(-1, 2)
    mark("lidar_points")


def on_extent(msg):
    with LOCK:
        S["ext"] = list(msg.data)
    mark("extent")


def on_decision(msg):
    if len(msg.data) >= 2:
        with LOCK:
            S["dec"] = (msg.data[0], msg.data[1])
        mark("decision")


def on_bypass_debug(msg):
    with LOCK:
        S["dtxt"] = msg.data


def status_text(raw):
    """slamware 的 SystemStatus / RelocalizationStatus 都是 uint64 + string。
    用 AnyMsg 自己解，就不必 source ~/aurora_ros/devel 才能看狀態。"""
    try:
        (n,) = struct.unpack_from("<I", raw, 8)
        return raw[12:12 + n].decode("utf-8", "replace")
    except Exception:
        return None


def on_slam_sys(msg):
    with LOCK:
        S["slam_sys"] = status_text(msg._buff)


def on_slam_reloc(msg):
    with LOCK:
        S["slam_reloc"] = status_text(msg._buff)


def on_slam_state(msg):
    with LOCK:
        S["slam_state"] = msg.data


# ---------------------------------------------------------------- 背景巡檢
def read_first(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def jetson_temp():
    best = None
    base = "/sys/class/thermal"
    try:
        zones = os.listdir(base)
    except OSError:
        return None
    for z in zones:
        kind = read_first(os.path.join(base, z, "type"))
        val = read_first(os.path.join(base, z, "temp"))
        if not kind or not val or not val.lstrip("-").isdigit():
            continue
        c = int(val) / 1000.0
        if kind == "tj-therm":
            return round(c, 1)
        if kind.endswith("-therm"):
            best = c if best is None else max(best, c)
    return None if best is None else round(best, 1)


def mem_used_pct():
    info = {}
    for line in (read_first("/proc/meminfo") or "").splitlines():
        k, _, v = line.partition(":")
        info[k] = int(v.split()[0]) if v.split() else 0
    if info.get("MemTotal"):
        return round(100.0 * (1 - info.get("MemAvailable", 0) / info["MemTotal"]), 1)
    return None


PROCS = {
    "光達 driver": "lslidar_driver_node",
    "scan_fix": "avoid/scan_fix.py",
    "Aurora 感測橋": "aurora/aurora_sensor_bridge.py",
    "tier1_geometry": "avoid/tier1_geometry.py",
    "safety_gate": "avoid/safety_gate.py",
}
SERVICES = ["gbm-roscore", "gbm-base", "gbm-aurora", "gbm-bridge", "gbm-agent"]


def running(pattern):
    return subprocess.call(["pgrep", "-f", pattern], stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL) == 0


def publishers_of(topic, me):
    try:
        pubs, _, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    except Exception:
        return []
    for name, nodes in pubs:
        if name == topic:
            return sorted(n for n in nodes if n != me)
    return []


def housekeeping(stop):
    me = rospy.get_name()
    while not stop.is_set():
        services = {}
        for unit in SERVICES:
            out = subprocess.run(["systemctl", "is-active", unit + ".service"],
                                 stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            services[unit] = out.stdout.decode().strip() or "unknown"
        procs = {label: running(pat) for label, pat in PROCS.items()}
        load = os.getloadavg()[0]
        with LOCK:
            S["services"] = services
            S["procs"] = procs
            S["host"] = {"temp_c": jetson_temp(), "load1": round(load, 2),
                         "cpus": os.cpu_count(), "mem_pct": mem_used_pct()}
            S["cmd_vel_pubs"] = publishers_of("/cmd_vel", me)
            S["cmd_raw_pubs"] = publishers_of("/cmd_vel_raw", me)
        TELEOP.recheck()
        stop.wait(3.0)


# ---------------------------------------------------------------- 遙控
class Teleop:
    def __init__(self, max_v):
        self.max_v = max_v
        self.state = CmdState()
        self.lock = threading.Lock()
        self.armed = False
        self.topic = None
        self.pub = None
        self.lease = 0.0
        self.message = "未啟用"
        self.last = (0.0, 0.0)

    def target(self):
        """(topic, 說明)：有閘門就經過閘門。"""
        if running(PROCS["safety_gate"]):
            return "/cmd_vel_raw", "經過 safety_gate（有避障煞停）"
        return "/cmd_vel", "直接驅動底盤（沒有避障閘門，請自己注意）"

    def arm(self):
        topic, why = self.target()
        others = publishers_of(topic, rospy.get_name())
        if topic == "/cmd_vel":
            others = [n for n in others if "safety_gate" not in n]
        if others:
            with self.lock:
                self.message = "拒絕啟用：%s 已經有人在發（%s）" % (topic, ", ".join(others))
            return False
        with self.lock:
            if self.armed and self.topic == topic:
                self.lease = time.time() + ARM_LEASE_S
                return True
            self._drop_locked()
            self.pub = rospy.Publisher(topic, Twist, queue_size=1)
            self.topic = topic
            self.armed = True
            self.lease = time.time() + ARM_LEASE_S
            self.message = why
        rospy.loginfo("teleop armed -> %s", topic)
        return True

    def disarm(self, why="已停用"):
        with self.lock:
            self._drop_locked()
            self.message = why

    def _drop_locked(self):
        if self.pub is not None:
            for _ in range(3):
                self.pub.publish(Twist())
                time.sleep(0.02)
            self.pub.unregister()
        self.pub = None
        self.topic = None
        self.armed = False
        self.state.set(0, 0, V_DEFAULT, W_DEFAULT)

    def command(self, vx, wz, v, w):
        with self.lock:
            if not self.armed:
                return False
            self.lease = time.time() + ARM_LEASE_S
        self.state.set(vx, wz, max(V_MIN, min(self.max_v, float(v))), w)
        return True

    def recheck(self):
        with self.lock:
            armed, topic = self.armed, self.topic
        if armed and self.target()[0] != topic:
            self.disarm("已自動停用：safety_gate 的狀態改變了，請重新啟用")

    def loop(self, stop):
        period = 1.0 / PUB_RATE_HZ
        tail_until = 0.0
        while not stop.is_set() and not rospy.is_shutdown():
            with self.lock:
                armed, lease, pub = self.armed, self.lease, self.pub
            if armed and time.time() > lease:
                self.disarm("已自動停用：頁面 %.0f 秒沒有回應" % ARM_LEASE_S)
                armed = False
            lin, ang, active = self.state.twist()
            if armed and pub is not None:
                now = time.time()
                if active:
                    t = Twist()
                    t.linear.x, t.angular.z = lin, ang
                    pub.publish(t)
                    tail_until = now + ZERO_TAIL_S
                elif now < tail_until:
                    pub.publish(Twist())
            self.last = (lin, ang) if armed else (0.0, 0.0)
            time.sleep(period)

    def snapshot(self):
        with self.lock:
            return {"armed": self.armed, "topic": self.topic, "message": self.message,
                    "lin": round(self.last[0], 3), "ang": round(self.last[1], 3),
                    "maxV": self.max_v, "minV": V_MIN, "minW": W_MIN, "maxW": W_MAX,
                    "defaultV": min(V_DEFAULT, self.max_v), "defaultW": W_DEFAULT}


# ---------------------------------------------------------------- 決策畫面
BEV_W, BEV_H = 720, 800
BEV_FPS = 6.0
REMOTE_STALE_S = 1.5
LIVE_PATH_BACK_M = 3.2        # 即時模式的參考線從車後 3.2 m 開始，沿車頭方向
DECISION_STALE_S = 5.0        # /bypass_decision 只在判斷改變時才發，放寬一點


def trail_in_base(odom, trail):
    """里程計軌跡（odom 座標）→ 目前車身座標。"""
    if odom is None:
        return []
    x0, y0, yaw = odom[0], odom[1], odom[2]
    c, s = math.cos(-yaw), math.sin(-yaw)
    out = []
    for x, y in trail:
        dx, dy = x - x0, y - y0
        out.append((dx * c - dy * s, dx * s + dy * c))
    return out


class DecisionView:
    """避障決策畫面（bev_view.render）。只有 /stream/bev 有人在看時才畫。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.remote = None            # (snapshot, 收到的時間)
        self.remote_trail = deque(maxlen=400)
        self.events = deque(maxlen=6)
        self.viewers = 0
        self.backoff_until = 0.0

    def watch(self, delta):
        with self.lock:
            self.viewers += delta

    def mode(self):
        with self.lock:
            remote = self.remote
        return "avoid" if remote is not None and time.time() - remote[1] < REMOTE_STALE_S else "live"

    def net_loop(self, stop):
        """接 straight_bypass 的 NetViewer（和 pc_view.sh 收的是同一份快照）。"""
        import pickle
        import socket
        while not stop.is_set():
            if time.time() < self.backoff_until:
                stop.wait(1.0)
                continue
            try:
                sock = socket.create_connection(("127.0.0.1", bev_view.NET_PORT), timeout=1.0)
            except OSError:
                stop.wait(2.0)
                continue
            started = time.time()
            with self.lock:
                self.remote_trail.clear()
                self.events.clear()
            try:
                sock.settimeout(10.0)
                while not stop.is_set():
                    n = struct.unpack("!I", bev_view._recv_exact(sock, 4))[0]
                    sn = pickle.loads(bev_view._recv_exact(sock, n))
                    with self.lock:
                        self.remote = (sn, time.time())
                        for e in sn.get("events") or []:
                            self.events.append(e)
                        p = sn.get("pose")
                        tr = self.remote_trail
                        if p is not None and (not tr or math.hypot(p[0] - tr[-1][0], p[1] - tr[-1][1]) > 0.03):
                            tr.append((p[0], p[1]))
            except (OSError, EOFError, struct.error, pickle.UnpicklingError):
                pass
            finally:
                sock.close()
            # NetViewer 是「最後連上的 viewer 贏」。straight_bypass 還在跑卻斷了 = 被
            # pc_view.sh 搶走：退讓 30 秒，不跟它互搶。
            if time.time() - started > 2.0 and running("avoid/straight_bypass.py"):
                self.backoff_until = time.time() + 30.0
            stop.wait(1.0)

    def live_snapshot(self):
        with LOCK:
            odom, pts, own = S["odom"], S["lidar_points"], S["lidar"]
            ext, dec, dtxt = S["ext"], S["dec"], S["dtxt"]
            gate, tier1, trail, cmd = S["gate"] or "", S["tier1"], list(S["trail"]), S["cmd_vel"]
        age = lambda k: rate_and_age(k)[1]   # noqa: E731
        if not fresh(age("lidar_points")):
            pts = own if fresh(age("lidar")) else None
        t1 = tier1 if fresh(age("tier1")) else None
        if not fresh(age("gate")):
            gate = ""
        if not fresh(age("extent")):
            ext = None
        dec_age = age("decision")
        if dec_age is None or dec_age > DECISION_STALE_S:
            dec, dtxt = None, ""

        tele = TELEOP.snapshot()
        if tele["armed"]:
            lin, ang, src = tele["lin"], tele["ang"], "後台遙控"
            live = {"title": "遙控中", "sub": tele["message"], "tone": "amber"}
        elif cmd is not None and time.time() - cmd[2] < 1.5 and (cmd[0] or cmd[1]):
            lin, ang, src = cmd[0], cmd[1], "/cmd_vel"
            live = {"title": "底盤有指令", "sub": "有其他程式在發 /cmd_vel", "tone": "plan"}
        else:
            lin, ang = (odom[3], odom[4]) if odom else (0.0, 0.0)
            src = "里程計"
            live = {"title": "", "sub": "", "tone": "grey"}     # 沒事時標題留白
        live["rows"] = [("指令來源", src),
                        ("光達", "%d 點" % len(pts) if pts is not None else "沒有資料")]
        v = odom[3] if odom else lin
        kappa = ang / lin if abs(lin) > 0.05 else 0.0
        sn = {
            "path": (-LIVE_PATH_BACK_M, 0.0, 0.0, 30.0), "pose": (0.0, 0.0, 0.0),
            "s": LIVE_PATH_BACK_M, "lat": 0.0, "want": 0.0, "hdg": 0.0,
            "v": float(v), "w": float(ang), "phase": "", "esc": "", "gate": gate,
            "cam": None if t1 is None else t1.orientation.w > 0.5, "kappa": float(kappa),
            "gate_d": t1.position.x if t1 is not None and t1.orientation.w > 0.5 else None,
            "pts": pts, "ext": ext, "dec": dec, "dtxt": dtxt, "estop": False, "done": False,
            "state": "idle", "off": 0.0, "returning": False, "rev_k": None,
            "plan_s": None, "plan_off": None, "events": [], "live": live,
        }
        return sn, trail_in_base(odom, trail)

    def render_loop(self, stop):
        period = 1.0 / BEV_FPS
        while not stop.is_set():
            t0 = time.time()
            with self.lock:
                watching = self.viewers > 0
                remote = self.remote
                trail = list(self.remote_trail)
                events = list(self.events)
            if watching:
                try:
                    if remote is not None and t0 - remote[1] < REMOTE_STALE_S:
                        sn = dict(remote[0])
                        sn["events"] = events
                        mode = "avoid"
                    else:
                        sn, trail = self.live_snapshot()
                        mode = "live"
                    # 後台不畫最下面那條「判斷」原文（避障判斷已在左下資訊框與狀態欄）
                    # 左下資訊框也不畫（狀態欄已有同樣的資訊）
                    sn = dict(sn, dtxt="", no_info=True)
                    img = bev_view.render(sn, BEV_W, BEV_H, trail=trail)
                    with LOCK:
                        S["bev"] = img
                        S["bev_seq"] += 1
                        S["bev_mode"] = mode
                except Exception as e:
                    rospy.logwarn_throttle(10, "決策畫面 render 失敗：%s" % e)
            stop.wait(max(0.02, period - (time.time() - t0)))


TELEOP = None
BEV = DecisionView()


# ---------------------------------------------------------------- 對外資料
def state_json():
    now = time.time()
    with LOCK:
        odom = S["odom"]
        lidar = S["lidar"]
        tier1 = S["tier1"]
        cmd = S["cmd_vel"]
        out = {
            "t": now,
            "battery": S["battery"],
            "gate": S["gate"], "tier1Debug": S["tier1_dbg"],
            "slam": {"system": S["slam_sys"], "reloc": S["slam_reloc"], "state": S["slam_state"]},
            "services": dict(S["services"]), "procs": dict(S["procs"]), "host": dict(S["host"]),
            "cmdVelPublishers": list(S["cmd_vel_pubs"]),
        }
    topics = {}
    for key, name in TOPICS.items():
        hz, age = rate_and_age(key)
        topics[key] = {"name": name, "hz": hz, "age": age}
    out["topics"] = topics
    out["odom"] = None if odom is None else {"v": round(odom[3], 3), "w": round(odom[4], 3)}
    out["cmdVel"] = None if cmd is None or now - cmd[2] > 1.5 else {
        "lin": round(cmd[0], 3), "ang": round(cmd[1], 3)}
    out["lidar"] = None
    if lidar is not None and fresh(topics["lidar"]["age"]):
        out["lidar"] = np.round(lidar, 2).tolist()
    out["laserTf"] = {"x": LASER_TF["x"], "yawDeg": round(math.degrees(LASER_TF["yaw"]), 1),
                      "source": LASER_TF["source"]}
    out["bev"] = {"mode": BEV.mode()}
    with LOCK:
        pose, ptrail = S["pose"], list(S["pose_trail"])
        gext, gseq, ginfo = S["grid_extent"], S["grid_seq"], S["grid_info"]
    _, pose_age = rate_and_age("pose")
    _, map_age = rate_and_age("map")
    out["map"] = {
        "pose": None if pose is None or not fresh(pose_age) else [round(a, 3) for a in pose],
        "poseAge": pose_age,
        "trail": [[round(x, 2), round(y, 2)] for x, y in ptrail[-600:]],
        "grid": None if gext is None else {"seq": gseq, "extent": gext, "info": ginfo, "age": map_age},
    }
    out["tier1"] = None
    if tier1 is not None and fresh(topics["tier1"]["age"]):
        out["tier1"] = {"valid": tier1.orientation.w > 0.5, "stop": tier1.orientation.x > 0.5,
                        "dist": round(tier1.position.x, 2), "lat": round(tier1.position.y, 2),
                        "height": round(tier1.position.z, 2)}
    out["teleop"] = TELEOP.snapshot()
    out["alerts"], out["autoStopS"] = collect_alerts(now)
    return out


def collect_alerts(now):
    """後台要顯示的異常：agent 的送件停車警報 ＋ 後台自己看到的自動行駛停車。"""
    alerts = []
    try:
        with open(ALERT_FILE, encoding="utf-8") as f:
            data = json.load(f)
        for a in data.get("alerts") or []:
            a = dict(a, source="agent（已回報網站）")
            if now - float(data.get("updatedAt") or 0) > 10:
                a["message"] = a.get("message", "") + "（agent 已停止更新，請確認 gbm-agent）"
            alerts.append(a)
    except (OSError, ValueError):
        pass
    with LOCK:
        since = S["auto_stop_since"]
    stopped = None if since is None else round(now - since, 1)
    if stopped is not None and stopped >= STOP_ALERT_S and not alerts:
        alerts.append({"type": "AUTO_STOPPED", "source": "後台",
                       "message": "自動行駛中停車 %d 秒" % int(stopped), "stoppedForS": stopped})
    return alerts, stopped


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n).decode("utf-8") or "{}")

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(PAGE, "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        elif self.path.startswith("/api/state"):
            self._json(state_json())
        elif self.path.startswith("/api/map/site"):
            # 每次重讀：新登錄的路段（register_leg 之後）不用重啟後台就看得到
            self._json(load_site())
        elif self.path.startswith("/api/map/grid"):
            with LOCK:
                png = S["grid_png"]
            if png is None:
                self._send(404, b"no map yet", "text/plain")
            else:
                self._send(200, png, "image/png")
        elif self.path.startswith("/stream/fisheye"):
            self._mjpeg("preview", "preview_seq", 12.0)
        elif self.path.startswith("/stream/depth"):
            self._mjpeg("depth", "depth_seq", 10.0)
        elif self.path.startswith("/stream/bev"):
            BEV.watch(+1)
            try:
                self._mjpeg("bev", "bev_seq", BEV_FPS)
            finally:
                BEV.watch(-1)
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):
        try:
            data = self._body()
        except ValueError:
            self._json({"ok": False, "error": "bad json"}, 400)
            return
        if self.path == "/api/arm":
            if data.get("arm"):
                ok = TELEOP.arm()
            else:
                TELEOP.disarm()
                ok = True
            self._json({"ok": ok, "teleop": TELEOP.snapshot()})
        elif self.path == "/api/teleop":
            ok = TELEOP.command(data.get("vx", 0), data.get("wz", 0),
                                data.get("v", V_DEFAULT), data.get("w", W_DEFAULT))
            self._json({"ok": ok, "teleop": TELEOP.snapshot()})
        elif self.path == "/api/estop":
            TELEOP.disarm("緊急停止：已停車並停用遙控")
            self._json({"ok": True, "teleop": TELEOP.snapshot()})
        else:
            self._json({"ok": False}, 404)

    def _mjpeg(self, key, seq_key, fps):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last_seq, period = -1, 1.0 / fps
        try:
            while not rospy.is_shutdown():
                with LOCK:
                    frame, seq = S[key], S[seq_key]
                if frame is None or seq == last_seq:
                    time.sleep(0.03)
                    continue
                last_seq = seq
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not ok:
                    continue
                data = jpg.tobytes()
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError):
            pass


def read_laser_tf():
    try:
        import tf2_ros
        buf = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buf)
        try:
            tr = buf.lookup_transform("base_footprint", "laser", rospy.Time(0), rospy.Duration(4.0))
        finally:
            # 只需要讀一次。一直掛著 /tf 會白吃 CPU，也會把別的節點的 TF 錯誤印進本程式的日誌
            listener.unregister()
        q = tr.transform.rotation
        LASER_TF["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        LASER_TF["x"] = tr.transform.translation.x
        LASER_TF["source"] = "tf"
    except Exception as e:
        rospy.logwarn("沒有 base_footprint->laser TF（%s），用預設值", e)


def main():
    global TELEOP
    ap = argparse.ArgumentParser(description="後台管理頁")
    ap.add_argument("--port", type=int, default=8780)
    ap.add_argument("--bind", default="127.0.0.1",
                    help="預設只給 ssh tunnel；改成 0.0.0.0 會讓同網段的人都能遙控")
    ap.add_argument("--max-speed", type=float, default=0.6, help="遙控線速度上限 (m/s)")
    args, _ = ap.parse_known_args()

    global SITE
    SITE = load_site()
    if SITE["error"]:
        print(SITE["error"], flush=True)
    rospy.init_node("admin_dashboard", disable_signals=True)
    TELEOP = Teleop(args.max_speed)
    big = 2 ** 24
    rospy.Subscriber(TOPICS["fisheye"], Image, on_preview, queue_size=1, buff_size=big)
    rospy.Subscriber(TOPICS["depth"], Image, on_depth, queue_size=1, buff_size=big)
    rospy.Subscriber(TOPICS["lidar"], LaserScan, on_scan, queue_size=1, buff_size=2 ** 20)
    rospy.Subscriber(TOPICS["odom"], Odometry, on_odom, queue_size=1)
    rospy.Subscriber(TOPICS["battery"], Float32, on_battery, queue_size=1)
    rospy.Subscriber(TOPICS["pose"], PoseStamped, on_pose, queue_size=1)
    rospy.Subscriber(TOPICS["tier1"], Pose, on_tier1, queue_size=1)
    rospy.Subscriber("/obstacle_debug", String, on_tier1_dbg, queue_size=1)
    rospy.Subscriber(TOPICS["gate"], String, on_gate, queue_size=1)
    rospy.Subscriber(TOPICS["cmd_vel"], Twist, on_cmd_vel, queue_size=1)
    rospy.Subscriber(SLAM + "system_status", rospy.AnyMsg, on_slam_sys, queue_size=1)
    rospy.Subscriber(SLAM + "relocalization_status", rospy.AnyMsg, on_slam_reloc, queue_size=1)
    rospy.Subscriber(SLAM + "state", String, on_slam_state, queue_size=1)
    rospy.Subscriber("/lidar_points", Float32MultiArray, on_lidar_points, queue_size=1)
    rospy.Subscriber(TOPICS["extent"], Float32MultiArray, on_extent, queue_size=1)
    rospy.Subscriber(TOPICS["decision"], Float32MultiArray, on_decision, queue_size=5)
    rospy.Subscriber("/bypass_debug", String, on_bypass_debug, queue_size=1)
    rospy.Subscriber(SLAM + "map", rospy.AnyMsg, on_map, queue_size=1, buff_size=2 ** 26)
    read_laser_tf()

    stop = threading.Event()
    threading.Thread(target=housekeeping, args=(stop,), daemon=True).start()
    threading.Thread(target=TELEOP.loop, args=(stop,), daemon=True).start()
    threading.Thread(target=BEV.net_loop, args=(stop,), daemon=True).start()
    threading.Thread(target=BEV.render_loop, args=(stop,), daemon=True).start()

    srv = ThreadingHTTPServer((args.bind, args.port), Handler)
    srv.daemon_threads = True
    print("後台管理頁：http://%s:%d/  （遙控上限 %.2f m/s）" % (args.bind, args.port, args.max_speed),
          flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        TELEOP.disarm("後台關閉")
        srv.server_close()
        rospy.signal_shutdown("admin dashboard exit")


if __name__ == "__main__":
    main()
