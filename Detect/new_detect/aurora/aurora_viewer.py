#!/usr/bin/env python3
# =============================================================================
# aurora_viewer.py — live browser view of what the Aurora is seeing right now:
# colour, depth and the on-device segmentation side by side, plus the Tier-1
# obstacle verdict.
#
# Browser-based on purpose. Development on this project is over SSH from WSL and
# the Jetson has no usable display, so rqt_image_view / cv2.imshow are not an
# option; this follows the pattern already used by ros_teleop_panel.py --web
# (:8765) and route_monitor.py. Nothing is written to disk.
#
#   http://10.0.11.2:8766/
#
# INPUT — all from aurora_sensor_bridge.py, which must be running:
#   /aurora/rect/image_raw     bgr8  416x224  colour, fisheye undistorted
#   /aurora/rect/depth         32FC1 416x224  metres
#   /aurora/semantic/label_map mono8 640x480  RAW class ids (7.5 fps)
#   /aurora/semantic/labels    String latched, the id->name table
#   /obstacle_debug            String, Tier-1's verdict (optional)
#
# The segmentation panel shows the live class breakdown, which is the thing you
# actually need in the field: it tells you whether the on-device segmenter is
# calling the brick path `road` or something else. Switch the device between its
# two label sets with the bridge's --alt-model (coco80 | cityscapes).
#
# Usage:
#   source /opt/ros/noetic/setup.bash
#   python3 Detect/new_detect/aurora/aurora_viewer.py
#   python3 Detect/new_detect/aurora/aurora_viewer.py --port 9000
# =============================================================================
import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

try:
    import cv2
except ImportError:
    sys.exit("needs opencv: pip3 install opencv-python")
try:
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String
except ModuleNotFoundError:
    sys.exit("rospy not found — source ROS first:\n  source /opt/ros/noetic/setup.bash")

# Fixed depth range for the colourmap. Fixed, not auto-scaled per frame: an
# auto-scale makes an empty corridor and a wall 40 cm away look identical, which
# is exactly the distinction you are watching for.
DEPTH_MIN_M, DEPTH_MAX_M = 0.30, 4.0

STATE = {"rgb": None, "depth": None, "seg": None, "labels": None, "scan": None,
         "obs": None, "tier1": "(tier1_geometry.py not running)",
         "gate": "(safety_gate.py not running)", "stamps": {}}
LOCK = threading.Lock()

# base_footprint -> laser, looked up once at startup; these are only the
# fallback if TF is not up yet. Measured on this robot: x -0.05, z 0.36,
# yaw 180 deg (the lidar is mounted facing backwards).
LASER_TF = {"x": -0.05, "yaw": math.pi, "mirror": False}

# Top-down plot: metres from the robot shown to each edge.
PLOT_RANGE_M = 4.0
PLOT_PX = 460


def palette(n):
    """Deterministic, reasonably distinct colours for class ids."""
    out = np.zeros((max(n, 1), 3), np.uint8)
    for i in range(max(n, 1)):
        h = (i * 47) % 180                      # stride through hue
        s = 180 + (i % 3) * 25
        v = 150 + (i % 4) * 25
        out[i] = cv2.cvtColor(np.uint8([[[h, s, v]]]), cv2.COLOR_HSV2BGR)[0, 0]
    out[0] = (40, 40, 40)                       # id 0 is background/(null)
    return out


PALETTE = palette(256)


def on_rgb(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    with LOCK:
        STATE["rgb"] = a.copy()
        STATE["stamps"]["rgb"] = time.time()


def on_depth(msg):
    d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    valid = np.isfinite(d) & (d > 0)
    norm = np.zeros(d.shape, np.uint8)
    scaled = (d - DEPTH_MIN_M) / (DEPTH_MAX_M - DEPTH_MIN_M)
    norm[valid] = np.clip(scaled[valid] * 255.0, 0, 255).astype(np.uint8)
    col = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
    col[~valid] = (0, 0, 0)                     # no reading -> black, not "far"
    with LOCK:
        STATE["depth"] = col
        STATE["stamps"]["depth"] = time.time()


def on_seg(msg):
    lab = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
    with LOCK:
        STATE["seg"] = lab.copy()
        STATE["stamps"]["seg"] = time.time()


def on_labels(msg):
    try:
        with LOCK:
            STATE["labels"] = json.loads(msg.data)
    except ValueError:
        pass


def on_scan(msg):
    with LOCK:
        STATE["scan"] = msg
        STATE["stamps"]["lidar"] = time.time()


def on_obs(msg):
    with LOCK:
        STATE["obs"] = msg


def on_tier1(msg):
    with LOCK:
        STATE["tier1"] = msg.data


def on_gate(msg):
    # 遙控面板會把這一行直接顯示出來：車停住時，這是「為什麼停」的唯一答案。
    with LOCK:
        STATE["gate"] = msg.data


def render_lidar():
    """Bird's-eye view: lidar scan + the Aurora's verdict on one picture.

    Both sensors drawn in the SAME robot frame, which is the point: the lidar
    covers 360 degrees but only the 0.36 m slice, the Aurora covers a forward
    cone but knows height. Seeing them together is also how you catch the lidar
    being mirrored left-right — if the Aurora marker and the near lidar returns
    end up on opposite sides, the scan's angle sign is wrong.
    """
    img = np.zeros((PLOT_PX, PLOT_PX, 3), np.uint8)
    img[:] = (24, 24, 24)
    c = PLOT_PX // 2
    ppm = (PLOT_PX / 2.0) / PLOT_RANGE_M          # pixels per metre

    def to_px(fwd, left):
        # robot +x forward (drawn up), +y left (drawn left)
        return int(c - left * ppm), int(c - fwd * ppm)

    for ring in (1.0, 2.0, 3.0, 4.0):
        if ring <= PLOT_RANGE_M:
            cv2.circle(img, (c, c), int(ring * ppm), (48, 48, 48), 1)
            cv2.putText(img, "%.0fm" % ring, (c + 4, c - int(ring * ppm) + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 90, 90), 1, cv2.LINE_AA)

    with LOCK:
        scan, obs = STATE["scan"], STATE["obs"]
    yaw, offx = LASER_TF["yaw"], LASER_TF["x"]

    if scan is not None:
        r = np.asarray(scan.ranges, np.float32)
        n = len(r)
        a = scan.angle_min + np.arange(n) * scan.angle_increment
        if LASER_TF["mirror"]:
            a = -a
        ok = np.isfinite(r) & (r > scan.range_min) & (r < PLOT_RANGE_M * 1.5)
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        bx = lx * math.cos(yaw) - ly * math.sin(yaw) + offx
        by = lx * math.sin(yaw) + ly * math.cos(yaw)
        for fx, fy in zip(bx, by):
            px, py = to_px(fx, fy)
            if 0 <= px < PLOT_PX and 0 <= py < PLOT_PX:
                img[py, px] = (90, 220, 255)       # lidar: amber

    # robot footprint, 0.65 m wide
    half_w = 0.325
    p1 = to_px(0.25, half_w)
    p2 = to_px(-0.25, -half_w)
    cv2.rectangle(img, p1, p2, (200, 200, 200), 1)
    cv2.line(img, (c, c), to_px(0.45, 0.0), (200, 200, 200), 1)

    # brake corridor, out to the plot edge
    for side in (half_w + 0.05, -(half_w + 0.05)):
        cv2.line(img, to_px(0.0, side), to_px(PLOT_RANGE_M, side), (70, 110, 70), 1)

    if obs is not None and obs.orientation.w > 0.5 and obs.position.x < PLOT_RANGE_M:
        px, py = to_px(obs.position.x, -obs.position.y)   # lat +ve = right
        cv2.circle(img, (px, py), 7, (90, 90, 255), 2)    # Aurora: red
        cv2.putText(img, "%.2fm h%.2f" % (obs.position.x, obs.position.z),
                    (px + 10, py + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (120, 120, 255), 1, cv2.LINE_AA)

    cv2.putText(img, "lidar 0.36m slice, 360deg", (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (90, 220, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "Aurora obstacle (has height)", (8, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 120, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "laser yaw %.0fdeg%s" % (math.degrees(yaw),
                                              "  MIRRORED" if LASER_TF["mirror"] else ""),
                (8, PLOT_PX - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                (150, 150, 150), 1, cv2.LINE_AA)
    return img


def render(which):
    if which == "lidar":
        img = render_lidar()
        ok, jpg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return jpg.tobytes() if ok else b""
    with LOCK:
        if which == "rgb":
            img = STATE["rgb"]
        elif which == "depth":
            img = STATE["depth"]
        else:
            lab, labels = STATE["seg"], STATE["labels"]
            img = None
            if lab is not None:
                img = PALETTE[lab]
                names = (labels or {}).get("names") or []
                ids, counts = np.unique(lab, return_counts=True)
                order = np.argsort(-counts)[:6]
                y = 18
                for k in order:
                    cid, frac = int(ids[k]), counts[k] / lab.size
                    if frac < 0.005:
                        continue
                    nm = names[cid] if cid < len(names) else "id %d" % cid
                    cv2.putText(img, "%s %.0f%%" % (nm, 100 * frac), (6, y),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                tuple(int(v) for v in PALETTE[cid]), 2, cv2.LINE_AA)
                    y += 20
    if img is None:
        img = np.zeros((224, 416, 3), np.uint8)
        cv2.putText(img, "waiting for %s" % which, (10, 112),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (120, 120, 120), 1, cv2.LINE_AA)
    ok, jpg = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return jpg.tobytes() if ok else b""


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>Aurora live</title><style>
body{background:#111;color:#ddd;font:14px system-ui,sans-serif;margin:0;padding:16px}
h1{font-size:16px;font-weight:600;margin:0 0 12px}
.grid{display:flex;flex-wrap:wrap;gap:14px}
.cell{background:#1a1a1a;border:1px solid #2c2c2c;border-radius:8px;padding:8px}
.cell h2{font-size:12px;font-weight:600;margin:0 0 6px;color:#9ab}
img{display:block;width:480px;max-width:90vw;image-rendering:pixelated;border-radius:4px}
#t1{margin-top:14px;padding:10px 12px;background:#1a1a1a;border:1px solid #2c2c2c;
    border-radius:8px;font-family:ui-monospace,monospace;white-space:pre-wrap}
.stop{color:#ff6b6b;font-weight:700}.clear{color:#6bcf7f}.unk{color:#ffd166;font-weight:700}
</style></head><body>
<h1>Aurora live &mdash; colour / depth / segmentation</h1>
<div class="grid">
  <div class="cell"><h2>RGB (rect 416&times;224)</h2><img src="/s/rgb"></div>
  <div class="cell"><h2>DEPTH 0.3&ndash;4.0 m (blue near &rarr; red far, black = no reading)</h2>
      <img src="/s/depth"></div>
  <div class="cell"><h2>SEGMENTATION (on-device)</h2><img src="/s/seg"></div>
  <div class="cell"><h2>TOP-DOWN &mdash; lidar (amber, 360&deg; @0.36 m) + Aurora obstacle (red)</h2>
      <img src="/s/lidar" style="width:460px"></div>
</div>
<div id="t1">tier1: &hellip;</div>
<script>
async function poll(){
  try{
    const r = await fetch('/status'); const j = await r.json();
    const e = document.getElementById('t1');
    let cls = j.tier1.startsWith('STOP') ? 'stop'
            : j.tier1.startsWith('UNKNOWN') ? 'unk'
            : j.tier1.startsWith('clear') ? 'clear' : '';
    e.innerHTML = 'label set: ' + j.label_set + '   |   rates: ' + j.rates
                + '\\ntier1: <span class="'+cls+'">' + j.tier1 + '</span>';
  }catch(e){}
  setTimeout(poll, 500);
}
poll();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass                                     # keep the console for ROS logs

    def do_GET(self):
        if self.path == "/":
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/status":
            with LOCK:
                now = time.time()
                rates = "  ".join(
                    "%s %s" % (k, "ok" if now - v < 1.5 else "STALE %.0fs" % (now - v))
                    for k, v in sorted(STATE["stamps"].items()))
                body = json.dumps({
                    "tier1": STATE["tier1"],
                    "gate": STATE["gate"],
                    "label_set": (STATE["labels"] or {}).get("label_set", "?"),
                    "rates": rates or "(no data)"}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.startswith("/f/"):
            # 單張 JPEG。MJPEG（/s/）是給瀏覽器 <img> 用的長連線；tkinter 面板
            # 沒有 MJPEG 解碼器，只能自己定時抓單張，所以另開這條。
            which = self.path[3:]
            if which not in ("rgb", "depth", "seg", "lidar"):
                self.send_error(404)
                return
            jpg = render(which)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpg)
            return
        if self.path.startswith("/s/"):
            which = self.path[3:]
            if which not in ("rgb", "depth", "seg", "lidar"):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while not rospy.is_shutdown():
                    jpg = render(which)
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " + str(len(jpg)).encode()
                                     + b"\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(1 / 15.0)
            except (BrokenPipeError, ConnectionResetError):
                pass                             # tab closed; normal
            return
        self.send_error(404)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--laser-yaw", type=float, default=None,
                    help="override base->laser yaw in degrees (default: read TF)")
    ap.add_argument("--mirror-lidar", action="store_true",
                    help="negate the scan angle. Use this to TEST whether the "
                         "driver publishes clockwise angles while LaserScan "
                         "expects counter-clockwise: if the amber returns only "
                         "line up with the red Aurora marker when this is on, "
                         "the scan is mirrored and belongs fixed at the driver")
    args, _ = ap.parse_known_args()

    rospy.init_node("aurora_viewer", anonymous=True)
    rospy.Subscriber("/aurora/rect/image_raw", Image, on_rgb, queue_size=1,
                     buff_size=2 ** 22)
    rospy.Subscriber("/aurora/rect/depth", Image, on_depth, queue_size=1,
                     buff_size=2 ** 22)
    rospy.Subscriber("/aurora/semantic/label_map", Image, on_seg, queue_size=1,
                     buff_size=2 ** 22)
    rospy.Subscriber("/aurora/semantic/labels", String, on_labels, queue_size=1)
    rospy.Subscriber("/obstacle_debug", String, on_tier1, queue_size=1)
    rospy.Subscriber("/safety_gate_status", String, on_gate, queue_size=1)
    rospy.Subscriber("/obstacle_info", Pose, on_obs, queue_size=1)
    rospy.Subscriber("/scan", LaserScan, on_scan, queue_size=1)

    LASER_TF["mirror"] = args.mirror_lidar
    if args.laser_yaw is not None:
        LASER_TF["yaw"] = math.radians(args.laser_yaw)
        rospy.loginfo("laser yaw forced to %.0f deg", args.laser_yaw)
    else:
        # Prefer the live TF over the hardcoded fallback: if someone fixes the
        # mount or the static_transform_publisher, this picks it up for free.
        try:
            buf = tf2_ros.Buffer()
            tf2_ros.TransformListener(buf)
            tr = buf.lookup_transform("base_footprint", "laser", rospy.Time(0),
                                      rospy.Duration(4.0))
            q = tr.transform.rotation
            LASER_TF["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                         1 - 2 * (q.y * q.y + q.z * q.z))
            LASER_TF["x"] = tr.transform.translation.x
            rospy.loginfo("laser TF from tf2: x=%.3f yaw=%.0f deg",
                          LASER_TF["x"], math.degrees(LASER_TF["yaw"]))
        except Exception as e:
            rospy.logwarn("no base_footprint->laser TF (%s); using fallback "
                          "x=%.2f yaw=%.0f", e, LASER_TF["x"],
                          math.degrees(LASER_TF["yaw"]))

    srv = ThreadingHTTPServer((args.bind, args.port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    rospy.loginfo("viewer on http://%s:%d/  (run aurora_sensor_bridge.py too)",
                  "10.0.11.2" if args.bind == "0.0.0.0" else args.bind, args.port)
    rospy.spin()
    srv.shutdown()


if __name__ == "__main__":
    main()
