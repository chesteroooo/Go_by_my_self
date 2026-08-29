#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fake_aurora_node.py — 假的 Aurora 節點，用來在**沒有 Aurora 硬體**時
測試 bridge.py 的 rospy 黏合層。

存在的理由：89 個單元測試全部用注入的假物件，`RosContext` 那一層
（真的 rospy publisher/subscriber/service proxy）從來沒有被執行過。
Aurora 現在接不上（eth0 NO-CARRIER），但這一層仍然可以測。

★ 這個節點**不會讓車移動**：
  - 它訂閱一個**模擬用**的 cmd_vel topic（預設 /cmd_vel_sim），
    底盤驅動訂閱的是 /cmd_vel，兩者不相通。
  - 它把收到的速度以單輪腳踏車模型積分成位姿，形成閉環，
    所以整段 leg 可以在純軟體中跑完。
  - 它另外發布模擬 odom（預設 /odom_sim），讓 safe-stop 的速度驗證
    有真實的回授可用。

★ 三道防呆，避免它被誤用成真的 Aurora：
  1. `GATEWAY_DEPLOY_ENV=production` 拒絕啟動
  2. 命名空間若等於真的 `/slamware_ros_sdk_server_node` 拒絕啟動
  3. cmd_vel topic 若等於 `/cmd_vel` 拒絕啟動 —— 那會直接驅動底盤

用法（在車上）：
    source /opt/ros/noetic/setup.bash
    source ~/aurora_ros/devel/setup.bash
    python3 tools/fake_aurora_node.py --plan <plan.csv>
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time

REAL_AURORA_NS = "/slamware_ros_sdk_server_node"
REAL_CMD_VEL = "/cmd_vel"

POSE_RATE_HZ = 15.0          # 與實測的 Aurora ~15 Hz 一致
ODOM_RATE_HZ = 20.0          # 與底盤實測 19.99 Hz 一致
MAP_LOAD_SECONDS = 3.0       # 真機是 60–80 秒，測試用短值
RELOC_DELAY_S = 1.0


class FakeAurora:
    def __init__(self, namespace, cmd_vel_topic, odom_topic, start_pose,
                 speed_scale=1.0, log=print):
        import rospy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from slamware_ros_sdk.msg import RelocalizationCancelRequest, RelocalizationStatus
        from slamware_ros_sdk.srv import RelocalizationRequest, SyncSetStcm

        self.rospy = rospy
        self._PoseStamped = PoseStamped
        self._Odometry = Odometry
        self._RelocalizationStatus = RelocalizationStatus
        self.log = log

        self._lock = threading.Lock()
        # 只影響模擬積分的速度，讓 165 m 的路段不用真的跑 4.5 分鐘。
        # 純模擬參數，對真車沒有任何意義。
        self.speed_scale = speed_scale
        self.x, self.y, self.yaw = start_pose
        self.v = 0.0
        self.w = 0.0
        self._last_cmd_at = time.time()
        self._map_loading_until = 0.0
        self._reloc_pending_until = None
        self._succeed_emitted = False
        self.commands_received = 0

        rospy.init_node("fake_aurora", anonymous=False, disable_signals=True)

        self._pose_pub = rospy.Publisher(namespace + "/robot_pose", PoseStamped, queue_size=1)
        self._status_pub = rospy.Publisher(namespace + "/relocalization_status",
                                           RelocalizationStatus, queue_size=10)
        self._odom_pub = rospy.Publisher(odom_topic, Odometry, queue_size=1)

        rospy.Subscriber(cmd_vel_topic, Twist, self._on_cmd, queue_size=1)
        rospy.Subscriber(namespace + "/relocalization/cancel",
                         RelocalizationCancelRequest, self._on_cancel, queue_size=1)
        rospy.Service(namespace + "/relocalization", RelocalizationRequest, self._on_reloc)
        rospy.Service(namespace + "/sync_set_stcm", SyncSetStcm, self._on_set_stcm)

        self.log("[fake-aurora] ns=%s  cmd_vel=%s  odom=%s" % (namespace, cmd_vel_topic, odom_topic))

    # ------------------------------------------------------------ callbacks
    def _on_cmd(self, message):
        with self._lock:
            self.v = message.linear.x
            self.w = message.angular.z
            self._last_cmd_at = time.time()
            self.commands_received += 1

    def _on_cancel(self, _message):
        with self._lock:
            self._reloc_pending_until = None
        self.log("[fake-aurora] relocalization cancelled")

    def _on_reloc(self, _request):
        from slamware_ros_sdk.srv import RelocalizationRequestResponse
        with self._lock:
            self._reloc_pending_until = time.time() + RELOC_DELAY_S
            self._succeed_emitted = False
        self.log("[fake-aurora] relocalization requested")
        try:
            return RelocalizationRequestResponse(success=True)
        except TypeError:
            return RelocalizationRequestResponse()

    def _on_set_stcm(self, request):
        from slamware_ros_sdk.srv import SyncSetStcmResponse
        # 每張 .stcm 的原點就是該段起站，所以換圖＋重定位之後位姿會落在
        # 新圖的起點。不模擬這一點，跑第二段時位姿會留在前一段的座標系，
        # 循跡就會判定 OFF_ROUTE。
        start = self._start_pose_for(getattr(request, "mapfile", ""))
        with self._lock:
            self._map_loading_until = time.time() + MAP_LOAD_SECONDS
            if start is not None:
                self.x, self.y, self.yaw = start
        self.log("[fake-aurora] loading map %r (%.0fs, pose pauses)"
                 % (getattr(request, "mapfile", "?"), MAP_LOAD_SECONDS))
        return SyncSetStcmResponse()

    def _start_pose_for(self, mapfile):
        """從 .stcm 檔名推回該段的 plan，取第一個 waypoint 當起始位姿。"""
        import os as _os
        name = _os.path.basename(str(mapfile))
        leg = name[:-5] if name.endswith(".stcm") else name
        plan = _os.path.expanduser(
            "~/Go_by_my_self/Detect/new_detect/route/routes_%s/plan_%s.csv" % (leg, leg))
        try:
            return read_start_pose(plan)
        except Exception:
            return None

    # ------------------------------------------------------------ 迴圈
    def spin(self):
        rate = self.rospy.Rate(max(POSE_RATE_HZ, ODOM_RATE_HZ))
        last = time.time()
        pose_period = 1.0 / POSE_RATE_HZ
        odom_period = 1.0 / ODOM_RATE_HZ
        next_pose = next_odom = time.time()

        while not self.rospy.is_shutdown():
            now = time.time()
            dt = now - last
            last = now

            with self._lock:
                # 指令逾時就當成停止（模擬有看門狗的行為；真機是否如此仍是 U3）
                if now - self._last_cmd_at > 0.5:
                    self.v = self.w = 0.0
                step = dt * self.speed_scale
                self.x += self.v * math.cos(self.yaw) * step
                self.y += self.v * math.sin(self.yaw) * step
                self.yaw += self.w * step
                loading = now < self._map_loading_until
                pending = self._reloc_pending_until
                x, y, yaw, v, w = self.x, self.y, self.yaw, self.v, self.w

            # ★ edge-triggered：Succeed 只發一次，之後改發 None
            if pending is not None and now >= pending:
                with self._lock:
                    emitted = self._succeed_emitted
                    self._succeed_emitted = True
                    self._reloc_pending_until = None
                self._publish_status("RelocalizationSucceed" if not emitted
                                     else "RelocalizationNone")
            elif now >= next_pose:
                self._publish_status("RelocalizationNone")

            # 換圖期間位姿暫停 —— 與真機行為一致
            if now >= next_pose:
                next_pose = now + pose_period
                if not loading:
                    self._publish_pose(x, y, yaw)

            if now >= next_odom:
                next_odom = now + odom_period
                self._publish_odom(v, w)

            rate.sleep()

    def _publish_status(self, status):
        message = self._RelocalizationStatus()
        try:
            message.status = status
        except Exception:
            return
        self._status_pub.publish(message)

    def _publish_pose(self, x, y, yaw):
        message = self._PoseStamped()
        message.header.stamp = self.rospy.Time.now()
        message.header.frame_id = "aurora_map"
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.orientation.w = math.cos(yaw / 2.0)
        self._pose_pub.publish(message)

    def _publish_odom(self, v, w):
        message = self._Odometry()
        message.header.stamp = self.rospy.Time.now()
        message.header.frame_id = "odom"
        message.twist.twist.linear.x = v
        message.twist.twist.angular.z = w
        self._odom_pub.publish(message)


def read_start_pose(plan_path):
    with open(plan_path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            return float(parts[0]), float(parts[1]), float(parts[2]) if len(parts) > 2 else 0.0
    raise SystemExit("plan %s has no waypoints" % plan_path)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("--plan", required=True, help="起始位姿取自這個 plan CSV 的第一點")
    parser.add_argument("--ns", default="/fake_aurora")
    parser.add_argument("--cmd-vel", default="/cmd_vel_sim")
    parser.add_argument("--odom", default="/odom_sim")
    parser.add_argument("--speed-scale", type=float, default=1.0,
                        help="模擬積分加速倍率（純模擬用，對真車無意義）")
    arguments = parser.parse_args()

    if os.environ.get("GATEWAY_DEPLOY_ENV") == "production":
        sys.stderr.write("Fake Aurora is forbidden in production.\n")
        return 1
    if arguments.ns == REAL_AURORA_NS:
        sys.stderr.write("Refusing to shadow the real Aurora namespace %s.\n" % REAL_AURORA_NS)
        return 1
    if arguments.cmd_vel == REAL_CMD_VEL:
        sys.stderr.write("Refusing to publish on %s — that drives the real base.\n" % REAL_CMD_VEL)
        return 1

    start = read_start_pose(arguments.plan)
    node = FakeAurora(arguments.ns, arguments.cmd_vel, arguments.odom, start,
                      speed_scale=arguments.speed_scale)
    sys.stdout.write("[fake-aurora] SIMULATION ONLY — the base driver is not connected to %s\n"
                     % arguments.cmd_vel)
    sys.stdout.flush()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
