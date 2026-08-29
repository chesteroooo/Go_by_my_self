#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bridge.py — 實機 ros_bridge（Phase 2）

**只能在車上跑**：需要 rospy，因此跑在系統 Python 3.8。
把 route_follower 與 aurora_facade 接上真的 ROS，並以與 mock_bridge
完全相同的 socket 協定對外，所以 agent 那一側一行都不用改。

已由讀原始碼確認的介面（見 ROBOT_INVENTORY.md §0.5.2）：

    /slamware_ros_sdk_server_node/robot_pose      geometry_msgs/PoseStamped
    /slamware_ros_sdk_server_node/relocalization_status
    /slamware_ros_sdk_server_node/relocalization  (service)
    /slamware_ros_sdk_server_node/relocalization/cancel
    /slamware_ros_sdk_server_node/sync_set_stcm   (service)
    /cmd_vel      geometry_msgs/Twist   底盤直送 STM32，**無逾時看門狗**
    /odom         nav_msgs/Odometry     twist.twist.linear.x = 底盤實測速度
    /PowerVoltage std_msgs/Float32      電池電壓（伏特）

★ 兩道獨立的閘門，都要處理才可能讓真車動：

  1. contracts/physical-route-manifest.v1.json 的 capabilityEnabled
     —— 擋住 agent 的 DISPATCH（`PHYSICAL_CAPABILITY_DISABLED`）
  2. 本檔的 wheels-off 確認 —— 擋住 bridge 層的 start_leg

  mapping 未簽核時，要跑 wheels-off 測試必須由**人**明確設定：

      GBM_UNAPPROVED_WHEELS_OFF=i-confirm-wheels-are-off

  這個值不會有預設、不會從檔案讀、也不會被推斷。
"""

from __future__ import annotations

import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from aurora_facade import AuroraError, AuroraFacade, LegRegistry  # noqa: E402
from protocol import SOCKET_PATH  # noqa: E402
from route_follower import RouteFollower  # noqa: E402
from server import BridgeServer  # noqa: E402

AURORA_NS = os.environ.get("AURORA_NS", "/slamware_ros_sdk_server_node")
CMD_VEL_TOPIC = os.environ.get("CMD_VEL_TOPIC", "/cmd_vel")
ODOM_TOPIC = os.environ.get("ODOM_TOPIC", "/odom")
VOLTAGE_TOPIC = os.environ.get("VOLTAGE_TOPIC", "/PowerVoltage")

WHEELS_OFF_ACK = "i-confirm-wheels-are-off"
TOPIC_WAIT_S = 15.0


class RosContext:
    """所有 rospy 互動集中在這裡。上層邏輯都不 import rospy。"""

    def __init__(self, log=print):
        import rospy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float32

        self.rospy = rospy
        self._Twist = Twist
        self.log = log
        self._lock = threading.Lock()
        self._pose = None
        self._pose_at = 0.0
        self._speed = None
        self._speed_at = 0.0
        self._voltage = None
        self._reloc_status = ""
        self._system_status = ""
        self._connection = ""

        rospy.init_node("gbm_ros_bridge", anonymous=False, disable_signals=True)

        self._cmd_pub = rospy.Publisher(CMD_VEL_TOPIC, Twist, queue_size=1)
        self._pose_sub = rospy.Subscriber(AURORA_NS + "/robot_pose", PoseStamped,
                                          self._on_pose, queue_size=1)
        rospy.Subscriber(ODOM_TOPIC, Odometry, self._on_odom, queue_size=1)
        rospy.Subscriber(VOLTAGE_TOPIC, Float32, self._on_voltage, queue_size=1)
        self._reloc_sub = self._subscribe_relocalization()

    def _subscribe_relocalization(self):
        try:
            from slamware_ros_sdk.msg import RelocalizationStatus
        except ImportError:
            self.log("[bridge] slamware_ros_sdk not on PYTHONPATH — "
                     "source ~/aurora_ros/devel/setup.bash")
            return None
        return self.rospy.Subscriber(AURORA_NS + "/relocalization_status",
                                     RelocalizationStatus, self._on_reloc, queue_size=10)

    # ------------------------------------------------------------ callbacks
    def _on_pose(self, message):
        import math
        q = message.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._pose = (message.pose.position.x, message.pose.position.y, yaw)
            self._pose_at = time.time()

    def _on_odom(self, message):
        with self._lock:
            self._speed = message.twist.twist.linear.x
            self._speed_at = time.time()

    def _on_voltage(self, message):
        with self._lock:
            self._voltage = float(message.data)

    def _on_reloc(self, message):
        with self._lock:
            self._reloc_status = str(getattr(message, "status", ""))

    # ------------------------------------------------------------ follower 介面
    def is_shutdown(self):
        return self.rospy.is_shutdown()

    def now(self):
        return time.time()

    def sleep(self, seconds):
        time.sleep(seconds)

    def publish_cmd(self, v, w):
        twist = self._Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self._cmd_pub.publish(twist)

    def get_pose(self):
        with self._lock:
            if self._pose is None:
                return None, float("inf")
            return self._pose, time.time() - self._pose_at

    def get_speed(self):
        """
        底盤實測速度。**回授過期就回 None** —— 沒有回授時
        route_follower 會判定 SAFE_STOP_FAILED，而不是假設車停了。
        """
        with self._lock:
            if self._speed is None or (time.time() - self._speed_at) > 2.0:
                return None
            return self._speed

    def get_voltage(self):
        with self._lock:
            return self._voltage

    # ------------------------------------------------------------ Aurora 介面
    def relocalization_subscriber_connected(self):
        return self._reloc_sub is not None and self._reloc_sub.get_num_connections() > 0

    def get_relocalization_status(self):
        with self._lock:
            return self._reloc_status

    def get_system_status(self):
        with self._lock:
            return self._system_status

    def get_connection_state(self):
        with self._lock:
            return self._connection or "connected"

    def cancel_relocalization(self):
        try:
            from slamware_ros_sdk.msg import RelocalizationCancelRequest
        except ImportError:
            return
        publisher = self.rospy.Publisher(AURORA_NS + "/relocalization/cancel",
                                         RelocalizationCancelRequest, queue_size=1)
        deadline = time.time() + 3.0
        while publisher.get_num_connections() == 0 and time.time() < deadline:
            time.sleep(0.1)
        publisher.publish(RelocalizationCancelRequest())

    def request_relocalization(self):
        try:
            from slamware_ros_sdk.srv import RelocalizationRequest
        except ImportError:
            return False
        try:
            self.rospy.wait_for_service(AURORA_NS + "/relocalization", timeout=10.0)
            return bool(self.rospy.ServiceProxy(AURORA_NS + "/relocalization",
                                                RelocalizationRequest)().success)
        except Exception as error:
            # service 掛掉也要繼續等 topic 結果（比照 reloc_wait.py）
            self.log("[bridge] relocalization service call failed: %r" % (error,))
            return False

    def load_map(self, path):
        try:
            from slamware_ros_sdk.srv import SyncSetStcm
        except ImportError:
            return False
        try:
            self.rospy.wait_for_service(AURORA_NS + "/sync_set_stcm", timeout=15.0)
            proxy = self.rospy.ServiceProxy(AURORA_NS + "/sync_set_stcm", SyncSetStcm)
            proxy(mapfile=path)
            return True
        except Exception as error:
            self.log("[bridge] sync_set_stcm failed: %r" % (error,))
            return False

    # ------------------------------------------------------------ 啟動檢查
    def wait_for_topics(self, timeout_s=TOPIC_WAIT_S):
        """
        確認需要的 topic 真的有資料。名稱猜錯時要吵鬧地失敗，
        而不是安靜地跑一個永遠收不到位姿的迴圈。
        """
        deadline = time.time() + timeout_s
        missing = []
        while time.time() < deadline:
            missing = []
            with self._lock:
                if self._pose is None:
                    missing.append(AURORA_NS + "/robot_pose")
                if self._speed is None:
                    missing.append(ODOM_TOPIC)
            if not missing:
                return []
            time.sleep(0.25)
        return missing


class RealBackend:
    """BridgeServer 的 backend。組合 Aurora 準備與循跡執行。"""

    def __init__(self, ros, follower, aurora, wheels_off_ack, log=print):
        self.ros = ros
        self.follower = follower
        self.aurora = aurora
        self.wheels_off_ack = wheels_off_ack
        self.log = log
        self._prepare_lock = threading.Lock()

    def start_leg(self, leg_id):
        if not self.wheels_off_ack and self.aurora.registry.mapping_status != "approved":
            return {"accepted": False, "errorCode": "PHYSICAL_MAPPING_UNAPPROVED",
                    "message": "A-D mapping is not signed off and wheels-off was not acknowledged"}
        with self._prepare_lock:
            try:
                self.aurora.prepare_leg(leg_id)
            except AuroraError as error:
                self.log("[bridge] prepare_leg failed: %s" % error.code)
                return {"accepted": False, "errorCode": error.code}
        return self.follower.start_leg(leg_id)

    def cancel(self):
        return self.follower.request_cancel()

    def status(self):
        status = self.follower.status()
        status["aurora"] = self.aurora.status()
        return status

    def health(self):
        health = self.aurora.health()
        health["wheelsOffAcknowledged"] = bool(self.wheels_off_ack)
        health["mappingStatus"] = self.aurora.registry.mapping_status
        health["speedFeedback"] = self.ros.get_speed() is not None
        return health

    def telemetry(self):
        status = self.follower.status()
        pose, pose_age = self.ros.get_pose()
        return {
            "vehicleState": status["state"],
            "speedMps": abs(self.ros.get_speed() or 0.0),
            "pose": ({"frameId": "aurora_map", "x": pose[0], "y": pose[1], "heading": pose[2]}
                     if pose is not None else None),
            "poseAgeS": None if pose is None else round(pose_age, 3),
            "batteryVoltageV": self.ros.get_voltage(),
            "legId": status["legId"],
            "legProgress": status["progress"],
            "lateralM": status["lateralM"],
            "localized": self.aurora.status()["localized"],
        }


def load_pure_pursuit():
    """重用手動工具的 PurePursuit，不另外實作一份。"""
    route_dir = os.path.expanduser("~/Go_by_my_self/Detect/new_detect/route")
    sys.path.insert(0, route_dir)
    from ros_move_follow_route import PurePursuit, load_plan
    return PurePursuit, load_plan


def main():
    log = print
    if os.environ.get("GATEWAY_DEPLOY_ENV") == "production":
        sys.stderr.write("Real bridge in production requires signed physical approval; "
                         "refusing to start.\n")
        return 1

    registry = LegRegistry(os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "legs.json"))

    wheels_off = os.environ.get("GBM_UNAPPROVED_WHEELS_OFF", "") == WHEELS_OFF_ACK
    if registry.mapping_status != "approved" and not wheels_off:
        log("[bridge] mapping is %r and wheels-off was NOT acknowledged; "
            "start_leg will be refused." % registry.mapping_status)
    if wheels_off:
        log("[bridge] " + "=" * 62)
        log("[bridge] WHEELS-OFF ACKNOWLEDGED. start_leg is permitted with an")
        log("[bridge] UNAPPROVED A-D mapping. The wheels must be off the ground")
        log("[bridge] and the physical e-stop must be in a person's hand.")
        log("[bridge] " + "=" * 62)

    try:
        PurePursuit, load_plan = load_pure_pursuit()
    except ImportError as error:
        sys.stderr.write("Cannot import PurePursuit from ros_move_follow_route: %r\n" % (error,))
        return 1

    ros = RosContext(log=log)
    missing = ros.wait_for_topics()
    if missing:
        sys.stderr.write("Required topics have no data: %s\n" % ", ".join(missing))
        sys.stderr.write("Refusing to start — a wrong topic name must fail loudly.\n")
        return 1

    follower = RouteFollower(
        ros,
        pure_pursuit_factory=lambda wp, cum: PurePursuit(wp, cum),
        plan_loader=lambda leg_id: load_plan(str(registry.plan_path(leg_id))),
        log=log)
    aurora = AuroraFacade(ros, registry, log=log)
    backend = RealBackend(ros, follower, aurora, wheels_off, log=log)

    socket_path = os.environ.get("GBM_BRIDGE_SOCKET", SOCKET_PATH)
    # ★ 實機**絕不**接受 SIM_* 合成 leg —— 那沒有對應的 .stcm
    server = BridgeServer(backend, socket_path, allowed_uids={os.getuid()},
                          log=log, allow_synthetic_legs=False)
    server.start()
    log("[bridge] real Aurora/ROS bridge ready")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        # 離開前先確保車是停的，再關 socket
        try:
            backend.cancel()
        except Exception as error:
            log("[bridge] safe-stop on shutdown failed: %r" % (error,))
        server.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
