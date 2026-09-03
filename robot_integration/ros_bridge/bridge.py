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

from aurora_facade import (  # noqa: E402
    AuroraError,
    AuroraFacade,
    LegRegistry,
    RelocalizationLatch,
)
from pose_on_plan import MAX_POSE_AGE_S, project_pose_onto_plan  # noqa: E402
from protocol import SOCKET_PATH  # noqa: E402
from route_follower import RouteFollower  # noqa: E402
from server import BridgeServer  # noqa: E402

AURORA_NS = os.environ.get("AURORA_NS", "/slamware_ros_sdk_server_node")
REAL_CMD_VEL = "/cmd_vel"          # 底盤驅動訂閱的那一個
CMD_VEL_TOPIC = os.environ.get("CMD_VEL_TOPIC", REAL_CMD_VEL)
ODOM_TOPIC = os.environ.get("ODOM_TOPIC", "/odom")
VOLTAGE_TOPIC = os.environ.get("VOLTAGE_TOPIC", "/PowerVoltage")

WHEELS_OFF_ACK = "i-confirm-wheels-are-off"
TOPIC_WAIT_S = 15.0

# ---------------------------------------------------------------- 巡航速度
# 自駕的巡航速度（m/s）。0 = 沿用手動工具的 MAX_SPEED_V。
#
# 手動工具寫著 0.6，但 2026-09-03 跑完 A_D 全程實測的是 0.376 平均、0.40 最高，
# 分布非常集中 —— 也就是說真正的上限**不在這個常數**，而在別處（純追蹤的轉角
# 減速項，或 STM32 韌體；ROS 驅動只是把數值放大千倍送下去，沒有夾限，韌體那層
# 無法從程式碼確認）。所以這個值要靠實測驗證，不能改完就當作生效了。
#
# 兩個跟著一起變、但**沒有**跟著調的量，第一趟要盯：
#
#   * 最小轉彎半徑 = 速度 / MAX_TURN_W。0.38 時是 0.63 m，0.85 時是 1.42 m。
#     八條示教路線用 3 公尺滑動窗量出來最彎的是 A_D 的 1.63 m —— 過得去，
#     但只剩 15% 餘裕，而純追蹤還要額外的角速度來修橫向誤差。
#   * 前視時間 = LOOKAHEAD / 速度。LOOKAHEAD 是 0.8 m，於是從 2.1 秒掉到
#     0.94 秒。前視時間變短是純追蹤產生蛇行的典型原因，若彎道開始左右擺盪，
#     要動的是 LOOKAHEAD 而不是再降速。
CRUISE_SPEED_MPS = float(os.environ.get("GBM_CRUISE_SPEED_MPS", "0.85"))

# ---------------------------------------------------------------- 監督測試
# mapping 還沒簽核，但有人站在車旁邊、要讓車在地上走一小段。
#
# 既有的兩個出口都不誠實描述這件事：mappingStatus=approved 是「整段路都驗過
# 了」，而 GBM_UNAPPROVED_WHEELS_OFF 字面上就是「輪子離地」—— 車在地上跑時
# 設它等於在紀錄裡說謊。所以這裡是第三個、明講的出口：**有人監督、且有硬性
# 距離上限**。
#
# 兩個環境變數都要給，都沒有預設、都不從檔案讀：
#     GBM_SUPERVISED_ACK=i-am-beside-the-vehicle
#     GBM_SUPERVISED_TEST_M=20
# 距離另外有上限，避免手滑多打一個零就變成放行整段路。
SUPERVISED_ACK = "i-am-beside-the-vehicle"
SUPERVISED_MAX_M = 50.0


def supervised_travel_limit(environ=None, log=print):
    """
    回傳監督測試的距離上限（公尺），沒有設定就回 None。

    設錯（只給一個、距離不是數字、超過上限）一律回 None 並說出原因 ——
    「設了但沒生效」若安靜發生，人會以為有上限而其實沒有。
    """
    environ = os.environ if environ is None else environ
    raw = (environ.get("GBM_SUPERVISED_TEST_M") or "").strip()
    ack = (environ.get("GBM_SUPERVISED_ACK") or "").strip()
    if not raw and not ack:
        return None
    if ack != SUPERVISED_ACK:
        log("[bridge] GBM_SUPERVISED_TEST_M ignored: GBM_SUPERVISED_ACK must be %r"
            % SUPERVISED_ACK)
        return None
    try:
        metres = float(raw)
    except ValueError:
        log("[bridge] supervised test ignored: GBM_SUPERVISED_TEST_M=%r is not a number" % raw)
        return None
    if not 0.0 < metres <= SUPERVISED_MAX_M:
        log("[bridge] supervised test ignored: %.1f m is outside (0, %.0f] m"
            % (metres, SUPERVISED_MAX_M))
        return None
    return metres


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
        self._odom_yaw = None
        self._odom_yaw_at = 0.0
        self._voltage = None
        # ★ Succeed 每次重定位只出現一則，數十毫秒後就被 None 蓋掉，
        #   而輪詢間隔是 200 ms —— 必須 latch，否則會錯過。
        self._reloc = RelocalizationLatch()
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
        import math
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._speed = message.twist.twist.linear.x
            self._speed_at = time.time()
            # 原地迴轉要量的是「相對轉了多少」，用輪速里程而不是地圖航向：
            # 迴轉發生在重定位**之前**（沒轉之前位姿本來就可能是錯的，那時
            # 拿地圖航向來量等於用結論當前提），而 odom 是局部量測，SLAM 掉
            # 追蹤時照樣有值。幾秒鐘的迴轉，輪速里程的漂移可以忽略。
            self._odom_yaw = yaw
            self._odom_yaw_at = time.time()

    def _on_voltage(self, message):
        with self._lock:
            self._voltage = float(message.data)

    def _on_reloc(self, message):
        self._reloc.observe(getattr(message, "status", ""))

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

    def get_odom_yaw(self):
        """
        輪速里程的偏航角（弧度）。過期就回 None —— 原地迴轉沒有航向回授時
        必須拒絕轉，不能盲轉一段時間就當作轉好了。
        """
        with self._lock:
            if self._odom_yaw is None or (time.time() - self._odom_yaw_at) > 2.0:
                return None
            return self._odom_yaw

    def get_voltage(self):
        with self._lock:
            return self._voltage

    # ------------------------------------------------------------ Aurora 介面
    def relocalization_subscriber_connected(self):
        return self._reloc_sub is not None and self._reloc_sub.get_num_connections() > 0

    def get_relocalization_status(self):
        return self._reloc.read()

    def reset_relocalization_latch(self):
        """新的重定位開始前清除，否則會讀到上一次的結果。"""
        self._reloc.reset()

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

    def set_map_mode(self, updating, localizing):
        """
        建圖模式 / 定位模式。實測（2026-09-02，圖資中心）：只送 relocalization
        服務而不切模式，狀態會一直停在 RelocalizationNone —— 服務回 success，
        但什麼都不會發生。要關掉建圖、打開定位，重定位才會真的跑起來。
        """
        try:
            from slamware_ros_sdk.msg import (MapKind, SetMapLocalizationRequest,
                                              SetMapUpdateRequest)
        except ImportError:
            return False
        sent = True
        for topic, message in (
            ("/set_map_update", SetMapUpdateRequest(enabled=bool(updating), kind=MapKind(kind=0))),
            ("/set_map_localization", SetMapLocalizationRequest(enabled=bool(localizing))),
        ):
            publisher = self.rospy.Publisher(AURORA_NS + topic, type(message), queue_size=1, latch=True)
            deadline = time.time() + 3.0
            while publisher.get_num_connections() == 0 and time.time() < deadline:
                time.sleep(0.1)
            if publisher.get_num_connections() == 0:
                self.log("[bridge] nobody is listening on %s" % topic)
                sent = False
            publisher.publish(message)
        time.sleep(1.0)
        return sent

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
    def topic_has_publisher(self, name):
        """
        這個 topic 有沒有人在發布 —— 與「有沒有資料」是兩回事。

        robot_pose 要等地圖載入才會有資料，但只要 SLAM 節點活著，它一直都是
        被發布的。分不開這兩件事的話，「還沒載圖」會被誤判成「名字打錯」。
        """
        try:
            return any(topic == name for topic, _ in self.rospy.get_published_topics())
        except Exception:
            return False

    def wait_for_topics(self, timeout_s=TOPIC_WAIT_S):
        """
        確認需要的 topic 真的存在。名稱猜錯時要吵鬧地失敗，而不是安靜地跑一個
        永遠收不到位姿的迴圈。

        odom 要有**資料** —— 底盤節點一起來就一直在發，沒資料就是真的不對。
        robot_pose 只要求**有人發布**：它要載圖之後才有資料，而載圖是投遞進來
        之後才做的事。以前這裡要求它有資料，等於逼開機先載一張根本還不知道
        要不要用的圖 —— 那要花 60–80 秒，而且重定位失敗就整個起不來。
        """
        deadline = time.time() + timeout_s
        missing = []
        pose_topic = AURORA_NS + "/robot_pose"
        while time.time() < deadline:
            missing = []
            with self._lock:
                if self._speed is None:
                    missing.append(ODOM_TOPIC)
            if self._pose is None and not self.topic_has_publisher(pose_topic):
                missing.append(pose_topic + " (no publisher — is the SLAM node up?)")
            if not missing:
                return []
            time.sleep(0.25)
        return missing


class RealBackend:
    """BridgeServer 的 backend。組合 Aurora 準備與循跡執行。"""

    def __init__(self, ros, follower, aurora, wheels_off_ack, log=print,
                 can_drive_real_vehicle=True, plan_loader=None,
                 supervised_travel_m=None, telemetry_plan_hint=None):
        self.ros = ros
        self.follower = follower
        self.aurora = aurora
        # 停著的車要把位姿換算成里程，得讀那一段的示教路徑。讀一次就留著 ——
        # 一張 plan 有數百個航點，每次遙測都重讀是白費的。
        self.plan_loader = plan_loader
        # 只給遙測用的「該拿哪條路徑量位姿」。**絕不**拿來判斷裝置上載了什麼圖。
        self.telemetry_plan_hint = telemetry_plan_hint
        self._plans = {}
        self.wheels_off_ack = wheels_off_ack
        # 有人監督的短距離測試。是距離（公尺）而不是布林 —— 「可以動」和
        # 「可以動多遠」是同一個決定，分開存會讓兩者有機會不一致。
        self.supervised_travel_m = supervised_travel_m
        # ★ 可驗證的事實，不是人的保證：
        #   cmd_vel 沒有指向底盤訂閱的那個 topic 時，這個 bridge 物理上
        #   就不可能驅動車輛，所以不需要 wheels-off 確認。
        #   把安全旗標拿來當模擬開關用，會讓那個旗標失去意義。
        self.can_drive_real_vehicle = can_drive_real_vehicle
        self.log = log
        self._prepare_lock = threading.Lock()
        self._prepare_thread = None
        self._prepare_phase = None      # None|preparing|localizing|failed
        self._prepare_error = None
        self._prepare_leg = None
        self._prepare_cancelled = threading.Event()

    def _may_start(self):
        if not self.can_drive_real_vehicle:
            return True
        if self.aurora.registry.mapping_status == "approved":
            return True
        # 有人在旁邊、而且距離有上限 —— follower 會在走滿之後安全停車。
        if self.supervised_travel_m is not None:
            return True
        return self.wheels_off_ack

    def start_leg(self, leg_id):
        """
        ★ 非阻塞。

        換圖在真機要 60–80 秒，重定位再加數十秒。若在這裡同步做完，
        socket 會被佔住整段時間 —— keepalive 送不出去，deadman 就會在
        一次**正常**的換圖中誤觸發。所以 prepare 丟到背景，改用 status() 觀察。
        """
        if not self._may_start():
            return {"accepted": False, "errorCode": "PHYSICAL_MAPPING_UNAPPROVED",
                    "message": "A-D mapping is not signed off and wheels-off was not acknowledged"}
        with self._prepare_lock:
            if self._prepare_thread is not None and self._prepare_thread.is_alive():
                return {"accepted": False, "errorCode": "LEG_ALREADY_RUNNING"}
            if self.follower.status()["running"]:
                return {"accepted": False, "errorCode": "LEG_ALREADY_RUNNING"}
            self._prepare_cancelled.clear()
            self._prepare_phase = "preparing"
            self._prepare_error = None
            self._prepare_leg = leg_id
            thread = threading.Thread(target=self._prepare_and_start, args=(leg_id,),
                                      name="bridge-prepare", daemon=True)
            self._prepare_thread = thread
        thread.start()
        return {"accepted": True, "legId": leg_id, "state": "preparing"}

    def _prepare_and_start(self, leg_id):
        try:
            self.aurora.prepare_leg(leg_id)
            if self._prepare_cancelled.is_set():
                with self._prepare_lock:
                    self._prepare_phase = "failed"
                    self._prepare_error = "COMMAND_CANCELLED_SAFE"
                return
            self.follower.start_leg(leg_id)
            with self._prepare_lock:
                self._prepare_phase = None
        except AuroraError as error:
            self.log("[bridge] prepare_leg failed: %s" % error.code)
            with self._prepare_lock:
                self._prepare_phase = "failed"
                self._prepare_error = error.code
        except Exception as error:
            self.log("[bridge] prepare_leg raised %r" % (error,))
            with self._prepare_lock:
                self._prepare_phase = "failed"
                self._prepare_error = "PREPARE_FAILED"

    def cancel(self):
        # prepare 期間的 cancel 也要生效 —— 換圖／重定位可能還要幾十秒
        self._prepare_cancelled.set()
        # ★ 這裡**不**呼叫 aurora.invalidate()。取消送件說的是「別送了」，
        #   不是「我不知道自己在哪」—— 2026-09-02 真車實測，按下取消的那一刻
        #   橫向偏差只有 0.06 m，位姿好得很。原本在這裡歸零 localized 的後果：
        #   之後每一筆遙測的 quality 都是 invalid，網站從此在地圖上找不到車，
        #   而且下一次派車會被迫重跑 60–80 秒的換圖＋重定位（圖資中心的重定位
        #   本來就會間歇失敗，等於讓取消一次就提高下一次出不了門的機率）。
        #   真的該讓位姿失效的是 OFF_ROUTE，那條線接在 follower 上。
        return self.follower.request_cancel()

    def status(self):
        with self._prepare_lock:
            phase = self._prepare_phase
            error_code = self._prepare_error
            leg_id = self._prepare_leg
            preparing = self._prepare_thread is not None and self._prepare_thread.is_alive()

        if preparing:
            aurora_status = self.aurora.status()
            return {
                "state": "localizing" if aurora_status.get("loadedLeg") else "preparing",
                "legId": leg_id, "progress": 0.0, "lateralM": 0.0, "remainM": 0.0,
                "running": True, "done": False, "outcome": None, "errorCode": None,
                "estop": False, "phase": "prepare", "aurora": aurora_status,
            }
        if phase == "failed":
            return {
                "state": "fault", "legId": leg_id, "progress": 0.0, "lateralM": 0.0,
                "remainM": 0.0, "running": False, "done": True, "outcome": "failed",
                "errorCode": error_code, "estop": False, "phase": "prepare",
                "aurora": self.aurora.status(),
            }
        status = self.follower.status()
        status["phase"] = "drive"
        status["aurora"] = self.aurora.status()
        return status

    def health(self):
        health = self.aurora.health()
        health["wheelsOffAcknowledged"] = bool(self.wheels_off_ack)
        health["canDriveRealVehicle"] = self.can_drive_real_vehicle
        health["mappingStatus"] = self.aurora.registry.mapping_status
        health["speedFeedback"] = self.ros.get_speed() is not None
        return health

    def _idle_position(self, pose, pose_age):
        """
        沒有在跑 leg 時，車仍然停在某個地方。用示教路徑把位姿換算成里程 ——
        沒有這個，車子只要沒在送件，網站地圖上就找不到它。

        位姿離那條路徑太遠就回 None：猜一個位置比說不知道更糟。

        ★ 這裡用的 leg 和「裝置上載的是哪張圖」是兩個不同的問題，不能混用：

          * 這裡問的是「該拿哪條路徑量這個位姿」。猜錯只是位置顯示錯，而且
            投影的橫向門檻會擋掉離譜的猜測。
          * prepare_leg 問的是「裝置上現在是哪張圖」。猜錯會讓車在錯的地圖上
            開，所以那個值只能是**這個行程自己上傳過**的，重啟後一律當作沒有。

        所以重啟之後這裡退回 GBM_BOOT_LEG 的提示值（裝置上的圖不會因為 bridge
        重啟而卸載，位姿還在發），而 aurora 那一側仍然誠實地說「我沒載過圖」。
        """
        loaded_leg = self.aurora.status().get("loadedLeg") or self.telemetry_plan_hint
        if pose is None or not loaded_leg or self.plan_loader is None:
            return None
        # 舊位姿要當成沒有位姿。換圖期間位姿會停 60–80 秒，掉追蹤時也可能停 ——
        # 兩種情況下拿最後一筆去報位置，都是把「不知道」講成一個確定的答案。
        if pose_age is None or pose_age > MAX_POSE_AGE_S:
            return None
        plan = self._plans.get(loaded_leg)
        if plan is None:
            try:
                plan = self.plan_loader(loaded_leg)
            except Exception as error:
                self.log("[bridge] cannot read the plan for %s: %r" % (loaded_leg, error))
                self._plans[loaded_leg] = (None, None)
                return None
            self._plans[loaded_leg] = plan
        waypoints, cumulative = plan
        if waypoints is None:
            return None
        placed = project_pose_onto_plan(waypoints, cumulative, pose[0], pose[1])
        if placed is None:
            return None
        return loaded_leg, placed

    def telemetry(self):
        status = self.follower.status()
        pose, pose_age = self.ros.get_pose()
        leg_id, leg_progress, lateral_m = status["legId"], status["progress"], status["lateralM"]
        if not status["running"]:
            # 跑完的 leg 不該一直回報進度（那會讓伺服器以為還在跑），但停著的車
            # 該回報它在哪。兩者的差別是 vehicleState，不是有沒有位置。
            idle = self._idle_position(pose, pose_age)
            if idle is None:
                leg_id, leg_progress, lateral_m = None, None, None
            else:
                leg_id, placed = idle
                leg_progress, lateral_m = placed["progress"], placed["lateralM"]
        return {
            "vehicleState": status["state"],
            "speedMps": abs(self.ros.get_speed() or 0.0),
            "pose": ({"frameId": "aurora_map", "x": pose[0], "y": pose[1], "heading": pose[2]}
                     if pose is not None else None),
            "poseAgeS": None if pose is None else round(pose_age, 3),
            "batteryVoltageV": self.ros.get_voltage(),
            "legId": leg_id,
            "legProgress": leg_progress,
            "lateralM": lateral_m,
            "localized": self.aurora.status()["localized"],
        }


def load_pure_pursuit():
    """
    重用手動工具的 PurePursuit，不另外實作一份。

    巡航速度在這裡覆寫，而**不是**去改 ros_move_follow_route.py：那支是現役的
    手動工具，也是目前唯一的人為停車手段（空白鍵）。改它等於讓手動工具跟著
    變快，而那是人在用手直接控車的場合。

    PurePursuit.step() 讀的是模組層的 MAX_SPEED_V，所以在 import 之後重新綁定
    這個屬性就會生效，檔案本身一個字都沒動。
    """
    route_dir = os.path.expanduser("~/Go_by_my_self/Detect/new_detect/route")
    sys.path.insert(0, route_dir)
    import ros_move_follow_route as manual

    if CRUISE_SPEED_MPS > 0:
        manual.MAX_SPEED_V = CRUISE_SPEED_MPS
    return manual.PurePursuit, manual.load_plan


# 開機自舉時，位姿必須落在那段路徑的起點附近才算數。示教路徑動輒一兩百公尺，
# 落在中段代表車不在它該在的站，載這張圖只會讓後續的判斷全部建在錯的前提上。
BOOT_START_TOLERANCE_M = 8.0

# 開機時等第一則位姿的窗。訂閱才剛建立，robot_pose 約 15 Hz —— 不等就會把
# 「訊息還沒到」當成「裝置上沒有圖」，於是起點檢查被靜默跳過。
BOOT_POSE_GRACE_S = 5.0


def bootstrap_pose(ros, aurora, registry, plan_loader, log=print):
    """
    開機時**不載圖**。只在已經有位姿的時候確認車在它該在的地方。

    以前這裡會載一張圖，因為 wait_for_topics 要求 robot_pose 有資料，而那要
    載圖之後才會有。代價是每次重啟都要付 60–80 秒的上傳加一次重定位，而重定位
    在現場會失敗（2026-09-03 實測 4 成功 / 12 失敗），失敗就整個起不來 ——
    為了一張還不知道要不要用的圖。

    地圖該在**投遞進來、知道要跑哪一段**之後才載，那正是 prepare_leg 在做的事。
    所以這裡只剩兩件事：

      * 裝置上已經有圖、位姿還在發（重啟 bridge 不會卸載裝置上的圖）——
        那就順便驗一下車還在 GBM_BOOT_LEG 說的地方，對不上就拒絕啟動。
      * 沒有位姿 —— 那就直接放行。第一次派車時 prepare_leg 會載圖並重定位，
        而那一次是有人真的要用它，失敗也才有意義。

    回傳 None 表示可以繼續；回傳字串表示拒絕啟動的理由。
    """
    boot_leg = os.environ.get("GBM_BOOT_LEG", "").strip()
    if not boot_leg:
        return None
    if not registry.known(boot_leg):
        return "GBM_BOOT_LEG=%r is not one of the taught legs" % boot_leg

    # 訂閱剛建立，第一則位姿還沒到 —— 那不代表裝置上沒有圖。不等一下就下結論，
    # 「車在不在該在的地方」這道檢查會在每次快速啟動時被靜默跳過，而那正是
    # 用來抓「有人把車移走了」的檢查。robot_pose 實測約 15 Hz，等幾秒足夠。
    deadline = time.time() + BOOT_POSE_GRACE_S
    pose, age = ros.get_pose()
    while (pose is None or age > MAX_POSE_AGE_S) and time.time() < deadline:
        time.sleep(0.2)
        pose, age = ros.get_pose()

    if pose is None or age > MAX_POSE_AGE_S:
        # 真的沒有位姿＝裝置上沒有載圖。這不是錯誤，只是還沒到載圖的時候。
        log("[bridge] boot: no map-frame pose yet; the first dispatch will load %s"
            % boot_leg)
        return None

    try:
        waypoints, cumulative = plan_loader(boot_leg)
    except Exception as error:
        return "cannot read the plan for %s: %r" % (boot_leg, error)

    placed = project_pose_onto_plan(waypoints, cumulative, pose[0], pose[1])
    if placed is None:
        return "there is a pose, but it is not on %s at all" % boot_leg
    if placed["arcM"] > BOOT_START_TOLERANCE_M:
        # 在這段路徑上，但不在起點 —— 車多半停在另一站。說出來，不要猜。
        return ("the pose sits %.1f m along %s, not at its start; "
                "the vehicle is probably not where GBM_BOOT_LEG says"
                % (placed["arcM"], boot_leg))
    log("[bridge] boot: already at the start of %s (%.1f m along, %.2f m off the path)"
        % (boot_leg, placed["arcM"], placed["lateralM"]))
    return None


def main():
    log = print
    if os.environ.get("GATEWAY_DEPLOY_ENV") == "production":
        sys.stderr.write("Real bridge in production requires signed physical approval; "
                         "refusing to start.\n")
        return 1

    registry = LegRegistry(os.path.join(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))), "legs.json"))

    wheels_off = os.environ.get("GBM_UNAPPROVED_WHEELS_OFF", "") == WHEELS_OFF_ACK
    if registry.mapping_status != "approved" and not wheels_off and CMD_VEL_TOPIC == REAL_CMD_VEL:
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
    plan_loader = lambda leg_id: load_plan(str(registry.plan_path(leg_id)))  # noqa: E731
    aurora = AuroraFacade(ros, registry, log=log, plan_loader=plan_loader)

    refused = bootstrap_pose(ros, aurora, registry, plan_loader, log=log)
    if refused:
        sys.stderr.write("Boot refused: %s\n" % refused)
        return 1

    missing = ros.wait_for_topics()
    if missing:
        sys.stderr.write("Required topics have no data: %s\n" % ", ".join(missing))
        sys.stderr.write("Refusing to start — a wrong topic name must fail loudly.\n")
        return 1

    supervised_m = supervised_travel_limit(log=log)
    follower = RouteFollower(
        ros,
        pure_pursuit_factory=lambda wp, cum: PurePursuit(wp, cum),
        plan_loader=plan_loader,
        log=log,
        max_travel_m=supervised_m,
        on_pose_untrusted=aurora.invalidate)
    can_drive = CMD_VEL_TOPIC == REAL_CMD_VEL
    if not can_drive:
        log("[bridge] cmd_vel is %r, not %r — this bridge CANNOT drive the base."
            % (CMD_VEL_TOPIC, REAL_CMD_VEL))
    if CRUISE_SPEED_MPS > 0:
        # 說出「生效值」和「代價」。只印一個數字的話，看 log 的人不會知道
        # 最小轉彎半徑和前視時間也跟著變了。
        log("[bridge] cruise speed %.2f m/s (min turn radius %.2f m, "
            "lookahead %.2f s) — tightest taught corner is 1.63 m"
            % (CRUISE_SPEED_MPS, CRUISE_SPEED_MPS / 0.6, 0.8 / CRUISE_SPEED_MPS))
    if supervised_m is not None:
        log("[bridge] SUPERVISED TEST: legs stop after %.1f m of travel "
            "(mappingStatus=%s). A person must be beside the vehicle."
            % (supervised_m, registry.mapping_status))
    backend = RealBackend(ros, follower, aurora, wheels_off, log=log,
                          can_drive_real_vehicle=can_drive,
                          plan_loader=plan_loader,
                          supervised_travel_m=supervised_m,
                          telemetry_plan_hint=os.environ.get("GBM_BOOT_LEG", "").strip() or None)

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
