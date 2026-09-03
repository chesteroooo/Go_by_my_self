#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
route_follower.py — 循跡後端（Phase 2）

刻意**不修改** `Detect/new_detect/route/ros_move_follow_route.py`。
那支是現役的手動工具，也是目前唯一的人為停車手段（空白鍵）；
改它等於拿最後一道保護冒險。這裡重用它的 `PurePursuit` 與調校常數，
自己跑控制迴圈。

★ ROS 互動全部經 `ros` 這個注入物件，所以整套安全邏輯可以用假 ROS
  在 Python 3.12 上測到底，不需要車、不需要 rospy。

★ safe-stop 的定義（依 ROBOT_INVENTORY.md §0.5.2 的調查結果）：

  底盤驅動 `Cmd_Vel_Callback` 直接把 twist 送 STM32，**ROS 層沒有任何
  cmd_vel 逾時看門狗**，而 STM32 韌體的逾時行為無法從程式碼確認。
  因此：

    1. 停止產生運動指令
    2. **持續**以控制頻率重複發零速（不是發一次）
    3. 用 odom 回授驗證車真的停了
    4. 停不下來 → SAFE_STOP_FAILED，不得謊報 cancelled success
    5. **絕不把「殺節點」當成停車手段** —— 節點死了就沒有人再發 /cmd_vel，
       車只會保持最後速度
    6. 只允許原地煞停並保持位姿，**不得倒車**（倒車會失去視覺重定位）
"""

from __future__ import annotations

import threading
import time

# 與手動工具共用同一組調校值。這裡不重新定義，避免兩份漂移。
MAX_SPEED_V = 0.6
MAX_TURN_W = 0.6
GOAL_TOL = 0.3
MAX_LATERAL = 3.0
LATERAL_HOLD_S = 1.0
RESNAP_M = 2.0
RESNAP_HOLD_S = 1.0
START_GRACE_S = 3.0
POSE_TIMEOUT = 1.5
RATE_HZ = 20

# safe-stop 參數
SAFE_STOP_HOLD_S = 2.0        # 至少持續發零速這麼久
SAFE_STOP_VERIFY_S = 3.0      # 等 odom 顯示停止的上限
STOPPED_SPEED_MPS = 0.02      # 低於此視為已停止

# 到站後的原地迴轉
#
# 示教路線是單向的：A_D 走到 D 時車頭朝著 A_D 的前進方向，而回程 D_A 的起點
# 車頭朝相反邊。不轉的話，下一段一開始就得倒車 —— 而倒車會失去視覺重定位
# （見本檔開頭 safe-stop 第 6 點）。
#
# 用 odom 偏航角量，不用地圖航向：迴轉發生在下一段的重定位**之前**，那時
# 位姿本來就可能是錯的，拿它來量等於用結論當前提。
TURN_AFTER_LEG_RAD = 3.141592653589793   # 180°
TURN_RATE_W = 0.4             # 迴轉角速度（MAX_TURN_W 是 0.6，留餘裕）
TURN_TOLERANCE_RAD = 0.09     # 約 5°，到這個範圍就算轉到了
TURN_TIMEOUT_S = 40.0         # 0.4 rad/s 轉 π 約需 8 秒，逾時是給打滑用的餘裕


class SafeStopFailed(Exception):
    """車沒有在期限內停下來。這是嚴重事實，必須往上傳成 failed/fault。"""

    code = "SAFE_STOP_FAILED"


class TurnUnavailable(Exception):
    """原地迴轉沒能完成。車已經到站，所以這不會讓那一段變成失敗。"""

    code = "TURN_UNAVAILABLE"


def _shortest_angle(delta: float) -> float:
    """
    把角度差收進 (-π, π]。

    偏航角在 ±π 會環繞：從 3.10 轉到 -3.10 實際只轉了約 0.08 rad，直接相減
    卻會得到 -6.2 —— 一次環繞就會讓累計轉角倒扣一整圈，車於是多轉一圈。
    """
    import math
    return (delta + math.pi) % (2 * math.pi) - math.pi


class RouteFollower:
    """
    單一 leg 的循跡執行。thread-safe：run_leg 在工作執行緒，
    request_cancel 可能同時被 bridge 的請求執行緒或 deadman 呼叫。
    """

    def __init__(self, ros, pure_pursuit_factory, plan_loader, log=print,
                 max_travel_m=None, on_pose_untrusted=None,
                 turn_after_leg_rad=TURN_AFTER_LEG_RAD) -> None:
        self.ros = ros
        self._make_pursuit = pure_pursuit_factory
        self._load_plan = plan_loader
        self.log = log
        # OFF_ROUTE 時通知上層「位姿不可信」。這是 aurora.invalidate() 唯一
        # 正當的觸發點 —— 之前它掛在 cancel 上，於是操作者按一次取消就等於
        # 宣告自己不知道車在哪。
        self._on_pose_untrusted = on_pose_untrusted
        # 到站後要轉多少。None = 不轉（測試與手動情境用）。
        self.turn_after_leg_rad = turn_after_leg_rad
        # 有人在旁邊監督的短距離測試用：走滿這個距離就安全停車。
        # 距離從**車出發的地方**起算，不是從 plan 的原點 —— 車可能已經在
        # 這段路徑的中間（實測開機時就在 A_D 的 2.7 m 處），從原點算會少走。
        self.max_travel_m = max_travel_m

        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._estop = threading.Event()
        self._thread = None

        self._state = "idle"
        self._leg_id = None
        self._progress = 0.0
        self._lateral = 0.0
        self._remain = 0.0
        self._outcome = None
        self._error_code = None
        self._turn_error = None

    # ------------------------------------------------------------ 狀態
    def _set(self, **fields) -> None:
        with self._lock:
            for key, value in fields.items():
                setattr(self, "_" + key, value)

    def status(self) -> dict:
        with self._lock:
            running = self._thread is not None and self._thread.is_alive()
            return {
                "state": self._state,
                "legId": self._leg_id,
                "progress": round(self._progress, 4),
                "lateralM": round(self._lateral, 3),
                "remainM": round(self._remain, 2),
                "running": running,
                "done": (not running) and self._outcome is not None,
                "outcome": self._outcome,
                "errorCode": self._error_code,
                "turnError": self._turn_error,
                "estop": self._estop.is_set(),
            }

    # ------------------------------------------------------------ e-stop
    def set_estop(self, engaged: bool) -> None:
        """
        手動 e-stop（有 TTY 時由鍵盤觸發）。

        注意：以 service 形式執行時沒有 TTY，這條路就不存在 ——
        自動化路徑的保護是 deadman watchdog 與**實體 e-stop**，不是這個。
        """
        if engaged:
            self._estop.set()
        else:
            self._estop.clear()

    # ------------------------------------------------------------ 啟動
    def start_leg(self, leg_id: str) -> dict:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return {"accepted": False, "errorCode": "LEG_ALREADY_RUNNING",
                        "state": self._state, "legId": self._leg_id}
        try:
            waypoints, cumulative = self._load_plan(leg_id)
        except Exception as error:
            self._set(state="fault", outcome="failed", error_code="PLAN_LOAD_FAILED")
            self.log("[follower] plan load failed for %s: %r" % (leg_id, error))
            return {"accepted": False, "errorCode": "PLAN_LOAD_FAILED"}

        self._cancel.clear()
        self._set(leg_id=leg_id, progress=0.0, lateral=0.0, remain=0.0,
                  outcome=None, error_code=None, turn_error=None, state="preparing")
        thread = threading.Thread(target=self._run_leg, args=(leg_id, waypoints, cumulative),
                                  name="route-follower", daemon=True)
        with self._lock:
            self._thread = thread
        thread.start()
        return {"accepted": True, "legId": leg_id, "state": "preparing"}

    # ------------------------------------------------------------ 主迴圈
    def _run_leg(self, leg_id, waypoints, cumulative) -> None:
        pursuit = self._make_pursuit(waypoints, cumulative)
        first_pose_at = None
        arc_at_start = None
        consecutive_bad = 0
        lateral_hold_ticks = max(int(LATERAL_HOLD_S * RATE_HZ), 1)
        period = 1.0 / RATE_HZ

        try:
            while not self.ros.is_shutdown():
                if self._cancel.is_set():
                    return self._finish_safe_stop("COMMAND_CANCELLED_SAFE")

                pose, pose_age = self.ros.get_pose()
                fresh = pose is not None and pose_age < POSE_TIMEOUT

                # e-stop 或位姿不新鮮 → 停車但不退出（比照手動工具）
                if self._estop.is_set() or not fresh:
                    self.ros.publish_cmd(0.0, 0.0)
                    self._set(state="safe_stopped" if self._estop.is_set() else "localizing")
                    self.ros.sleep(period)
                    continue

                if first_pose_at is None:
                    first_pose_at = self.ros.now()

                velocity, omega, info = pursuit.step(*pose)

                if info["done"]:
                    # ★ 到達也要確實停下來，不是只 break
                    self._sustain_zero(SAFE_STOP_HOLD_S)
                    self._verify_stopped()
                    self.log("[follower] leg %s reached goal" % leg_id)
                    # 迴轉排在回報 completed **之前**（車要先擺好姿勢再說到了），
                    # 但轉失敗不會把「已抵達」變成失敗 —— 車確實到了，那筆送件
                    # 該照常發收件碼。轉不動是另一件事，記在 log 與 turnError 裡。
                    self._turn_after_leg(leg_id)
                    self._set(state="at_stop", progress=1.0, remain=0.0,
                              outcome="completed", error_code=None)
                    return

                self._set(lateral=info["lateral"], remain=info["remain"],
                          progress=self._progress_from(pursuit, cumulative))

                # ★ 監督測試的距離上限。放在 publish_cmd 之前 —— 先確定不再
                #   下速度指令，再收尾。到達上限**不是** completed：這一段
                #   並沒有走完，回報完成會讓伺服器以為車到站了。
                if self.max_travel_m is not None:
                    arc = self._arc_from(pursuit, cumulative)
                    if arc_at_start is None:
                        arc_at_start = arc
                    travelled = arc - arc_at_start
                    if travelled >= self.max_travel_m:
                        self.log("[follower] supervised limit: travelled %.1f m of %s -> stop"
                                 % (travelled, leg_id))
                        return self._finish_safe_stop("SUPERVISED_TRAVEL_LIMIT")

                if info["lateral"] > MAX_LATERAL:
                    consecutive_bad += 1
                    within_grace = (self.ros.now() - first_pose_at) < START_GRACE_S
                    if within_grace or consecutive_bad < lateral_hold_ticks:
                        self.ros.publish_cmd(0.0, 0.0)      # 停著等位姿收斂，不退出
                        self._set(state="localizing")
                        self.ros.sleep(period)
                        continue
                    self.log("[follower] lateral %.1f m held over %.0f s -> stop"
                             % (info["lateral"], LATERAL_HOLD_S))
                    return self._finish_safe_stop("OFF_ROUTE")
                consecutive_bad = 0

                self.ros.publish_cmd(velocity, omega)
                self._set(state="moving")
                self.ros.sleep(period)

            # rospy 關閉 → 一樣要停車，不能就這樣離開
            return self._finish_safe_stop("ROS_SHUTDOWN")

        except SafeStopFailed:
            self._set(state="fault", outcome="failed", error_code=SafeStopFailed.code)
            self.log("[follower] SAFE STOP FAILED on leg %s" % leg_id)
        except Exception as error:
            # 失敗必須是終局事實；但離開前仍要盡力停車
            self.log("[follower] leg %s raised %r" % (leg_id, error))
            try:
                self._sustain_zero(SAFE_STOP_HOLD_S)
                self._verify_stopped()
                self._set(state="fault", outcome="failed",
                          error_code="FOLLOWER_EXECUTION_FAILED")
            except SafeStopFailed:
                self._set(state="fault", outcome="failed", error_code=SafeStopFailed.code)

    # ------------------------------------------------------------ 原地迴轉
    def _turn_after_leg(self, leg_id) -> None:
        """
        到站後原地轉 TURN_AFTER_LEG_RAD。**盡力而為**：轉不成只記錄，不改變
        這一段「已完成」的事實。

        轉不動的原因寫進 turnError，讓遙測看得到，而不是只留在 log 裡。
        """
        if self.turn_after_leg_rad is None:
            return
        try:
            self._set(turn_error=None)
            self._turn_in_place(self.turn_after_leg_rad)
            self.log("[follower] turned in place after %s" % leg_id)
        except SafeStopFailed:
            # 迴轉停不下來是嚴重的，這一個要往上傳成 fault。
            self._set(turn_error=SafeStopFailed.code)
            self.log("[follower] SAFE STOP FAILED while turning after %s" % leg_id)
        except Exception as error:
            self._set(turn_error=getattr(error, "code", "TURN_FAILED"))
            self.log("[follower] turn after %s did not finish: %r" % (leg_id, error))

    def _turn_in_place(self, radians: float) -> None:
        """
        原地轉指定弧度，用 odom 偏航角量實際轉了多少。

        沒有航向回授就拒絕轉：盲轉固定秒數等於把「應該轉了」當成「轉好了」，
        而下一段會從一個沒人驗證過的朝向開始。
        """
        start_yaw = self.ros.get_odom_yaw()
        if start_yaw is None:
            raise TurnUnavailable("no odom heading; refusing to turn blind")

        target = abs(radians)
        turned = 0.0
        previous = start_yaw
        omega = TURN_RATE_W if radians >= 0 else -TURN_RATE_W
        period = 1.0 / RATE_HZ
        deadline = self.ros.now() + TURN_TIMEOUT_S

        try:
            while True:
                if self._cancel.is_set() or self._estop.is_set():
                    raise TurnUnavailable("cancelled while turning")
                if self.ros.is_shutdown():
                    raise TurnUnavailable("ros shut down while turning")
                if self.ros.now() > deadline:
                    raise TurnUnavailable("turn did not finish within %.0fs" % TURN_TIMEOUT_S)

                yaw = self.ros.get_odom_yaw()
                if yaw is None:
                    raise TurnUnavailable("odom heading went away mid-turn")
                turned += _shortest_angle(yaw - previous)
                previous = yaw
                if abs(turned) >= target - TURN_TOLERANCE_RAD:
                    break

                # 直線速度一律 0 —— 這是原地轉，不是弧線。
                self.ros.publish_cmd(0.0, omega)
                self.ros.sleep(period)
        finally:
            # 不論成功、逾時、取消，都要確實停下來再離開。
            self._sustain_zero(SAFE_STOP_HOLD_S)
            self._verify_stopped()

    def _arc_from(self, pursuit, cumulative) -> float:
        """目前最近航點的累積里程（公尺）。讀不到就回 0，交給呼叫端判斷。"""
        try:
            return float(cumulative[pursuit.i_near])
        except Exception:
            return 0.0

    def _progress_from(self, pursuit, cumulative) -> float:
        try:
            total = float(cumulative[-1])
            if total <= 0:
                return 0.0
            return max(0.0, min(1.0, float(cumulative[pursuit.i_near]) / total))
        except Exception:
            return self._progress

    # ------------------------------------------------------------ safe-stop
    def _sustain_zero(self, seconds: float) -> None:
        """
        ★ 持續發零速，不是發一次。

        底盤沒有 ROS 層的 cmd_vel 逾時，單一則零速若遺失就沒有第二次機會。
        """
        period = 1.0 / RATE_HZ
        deadline = self.ros.now() + seconds
        while self.ros.now() < deadline:
            self.ros.publish_cmd(0.0, 0.0)
            self.ros.sleep(period)

    def _verify_stopped(self) -> None:
        """用 odom 回授確認車真的停了。停不下來就是 SAFE_STOP_FAILED。"""
        period = 1.0 / RATE_HZ
        deadline = self.ros.now() + SAFE_STOP_VERIFY_S
        while self.ros.now() < deadline:
            speed = self.ros.get_speed()
            if speed is not None and abs(speed) <= STOPPED_SPEED_MPS:
                return
            self.ros.publish_cmd(0.0, 0.0)     # 邊等邊繼續發
            self.ros.sleep(period)
        speed = self.ros.get_speed()
        if speed is None:
            # 沒有回授就無法宣稱已停止 —— 不得假設成功
            raise SafeStopFailed("no odom feedback; cannot confirm the vehicle stopped")
        if abs(speed) > STOPPED_SPEED_MPS:
            raise SafeStopFailed("vehicle still moving at %.3f m/s" % speed)

    def _finish_safe_stop(self, error_code: str) -> None:
        self._sustain_zero(SAFE_STOP_HOLD_S)
        self._verify_stopped()
        self._set(state="safe_stopped", outcome="failed", error_code=error_code)
        self.log("[follower] safe-stopped (%s)" % error_code)
        # 只有 OFF_ROUTE 是「位姿不可信」的證據：車以為自己在路徑上，實際卻
        # 持續離得很遠 —— 那多半是重定位定到了錯的地方。其他的停車原因
        # （操作者取消、ROS 關閉）都沒有說位姿有問題。
        if error_code == "OFF_ROUTE" and self._on_pose_untrusted is not None:
            try:
                self._on_pose_untrusted()
            except Exception as error:      # 回報位姿失效失敗不該蓋掉停車這件事
                self.log("[follower] on_pose_untrusted raised %r" % (error,))

    # ------------------------------------------------------------ 取消
    def request_cancel(self) -> dict:
        """
        Idempotent safe-stop。可與 run_leg 並行，也可能被 deadman 重複呼叫。

        沒有 leg 在跑時仍然會發零速並驗證 —— 「確認車是停的」本身就是有意義的操作。
        """
        self._cancel.set()
        with self._lock:
            thread = self._thread
        try:
            if thread is not None and thread.is_alive():
                thread.join(timeout=SAFE_STOP_HOLD_S + SAFE_STOP_VERIFY_S + 2.0)
                if thread.is_alive():
                    raise SafeStopFailed("follower thread did not stop")
                with self._lock:
                    state, error_code = self._state, self._error_code
                if error_code == SafeStopFailed.code:
                    return {"safeStop": False, "state": state, "errorCode": SafeStopFailed.code}
                return {"safeStop": True, "state": state}

            self._sustain_zero(SAFE_STOP_HOLD_S)
            self._verify_stopped()
            with self._lock:
                if self._state not in ("safe_stopped", "fault", "at_stop"):
                    self._state = "safe_stopped"
                state = self._state
            return {"safeStop": True, "state": state}
        except SafeStopFailed as error:
            self._set(state="fault", outcome="failed", error_code=SafeStopFailed.code)
            self.log("[follower] SAFE STOP FAILED: %s" % error)
            return {"safeStop": False, "state": "fault", "errorCode": SafeStopFailed.code}
