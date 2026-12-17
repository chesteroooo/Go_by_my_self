#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 2 循跡後端測試 —— 不需要 ROS、不需要車。

重點在 safe-stop 的**失敗**路徑：底盤沒有 ROS 層的 cmd_vel 逾時，
所以「發一次零速就當作停好了」是不成立的假設（見 ROBOT_INVENTORY.md §0.5.2）。
"""

from __future__ import annotations

import sys
import threading
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

from route_follower import (  # noqa: E402
    MAX_LATERAL,
    POSE_TIMEOUT,
    TURN_RATE_W,
    RouteFollower,
    SafeStopFailed,
)

QUIET = lambda *args, **kwargs: None  # noqa: E731


class FakeRos:
    """假 ROS，虛擬時鐘。sleep 只推進時間，所以測試是即時的。"""

    def __init__(self, speed=0.0, pose=(0.0, 0.0, 0.0), pose_age=0.0,
                 odom_yaw=0.0):
        self.lock = threading.Lock()
        self.time = 1000.0
        self.commands = []            # [(v, w)]
        self.shutdown = False
        self._speed = speed
        self._pose = pose
        self._pose_age = pose_age
        self._odom_yaw = odom_yaw     # None = 沒有航向回授
        self.stop_after_zero_commands = None   # 收到幾則零速後，odom 才顯示停止

    # -- follower 用的介面
    def is_shutdown(self):
        with self.lock:
            return self.shutdown

    def now(self):
        with self.lock:
            return self.time

    def sleep(self, seconds):
        with self.lock:
            self.time += seconds

    def publish_cmd(self, v, w):
        import math
        with self.lock:
            self.commands.append((v, w))
            if w != 0.0 and self._odom_yaw is not None:
                # 以 RATE_HZ 的週期積分，並且真的讓角度在 ±pi 環繞 ——
                # 環繞是這段程式最容易錯的地方，假 ROS 不該把它藏起來。
                self._odom_yaw += w * (1.0 / 20)
                self._odom_yaw = (self._odom_yaw + math.pi) % (2 * math.pi) - math.pi
            if (self.stop_after_zero_commands is not None
                    and v == 0.0 and w == 0.0
                    and self.zero_count_locked() >= self.stop_after_zero_commands):
                self._speed = 0.0

    def zero_count_locked(self):
        return sum(1 for v, w in self.commands if v == 0.0 and w == 0.0)

    def get_pose(self):
        with self.lock:
            return self._pose, self._pose_age

    def get_speed(self):
        with self.lock:
            return self._speed

    def get_odom_yaw(self):
        with self.lock:
            return self._odom_yaw

    # -- 測試用
    def set(self, **fields):
        with self.lock:
            for key, value in fields.items():
                setattr(self, "_" + key if key in ("speed", "pose", "pose_age") else key, value)

    @property
    def zero_commands(self):
        with self.lock:
            return self.zero_count_locked()

    @property
    def last_command(self):
        with self.lock:
            return self.commands[-1] if self.commands else None


class FakePursuit:
    """可控的 pure pursuit 替身。"""

    def __init__(self, steps_to_goal=5, lateral=0.05, start_index=0):
        # start_index：車不見得從路徑起點出發（真車開機時就在 A_D 的 2.7 m 處）。
        self.start_index = start_index
        self.i_near = start_index
        self.steps = 0
        self.steps_to_goal = steps_to_goal
        self.lateral = lateral

    def step(self, x, y, yaw):
        self.steps += 1
        self.i_near = min(self.start_index + self.steps, 99)
        done = self.steps >= self.steps_to_goal
        return 0.5, 0.1, {"done": done, "lateral": self.lateral,
                          "remain": max(0.0, self.steps_to_goal - self.steps),
                          "resnap": False}


def build(ros, pursuit=None, cumulative=None, max_travel_m=None,
          on_pose_untrusted=None, turn_after_leg_rad=None):
    pursuit = pursuit or FakePursuit()
    cumulative = cumulative if cumulative is not None else list(range(100))
    follower = RouteFollower(
        ros,
        pure_pursuit_factory=lambda wp, cum: pursuit,
        plan_loader=lambda leg_id: ([(0, 0)], cumulative),
        log=QUIET,
        max_travel_m=max_travel_m,
        on_pose_untrusted=on_pose_untrusted,
        turn_after_leg_rad=turn_after_leg_rad)
    return follower, pursuit


def wait_for_commands(ros, count=1, timeout=10.0):
    """
    等到控制迴圈真的送出指令為止。

    用固定的 sleep 當同步手段在忙碌的機器上會太短：迴圈還沒開始跑就被推進到
    下一步，測到的就不是想測的那個狀態。這裡等的是可觀察的事實。
    """
    waiter = threading.Event()
    for _ in range(int(timeout * 200)):
        with ros.lock:
            if len(ros.commands) >= count:
                return True
        waiter.wait(0.005)
    return False


def wait_done(follower, timeout=10.0):
    deadline = threading.Event()
    for _ in range(int(timeout * 200)):
        if follower.status()["done"]:
            return True
        deadline.wait(0.005)
    return follower.status()["done"]


class ReachingGoal(unittest.TestCase):
    def test_completed_and_sustains_zero_velocity(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros)
        follower.start_leg("A_B")
        self.assertTrue(wait_done(follower))

        status = follower.status()
        self.assertEqual(status["outcome"], "completed")
        self.assertEqual(status["state"], "at_stop")
        self.assertEqual(ros.last_command, (0.0, 0.0))
        # ★ 不是發一次就算 —— 必須持續發
        self.assertGreater(ros.zero_commands, 10,
                           "safe-stop must publish zero repeatedly, not once")

    def test_never_commands_reverse(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros)
        follower.start_leg("A_B")
        wait_done(follower)
        self.assertTrue(all(v >= 0.0 for v, _ in ros.commands),
                        "safe-stop and driving must never command reverse")


class SupervisedTravelLimit(unittest.TestCase):
    """
    有人站在車旁的短距離測試：走滿設定的公尺數就安全停車。

    cumulative = range(100)，所以 cumulative[i_near] 就是「第幾公尺」。
    """

    def test_it_stops_after_the_configured_distance(self):
        ros = FakeRos(speed=0.0)
        # steps_to_goal 遠大於上限 —— 這一段不會被走完
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=500),
                            max_travel_m=5.0)
        follower.start_leg("A_D")
        self.assertTrue(wait_done(follower))

        status = follower.status()
        self.assertEqual(status["errorCode"], "SUPERVISED_TRAVEL_LIMIT")
        self.assertEqual(status["state"], "safe_stopped")
        self.assertEqual(ros.last_command, (0.0, 0.0))
        self.assertGreater(ros.zero_commands, 10, "safe-stop must keep publishing zero")

    def test_hitting_the_limit_is_not_reported_as_completed(self):
        """
        回報 completed 等於告訴伺服器車到站了 —— 它會把車的位置記成終點站，
        而車其實只走了 20 公尺。這個錯誤會一路傳到下一次派車挑錯地圖。
        """
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=500),
                            max_travel_m=5.0)
        follower.start_leg("A_D")
        wait_done(follower)

        self.assertEqual(follower.status()["outcome"], "failed")
        self.assertNotEqual(follower.status()["state"], "at_stop")

    def test_the_distance_is_measured_from_where_the_vehicle_started(self):
        """
        車開機時就已經在 A_D 的 2.7 m 處。從 plan 原點起算的話，設 20 m
        只會走 17.3 m —— 少走的那一段正是操作者以為自己買到的餘裕。
        """
        ros = FakeRos(speed=0.0)
        pursuit = FakePursuit(steps_to_goal=500, start_index=30)
        follower, _ = build(ros, pursuit=pursuit, max_travel_m=5.0)
        follower.start_leg("A_D")
        self.assertTrue(wait_done(follower))

        # 從第 30 公尺出發、走 5 公尺 → 停在 35 公尺附近，而不是 5 公尺處
        self.assertGreaterEqual(pursuit.i_near, 35)
        self.assertLess(pursuit.i_near, 38)

    def test_without_a_limit_the_leg_still_runs_to_the_goal(self):
        """沒設上限時行為必須完全不變。"""
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros)
        follower.start_leg("A_B")
        self.assertTrue(wait_done(follower))

        self.assertEqual(follower.status()["outcome"], "completed")


class SafeStopFailure(unittest.TestCase):
    """★ 車停不下來時，絕不能回報成功。"""

    def test_persistent_motion_reports_safe_stop_failed(self):
        ros = FakeRos(speed=0.4)          # odom 一直說還在動
        follower, _ = build(ros)
        follower.start_leg("A_B")
        self.assertTrue(wait_done(follower))

        status = follower.status()
        self.assertEqual(status["outcome"], "failed")
        self.assertEqual(status["errorCode"], SafeStopFailed.code)
        self.assertEqual(status["state"], "fault")

    def test_missing_odom_feedback_is_not_treated_as_stopped(self):
        ros = FakeRos(speed=None)         # 完全沒有回授
        follower, _ = build(ros)
        follower.start_leg("A_B")
        self.assertTrue(wait_done(follower))
        self.assertEqual(follower.status()["errorCode"], SafeStopFailed.code)

    def test_cancel_reports_failure_when_vehicle_keeps_moving(self):
        ros = FakeRos(speed=0.4)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        result = follower.request_cancel()
        self.assertFalse(result["safeStop"])
        self.assertEqual(result["errorCode"], SafeStopFailed.code)

    def test_vehicle_that_stops_late_still_succeeds(self):
        ros = FakeRos(speed=0.4)
        ros.stop_after_zero_commands = 5   # 發了幾則零速之後才真的停
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        result = follower.request_cancel()
        self.assertTrue(result["safeStop"])
        self.assertEqual(result["state"], "safe_stopped")


class Cancellation(unittest.TestCase):
    def test_cancel_stops_a_long_leg(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        result = follower.request_cancel()

        self.assertTrue(result["safeStop"])
        status = follower.status()
        self.assertEqual(status["outcome"], "failed")
        self.assertEqual(status["errorCode"], "COMMAND_CANCELLED_SAFE")
        self.assertEqual(ros.last_command, (0.0, 0.0))

    def test_cancel_is_idempotent(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        for _ in range(3):
            self.assertTrue(follower.request_cancel()["safeStop"])

    def test_cancel_with_no_leg_still_verifies_the_vehicle_is_stopped(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros)
        result = follower.request_cancel()
        self.assertTrue(result["safeStop"])
        self.assertGreater(ros.zero_commands, 0,
                           "cancel must assert zero velocity even with no active leg")

    def test_second_start_while_running_is_refused(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        second = follower.start_leg("B_C")
        self.assertFalse(second["accepted"])
        self.assertEqual(second["errorCode"], "LEG_ALREADY_RUNNING")
        follower.request_cancel()


class ExistingGuardsPreserved(unittest.TestCase):
    """手動工具的四項保護必須原樣保留。"""

    def test_stale_pose_stops_but_does_not_exit(self):
        ros = FakeRos(speed=0.0, pose_age=POSE_TIMEOUT + 1.0)
        follower, pursuit = build(ros, pursuit=FakePursuit(steps_to_goal=3))
        follower.start_leg("A_B")

        for _ in range(400):
            if ros.zero_commands > 5:
                break
            threading.Event().wait(0.005)

        self.assertGreater(ros.zero_commands, 5, "stale pose must command zero")
        self.assertEqual(pursuit.steps, 0, "pursuit must not run on a stale pose")
        self.assertFalse(follower.status()["done"], "stale pose must not end the leg")
        follower.request_cancel()

    def test_estop_commands_zero_immediately(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        follower.set_estop(True)

        for _ in range(400):
            if ros.last_command == (0.0, 0.0):
                break
            threading.Event().wait(0.005)
        self.assertEqual(ros.last_command, (0.0, 0.0))
        self.assertTrue(follower.status()["estop"])
        follower.request_cancel()

    def test_sustained_lateral_excursion_ends_as_off_route(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000,
                                                     lateral=MAX_LATERAL + 1.0))
        follower.start_leg("A_B")
        self.assertTrue(wait_done(follower))
        status = follower.status()
        self.assertEqual(status["errorCode"], "OFF_ROUTE")
        self.assertEqual(status["state"], "safe_stopped")

    def test_ros_shutdown_safe_stops_instead_of_exiting_silently(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10_000))
        follower.start_leg("A_B")
        self.assertTrue(wait_for_commands(ros), "follower never started publishing")
        ros.set(shutdown=True)
        self.assertTrue(wait_done(follower))
        status = follower.status()
        self.assertEqual(status["errorCode"], "ROS_SHUTDOWN")
        self.assertEqual(ros.last_command, (0.0, 0.0))


class PlanLoading(unittest.TestCase):
    def test_plan_load_failure_is_reported_not_swallowed(self):
        ros = FakeRos(speed=0.0)
        follower = RouteFollower(
            ros,
            pure_pursuit_factory=lambda wp, cum: FakePursuit(),
            plan_loader=lambda leg_id: (_ for _ in ()).throw(FileNotFoundError(leg_id)),
            log=QUIET)
        result = follower.start_leg("A_B")
        self.assertFalse(result["accepted"])
        self.assertEqual(result["errorCode"], "PLAN_LOAD_FAILED")


if __name__ == "__main__":
    unittest.main(verbosity=2)


class PoseTrustIsSeparateFromStopping(unittest.TestCase):
    """
    ★ 「車停下來了」與「我不知道車在哪」是兩件事。

    2026-09-02 真車實測：操作者在網站上按取消，bridge 順手把 Aurora 的
    localized 歸零，於是之後每一筆遙測的 quality 都是 invalid，網站在地圖上
    再也找不到車 —— 而按下取消的那一刻橫向偏差只有 0.06 m，位姿好得很。
    """

    def test_an_operator_cancel_does_not_declare_the_pose_untrustworthy(self):
        ros = FakeRos(speed=0.0)
        called = []
        # FakeRos.sleep 只推進虛擬時間、不真的等，500 步幾毫秒就跑完，
        # 快的機器上 leg 會在 request_cancel 之前就「到達」。讓它永遠到不了。
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=10 ** 9),
                            on_pose_untrusted=lambda: called.append(True))
        follower.start_leg("A_D")
        self.assertTrue(wait_for_commands(ros, count=3))
        follower.request_cancel()
        wait_done(follower)

        self.assertEqual(follower.status()["errorCode"], "COMMAND_CANCELLED_SAFE")
        self.assertEqual(called, [], "cancelling a delivery says nothing about localization")

    def test_a_sustained_lateral_excursion_does_declare_it(self):
        """車以為自己在路徑上、實際持續離很遠 —— 那才是重定位定錯了。"""
        ros = FakeRos(speed=0.0)
        called = []
        follower, _ = build(ros, pursuit=FakePursuit(steps_to_goal=500, lateral=99.0),
                            on_pose_untrusted=lambda: called.append(True))
        follower.start_leg("A_D")
        wait_done(follower)

        self.assertEqual(follower.status()["errorCode"], "OFF_ROUTE")
        self.assertEqual(called, [True])

    def test_reaching_the_goal_does_not_declare_it(self):
        ros = FakeRos(speed=0.0)
        called = []
        follower, _ = build(ros, on_pose_untrusted=lambda: called.append(True))
        follower.start_leg("A_B")
        wait_done(follower)

        self.assertEqual(follower.status()["outcome"], "completed")
        self.assertEqual(called, [])


class TurnInPlaceAfterEachLeg(unittest.TestCase):
    """
    示教路線是單向的：走到終點時車頭朝著前進方向，回程那一段的起點卻朝反邊。
    不轉的話下一段一開始就得倒車，而倒車會失去視覺重定位。

    用 odom 偏航角量，不用地圖航向 —— 迴轉發生在下一段重定位**之前**，
    那時位姿本來就可能是錯的，拿它來量等於用結論當前提。
    """

    import math as _math
    PI = _math.pi

    def test_it_turns_about_180_degrees_and_then_stops(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, turn_after_leg_rad=self.PI)
        follower.start_leg("A_D")
        self.assertTrue(wait_done(follower))

        self.assertAlmostEqual(abs(ros.get_odom_yaw()), self.PI, delta=0.15)
        self.assertEqual(ros.last_command, (0.0, 0.0))

    def test_turning_never_commands_forward_motion(self):
        """
        原地轉就是原地轉 —— 帶著直線速度會變成畫弧，車會離開站點。

        只看迴轉自己發的指令：行駛階段本來就會同時有直線與角速度，把兩者
        混在一起檢查，測到的不是這件事。
        """
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, turn_after_leg_rad=self.PI)
        follower.start_leg("A_D")
        wait_done(follower)

        turning = [(v, w) for v, w in ros.commands if abs(w) == TURN_RATE_W]
        self.assertTrue(turning, "the turn must actually have issued commands")
        self.assertTrue(all(v == 0.0 for v, _ in turning),
                        "an in-place turn must have zero linear velocity")

    def test_the_leg_is_still_completed_after_turning(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, turn_after_leg_rad=self.PI)
        follower.start_leg("A_D")
        wait_done(follower)

        status = follower.status()
        self.assertEqual(status["outcome"], "completed")
        self.assertEqual(status["state"], "at_stop")
        self.assertIsNone(status["turnError"])

    def test_no_heading_feedback_refuses_to_turn_but_keeps_the_arrival(self):
        """
        盲轉固定秒數等於把「應該轉了」當成「轉好了」，下一段會從一個沒人
        驗證過的朝向出發。但車確實到站了 —— 那筆送件該照常發收件碼。
        """
        ros = FakeRos(speed=0.0, odom_yaw=None)
        follower, _ = build(ros, turn_after_leg_rad=self.PI)
        follower.start_leg("A_D")
        self.assertTrue(wait_done(follower))

        status = follower.status()
        self.assertEqual(status["outcome"], "completed", "arrival is a fact; the turn is not")
        self.assertEqual(status["turnError"], "TURN_UNAVAILABLE")

    def test_the_angle_wrap_does_not_cost_a_whole_extra_turn(self):
        """
        偏航角在 ±π 環繞：從 3.10 轉到 -3.10 實際只轉了 0.08 rad，直接相減
        會得到 -6.2。少了收斂處理，累計轉角會倒扣一整圈，車就多轉一圈。
        起始角刻意設在環繞點附近，讓這件事一定會發生。
        """
        ros = FakeRos(speed=0.0, odom_yaw=3.10)
        follower, _ = build(ros, turn_after_leg_rad=self.PI)
        follower.start_leg("A_D")
        self.assertTrue(wait_done(follower))

        turning = [w for v, w in ros.commands if w != 0.0]
        # π / 0.4 rad/s ≈ 8 秒 ≈ 157 個週期。多轉一圈會是這個的三倍。
        self.assertLess(len(turning), 250,
                        "wrapping at ±pi must not add an extra revolution")

    def test_no_turn_configured_means_no_turning_commands(self):
        ros = FakeRos(speed=0.0)
        follower, _ = build(ros, turn_after_leg_rad=None)
        follower.start_leg("A_B")
        wait_done(follower)

        self.assertTrue(all(w == 0.0 or v > 0.0 for v, w in ros.commands))
