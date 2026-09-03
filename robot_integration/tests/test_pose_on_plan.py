"""
位姿投影用真實的示教路徑驗證 —— A_B 的 281 個航點、164.7 m。

自己編一條直線來測，只會證明我對自己的假資料算得對。
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))

from pose_on_plan import project_pose_onto_plan  # noqa: E402

PLAN = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "Detect", "new_detect", "route", "routes_A_B", "plan_A_B.csv")


def load_plan(path):
    """與 ros_move_follow_route.load_plan 相同的讀法，避免測試相依於 rospy。"""
    rows = np.loadtxt(path, delimiter=",", comments="#", encoding="utf-8")
    wp = rows[:, :2]
    seg = np.linalg.norm(np.diff(wp, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    return wp, cum


@unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
class PoseOnTheTaughtPath(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.wp, cls.cum = load_plan(PLAN)

    def test_a_waypoint_lands_on_its_own_mileage(self):
        """路徑上的點，里程就是它自己的累積距離，橫向偏差是零。"""
        for index in (0, 50, 140, len(self.wp) - 1):
            with self.subTest(index=index):
                x, y = self.wp[index]
                out = project_pose_onto_plan(self.wp, self.cum, x, y)
                self.assertIsNotNone(out)
                self.assertAlmostEqual(out["arcM"], float(self.cum[index]), delta=0.05)
                self.assertLess(out["lateralM"], 0.05)

    def test_progress_runs_from_zero_to_one(self):
        first = project_pose_onto_plan(self.wp, self.cum, *self.wp[0])
        last = project_pose_onto_plan(self.wp, self.cum, *self.wp[-1])
        self.assertAlmostEqual(first["progress"], 0.0, delta=0.01)
        self.assertAlmostEqual(last["progress"], 1.0, delta=0.01)

    def test_a_step_off_the_path_is_measured_not_hidden(self):
        """站在路徑旁一公尺：里程幾乎不變，lateralM 說出那一公尺。"""
        index = 120
        here = self.wp[index]
        forward = self.wp[index + 1] - here
        normal = np.array([-forward[1], forward[0]])
        normal = normal / np.linalg.norm(normal)
        out = project_pose_onto_plan(self.wp, self.cum, *(here + normal * 1.0))

        self.assertIsNotNone(out)
        self.assertAlmostEqual(out["lateralM"], 1.0, delta=0.05)
        self.assertAlmostEqual(out["arcM"], float(self.cum[index]), delta=0.3)

    def test_somewhere_else_entirely_reports_nothing(self):
        """離路徑太遠就不回報 —— 猜一個位置比說不知道更糟。"""
        x, y = self.wp[100]
        self.assertIsNone(project_pose_onto_plan(self.wp, self.cum, x + 40.0, y + 40.0))

    def test_between_two_waypoints_lands_between_their_mileages(self):
        """點距約 0.6 m，只取最近航點會有 0.3 m 誤差 —— 投影到線段才不會。"""
        index = 200
        middle = (self.wp[index] + self.wp[index + 1]) / 2.0
        out = project_pose_onto_plan(self.wp, self.cum, *middle)
        expected = (float(self.cum[index]) + float(self.cum[index + 1])) / 2.0

        self.assertLess(out["lateralM"], 0.02)
        self.assertAlmostEqual(out["arcM"], expected, delta=0.02)

    def test_a_path_with_no_length_has_no_position_on_it(self):
        wp = np.array([[1.0, 1.0], [1.0, 1.0]])
        cum = np.array([0.0, 0.0])
        self.assertIsNone(project_pose_onto_plan(wp, cum, 1.0, 1.0))



class IdlePositionReporting(unittest.TestCase):
    """
    停著的車該回報位置，但不該回報「正在跑」。這兩件事在遙測裡是分開的欄位，
    先前 legId 只在跑 leg 時才有值，於是車一停下來就從地圖上消失。
    """

    def _backend(self, running, loaded_leg, pose, pose_age=0.1, plan_hint=None):
        sys.path.insert(0, os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))
        import bridge

        wp, cum = load_plan(PLAN)
        follower = type("F", (), {"status": lambda self: {
            "state": "moving" if running else "at_stop", "legId": "A_B" if running else None,
            "progress": 0.5 if running else 0.0, "lateralM": 0.1 if running else 0.0,
            "running": running}})()
        aurora = type("A", (), {"status": lambda self: {"loadedLeg": loaded_leg, "localized": True}})()
        ros = type("R", (), {
            "get_pose": lambda self: (pose, pose_age),
            "get_speed": lambda self: 0.0,
            "get_voltage": lambda self: 24.5})()
        backend = bridge.RealBackend.__new__(bridge.RealBackend)
        backend.ros, backend.follower, backend.aurora = ros, follower, aurora
        backend.log = lambda *_: None
        backend.plan_loader = lambda leg_id: (wp, cum)
        backend.telemetry_plan_hint = plan_hint
        backend._plans = {}
        return backend, wp

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_a_parked_vehicle_still_says_where_it_is(self):
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg="A_B", pose=(wp[100][0], wp[100][1], 0.0))

        out = backend.telemetry()

        self.assertEqual(out["legId"], "A_B")
        self.assertIsNotNone(out["legProgress"])
        self.assertEqual(out["vehicleState"], "at_stop")

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_a_pose_far_from_the_loaded_map_reports_no_position(self):
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg="A_B",
                                   pose=(wp[100][0] + 60.0, wp[100][1] + 60.0, 0.0))

        self.assertIsNone(backend.telemetry()["legId"])

    def test_no_map_loaded_means_no_position(self):
        backend, _ = self._backend(running=False, loaded_leg=None, pose=(0.0, 0.0, 0.0))

        self.assertIsNone(backend.telemetry()["legId"])

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_an_old_pose_is_treated_as_no_pose(self):
        """
        get_pose() 記著最後一筆、永遠不過期，而換圖期間位姿會停 60–80 秒。
        拿那一筆去報位置，等於把車畫在它早就離開的地方。
        """
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg="A_B",
                                   pose=(wp[100][0], wp[100][1], 0.0), pose_age=90.0)

        out = backend.telemetry()

        self.assertIsNone(out["legId"])
        self.assertEqual(out["poseAgeS"], 90.0)

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_a_pose_from_a_moment_ago_is_still_good(self):
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg="A_B",
                                   pose=(wp[100][0], wp[100][1], 0.0), pose_age=1.5)

        self.assertEqual(backend.telemetry()["legId"], "A_B")

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_a_running_leg_still_reports_the_follower_not_the_pose(self):
        # 跑的時候要用循跡器的進度：那是它正在追的那條線，不是最近的一點。
        backend, _ = self._backend(running=True, loaded_leg="A_B", pose=(0.0, 0.0, 0.0))

        out = backend.telemetry()

        self.assertEqual(out["legId"], "A_B")
        self.assertEqual(out["legProgress"], 0.5)


    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_after_a_restart_the_boot_hint_still_places_the_vehicle(self):
        """
        重啟 bridge 不會卸載裝置上的圖，位姿照樣在發 —— 但 aurora 那一側誠實地
        說「我這個行程沒載過圖」。少了提示值，網站就會在重啟後看不到停著的車。

        提示值只用來決定「拿哪條路徑量位姿」，不會被當成「裝置上載了什麼圖」：
        後者猜錯會讓車在錯的地圖上開。
        """
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg=None,
                                   pose=(wp[100][0], wp[100][1], 0.0), plan_hint="A_B")

        self.assertEqual(backend.telemetry()["legId"], "A_B")

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_the_hint_is_still_checked_against_the_pose(self):
        """提示值不是免死金牌 —— 位姿離那條路太遠就照樣回不知道。"""
        wp, _ = load_plan(PLAN)
        backend, _ = self._backend(running=False, loaded_leg=None,
                                   pose=(wp[100][0] + 60.0, wp[100][1] + 60.0, 0.0),
                                   plan_hint="A_B")

        self.assertIsNone(backend.telemetry()["legId"])

if __name__ == "__main__":
    unittest.main()
