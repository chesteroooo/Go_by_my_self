"""
開機自舉：先載一張圖，讓地圖座標系的位姿存在。

這是一個真的迴圈，2026-09-02 在車上量到的：bridge 的 wait_for_topics 要有
robot_pose 才肯啟動，而 robot_pose 要載入地圖之後才會發（實測 ~15 Hz），
載地圖又是 bridge 自己在做的事。所以開機時得先自己載一次。
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))

import bridge  # noqa: E402
from aurora_facade import AuroraError  # noqa: E402

PLAN = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
    "Detect", "new_detect", "route", "routes_A_B", "plan_A_B.csv")


def load_plan(path):
    rows = np.loadtxt(path, delimiter=",", comments="#", encoding="utf-8")
    wp = rows[:, :2]
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(wp, axis=0), axis=1))])
    return wp, cum


class FakeAurora:
    def __init__(self, error=None):
        self.error = error
        self.prepared = []

    def prepare_leg(self, leg_id):
        self.prepared.append(leg_id)
        if self.error:
            raise self.error
        return {"ready": True}


class FakeRos:
    def __init__(self, pose, age=0.1):
        self._pose, self._age = pose, age

    def get_pose(self):
        return self._pose, self._age


class FakeRegistry:
    def known(self, leg_id):
        return leg_id in ("A_B", "B_A")


@unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
class BootBootstrap(unittest.TestCase):
    def setUp(self):
        self.wp, self.cum = load_plan(PLAN)
        self.loader = lambda leg_id: (self.wp, self.cum)
        os.environ.pop("GBM_BOOT_LEG", None)

    def tearDown(self):
        os.environ.pop("GBM_BOOT_LEG", None)

    def _run(self, aurora, ros):
        return bridge.bootstrap_pose(ros, aurora, FakeRegistry(), self.loader, log=lambda *_: None)

    def test_without_a_boot_leg_nothing_is_loaded(self):
        """沒設就照舊 —— 猜一張圖會讓車以為自己在別的站。"""
        aurora = FakeAurora()

        self.assertIsNone(self._run(aurora, FakeRos((0.0, 0.0, 0.0))))
        self.assertEqual(aurora.prepared, [])

    def test_at_the_start_of_the_boot_leg_it_proceeds(self):
        os.environ["GBM_BOOT_LEG"] = "A_B"
        aurora = FakeAurora()
        ros = FakeRos((self.wp[0][0], self.wp[0][1], 0.0))

        self.assertIsNone(self._run(aurora, ros))
        self.assertEqual(aurora.prepared, ["A_B"])

    def test_parked_halfway_down_the_leg_is_refused(self):
        """在這條路上但不在起點 —— 車多半停在另一站，說出來而不是繼續。"""
        os.environ["GBM_BOOT_LEG"] = "A_B"
        here = self.wp[len(self.wp) // 2]
        ros = FakeRos((here[0], here[1], 0.0))

        refused = self._run(FakeAurora(), ros)

        self.assertIsNotNone(refused)
        self.assertIn("not at its start", refused)

    def test_a_pose_nowhere_near_the_leg_is_refused(self):
        os.environ["GBM_BOOT_LEG"] = "A_B"
        ros = FakeRos((self.wp[0][0] + 80.0, self.wp[0][1] + 80.0, 0.0))

        self.assertIn("not on A_B", self._run(FakeAurora(), ros))

    def test_an_unknown_boot_leg_is_refused_before_anything_loads(self):
        os.environ["GBM_BOOT_LEG"] = "Z_Q"
        aurora = FakeAurora()

        self.assertIn("not one of the taught legs", self._run(aurora, FakeRos((0.0, 0.0, 0.0))))
        self.assertEqual(aurora.prepared, [])

    def test_a_failed_localization_refuses_with_its_code(self):
        os.environ["GBM_BOOT_LEG"] = "A_B"
        aurora = FakeAurora(error=AuroraError("RELOCALIZATION_TIMEOUT", "no result"))

        self.assertIn("RELOCALIZATION_TIMEOUT", self._run(aurora, FakeRos((0.0, 0.0, 0.0))))

    def test_a_stale_pose_after_loading_is_refused(self):
        os.environ["GBM_BOOT_LEG"] = "A_B"
        ros = FakeRos((self.wp[0][0], self.wp[0][1], 0.0), age=120.0)

        self.assertIn("no fresh pose", self._run(FakeAurora(), ros))


if __name__ == "__main__":
    unittest.main()


class SupervisedTestGate(unittest.TestCase):
    """
    監督測試的閘門：兩個環境變數都要對，距離要在範圍內。

    重點不只是「設錯要擋下來」，而是**擋下來要說出原因**。設了卻安靜失效
    的話，人會以為車有 20 公尺的上限，而其實根本沒有上限。
    """

    def _limit(self, **environ):
        said = []
        value = bridge.supervised_travel_limit(environ=environ, log=said.append)
        return value, " ".join(said)

    def test_both_variables_together_give_the_limit(self):
        value, _ = self._limit(GBM_SUPERVISED_ACK="i-am-beside-the-vehicle",
                               GBM_SUPERVISED_TEST_M="20")
        self.assertEqual(value, 20.0)

    def test_neither_variable_means_no_supervised_test(self):
        value, said = self._limit()
        self.assertIsNone(value)
        self.assertEqual(said, "", "saying nothing is right when nothing was asked for")

    def test_a_distance_without_the_acknowledgement_is_refused_out_loud(self):
        value, said = self._limit(GBM_SUPERVISED_TEST_M="20")
        self.assertIsNone(value)
        self.assertIn("GBM_SUPERVISED_ACK", said)

    def test_a_wrong_acknowledgement_is_refused(self):
        value, said = self._limit(GBM_SUPERVISED_ACK="yes",
                                  GBM_SUPERVISED_TEST_M="20")
        self.assertIsNone(value)
        self.assertIn("GBM_SUPERVISED_ACK", said)

    def test_a_distance_that_is_not_a_number_is_refused(self):
        value, said = self._limit(GBM_SUPERVISED_ACK="i-am-beside-the-vehicle",
                                  GBM_SUPERVISED_TEST_M="twenty")
        self.assertIsNone(value)
        self.assertIn("not a number", said)

    def test_an_extra_zero_does_not_authorise_the_whole_leg(self):
        """手滑打成 200 不該變成放行整段路。"""
        value, said = self._limit(GBM_SUPERVISED_ACK="i-am-beside-the-vehicle",
                                  GBM_SUPERVISED_TEST_M="200")
        self.assertIsNone(value)
        self.assertIn("outside", said)

    def test_zero_and_negative_are_refused(self):
        for bad in ("0", "-5"):
            with self.subTest(distance=bad):
                value, _ = self._limit(GBM_SUPERVISED_ACK="i-am-beside-the-vehicle",
                                       GBM_SUPERVISED_TEST_M=bad)
                self.assertIsNone(value)
