"""
開機自舉：**不載圖**，只在已經有位姿時確認車在它該在的地方。

原本開機會載一張圖，因為 wait_for_topics 要求 robot_pose 有資料，而那要載圖
之後才會有。代價是每次重啟都要付 60–80 秒上傳加一次重定位，而重定位在現場
會失敗（2026-09-03 實測 4 成功 / 12 失敗），失敗就整個起不來 —— 全都是為了
一張還不知道要不要用的圖。

圖改成投遞進來、知道要跑哪一段之後才載（prepare_leg）。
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
    def __init__(self, pose, age=0.1, arrives_after_calls=0):
        self._pose, self._age = pose, age
        # 模擬「訂閱剛建立、第一則位姿還沒到」：前幾次讀取回 None。
        self._calls = 0
        self._arrives_after = arrives_after_calls

    def get_pose(self):
        self._calls += 1
        if self._calls <= self._arrives_after:
            return None, float("inf")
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

    def test_at_the_start_of_the_boot_leg_it_proceeds_without_loading(self):
        os.environ["GBM_BOOT_LEG"] = "A_B"
        aurora = FakeAurora()
        ros = FakeRos((self.wp[0][0], self.wp[0][1], 0.0))

        self.assertIsNone(self._run(aurora, ros))
        self.assertEqual(aurora.prepared, [],
                         "boot must never load a map — that is what dispatch is for")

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

    def test_an_unknown_boot_leg_is_refused_before_anything_else(self):
        os.environ["GBM_BOOT_LEG"] = "Z_Q"
        aurora = FakeAurora()

        self.assertIn("not one of the taught legs", self._run(aurora, FakeRos((0.0, 0.0, 0.0))))
        self.assertEqual(aurora.prepared, [])

    def test_no_pose_at_all_still_starts(self):
        """
        裝置上沒有圖就沒有位姿。那不是錯誤，只是還沒到載圖的時候 —— 拒絕啟動
        會讓一台剛開機的車連遙測都上不了線。
        """
        os.environ["GBM_BOOT_LEG"] = "A_B"
        aurora = FakeAurora()

        self.assertIsNone(self._run(aurora, FakeRos(None, age=float("inf"))))
        self.assertEqual(aurora.prepared, [])

    def test_a_stale_pose_is_treated_as_no_pose_and_still_starts(self):
        """換圖期間位姿會停 60–80 秒。舊的那一筆不能拿來驗證位置。"""
        os.environ["GBM_BOOT_LEG"] = "A_B"
        # 位置刻意放在半路 —— 若誤用這筆舊位姿，會以「不在起點」拒絕啟動。
        here = self.wp[len(self.wp) // 2]
        ros = FakeRos((here[0], here[1], 0.0), age=120.0)

        self.assertIsNone(self._run(FakeAurora(), ros))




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


class BootWaitsForTheFirstPose(unittest.TestCase):
    """
    訂閱剛建立時第一則位姿還沒到。不等就下結論的話，「車在不在該在的地方」
    這道檢查會在每次快速啟動時被靜默跳過 —— 而它正是用來抓「有人把車移走了」。
    """

    def setUp(self):
        self.wp, self.cum = load_plan(PLAN)
        self.loader = lambda leg_id: (self.wp, self.cum)
        os.environ["GBM_BOOT_LEG"] = "A_B"
        self.addCleanup(lambda: os.environ.pop("GBM_BOOT_LEG", None))

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_a_late_first_pose_is_still_checked(self):
        here = self.wp[len(self.wp) // 2]          # 半路：若真的檢查了就會被拒絕
        ros = FakeRos((here[0], here[1], 0.0), arrives_after_calls=3)

        refused = bridge.bootstrap_pose(ros, FakeAurora(), FakeRegistry(),
                                        self.loader, log=lambda *_: None)

        self.assertIsNotNone(refused, "the check must not be skipped just because the "
                                      "first pose was a moment late")
        self.assertIn("not at its start", refused)

    @unittest.skipUnless(os.path.exists(PLAN), "plan_A_B.csv not in this checkout")
    def test_giving_up_waiting_still_starts(self):
        """真的一直沒有位姿（裝置上沒圖）—— 放行，第一次派車再載。"""
        ros = FakeRos(None, age=float("inf"))
        saved = bridge.BOOT_POSE_GRACE_S
        bridge.BOOT_POSE_GRACE_S = 0.3
        try:
            self.assertIsNone(bridge.bootstrap_pose(ros, FakeAurora(), FakeRegistry(),
                                                    self.loader, log=lambda *_: None))
        finally:
            bridge.BOOT_POSE_GRACE_S = saved


if __name__ == "__main__":
    unittest.main()
