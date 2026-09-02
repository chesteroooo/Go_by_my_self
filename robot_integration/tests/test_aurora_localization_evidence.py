"""
重定位的成功判準，以及它為什麼不能被搶答。

2026-09-02 在車上量到的：裝置**會**明白地說 `RelocalizationSucceed` 或
`RelocalizationFailed`。先前以為「它從來不說 Succeed」，是因為當時多加了一條
「位姿落在示教路徑上就算成功」的證據搶先回傳 —— 裝置還沒開口就先答了，於是
真正的訊號（包括一次真的 Failed）從來沒被聽見。那條證據已經移除。

這裡守的是：判斷必須來自裝置，而且失敗要當成失敗。
"""

import os
import sys
import threading
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))

from aurora_facade import AuroraError, AuroraFacade  # noqa: E402


class FakeRos:
    """狀態依序回傳，模擬裝置 None → Running → 結果 的真實序列。"""

    def __init__(self, statuses, poses=((0.0, 0.0, 0.0),)):
        self._statuses = list(statuses)
        self._poses = list(poses)
        self._t = 0.0
        self.mode_calls = []

    def now(self):
        self._t += 0.05
        return self._t

    def sleep(self, _s):
        pass

    def is_shutdown(self):
        return False

    def relocalization_subscriber_connected(self):
        return True

    def get_pose(self):
        pose = self._poses[0] if len(self._poses) == 1 else self._poses.pop(0)
        return pose, 0.1

    def reset_relocalization_latch(self):
        pass

    def cancel_relocalization(self):
        pass

    def request_relocalization(self):
        return True

    def get_relocalization_status(self):
        return self._statuses.pop(0) if len(self._statuses) > 1 else self._statuses[0]

    def set_map_mode(self, updating, localizing):
        self.mode_calls.append((updating, localizing))
        return True


def facade_for(ros):
    facade = AuroraFacade.__new__(AuroraFacade)
    facade.ros = ros
    facade.log = lambda *_: None
    facade.plan_loader = None
    facade._lock = threading.Lock()
    facade._localized = False
    facade._loaded_leg = None
    return facade


class RelocalizationEvidence(unittest.TestCase):
    def test_the_device_saying_it_succeeded_is_what_counts(self):
        ros = FakeRos(["RelocalizationNone", "RelocalizationRunning", "RelocalizationSucceed"])

        result = facade_for(ros).relocalize(timeout_s=5.0)

        self.assertTrue(result["localized"])
        self.assertEqual(result["evidence"], "topic")

    def test_a_failure_is_a_failure_and_is_not_talked_around(self):
        """實測過一次真的 RelocalizationFailed。那時不能繼續開。"""
        ros = FakeRos(["RelocalizationNone", "RelocalizationRunning", "RelocalizationFailed"])

        with self.assertRaises(AuroraError) as caught:
            facade_for(ros).relocalize(timeout_s=5.0)
        self.assertEqual(caught.exception.code, "RELOCALIZATION_FAILED")

    def test_a_pose_that_jumped_far_still_rescues_a_missed_message(self):
        """topic 那則訊息真的被漏掉時的備援，門檻是 POSE_JUMP_M。"""
        ros = FakeRos(["RelocalizationNone"], poses=[(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)])

        self.assertEqual(facade_for(ros).relocalize(timeout_s=5.0)["evidence"], "pose_jump")

    def test_sitting_still_with_no_word_from_the_device_times_out(self):
        """
        沒有結果就是沒有結果。位姿在路徑附近不能拿來當定位成功 —— 車停在某段
        起點時，一個沒定位、停在座標原點的位姿看起來一模一樣。
        """
        ros = FakeRos(["RelocalizationNone"], poses=[(0.0, 0.0, 0.0)])

        with self.assertRaises(AuroraError) as caught:
            facade_for(ros).relocalize(timeout_s=1.0)
        self.assertEqual(caught.exception.code, "RELOCALIZATION_TIMEOUT")


if __name__ == "__main__":
    unittest.main()
