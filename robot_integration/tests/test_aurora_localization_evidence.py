"""
重定位的成功判準。

2026-09-02 在圖資中心實測到的事實決定了這裡的設計：
  - 只送 relocalization 服務、不切模式 → 狀態永遠停在 RelocalizationNone
  - 狀態從來不會變成 "Succeed"，跑完就回到 "None"
  - 車停在路徑起點時，重定位造成的位姿跳變只有 0.33 m，而門檻是 1.0 m

所以光靠原本那兩條證據（topic 說 Succeed、位姿跳變），自動流程會一路等到
逾時。加入第三條：位姿落在這張圖的示教路徑上。
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))

from aurora_facade import AuroraFacade  # noqa: E402


class FakeRos:
    def __init__(self, poses, status="RelocalizationNone"):
        self._poses = list(poses)
        self._status = status
        self.mode_calls = []
        self._t = 0.0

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
        return self._status

    def set_map_mode(self, updating, localizing):
        self.mode_calls.append((updating, localizing))
        return True


class RelocalizationEvidence(unittest.TestCase):
    def _facade(self, ros):
        facade = AuroraFacade.__new__(AuroraFacade)
        facade.ros = ros
        facade.log = lambda *_: None
        facade.plan_loader = None
        import threading
        facade._lock = threading.Lock()
        facade._localized = False
        facade._loaded_leg = None
        return facade

    def test_a_pose_on_the_taught_path_counts_as_localized(self):
        """實測的情況：狀態一直是 None、跳變只有 0.33 m。"""
        ros = FakeRos(poses=[(0.0, 0.0, 0.0), (0.33, 0.0, 0.0)])
        facade = self._facade(ros)

        result = facade.relocalize(timeout_s=5.0, settled=lambda pose: True)

        self.assertTrue(result["localized"])
        self.assertEqual(result["evidence"], "on_plan")

    def test_a_pose_nowhere_near_the_path_is_not_accepted(self):
        """不在路徑上，就只剩原本的證據 —— 而它們都不成立，所以要逾時。"""
        from aurora_facade import AuroraError

        ros = FakeRos(poses=[(0.0, 0.0, 0.0)])
        facade = self._facade(ros)

        with self.assertRaises(AuroraError) as caught:
            facade.relocalize(timeout_s=1.0, settled=lambda pose: False)
        self.assertEqual(caught.exception.code, "RELOCALIZATION_TIMEOUT")

    def test_a_big_jump_still_counts_when_there_is_no_plan(self):
        """沒有 plan 可比對時，原本的跳變證據不能失效。"""
        ros = FakeRos(poses=[(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)])
        facade = self._facade(ros)

        result = facade.relocalize(timeout_s=5.0, settled=None)

        self.assertEqual(result["evidence"], "pose_jump")

    def test_the_status_topic_still_wins_when_it_speaks(self):
        ros = FakeRos(poses=[(0.0, 0.0, 0.0)], status="RelocalizationSucceed")
        facade = self._facade(ros)

        result = facade.relocalize(timeout_s=5.0, settled=lambda pose: False)

        self.assertEqual(result["evidence"], "topic")


if __name__ == "__main__":
    unittest.main()
