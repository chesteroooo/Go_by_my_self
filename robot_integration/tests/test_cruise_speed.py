#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
巡航速度的覆寫方式：改 bridge 這一側，不動手動工具的檔案。

ros_move_follow_route.py 是現役的手動工具，也是目前唯一的人為停車手段
（空白鍵）。自駕提速不該連帶讓人在手動控車時也變快。
"""

from __future__ import annotations

import sys
import types
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))


def fake_manual_module(initial_speed=0.6):
    """假的 ros_move_follow_route，只有 step() 會讀到的那個模組層常數。"""
    module = types.ModuleType("ros_move_follow_route")
    module.MAX_SPEED_V = initial_speed

    class PurePursuit:
        def __init__(self, wp, cum):
            self.wp, self.cum = wp, cum

        def step(self, x, y, yaw):
            # 真的 step() 也是這樣讀模組層常數的 —— 重點就在這裡。
            return module.MAX_SPEED_V, 0.0, {"done": False, "lateral": 0.0,
                                             "remain": 1.0, "resnap": False}

    module.PurePursuit = PurePursuit
    module.load_plan = lambda path: (None, None)
    return module


class CruiseSpeedOverride(unittest.TestCase):
    def setUp(self):
        self.saved = sys.modules.get("ros_move_follow_route")
        self.addCleanup(self._restore)

    def _restore(self):
        if self.saved is None:
            sys.modules.pop("ros_move_follow_route", None)
        else:
            sys.modules["ros_move_follow_route"] = self.saved

    def _load_with(self, speed, initial=0.6):
        import bridge
        sys.modules["ros_move_follow_route"] = fake_manual_module(initial)
        saved = bridge.CRUISE_SPEED_MPS
        bridge.CRUISE_SPEED_MPS = speed
        try:
            pursuit_class, _ = bridge.load_pure_pursuit()
        finally:
            bridge.CRUISE_SPEED_MPS = saved
        return pursuit_class, sys.modules["ros_move_follow_route"]

    def test_the_configured_speed_is_what_pure_pursuit_uses(self):
        pursuit_class, module = self._load_with(0.85)

        velocity, _, _ = pursuit_class(None, None).step(0.0, 0.0, 0.0)

        self.assertEqual(module.MAX_SPEED_V, 0.85)
        self.assertEqual(velocity, 0.85)

    def test_zero_keeps_the_manual_tool_tuning(self):
        """0 = 不覆寫。留一個明確的「照舊」出口。"""
        _, module = self._load_with(0.0, initial=0.6)

        self.assertEqual(module.MAX_SPEED_V, 0.6)

    def test_the_manual_tool_file_is_never_edited(self):
        """
        覆寫必須只發生在記憶體裡。改到檔案的話，手動工具（唯一的人為停車手段）
        也會跟著變快，而那是人用手直接控車的場合。
        """
        source = (REPO_ROOT.parent / "Detect" / "new_detect" / "route"
                  / "ros_move_follow_route.py")
        if not source.exists():
            self.skipTest("manual tool not in this checkout")
        before = source.read_bytes()
        self._load_with(0.85)
        self.assertEqual(source.read_bytes(), before)


class TurnRadiusIsCoupledToSpeed(unittest.TestCase):
    """
    提速會縮小可轉的彎。這個測試不驗程式，驗的是**這條路線還走得過**——
    一旦有人把速度再往上調，它會先在這裡失敗，而不是在路上。
    """

    MAX_TURN_W = 0.6          # 與手動工具相同
    TIGHTEST_TAUGHT_CORNER_M = 1.63   # 八條路線用 3 m 滑動窗量得，最彎的是 A_D

    def test_the_configured_speed_still_fits_the_tightest_corner(self):
        import bridge
        speed = bridge.CRUISE_SPEED_MPS or 0.6
        min_radius = speed / self.MAX_TURN_W

        self.assertLess(
            min_radius, self.TIGHTEST_TAUGHT_CORNER_M,
            "at %.2f m/s the vehicle cannot turn tighter than %.2f m, but the "
            "taught routes contain a %.2f m corner — raise MAX_TURN_W or lower "
            "the speed" % (speed, min_radius, self.TIGHTEST_TAUGHT_CORNER_M))


if __name__ == "__main__":
    unittest.main(verbosity=2)
