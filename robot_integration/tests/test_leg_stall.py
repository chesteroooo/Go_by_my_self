#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一段路「跑很久」與「出事了」是兩回事。

2026-09-03 真車實測：A_D 全長 432.7 m，巡航 0.38 m/s，跑完要 19 分鐘。當時
agent 的總時間上限是 15 分鐘，於是車走到 344 m（80%、離終點只剩 89 m）、
橫向偏差 0.02 m、全程沒有一筆速度接近零，卻被時鐘判定失敗並強制停車。

改成看進度有沒有前進。這裡的測試不用真的等，時間由假時鐘推。
"""

from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

import bridge_client  # noqa: E402


class FakeClock:
    """假單調時鐘。sleep 只推進時間，所以測試是即時的。"""

    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class ScriptedBridge:
    """照腳本回覆 status 的假 bridge。"""

    def __init__(self, statuses):
        self.statuses = list(statuses)
        self.last = statuses[-1]
        self.cancelled = 0

    def request(self, op, **kwargs):
        if op == "status":
            payload = self.statuses.pop(0) if self.statuses else self.last
            return {"ok": True, "result": payload}
        if op == "cancel":
            self.cancelled += 1
            return {"ok": True, "result": {"safeStop": True, "state": "safe_stopped"}}
        raise AssertionError("unexpected op %r" % op)


def moving(progress):
    return {"state": "moving", "progress": progress, "done": False}


def preparing():
    return {"state": "preparing", "progress": 0.0, "done": False}


def finished(outcome="completed", error_code=None):
    return {"state": "at_stop", "progress": 1.0, "done": True,
            "outcome": outcome, "errorCode": error_code}


class LegDurationIsNotAFailure(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self._real_monotonic = bridge_client.time.monotonic
        self._real_sleep = bridge_client.time.sleep
        bridge_client.time.monotonic = self.clock.monotonic
        bridge_client.time.sleep = self.clock.sleep
        self.addCleanup(self._restore)

    def _restore(self):
        bridge_client.time.monotonic = self._real_monotonic
        bridge_client.time.sleep = self._real_sleep

    def _hardware(self, statuses):
        bridge = ScriptedBridge(statuses)
        hardware = bridge_client.BridgeHardware.__new__(bridge_client.BridgeHardware)
        hardware.client = bridge
        hardware.log = lambda *_: None
        return hardware, bridge

    def test_a_long_but_healthy_leg_is_not_cut_off(self):
        """
        A_D 的實測形狀：19 分鐘、一路穩定前進。這在舊的 15 分鐘上限下必失敗。
        """
        steps = int(19 * 60 / bridge_client.LEG_POLL_INTERVAL_S)
        statuses = [moving(i / steps) for i in range(steps)] + [finished()]
        hardware, bridge = self._hardware(statuses)

        result = hardware._await_leg("A_D")

        self.assertEqual(result["state"], "completed")
        self.assertEqual(bridge.cancelled, 0, "a healthy leg must never be cancelled")

    def test_a_vehicle_that_stops_advancing_is_caught(self):
        """真的卡住 —— 宣稱在動，進度卻不再增加。"""
        statuses = [moving(0.4)] * 20000
        hardware, bridge = self._hardware(statuses)

        result = hardware._await_leg("A_D")

        self.assertEqual(result["state"], "failed")
        self.assertEqual(result["errorCode"], "LEG_STALLED")
        self.assertEqual(bridge.cancelled, 1, "giving up must stop the vehicle first")

    def test_a_stall_is_caught_far_sooner_than_the_old_clock(self):
        """卡住要在幾分鐘內抓到，而不是等滿一個總時間上限。"""
        statuses = [moving(0.4)] * 20000
        hardware, _ = self._hardware(statuses)
        began = self.clock.now

        hardware._await_leg("A_D")

        self.assertLess(self.clock.now - began, 15 * 60,
                        "a stuck vehicle must be caught sooner than the old 15-minute cap")

    def test_preparing_does_not_count_as_stalled(self):
        """
        換圖 60–80 秒、重定位失敗重試，進度本來就是 0。那不是卡住，
        而且那兩件事各自有自己的逾時。
        """
        holding = int(10 * 60 / bridge_client.LEG_POLL_INTERVAL_S)
        statuses = [preparing()] * holding + [moving(0.1), finished()]
        hardware, bridge = self._hardware(statuses)

        result = hardware._await_leg("A_D")

        self.assertEqual(result["state"], "completed")
        self.assertEqual(bridge.cancelled, 0)

    def test_a_failed_leg_still_reports_its_own_reason(self):
        statuses = [moving(0.2), finished(outcome="failed", error_code="OFF_ROUTE")]
        hardware, _ = self._hardware(statuses)

        result = hardware._await_leg("A_D")

        self.assertEqual(result["state"], "failed")
        self.assertEqual(result["errorCode"], "OFF_ROUTE")

    def test_no_total_time_limit_by_default(self):
        """預設不設總時間上限 —— 長度不是失敗的證據。"""
        self.assertEqual(bridge_client.LEG_POLL_TIMEOUT_S, 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)


class ReconnectingAgentCanStillDispatch(unittest.TestCase):
    """
    agent 斷線會讓 bridge latch 住 safe-stop，而重連本身不解除它。

    沒有確認這一步的話，agent 只要重啟過一次，派車就永久被擋 —— 唯一的復原
    手段是重啟 bridge，而那要重跑一次換圖＋重定位（2026-09-03 的成功率 4/13）。
    """

    def _hardware(self, bridge):
        hardware = bridge_client.BridgeHardware.__new__(bridge_client.BridgeHardware)
        hardware.client = bridge
        hardware.log = lambda *_: None
        return hardware

    def _dispatch(self):
        return {"type": "DISPATCH", "payload": {"legId": "A_D"}, "preconditions": {}}

    def test_a_latched_safe_stop_is_acknowledged_and_the_leg_starts(self):
        class Latched:
            def __init__(self):
                self.latched = True
                self.cancelled = 0
                self.started = []

            def request(self, op, **kwargs):
                if op == "status":
                    return {"ok": True, "result": {"state": "safe_stopped", "done": False,
                                                   "progress": 0.0}}
                if op == "start_leg":
                    if self.latched:
                        return {"ok": False, "errorCode": "BRIDGE_DEADMAN_TRIPPED"}
                    self.started.append(kwargs["legId"])
                    return {"ok": True, "result": {"accepted": True}}
                if op == "cancel":
                    self.cancelled += 1
                    self.latched = False
                    return {"ok": True, "result": {"safeStop": True, "state": "safe_stopped"}}
                raise AssertionError(op)

        bridge = Latched()
        hardware = self._hardware(bridge)
        hardware._await_leg = lambda leg_id: {"state": "completed", "evidence": {"legId": leg_id}}

        result = hardware.execute(self._dispatch())

        self.assertEqual(result["state"], "completed")
        self.assertEqual(bridge.cancelled, 1, "the latch must be acknowledged exactly once")
        self.assertEqual(bridge.started, ["A_D"])

    def test_a_failed_safe_stop_is_not_papered_over(self):
        """確認不了就不要開跑 —— 車可能根本沒停住。"""
        class WontStop:
            def request(self, op, **kwargs):
                if op == "status":
                    return {"ok": True, "result": {"state": "moving", "done": False,
                                                   "progress": 0.0}}
                if op == "start_leg":
                    return {"ok": False, "errorCode": "BRIDGE_DEADMAN_TRIPPED"}
                if op == "cancel":
                    return {"ok": True, "result": {"safeStop": False,
                                                   "errorCode": "SAFE_STOP_FAILED"}}
                raise AssertionError(op)

        result = self._hardware(WontStop()).execute(self._dispatch())

        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["errorCode"], "SAFE_STOP_FAILED")

    def test_other_rejections_are_not_retried(self):
        """只有 latch 才確認後重試。未簽核之類的拒絕重試一次也還是拒絕。"""
        class Refuses:
            def __init__(self):
                self.attempts = 0

            def request(self, op, **kwargs):
                if op == "status":
                    return {"ok": True, "result": {"state": "idle", "done": False,
                                                   "progress": 0.0}}
                if op == "start_leg":
                    self.attempts += 1
                    return {"ok": False, "errorCode": "PHYSICAL_MAPPING_UNAPPROVED"}
                raise AssertionError(op)

        bridge = Refuses()
        result = self._hardware(bridge).execute(self._dispatch())

        self.assertEqual(result["errorCode"], "PHYSICAL_MAPPING_UNAPPROVED")
        self.assertEqual(bridge.attempts, 1)
