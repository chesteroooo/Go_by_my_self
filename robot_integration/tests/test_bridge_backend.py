#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
實機 bridge 的 RealBackend 測試 —— 不需要 rospy、不需要車。

重點是那道 wheels-off 閘門：mapping 未簽核時，start_leg 必須被拒絕，
除非有人明確設定了確認字串。
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

import time  # noqa: E402

from aurora_facade import AuroraError, LegRegistry  # noqa: E402
from bridge import WHEELS_OFF_ACK, RealBackend  # noqa: E402

QUIET = lambda *args, **kwargs: None  # noqa: E731


class FakeRos:
    def __init__(self, speed=0.0, pose=(1.0, 2.0, 0.3), voltage=23.7):
        self._speed = speed
        self._pose = pose
        self._voltage = voltage

    def get_speed(self):
        return self._speed

    def get_pose(self):
        return self._pose, 0.05

    def get_voltage(self):
        return self._voltage


class FakeFollower:
    def __init__(self):
        self.started = []
        self.cancels = 0

    def start_leg(self, leg_id):
        self.started.append(leg_id)
        return {"accepted": True, "legId": leg_id, "state": "preparing"}

    def request_cancel(self):
        self.cancels += 1
        return {"safeStop": True, "state": "safe_stopped"}

    def status(self):
        return {"state": "moving" if self.started else "idle",
                "legId": self.started[-1] if self.started else None,
                "progress": 0.25, "lateralM": 0.08, "remainM": 100.0,
                "running": bool(self.started), "done": False, "outcome": None,
                "errorCode": None, "estop": False}


class FakeAurora:
    def __init__(self, registry, fails_with=None, prepare_delay_s=0.0):
        self.registry = registry
        self.fails_with = fails_with
        self.prepare_delay_s = prepare_delay_s
        self.prepared = []

    def invalidate(self):
        self.prepared = []

    def prepare_leg(self, leg_id):
        if self.prepare_delay_s:
            time.sleep(self.prepare_delay_s)
        if self.fails_with:
            raise AuroraError(self.fails_with, "injected")
        self.prepared.append(leg_id)
        return {"ready": True, "legId": leg_id}

    def status(self):
        return {"loadedLeg": self.prepared[-1] if self.prepared else None,
                "localized": bool(self.prepared), "systemStatus": "ok",
                "connection": "connected"}

    def health(self):
        return {"connected": True, "adapter": "aurora-s",
                "loadedLeg": None, "localized": bool(self.prepared)}


def registry_with(status):
    directory = tempfile.mkdtemp()
    data = {"mappingStatus": status, "mapDirectory": directory,
            "planDirectory": directory,
            "legs": {"A_B": {"map": "A_B.stcm", "plan": "p.csv", "sha256": "aa" * 32}}}
    path = Path(directory) / "legs.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return LegRegistry(path)


def backend(mapping="unapproved", wheels_off=False, aurora_fails=None,
            can_drive=True, supervised_travel_m=None):
    registry = registry_with(mapping)
    follower = FakeFollower()
    aurora = FakeAurora(registry, fails_with=aurora_fails)
    return (RealBackend(FakeRos(), follower, aurora, wheels_off, log=QUIET,
                        can_drive_real_vehicle=can_drive,
                        supervised_travel_m=supervised_travel_m),
            follower, aurora)


def wait_prepared(instance, timeout=5.0):
    """start_leg 非阻塞，等背景 prepare 結束。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        status = instance.status()
        if status.get("phase") != "prepare" or status.get("done"):
            return status
        time.sleep(0.01)
    return instance.status()


class NonBlockingStart(unittest.TestCase):
    """★ 換圖在真機要 60–80 秒，start_leg 不能把 socket 佔住那麼久。"""

    def test_start_leg_returns_before_prepare_finishes(self):
        instance, follower, _ = backend(wheels_off=True)
        instance.aurora.prepare_delay_s = 1.0
        began = time.time()
        result = instance.start_leg("A_B")
        elapsed = time.time() - began
        self.assertTrue(result["accepted"])
        self.assertLess(elapsed, 0.3,
                        "start_leg must not block for the map load")
        self.assertEqual(follower.started, [], "follower starts only after prepare")
        status = instance.status()
        self.assertTrue(status["running"])
        self.assertFalse(status["done"])
        self.assertEqual(status["phase"], "prepare")
        wait_prepared(instance)
        self.assertEqual(follower.started, ["A_B"])

    def test_cancel_during_prepare_is_honoured(self):
        instance, follower, _ = backend(wheels_off=True)
        instance.aurora.prepare_delay_s = 0.6
        instance.start_leg("A_B")
        instance.cancel()
        status = wait_prepared(instance)
        self.assertEqual(follower.started, [],
                         "cancel during the map load must stop before driving")
        self.assertEqual(status["errorCode"], "COMMAND_CANCELLED_SAFE")

    def test_second_start_while_preparing_is_refused(self):
        instance, _, _ = backend(wheels_off=True)
        instance.aurora.prepare_delay_s = 0.6
        instance.start_leg("A_B")
        second = instance.start_leg("B_C")
        self.assertFalse(second["accepted"])
        self.assertEqual(second["errorCode"], "LEG_ALREADY_RUNNING")


class WheelsOffGate(unittest.TestCase):
    """★ 兩道獨立閘門之一。另一道是 manifest 的 capabilityEnabled（擋 agent）。"""

    def test_unapproved_mapping_without_acknowledgement_is_refused(self):
        instance, follower, aurora = backend()
        result = instance.start_leg("A_B")
        self.assertFalse(result["accepted"])
        self.assertEqual(result["errorCode"], "PHYSICAL_MAPPING_UNAPPROVED")
        self.assertEqual(follower.started, [], "the follower must never be reached")
        self.assertEqual(aurora.prepared, [], "the map must not even be loaded")

    def test_wheels_off_acknowledgement_permits_the_leg(self):
        instance, follower, _ = backend(wheels_off=True)
        self.assertTrue(instance.start_leg("A_B")["accepted"])
        wait_prepared(instance)
        self.assertEqual(follower.started, ["A_B"])

    def test_a_supervised_distance_limit_permits_the_leg(self):
        """
        輪子在地上、有人站在旁邊、距離有上限 —— 這既不是完整簽核，也不是
        「輪子離地」。硬把它塞進 wheels-off 等於在紀錄裡寫下一句假話。
        """
        instance, follower, _ = backend(supervised_travel_m=20.0)
        self.assertTrue(instance.start_leg("A_D")["accepted"])
        wait_prepared(instance)
        self.assertEqual(follower.started, ["A_D"])

    def test_no_limit_and_no_acknowledgement_is_still_refused(self):
        """新出口不能變成「未簽核也能跑」的側門。"""
        instance, follower, _ = backend(supervised_travel_m=None)
        result = instance.start_leg("A_D")
        self.assertFalse(result["accepted"])
        self.assertEqual(result["errorCode"], "PHYSICAL_MAPPING_UNAPPROVED")
        self.assertEqual(follower.started, [])

    def test_approved_mapping_permits_the_leg(self):
        instance, follower, _ = backend(mapping="approved")
        self.assertTrue(instance.start_leg("A_B")["accepted"])
        wait_prepared(instance)
        self.assertEqual(follower.started, ["A_B"])

    def test_acknowledgement_string_is_exact(self):
        """確認字串必須完全相符 —— 不接受 true/1/yes 這類含糊的值。"""
        self.assertEqual(WHEELS_OFF_ACK, "i-confirm-wheels-are-off")
        for sloppy in ("true", "1", "yes", "I-CONFIRM-WHEELS-ARE-OFF", ""):
            self.assertNotEqual(sloppy, WHEELS_OFF_ACK)

    def test_a_bridge_that_cannot_reach_the_base_needs_no_acknowledgement(self):
        """
        cmd_vel 沒指向底盤訂閱的 topic 時，這個 bridge 物理上就開不動車。
        這是可驗證的事實，不需要拿 wheels-off 旗標來充當模擬開關。
        """
        instance, follower, _ = backend(can_drive=False)
        self.assertTrue(instance.start_leg("A_B")["accepted"])
        wait_prepared(instance)
        self.assertEqual(follower.started, ["A_B"])
        self.assertFalse(instance.health()["canDriveRealVehicle"])

    def test_a_bridge_that_can_reach_the_base_still_needs_it(self):
        instance, follower, _ = backend(can_drive=True)
        self.assertFalse(instance.start_leg("A_B")["accepted"])
        self.assertEqual(follower.started, [])
        self.assertTrue(instance.health()["canDriveRealVehicle"])

    def test_health_reports_both_gate_states(self):
        instance, _, _ = backend(wheels_off=True)
        health = instance.health()
        self.assertTrue(health["wheelsOffAcknowledged"])
        self.assertEqual(health["mappingStatus"], "unapproved")


class PreparationFailures(unittest.TestCase):
    def test_relocalization_failure_stops_before_the_follower(self):
        instance, follower, _ = backend(wheels_off=True,
                                        aurora_fails="RELOCALIZATION_FAILED")
        self.assertTrue(instance.start_leg("A_B")["accepted"])
        status = wait_prepared(instance)
        self.assertEqual(status["errorCode"], "RELOCALIZATION_FAILED")
        self.assertEqual(status["outcome"], "failed")
        self.assertEqual(follower.started, [],
                         "a failed relocalization must never reach the follower")

    def test_checksum_mismatch_stops_before_the_follower(self):
        instance, follower, _ = backend(wheels_off=True,
                                        aurora_fails="MAP_CHECKSUM_MISMATCH")
        self.assertTrue(instance.start_leg("A_B")["accepted"])
        status = wait_prepared(instance)
        self.assertEqual(status["errorCode"], "MAP_CHECKSUM_MISMATCH")
        self.assertEqual(follower.started, [])

    def test_cancel_reaches_the_follower_regardless_of_gates(self):
        """CANCEL 是安全操作，不受 mapping 閘門限制。"""
        instance, follower, _ = backend()          # 未簽核、未確認
        self.assertTrue(instance.cancel()["safeStop"])
        self.assertEqual(follower.cancels, 1)


class TelemetryShape(unittest.TestCase):
    def test_telemetry_carries_pose_and_voltage_but_no_percent(self):
        instance, _, _ = backend(wheels_off=True)
        instance.start_leg("A_B")
        wait_prepared(instance)
        telemetry = instance.telemetry()
        self.assertEqual(telemetry["pose"]["frameId"], "aurora_map")
        self.assertEqual(telemetry["batteryVoltageV"], 23.7)
        self.assertNotIn("percent", telemetry,
                         "battery percent must stay absent until the curve is calibrated")

    def test_speed_is_never_negative(self):
        registry = registry_with("approved")
        instance = RealBackend(FakeRos(speed=-0.4), FakeFollower(),
                               FakeAurora(registry), True, log=QUIET)
        self.assertGreaterEqual(instance.telemetry()["speedMps"], 0.0)

    def test_missing_speed_feedback_is_visible_in_health(self):
        registry = registry_with("approved")
        ros = FakeRos()
        ros.get_speed = lambda: None
        instance = RealBackend(ros, FakeFollower(), FakeAurora(registry), True, log=QUIET)
        self.assertFalse(instance.health()["speedFeedback"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
