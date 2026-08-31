#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 3 telemetry 測試。

三條紀律各自有測試把關：
  - `battery.percent` 在校正前永遠 null
  - `receivedAt` 絕不由車端送
  - raw pose 進 envelope，但絕不進 log
"""

from __future__ import annotations

import json
import sys
import time
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))

from agent import DurableState, TelemetryLoop  # noqa: E402
from projection import ProgressMonotonic, SegmentProjector  # noqa: E402
from telemetry import (  # noqa: E402
    OutOfOrder,
    RateLimited,
    TelemetryBuilder,
    TelemetrySender,
    dumps_for_log,
    new_boot_id,
)

SCHEMA = json.loads(
    (REPO_ROOT / "vendor" / "contracts" / "telemetry.schema.json").read_text(encoding="utf-8"))
VERSION = "ndhu-four-stop-route-v4"
CHECKSUM = "sha256:712c4b12e3932647eb0856699fe4ace4bd9a2434c325b97451e07abbd7120ef9"
VEHICLE = "a0000000-0000-4000-8000-000000000003"

PHYSICAL = {
    "vehicleState": "moving",
    "speedMps": 0.55,
    "pose": {"frameId": "aurora_map", "x": 118.42, "y": 3.07, "heading": -1.14},
    "batteryVoltageV": 25.9,
    "legId": "A_B",
    "legProgress": 0.42,
    "lateralM": 0.11,
    "localized": True,
}


def builder(projector=None):
    return TelemetryBuilder(VEHICLE, new_boot_id(), projector=projector,
                            route_version=VERSION, route_checksum=CHECKSUM)


def approved_projector():
    return SegmentProjector({
        "status": "approved",
        "routeGraphVersion": VERSION,
        "routeGraphChecksum": CHECKSUM,
        "legs": {"A_B": {"segments": [
            {"segmentId": "edge-trunk-north", "fromProgress": 0.0, "toProgress": 1.0}]}},
    }, VERSION, CHECKSUM)


class SchemaConformance(unittest.TestCase):
    """對照 vendored 的 telemetry.schema.json，不是憑印象。"""

    def setUp(self):
        self.envelope = builder().build(PHYSICAL, sequence=1)

    def test_all_required_fields_present(self):
        for field in SCHEMA["required"]:
            self.assertIn(field, self.envelope, field)

    def test_no_extra_top_level_fields(self):
        allowed = set(SCHEMA["properties"])
        self.assertEqual(set(self.envelope) - allowed, set(),
                         "schema has additionalProperties:false")

    def test_received_at_is_never_sent(self):
        """★ receivedAt 由 server 產生；車端送出去會被判 CONTRACT_SCHEMA_INVALID。"""
        self.assertNotIn("receivedAt", self.envelope)

    def test_enums_are_respected(self):
        self.assertIn(self.envelope["vehicleState"],
                      SCHEMA["$defs"]["vehicleState"]["enum"])
        self.assertIn(self.envelope["quality"], SCHEMA["properties"]["quality"]["enum"])
        self.assertEqual(self.envelope["schemaVersion"], 2)

    def test_pose_and_battery_shape(self):
        pose = self.envelope["pose"]
        self.assertEqual(set(pose), set(SCHEMA["properties"]["pose"]["required"]))
        self.assertEqual(set(self.envelope["battery"]), {"voltageV", "percent"})

    def test_heading_stays_in_range(self):
        envelope = builder().build(dict(PHYSICAL, pose=dict(PHYSICAL["pose"], heading=-1.14)),
                                   sequence=1)
        self.assertGreaterEqual(envelope["pose"]["heading"], -360)
        self.assertLessEqual(envelope["pose"]["heading"], 360)


class BatteryDiscipline(unittest.TestCase):
    def test_percent_is_always_null(self):
        """★ 放電曲線未校正 —— 不得憑電壓猜百分比。"""
        for voltage in (25.9, 22.0, 30.0, None):
            envelope = builder().build(dict(PHYSICAL, batteryVoltageV=voltage), sequence=1)
            self.assertIsNone(envelope["battery"]["percent"], str(voltage))

    def test_voltage_passes_through(self):
        envelope = builder().build(PHYSICAL, sequence=1)
        self.assertAlmostEqual(envelope["battery"]["voltageV"], 25.9)

    def test_missing_voltage_is_null_not_zero(self):
        envelope = builder().build(dict(PHYSICAL, batteryVoltageV=None), sequence=1)
        self.assertIsNone(envelope["battery"]["voltageV"],
                          "absent voltage must not be reported as 0 V")


class LegReportingStopsWithTheLeg(unittest.TestCase):
    """
    Reporting a legId after the leg has finished makes every later envelope
    reference a route job the server has already closed. The server raises
    ROUTE_SEGMENT_NOT_ALLOWED, the edge turns any database error into 409, and
    telemetry is dead until someone restarts the bridge — while the log says
    only that sending failed.
    """

    def backend(self):
        sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))
        from mock_bridge import MockBackend
        return MockBackend(leg_duration_s=0.2)

    def test_no_leg_is_reported_before_one_starts(self):
        payload = self.backend().telemetry()
        self.assertIsNone(payload["legId"])
        self.assertIsNone(payload["legProgress"])

    def test_the_leg_is_reported_while_it_runs(self):
        backend = self.backend()
        backend.start_leg("SIM_HSS1_LIBRARY")
        payload = backend.telemetry()
        self.assertEqual(payload["legId"], "SIM_HSS1_LIBRARY")

    def test_the_leg_is_dropped_once_it_finishes(self):
        backend = self.backend()
        backend.start_leg("SIM_HSS1_LIBRARY")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and backend.status()["running"]:
            time.sleep(0.05)
        self.assertFalse(backend.status()["running"], "leg never finished")
        payload = backend.telemetry()
        self.assertIsNone(payload["legId"], "a finished leg must not keep being reported")
        self.assertIsNone(payload["legProgress"])


class BridgeTelemetryContract(unittest.TestCase):
    """
    Agent 的 quality／route 判斷只讀 bridge 回傳的幾個鍵。少一個不會報錯，
    只會靜靜地把每一則遙測降級成 invalid —— 於是不投影、網站上永遠沒有車。
    mock bridge 曾經就少了 `localized`，892 則遙測全被判 invalid 才被發現。
    """

    REQUIRED = {"vehicleState", "pose", "speedMps", "batteryVoltageV",
                "localized", "lateralM", "legId", "legProgress"}

    def test_mock_bridge_reports_every_key_the_agent_reads(self):
        sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))
        from mock_bridge import MockBackend
        payload = MockBackend().telemetry()
        missing = self.REQUIRED - set(payload)
        self.assertFalse(missing, "mock bridge telemetry is missing %s" % sorted(missing))

    def test_mock_bridge_claims_a_fix_so_its_telemetry_is_usable(self):
        sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))
        from mock_bridge import MockBackend
        payload = MockBackend().telemetry()
        self.assertTrue(payload["localized"],
                        "a mock with a deterministic pose must not report itself unlocalised")
        builder = TelemetryBuilder("v", "b")
        self.assertNotEqual(builder.quality_for(payload), "invalid")


class Quality(unittest.TestCase):
    def quality(self, **overrides):
        return builder().build(dict(PHYSICAL, **overrides), sequence=1)["quality"]

    def test_normal_driving_is_valid(self):
        self.assertEqual(self.quality(), "valid")

    def test_not_localized_is_invalid(self):
        self.assertEqual(self.quality(localized=False), "invalid")

    def test_map_switch_phases_are_invalid(self):
        self.assertEqual(self.quality(vehicleState="preparing"), "invalid")
        self.assertEqual(self.quality(vehicleState="localizing"), "invalid")

    def test_large_lateral_is_off_route(self):
        self.assertEqual(self.quality(lateralM=8.7), "off_route")

    def test_moderate_lateral_is_degraded(self):
        self.assertEqual(self.quality(lateralM=1.5), "degraded")

    def test_settling_after_a_pose_jump_is_degraded(self):
        envelope = builder().build(PHYSICAL, sequence=1, settling=True)
        self.assertEqual(envelope["quality"], "degraded")

    def test_unknown_state_becomes_fault_not_a_crash(self):
        self.assertEqual(
            builder().build(dict(PHYSICAL, vehicleState="teleporting"), sequence=1)["vehicleState"],
            "fault")


class RouteProjection(unittest.TestCase):
    def test_route_is_null_without_calibration(self):
        """★ 現況：校正未簽核，所以 route 一律 null。"""
        self.assertIsNone(builder().build(PHYSICAL, sequence=1)["route"])

    def test_route_is_populated_once_calibration_is_approved(self):
        envelope = builder(approved_projector()).build(PHYSICAL, sequence=1)
        route = envelope["route"]
        self.assertIsNotNone(route)
        self.assertEqual(route["segmentId"], "edge-trunk-north")
        self.assertEqual(route["routeGraphVersion"], VERSION)
        self.assertEqual(route["routeGraphChecksum"], CHECKSUM)
        self.assertEqual(set(route), set(
            SCHEMA["properties"]["route"]["oneOf"][1]["required"]))

    def test_off_route_does_not_project(self):
        envelope = builder(approved_projector()).build(
            dict(PHYSICAL, lateralM=8.7), sequence=1)
        self.assertEqual(envelope["quality"], "off_route")
        self.assertIsNone(envelope["route"], "an off-route pose must not move the marker")

    def test_invalid_does_not_project(self):
        envelope = builder(approved_projector()).build(
            dict(PHYSICAL, localized=False), sequence=1)
        self.assertIsNone(envelope["route"])

    def test_lateral_is_never_negative(self):
        envelope = builder(approved_projector()).build(
            dict(PHYSICAL, lateralM=-0.4), sequence=1)
        self.assertGreaterEqual(envelope["route"]["lateralM"], 0.0)


class Redaction(unittest.TestCase):
    """★ 安全規則 9：精準 SLAM 座標不得出現在一般 log。"""

    def test_pose_is_redacted_in_log_output(self):
        envelope = builder().build(PHYSICAL, sequence=1)
        text = dumps_for_log(envelope)
        self.assertNotIn("118.42", text)
        self.assertNotIn("3.07", text)
        self.assertIn("<redacted>", text)

    def test_envelope_itself_still_carries_the_pose(self):
        """遮蔽只在 log —— server 需要真實座標。"""
        envelope = builder().build(PHYSICAL, sequence=1)
        self.assertAlmostEqual(envelope["pose"]["x"], 118.42)

    def test_redaction_reaches_nested_keys(self):
        text = dumps_for_log({"outer": {"authorization": "Bearer abc", "ok": 1}})
        self.assertNotIn("Bearer", text)


class FakePost:
    def __init__(self):
        self.sent = []
        self.raise_next = None

    def __call__(self, envelope):
        if self.raise_next is not None:
            error, self.raise_next = self.raise_next, None
            raise error
        self.sent.append(envelope)


class Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def sender(post=None, limit=5, per_second=2.0):
    directory = tempfile.mkdtemp()
    state = DurableState(Path(directory) / "ledger.json")
    clock = Clock()
    instance = TelemetrySender(post or FakePost(), state, builder(),
                               log=lambda *a: None, buffer_limit=limit,
                               backfill_per_second=per_second, clock=clock)
    return instance, clock


class Sequencing(unittest.TestCase):
    def test_sequence_is_persisted_before_sending(self):
        """★ 審查 E-2：先寫檔再送。崩潰只造成跳號，跳號是安全的。"""
        post = FakePost()
        instance, _ = sender(post)
        for _ in range(3):
            instance.publish(PHYSICAL)
        self.assertEqual([e["sequence"] for e in post.sent], [1, 2, 3])
        self.assertEqual(instance.state.sequence, 3)

    def test_a_failed_send_still_consumed_its_sequence(self):
        post = FakePost()
        post.raise_next = OSError("network down")
        instance, _ = sender(post)
        instance.publish(PHYSICAL)      # 失敗 → 進緩衝
        instance.publish(PHYSICAL)
        self.assertEqual(post.sent[0]["sequence"], 2,
                         "the failed message keeps its number; gaps are fine")

    def test_boot_id_is_stable_within_a_builder(self):
        instance = builder()
        first = instance.build(PHYSICAL, sequence=1)["bootId"]
        second = instance.build(PHYSICAL, sequence=2)["bootId"]
        self.assertEqual(first, second)
        self.assertNotEqual(first, builder().build(PHYSICAL, sequence=1)["bootId"])


class Buffering(unittest.TestCase):
    """★ 審查 E-3：robot-api 的 telemetry 上限是 180/min。"""

    def test_buffer_is_bounded_and_drops_the_oldest(self):
        post = FakePost()
        instance, _ = sender(post, limit=3)
        for _ in range(6):
            post.raise_next = OSError("down")
            instance.publish(PHYSICAL)
        self.assertLessEqual(len(instance.buffer), 3)
        self.assertGreater(instance.dropped, 0, "the buffer must not grow without bound")

    def test_backfill_is_rate_limited(self):
        post = FakePost()
        instance, clock = sender(post, limit=10, per_second=2.0)
        for _ in range(4):
            post.raise_next = OSError("down")
            instance.publish(PHYSICAL)
        buffered = len(instance.buffer)
        self.assertGreater(buffered, 0)

        self.assertEqual(instance.backfill(), 1)
        self.assertEqual(instance.backfill(), 0, "a second send in the same instant is refused")
        clock.now += 0.5
        self.assertEqual(instance.backfill(), 1)

    def test_rate_limit_response_backs_off(self):
        post = FakePost()
        instance, clock = sender(post, limit=10)
        post.raise_next = RateLimited()
        instance.publish(PHYSICAL)
        before = len(post.sent)
        instance.publish(PHYSICAL)          # 仍在退讓期
        self.assertEqual(len(post.sent), before, "must not keep hammering while backing off")
        clock.now += 5.0
        instance.publish(PHYSICAL)
        self.assertGreater(len(post.sent), before)

    def test_out_of_order_is_recorded_not_retried(self):
        """★ 退休 boot 或倒退 sequence 被拒 —— 只記錄，不重試風暴。"""
        post = FakePost()
        instance, _ = sender(post)
        post.raise_next = OutOfOrder()
        instance.publish(PHYSICAL)
        self.assertEqual(instance.rejected, 1)
        self.assertEqual(len(instance.buffer), 0,
                         "a rejected sequence must not be requeued forever")


class FakeHardware:
    def __init__(self, physical=None, raises=None):
        self.physical = physical if physical is not None else dict(PHYSICAL)
        self.raises = raises

    def telemetry(self):
        if self.raises:
            raise self.raises
        return self.physical


class Loop(unittest.TestCase):
    """telemetry 與 command polling 分開跑，長時間 DISPATCH 不能讓它靜默。"""

    def loop_with(self, hardware):
        post = FakePost()
        instance, _ = sender(post)
        return TelemetryLoop(hardware, instance, ProgressMonotonic(),
                             log=lambda *a: None), post

    def test_tick_publishes_one_envelope(self):
        loop, post = self.loop_with(FakeHardware())
        loop.tick()
        self.assertEqual(len(post.sent), 1)
        self.assertEqual(post.sent[0]["quality"], "valid")

    def test_bridge_loss_reports_invalid_rather_than_guessing(self):
        from bridge_client import BridgeUnavailable
        loop, post = self.loop_with(FakeHardware(raises=BridgeUnavailable("gone")))
        loop.tick()
        self.assertEqual(len(post.sent), 1)
        self.assertEqual(post.sent[0]["quality"], "invalid")
        self.assertEqual(post.sent[0]["vehicleState"], "fault")
        self.assertIsNone(post.sent[0]["route"])

    def test_an_unexpected_hardware_error_does_not_kill_the_loop(self):
        loop, post = self.loop_with(FakeHardware(raises=RuntimeError("boom")))
        loop.tick()
        self.assertEqual(post.sent, [], "nothing sent, but no crash either")

    def test_progress_is_kept_monotonic_across_ticks(self):
        hardware = FakeHardware()
        loop, post = self.loop_with(hardware)
        hardware.physical = dict(PHYSICAL, legProgress=0.5)
        loop.tick()
        hardware.physical = dict(PHYSICAL, legProgress=0.2)   # 位姿跳回去
        loop.tick()
        # route 目前是 null（未校正），但降級必須看得到
        self.assertEqual(post.sent[-1]["quality"], "degraded",
                         "a backward pose jump must degrade, not rewind the marker")


if __name__ == "__main__":
    unittest.main(verbosity=2)
