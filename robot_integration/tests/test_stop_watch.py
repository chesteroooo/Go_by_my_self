#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""送件途中停車超過 30 秒 → 回報一筆 robot-fault，並寫本機警報檔給後台。"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))

import stop_watch  # noqa: E402
from stop_watch import StopWatch  # noqa: E402

VEHICLE = "52a9b769-0e51-4c9c-9490-1c0b4ca0f7d2"
COMMAND = {"commandId": "6f1c2a3b-4d5e-4f60-8a7b-9c0d1e2f3a4b",
           "target": {"kind": "delivery", "id": "0b1c2d3e-4f50-4617-8899-aabbccddeeff"}}


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def make(command=COMMAND, alert_file=None):
    clock, sent = Clock(), []
    holder = {"cmd": command}
    watch = StopWatch(VEHICLE, lambda: holder["cmd"], sent.append, alert_file=alert_file,
                      clock=clock, log=lambda *_: None, background=False)
    return watch, clock, sent, holder


def feed(watch, clock, seconds, state="moving", speed=0.0, leg="HC_MAIN_SIDE"):
    for _ in range(int(seconds)):
        watch.observe({"vehicleState": state, "speedMps": speed, "legId": leg})
        clock.t += 1.0
    watch.observe({"vehicleState": state, "speedMps": speed, "legId": leg})


class StoppedTooLong(unittest.TestCase):
    def test_29_seconds_is_not_reported(self):
        watch, clock, sent, _ = make()
        feed(watch, clock, 29)
        self.assertEqual(sent, [])

    def test_30_seconds_reports_exactly_once(self):
        watch, clock, sent, _ = make()
        feed(watch, clock, 30)
        self.assertEqual(len(sent), 1)
        feed(watch, clock, 120)                       # 繼續停著不會一直洗
        self.assertEqual(len(sent), 1)
        fault = sent[0]
        self.assertEqual(fault["type"], "VEHICLE_STOPPED_TOO_LONG")
        self.assertEqual(fault["severity"], "warning")
        self.assertEqual(fault["deliveryId"], COMMAND["target"]["id"])
        self.assertEqual(fault["evidence"]["legId"], "HC_MAIN_SIDE")
        self.assertEqual(fault["evidence"]["vehicleState"], "moving")

    def test_safety_gate_hold_and_lost_pose_count(self):
        for state in ("safe_stopped", "localizing"):
            watch, clock, sent, _ = make()
            feed(watch, clock, 30, state=state)
            self.assertEqual(len(sent), 1, state)

    def test_creeping_is_not_stopped(self):
        watch, clock, sent, _ = make()
        feed(watch, clock, 60, speed=0.08)
        self.assertEqual(sent, [])

    def test_map_loading_and_arrival_are_quiet(self):
        for state in ("preparing", "at_stop", "idle"):
            watch, clock, sent, _ = make()
            feed(watch, clock, 200, state=state)
            self.assertEqual(sent, [], state)

    def test_no_command_no_alert(self):
        watch, clock, sent, _ = make(command=None)
        feed(watch, clock, 200)
        self.assertEqual(sent, [])

    def test_moving_again_resets_and_a_second_stop_reports_again(self):
        watch, clock, sent, _ = make()
        feed(watch, clock, 20)
        feed(watch, clock, 2, speed=0.4)              # 動了一下：計時重來
        feed(watch, clock, 20)
        self.assertEqual(sent, [])
        feed(watch, clock, 15)
        self.assertEqual(len(sent), 1)
        feed(watch, clock, 3, speed=0.4)
        feed(watch, clock, 30)
        self.assertEqual(len(sent), 2)

    def test_report_failure_does_not_raise(self):
        clock = Clock()

        def broken(_envelope):
            raise OSError("offline")
        watch = StopWatch(VEHICLE, lambda: COMMAND, broken, clock=clock,
                          log=lambda *_: None, background=False)
        stop_watch.REPORT_RETRY_S, saved = 0.0, stop_watch.REPORT_RETRY_S
        try:
            feed(watch, clock, 30)
        finally:
            stop_watch.REPORT_RETRY_S = saved
        self.assertEqual(len(watch.reported), 1)


class AlertFile(unittest.TestCase):
    def test_written_while_stopped_and_cleared_after(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "alerts.json"
            watch, clock, _sent, holder = make(alert_file=path)
            self.assertEqual(json.loads(path.read_text("utf-8"))["alerts"], [])
            feed(watch, clock, 45)
            alerts = json.loads(path.read_text("utf-8"))["alerts"]
            self.assertEqual(len(alerts), 1)
            self.assertGreaterEqual(alerts[0]["stoppedForS"], 45)
            holder["cmd"] = None                      # 指令結束
            feed(watch, clock, 1)
            self.assertEqual(json.loads(path.read_text("utf-8"))["alerts"], [])


class MatchesTheContract(unittest.TestCase):
    def test_envelope_validates_against_robot_fault_schema(self):
        try:
            import jsonschema
        except ImportError:
            self.skipTest("jsonschema not installed")
        schema = json.loads((REPO_ROOT / "vendor" / "contracts" / "robot-fault.schema.json")
                            .read_text("utf-8"))
        checker = jsonschema.FormatChecker()
        for command in (COMMAND, {"commandId": COMMAND["commandId"],
                                  "target": {"kind": "route_job", "id": COMMAND["target"]["id"]}}):
            watch, clock, sent, _ = make(command=command)
            feed(watch, clock, 30, state="safe_stopped")
            jsonschema.validate(sent[0], schema, format_checker=checker)


if __name__ == "__main__":
    unittest.main()
