#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 3 route projection 測試。

核心紀律：校正未簽核就**不投影**。投影出一個沒人量過的數字，
網站上的車就會停在錯的地方 —— 那比不顯示更糟。
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))

from projection import (  # noqa: E402
    ProgressMonotonic,
    ProjectionUnavailable,
    SegmentProjector,
)

VERSION = "ndhu-four-stop-route-v4"
CHECKSUM = "sha256:712c4b12e3932647eb0856699fe4ace4bd9a2434c325b97451e07abbd7120ef9"


def calibration(status="approved", version=VERSION, checksum=CHECKSUM, legs=None):
    return {
        "status": status,
        "routeGraphVersion": version,
        "routeGraphChecksum": checksum,
        "legs": legs if legs is not None else {
            "A_B": {"segments": [
                {"segmentId": "edge-north-library", "fromProgress": 0.0, "toProgress": 0.4},
                {"segmentId": "edge-trunk-north", "fromProgress": 0.4, "toProgress": 1.0},
            ]},
        },
    }


def projector(**kwargs):
    return SegmentProjector(calibration(**kwargs), VERSION, CHECKSUM)


class Gating(unittest.TestCase):
    """★ 審查 E-4：示意圖是像素，不是公尺，切分點只能來自實地校正。"""

    def assert_unavailable(self, instance, code, leg="A_B", progress=0.5):
        with self.assertRaises(ProjectionUnavailable) as caught:
            instance.project(leg, progress)
        self.assertEqual(caught.exception.code, code)

    def test_unapproved_calibration_refuses_to_project(self):
        self.assert_unavailable(projector(status="unapproved"), "CALIBRATION_UNAPPROVED")

    def test_absent_calibration_refuses_to_project(self):
        instance = SegmentProjector(None, VERSION, CHECKSUM)
        self.assertFalse(instance.approved)
        self.assert_unavailable(instance, "CALIBRATION_UNAPPROVED")

    def test_missing_file_is_treated_as_absent(self):
        with tempfile.TemporaryDirectory() as directory:
            instance = SegmentProjector.from_path(
                Path(directory) / "nope.json", VERSION, CHECKSUM)
            self.assertFalse(instance.approved)
            self.assertEqual(instance.status()["status"], "absent")

    def test_calibration_signed_against_another_graph_is_refused(self):
        self.assert_unavailable(projector(checksum="sha256:" + "0" * 64),
                                "ROUTE_VERSION_MISMATCH")
        self.assert_unavailable(projector(version="something-else"),
                                "ROUTE_VERSION_MISMATCH")

    def test_uncalibrated_leg_is_refused(self):
        self.assert_unavailable(projector(), "LEG_NOT_CALIBRATED", leg="C_D")

    def test_segment_outside_the_allowed_list_is_refused(self):
        with self.assertRaises(ProjectionUnavailable) as caught:
            projector().project("A_B", 0.1, allowed_segment_ids=["edge-hss1"])
        self.assertEqual(caught.exception.code, "ROUTE_SEGMENT_NOT_ALLOWED")


class Projecting(unittest.TestCase):
    def test_first_and_second_span(self):
        instance = projector()
        early = instance.project("A_B", 0.2)
        self.assertEqual(early["segmentId"], "edge-north-library")
        self.assertAlmostEqual(early["progress"], 0.5, places=3)

        late = instance.project("A_B", 0.7)
        self.assertEqual(late["segmentId"], "edge-trunk-north")
        self.assertAlmostEqual(late["progress"], 0.5, places=3)

    def test_boundaries_are_covered(self):
        instance = projector()
        self.assertEqual(instance.project("A_B", 0.0)["segmentId"], "edge-north-library")
        self.assertEqual(instance.project("A_B", 0.4)["segmentId"], "edge-trunk-north")
        # 進度剛好 1.0 必須落在最後一段，不能掉出所有區間
        end = instance.project("A_B", 1.0)
        self.assertEqual(end["segmentId"], "edge-trunk-north")
        self.assertAlmostEqual(end["progress"], 1.0, places=3)

    def test_progress_is_clamped(self):
        instance = projector()
        self.assertEqual(instance.project("A_B", -5.0)["segmentId"], "edge-north-library")
        self.assertEqual(instance.project("A_B", 42.0)["segmentId"], "edge-trunk-north")

    def test_allowed_segment_list_permits_its_own_segments(self):
        result = projector().project("A_B", 0.7,
                                     allowed_segment_ids=["edge-north-library",
                                                          "edge-trunk-north"])
        self.assertEqual(result["segmentId"], "edge-trunk-north")

    def test_non_increasing_span_is_rejected(self):
        bad = projector(legs={"A_B": {"segments": [
            {"segmentId": "edge-a", "fromProgress": 0.5, "toProgress": 0.5}]}})
        with self.assertRaises(ProjectionUnavailable) as caught:
            bad.project("A_B", 0.5)
        self.assertEqual(caught.exception.code, "CALIBRATION_INVALID")

    def test_gap_in_coverage_is_reported(self):
        sparse = projector(legs={"A_B": {"segments": [
            {"segmentId": "edge-a", "fromProgress": 0.0, "toProgress": 0.3}]}})
        with self.assertRaises(ProjectionUnavailable) as caught:
            sparse.project("A_B", 0.9)
        self.assertEqual(caught.exception.code, "CALIBRATION_INCOMPLETE")


class ShippedState(unittest.TestCase):
    def test_no_calibration_is_shipped_yet(self):
        """校正尚未量測，更未簽核 —— 現況就該是投影不出來。"""
        instance = SegmentProjector.from_path(
            REPO_ROOT / "calibration.json", VERSION, CHECKSUM)
        self.assertFalse(instance.approved,
                         "shipping an approved calibration requires a signed measurement")


class Monotonic(unittest.TestCase):
    """★ 審查 E-5：重定位收斂時位姿會跳，marker 不能跟著往回跳。"""

    def test_progress_only_moves_forward(self):
        tracker = ProgressMonotonic(settle_s=2.0)
        self.assertAlmostEqual(tracker.update("A_B", 0.30, now=100.0), 0.30)
        self.assertAlmostEqual(tracker.update("A_B", 0.45, now=101.0), 0.45)
        # 位姿跳回去 —— 對外的進度不得倒退
        self.assertAlmostEqual(tracker.update("A_B", 0.20, now=102.0), 0.45)

    def test_backward_jump_starts_a_settling_window(self):
        tracker = ProgressMonotonic(settle_s=2.0)
        tracker.update("A_B", 0.5, now=100.0)
        self.assertFalse(tracker.settling(100.5))
        tracker.update("A_B", 0.2, now=101.0)
        self.assertTrue(tracker.settling(102.0), "must go degraded right after a jump")
        self.assertFalse(tracker.settling(103.5), "and recover once it settles")

    def test_changing_leg_resets_progress(self):
        tracker = ProgressMonotonic()
        tracker.update("A_B", 0.9, now=100.0)
        self.assertAlmostEqual(tracker.update("B_C", 0.1, now=101.0), 0.1,
                               msg="a new leg starts from its own beginning")


if __name__ == "__main__":
    unittest.main(verbosity=2)
