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

ROUTE_GRAPH = json.loads(
    (REPO_ROOT / "vendor" / "contracts" / "route-graph.v5.json").read_text(encoding="utf-8"))
VERSION = ROUTE_GRAPH["version"]
CHECKSUM = ROUTE_GRAPH["checksum"]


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


class SyntheticLegs(unittest.TestCase):
    """合成 leg 沒有實體地圖，因此不需要也不可能有校正資料。"""

    def projector(self, **kwargs):
        return SegmentProjector(calibration(**kwargs), VERSION, CHECKSUM, ROUTE_GRAPH)

    def test_synthetic_leg_projects_without_calibration(self):
        instance = SegmentProjector(None, VERSION, CHECKSUM, ROUTE_GRAPH)
        self.assertFalse(instance.approved)
        result = instance.project("SIM_LIBRARY_HSS2", 0.5)
        self.assertEqual(result["segmentId"], "edge-library-hss2")
        self.assertAlmostEqual(result["progress"], 0.5, places=2)

    def test_synthetic_leg_runs_backwards_along_a_shared_edge(self):
        instance = self.projector()
        start = instance.project("SIM_HSS2_LIBRARY", 0.0)
        end = instance.project("SIM_HSS2_LIBRARY", 1.0)
        self.assertEqual(start["segmentId"], "edge-library-hss2")
        self.assertEqual(start["progress"], 1.0)
        self.assertEqual(end["progress"], 0.0)

    def test_synthetic_leg_crosses_every_edge_between_distant_stops(self):
        instance = self.projector()
        seen = {instance.project("SIM_LIBRARY_ADMIN", step / 40.0)["segmentId"]
                for step in range(41)}
        self.assertEqual(seen, {"edge-library-hss2", "edge-hss2-hss1", "edge-hss1-admin"})

    def test_synthetic_leg_honours_the_allowed_segments(self):
        instance = self.projector()
        with self.assertRaises(ProjectionUnavailable) as caught:
            instance.project("SIM_LIBRARY_HSS2", 0.5, allowed_segment_ids=["edge-hss1-admin"])
        self.assertEqual(caught.exception.code, "ROUTE_SEGMENT_NOT_ALLOWED")

    def test_synthetic_leg_needs_the_route_graph(self):
        instance = SegmentProjector(None, VERSION, CHECKSUM)
        with self.assertRaises(ProjectionUnavailable) as caught:
            instance.project("SIM_LIBRARY_HSS2", 0.5)
        self.assertEqual(caught.exception.code, "ROUTE_GRAPH_UNAVAILABLE")


class ReversedEdges(unittest.TestCase):
    """反向行駛時 marker 必須沿著同一條邊往回走，而不是重新從 0 開始。"""

    def test_edge_progress_runs_from_one_to_zero(self):
        instance = SegmentProjector(calibration(legs={"B_A": {"segments": [
            {"segmentId": "edge-library-hss2", "fromProgress": 0.0, "toProgress": 1.0,
             "edgeFrom": 1.0, "edgeTo": 0.0}]}}), VERSION, CHECKSUM)
        self.assertEqual(instance.project("B_A", 0.0)["progress"], 1.0)
        self.assertEqual(instance.project("B_A", 0.25)["progress"], 0.75)
        self.assertEqual(instance.project("B_A", 1.0)["progress"], 0.0)

    def test_missing_direction_still_reads_as_forward(self):
        instance = SegmentProjector(calibration(legs={"A_B": {"segments": [
            {"segmentId": "edge-library-hss2", "fromProgress": 0.0, "toProgress": 1.0}]}}),
            VERSION, CHECKSUM)
        self.assertEqual(instance.project("A_B", 0.25)["progress"], 0.25)


class ShippedState(unittest.TestCase):
    """
    以前這裡擋的是「不准出貨已簽核的校正」，因為 v4 的示意圖是憑空畫的，
    切分點沒有人量過。v5 的示意圖就是實測道路中心線，所以規則改成：
    要出貨 `approved`，就必須說得出數字是從哪份量測來的，而且對應當前的
    route graph、涵蓋全部八段。**沒有來源就不准 approved** 這條沒有放寬。
    """

    def setUp(self):
        path = REPO_ROOT / "calibration.json"
        self.shipped = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}

    def test_approved_calibration_must_name_the_survey_it_came_from(self):
        if self.shipped.get("status") != "approved":
            return
        source = self.shipped.get("source", {})
        spine = source.get("spine", "")
        self.assertTrue(spine, "an approved calibration must name the survey it came from")
        self.assertTrue((REPO_ROOT.parent / spine).exists(),
                        "the named survey file %r does not exist" % spine)
        self.assertEqual(sorted(source.get("stationArcFractions", {})), ["A", "B", "C", "D"])

    def test_approved_calibration_matches_the_pinned_route_graph(self):
        if self.shipped.get("status") != "approved":
            return
        self.assertEqual(self.shipped.get("routeGraphVersion"), VERSION)
        self.assertEqual(self.shipped.get("routeGraphChecksum"), CHECKSUM)

    def test_approved_calibration_covers_every_taught_leg_end_to_end(self):
        if self.shipped.get("status") != "approved":
            return
        legs = self.shipped.get("legs", {})
        # 校園的校正只涵蓋校園的八段；花創展場有自己的 calibration.huachuang.json。
        self.assertEqual(sorted(legs), sorted(leg for leg in json.loads(
            (REPO_ROOT / "legs.json").read_text(encoding="utf-8"))["legs"] if not leg.startswith("HC_")))
        edge_ids = {edge["id"] for edge in ROUTE_GRAPH["edges"]}
        for leg_id, leg in legs.items():
            spans = leg["segments"]
            self.assertAlmostEqual(spans[0]["fromProgress"], 0.0, msg=leg_id)
            self.assertAlmostEqual(spans[-1]["toProgress"], 1.0, msg=leg_id)
            for index, span in enumerate(spans):
                self.assertIn(span["segmentId"], edge_ids, leg_id)
                if index:
                    self.assertAlmostEqual(span["fromProgress"], spans[index - 1]["toProgress"],
                                           msg="%s has a gap" % leg_id)

    def test_shipped_calibration_is_reproducible_from_the_survey(self):
        """手改過的校正檔會在這裡被抓到 —— 那些數字必須是算出來的。"""
        if self.shipped.get("status") != "approved":
            return
        sys.path.insert(0, str(REPO_ROOT / "tools"))
        import build_calibration
        built = build_calibration.build()
        self.assertEqual(self.shipped["legs"], built["legs"],
                         "calibration.json no longer matches the surveyed centreline")
        self.assertEqual(self.shipped["source"], built["source"])

    def test_shipped_calibration_projects_the_whole_of_every_leg(self):
        instance = SegmentProjector(self.shipped, VERSION, CHECKSUM, ROUTE_GRAPH)
        if not instance.approved:
            return
        for leg_id in self.shipped.get("legs", {}):
            for step in range(21):
                result = instance.project(leg_id, step / 20.0)
                self.assertGreaterEqual(result["progress"], 0.0, leg_id)
                self.assertLessEqual(result["progress"], 1.0, leg_id)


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
