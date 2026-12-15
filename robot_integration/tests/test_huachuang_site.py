#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
第二個場地：花創展場（大門 ↔ 側門）。

和校園完全分開：自己的 leg、自己的校正檔、自己的路線圖版本。這裡驗證的是
「錄好地圖、登錄 checksum 之後，車端不需要再改程式碼」—— 以及在那之前，
每一道關卡都會安全地拒絕。
"""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "agent"))
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

from aurora_facade import AuroraError, LegRegistry  # noqa: E402
from projection import ProjectionUnavailable, SiteProjectors, SegmentProjector, build_site_projectors  # noqa: E402
from protocol import valid_leg_id  # noqa: E402
from telemetry import TelemetryBuilder  # noqa: E402

HC_VERSION = "huachuang-two-stop-route-v1"
HC_CHECKSUM = "sha256:213495fbc05faf8d4f2a799e99e644fcf08e67d597da3c03747aa4c5caabfb04"
CAMPUS_GRAPH = json.loads((REPO_ROOT / "vendor" / "contracts" / "route-graph.v5.json").read_text(encoding="utf-8"))
# 與網站 contracts/route-graph.huachuang-v1.json 相同的內容；vendor 更新前先內嵌。
HC_GRAPH = {
    "version": HC_VERSION, "checksum": HC_CHECKSUM, "viewBox": [0, 0, 1000, 650],
    "nodes": [{"id": "MAIN_GATE", "x": 430, "y": 130}, {"id": "SIDE_GATE", "x": 430, "y": 520}],
    "edges": [{"id": "edge-main-gate-side-gate", "fromNodeId": "MAIN_GATE", "toNodeId": "SIDE_GATE",
               "points": [[800, 130], [800, 520]]}],
}


def read_json(name):
    return json.loads((REPO_ROOT / name).read_text(encoding="utf-8"))


def site_projectors():
    return SiteProjectors([
        SegmentProjector(read_json("calibration.json"), CAMPUS_GRAPH["version"], CAMPUS_GRAPH["checksum"], CAMPUS_GRAPH),
        SegmentProjector(read_json("calibration.huachuang.json"), HC_VERSION, HC_CHECKSUM, HC_GRAPH),
    ])


class BridgeKnowsTheLegs(unittest.TestCase):
    def test_both_huachuang_legs_are_allowed(self):
        self.assertTrue(valid_leg_id("HC_MAIN_SIDE"))
        self.assertTrue(valid_leg_id("HC_SIDE_MAIN"))
        self.assertFalse(valid_leg_id("HC_MAIN"))
        self.assertFalse(valid_leg_id("A_SIDE"))

    def test_registry_lists_them_unsigned_until_taught(self):
        legs = read_json("legs.json")["legs"]
        self.assertEqual(legs["HC_MAIN_SIDE"]["plan"], "routes_HC_MAIN_SIDE/plan_MAIN_SIDE.csv")
        self.assertEqual(legs["HC_SIDE_MAIN"]["plan"], "routes_HC_SIDE_MAIN/plan_SIDE_MAIN.csv")
        self.assertEqual(legs["HC_MAIN_SIDE"]["map"], "HC_MAIN_SIDE.stcm")
        # 校園八段原封不動
        self.assertEqual(sorted(k for k in legs if not k.startswith("HC_")),
                         ["A_B", "A_D", "B_A", "B_C", "C_B", "C_D", "D_A", "D_C"])

    def test_an_unsigned_map_is_refused_even_if_the_file_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory) / "HC_MAIN_SIDE.stcm").write_bytes(b"map")
            registry_file = Path(directory) / "legs.json"
            registry_file.write_text(json.dumps({
                "mapDirectory": directory, "planDirectory": directory,
                "legs": {"HC_MAIN_SIDE": {"map": "HC_MAIN_SIDE.stcm", "plan": "p.csv", "sha256": None}},
            }), encoding="utf-8")
            with self.assertRaises(AuroraError) as caught:
                LegRegistry(registry_file).verify_map("HC_MAIN_SIDE")
            self.assertEqual(caught.exception.code, "MAP_NOT_REGISTERED")


class TelemetryNamesTheRightSite(unittest.TestCase):
    def test_huachuang_leg_projects_onto_the_huachuang_graph(self):
        projected = site_projectors().project("HC_MAIN_SIDE", 0.25)
        self.assertEqual(projected["segmentId"], "edge-main-gate-side-gate")
        self.assertAlmostEqual(projected["progress"], 0.25)
        self.assertEqual(projected["routeGraphVersion"], HC_VERSION)
        self.assertEqual(projected["routeGraphChecksum"], HC_CHECKSUM)

    def test_the_return_leg_runs_the_edge_backwards(self):
        self.assertAlmostEqual(site_projectors().project("HC_SIDE_MAIN", 0.25)["progress"], 0.75)

    def test_campus_legs_still_report_the_campus_graph(self):
        projected = site_projectors().project("A_B", 0.5)
        self.assertEqual(projected["routeGraphVersion"], CAMPUS_GRAPH["version"])

    def test_synthetic_leg_finds_its_site_by_stops(self):
        projected = site_projectors().project("SIM_LIBRARY_HSS2", 0.5)
        self.assertEqual(projected["routeGraphVersion"], CAMPUS_GRAPH["version"])

    def test_unknown_leg_is_not_drawn(self):
        with self.assertRaises(ProjectionUnavailable):
            site_projectors().project("Z_Q", 0.5)

    def test_telemetry_carries_the_version_of_the_leg_it_is_on(self):
        builder = TelemetryBuilder("vehicle", "boot", projector=site_projectors(),
                                   route_version=CAMPUS_GRAPH["version"], route_checksum=CAMPUS_GRAPH["checksum"])
        route = builder.route_for({"legId": "HC_MAIN_SIDE", "legProgress": 0.5, "lateralM": 0.1}, "valid")
        self.assertEqual(route["routeGraphVersion"], HC_VERSION)
        self.assertEqual(route["routeGraphChecksum"], HC_CHECKSUM)
        self.assertEqual(route["segmentId"], "edge-main-gate-side-gate")

    def test_calibration_files_are_matched_to_graphs_by_version(self):
        projectors = build_site_projectors(REPO_ROOT, {CAMPUS_GRAPH["version"]: CAMPUS_GRAPH, HC_VERSION: HC_GRAPH})
        self.assertTrue(projectors.approved)
        self.assertIn("HC_MAIN_SIDE", projectors.status()["legs"])
        self.assertIn("A_B", projectors.status()["legs"])

    def test_a_graph_without_calibration_draws_nothing_for_physical_legs(self):
        with tempfile.TemporaryDirectory() as directory:
            projectors = build_site_projectors(directory, {HC_VERSION: HC_GRAPH})
            self.assertFalse(projectors.approved)
            with self.assertRaises(ProjectionUnavailable):
                projectors.project("HC_MAIN_SIDE", 0.5)

    def test_two_calibrations_for_one_graph_are_refused(self):
        with tempfile.TemporaryDirectory() as directory:
            for name in ("calibration.json", "calibration.copy.json"):
                (Path(directory) / name).write_text(json.dumps({"routeGraphVersion": HC_VERSION}), encoding="utf-8")
            with self.assertRaises(ValueError):
                build_site_projectors(directory, {HC_VERSION: HC_GRAPH})


class RegisteringATaughtLeg(unittest.TestCase):
    SCRIPT = REPO_ROOT / "scripts" / "register_leg.py"

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        root = Path(self.directory.name)
        (root / "HC_MAIN_SIDE.stcm").write_bytes(b"taught map")
        (root / "routes_HC_MAIN_SIDE").mkdir()
        (root / "routes_HC_MAIN_SIDE" / "plan_MAIN_SIDE.csv").write_text(
            "# 路線 MAIN→SIDE (x,y,yaw_rad)\n0,0,0\n3,0,0\n3,4,1.57\n", encoding="utf-8")
        self.registry = root / "legs.json"
        self.registry.write_text(json.dumps({
            "mappingStatus": "unapproved", "mapDirectory": str(root), "planDirectory": str(root),
            "legs": {"HC_MAIN_SIDE": {"map": "HC_MAIN_SIDE.stcm", "plan": "routes_HC_MAIN_SIDE/plan_MAIN_SIDE.csv",
                                      "sha256": None, "lengthM": None, "waypoints": None}},
        }), encoding="utf-8")

    def tearDown(self):
        self.directory.cleanup()

    def run_script(self, *args):
        return subprocess.run([sys.executable, str(self.SCRIPT), "--registry", str(self.registry), *args],
                              capture_output=True, text=True)

    def test_writes_checksum_length_and_waypoints(self):
        result = self.run_script("HC_MAIN_SIDE")
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        leg = json.loads(self.registry.read_text(encoding="utf-8"))["legs"]["HC_MAIN_SIDE"]
        self.assertEqual(leg["sha256"], hashlib.sha256(b"taught map").hexdigest())
        self.assertEqual(leg["lengthM"], 7.0)
        self.assertEqual(leg["waypoints"], 3)
        self.assertEqual(json.loads(self.registry.read_text(encoding="utf-8"))["mappingStatus"], "unapproved")

    def test_dry_run_writes_nothing(self):
        self.assertEqual(self.run_script("--dry-run", "HC_MAIN_SIDE").returncode, 0)
        self.assertIsNone(json.loads(self.registry.read_text(encoding="utf-8"))["legs"]["HC_MAIN_SIDE"]["sha256"])

    def test_a_different_map_needs_replace(self):
        self.assertEqual(self.run_script("HC_MAIN_SIDE").returncode, 0)
        (Path(self.directory.name) / "HC_MAIN_SIDE.stcm").write_bytes(b"re-taught map")
        self.assertNotEqual(self.run_script("HC_MAIN_SIDE").returncode, 0)
        self.assertEqual(self.run_script("--replace", "HC_MAIN_SIDE").returncode, 0)

    def test_keeps_the_supervised_backup_in_step(self):
        backup = Path(str(self.registry) + ".orig")
        backup.write_text(self.registry.read_text(encoding="utf-8"), encoding="utf-8")
        self.assertEqual(self.run_script("HC_MAIN_SIDE").returncode, 0)
        self.assertEqual(json.loads(backup.read_text(encoding="utf-8"))["legs"]["HC_MAIN_SIDE"]["sha256"],
                         hashlib.sha256(b"taught map").hexdigest())

    def test_refuses_a_leg_the_code_does_not_know(self):
        self.assertNotEqual(self.run_script("HC_NOWHERE").returncode, 0)

    def test_refuses_when_the_map_is_missing(self):
        (Path(self.directory.name) / "HC_MAIN_SIDE.stcm").unlink()
        self.assertNotEqual(self.run_script("HC_MAIN_SIDE").returncode, 0)


if __name__ == "__main__":
    unittest.main()
