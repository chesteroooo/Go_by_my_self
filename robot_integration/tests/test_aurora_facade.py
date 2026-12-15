#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 2 Aurora 換圖／重定位測試 —— 不需要 ROS、不需要 Aurora、不需要車。

重點：
  - edge-triggered 的 Succeed 只出現一則，訂閱必須先接上才送請求
  - 逾時／失敗狀態不得被當成成功
  - checksum 不符必須拒絕載入
  - 重定位失敗時不得宣稱就緒
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

from aurora_facade import (  # noqa: E402
    POSE_JUMP_M,
    AuroraError,
    AuroraFacade,
    LegRegistry,
    RelocalizationLatch,
)

QUIET = lambda *args, **kwargs: None  # noqa: E731


class FakeAuroraRos:
    """假 Aurora，虛擬時鐘。可精確重現 edge-triggered 的行為。"""

    def __init__(self, *, subscriber_connected_after=0.0, pose=(10.0, 20.0),
                 status_script=None, load_ok=True, pose_after_load=True):
        self.time = 500.0
        self.shutdown = False
        self._pose = pose
        self._subscriber_connected_after = subscriber_connected_after
        self._subscribe_started = None
        self.status_script = list(status_script or [])   # [(delay_s, status)]
        self._reloc_requested_at = None
        self.cancel_calls = 0
        self.request_calls = 0
        self.load_calls = []
        self.load_ok = load_ok
        self.pose_after_load = pose_after_load
        self._map_loaded_at = None
        self.request_returns = True

    # -- facade 用的介面
    def now(self):
        return self.time

    def sleep(self, seconds):
        self.time += seconds

    def is_shutdown(self):
        return self.shutdown

    def relocalization_subscriber_connected(self):
        if self._subscribe_started is None:
            self._subscribe_started = self.time
        return (self.time - self._subscribe_started) >= self._subscriber_connected_after

    def get_pose(self):
        if self._map_loaded_at is not None:
            if not self.pose_after_load:
                return None, 99.0
            if self.time - self._map_loaded_at < 1.0:
                return None, 99.0      # 載入期間位姿暫停
        return self._pose, 0.1

    def get_relocalization_status(self):
        """★ Succeed 只在腳本指定的那一刻出現一次，之後回 None（模擬 edge-trigger）。"""
        if self._reloc_requested_at is None:
            return ""
        elapsed = self.time - self._reloc_requested_at
        for delay, status in self.status_script:
            if delay <= elapsed < delay + 0.3:
                return status
        return "RelocalizationNone"

    def cancel_relocalization(self):
        self.cancel_calls += 1

    def request_relocalization(self):
        self.request_calls += 1
        self._reloc_requested_at = self.time
        return self.request_returns

    def load_map(self, path):
        self.load_calls.append(path)
        self._map_loaded_at = self.time
        return self.load_ok

    def get_system_status(self):
        return "ok"

    def get_connection_state(self):
        return "connected"

    def move_pose(self, dx, dy=0.0):
        self._pose = (self._pose[0] + dx, self._pose[1] + dy)


def make_registry(tmpdir, checksum=None, create_file=True):
    map_dir = Path(tmpdir) / "maps"
    map_dir.mkdir(parents=True, exist_ok=True)
    if create_file:
        (map_dir / "A_B.stcm").write_bytes(b"pretend map")
    real = "aa" * 32
    data = {
        "mappingStatus": "unapproved",
        "mapDirectory": str(map_dir),
        "planDirectory": str(Path(tmpdir) / "route"),
        "legs": {"A_B": {"map": "A_B.stcm", "plan": "routes_A_B/plan_A_B.csv",
                         "sha256": checksum or real}},
    }
    path = Path(tmpdir) / "legs.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return LegRegistry(path)


def facade(ros, registry, hasher_value="aa" * 32):
    instance = AuroraFacade(ros, registry, log=QUIET)
    registry.verify_map = lambda leg_id, _h=None: (
        None if registry.legs[leg_id]["sha256"] == hasher_value
        else (_ for _ in ()).throw(AuroraError("MAP_CHECKSUM_MISMATCH", "mismatch")))
    return instance


class ShippedRegistry(unittest.TestCase):
    """實際 legs.json 的內容檢查。"""

    def setUp(self):
        self.registry = LegRegistry(REPO_ROOT / "legs.json")

    def test_all_eight_legs_present_with_checksums(self):
        campus = {leg_id: entry for leg_id, entry in self.registry.legs.items() if not leg_id.startswith("HC_")}
        self.assertEqual(len(campus), 8)
        for leg_id, entry in campus.items():
            self.assertRegex(entry["sha256"], r"^[0-9a-f]{64}$", leg_id)
            self.assertTrue(entry["map"].endswith(".stcm"), leg_id)

    def test_huachuang_legs_are_unsigned_or_properly_signed(self):
        # 花創展場兩段：錄圖前 sha256 是 null（bridge 會拒絕），登錄後必須是完整 checksum。
        huachuang = {leg_id: entry for leg_id, entry in self.registry.legs.items() if leg_id.startswith("HC_")}
        self.assertEqual(sorted(huachuang), ["HC_MAIN_SIDE", "HC_SIDE_MAIN"])
        for leg_id, entry in huachuang.items():
            if entry["sha256"] is not None:
                self.assertRegex(entry["sha256"], r"^[0-9a-f]{64}$", leg_id)
            self.assertTrue(entry["map"].endswith(".stcm"), leg_id)

    def test_mapping_is_still_unapproved(self):
        self.assertEqual(self.registry.mapping_status, "unapproved")

    def test_registry_accepts_a_string_path(self):
        """bridge.py 用 os.path.join 組路徑，傳進來的是 str 不是 Path。"""
        registry = LegRegistry(str(REPO_ROOT / "legs.json"))
        self.assertEqual(registry.legs, self.registry.legs)

    def test_unknown_leg_is_refused(self):
        with self.assertRaises(AuroraError) as caught:
            self.registry.map_path("Z_Q")
        self.assertEqual(caught.exception.code, "LEG_ID_NOT_ALLOWED")

    def test_paths_are_resolved_internally_not_supplied(self):
        """路徑一定落在登錄的目錄下，不會因為 legId 而逃逸。"""
        for leg_id in self.registry.legs:
            self.assertEqual(self.registry.map_path(leg_id).parent,
                             self.registry.map_directory)


class Latch(unittest.TestCase):
    """
    ★ 車上整合測試實際踩到的 bug：Succeed 只出現一則，數十毫秒後被
    RelocalizationNone 蓋掉，而輪詢間隔 200 ms —— 只存「最新值」就會錯過，
    重定位永遠卡在 localizing。
    """

    def test_succeed_survives_being_overwritten_by_none(self):
        latch = RelocalizationLatch()
        latch.observe("RelocalizationNone")
        latch.observe("RelocalizationSucceed")      # 唯一的一則
        for _ in range(50):
            latch.observe("RelocalizationNone")     # 後續不斷覆蓋
        self.assertIn("Succeed", latch.read(),
                      "the single Succeed must not be lost")

    def test_failure_also_survives(self):
        latch = RelocalizationLatch()
        latch.observe("RelocalizationFailed")
        latch.observe("RelocalizationNone")
        self.assertIn("Failed", latch.read())

    def test_reset_clears_the_previous_result(self):
        latch = RelocalizationLatch()
        latch.observe("RelocalizationSucceed")
        latch.reset()
        latch.observe("RelocalizationNone")
        self.assertNotIn("Succeed", latch.read(),
                         "a new attempt must not read the previous Succeed")

    def test_non_terminal_status_is_still_visible_for_logging(self):
        latch = RelocalizationLatch()
        latch.observe("RelocalizationWorking")
        self.assertEqual(latch.read(), "RelocalizationWorking")

    def test_none_and_empty_are_tolerated(self):
        latch = RelocalizationLatch()
        latch.observe(None)
        self.assertEqual(latch.read(), "")


class MapChecksum(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)

    def test_missing_map_file_is_reported(self):
        registry = make_registry(self.temporary.name, create_file=False)
        with self.assertRaises(AuroraError) as caught:
            registry.verify_map("A_B")
        self.assertEqual(caught.exception.code, "MAP_FILE_MISSING")

    def test_checksum_mismatch_refuses_the_map(self):
        registry = make_registry(self.temporary.name, checksum="bb" * 32)
        with self.assertRaises(AuroraError) as caught:
            registry.verify_map("A_B")
        self.assertEqual(caught.exception.code, "MAP_CHECKSUM_MISMATCH")

    def test_matching_checksum_passes(self):
        import hashlib
        digest = hashlib.sha256(b"pretend map").hexdigest()
        registry = make_registry(self.temporary.name, checksum=digest)
        registry.verify_map("A_B")            # 不應丟出例外


class Relocalization(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.registry = make_registry(self.temporary.name)

    def test_subscriber_must_connect_before_the_request_is_sent(self):
        """★ 若先送請求再訂閱，那唯一一則 Succeed 會被漏掉。"""
        ros = FakeAuroraRos(subscriber_connected_after=2.0,
                            status_script=[(1.0, "RelocalizationSucceed")])
        instance = facade(ros, self.registry)
        result = instance.relocalize()
        self.assertTrue(result["localized"])
        self.assertEqual(ros.request_calls, 1)
        # 請求必須在訂閱接上之後才送出
        self.assertGreaterEqual(ros._reloc_requested_at, 500.0 + 2.0)

    def test_absent_aurora_node_fails_instead_of_hanging(self):
        ros = FakeAuroraRos(subscriber_connected_after=10_000.0)
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError) as caught:
            instance.relocalize()
        self.assertEqual(caught.exception.code, "AURORA_NODE_ABSENT")
        self.assertEqual(ros.request_calls, 0, "must not request without a subscriber")

    def test_stale_request_is_cancelled_first(self):
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationSucceed")])
        instance = facade(ros, self.registry)
        instance.relocalize()
        self.assertEqual(ros.cancel_calls, 1,
                         "a lingering request makes the retry a no-op; must cancel first")

    def test_service_returning_false_still_waits_for_the_result(self):
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationSucceed")])
        ros.request_returns = False        # "already in progress"
        instance = facade(ros, self.registry)
        self.assertTrue(instance.relocalize()["localized"])

    def test_pose_jump_is_accepted_when_the_topic_message_is_missed(self):
        """topic 那一則被漏掉時，位姿跳變仍然是有效佐證。"""
        ros = FakeAuroraRos(status_script=[])      # 永遠不會出現 Succeed
        instance = facade(ros, self.registry)
        original_sleep = ros.sleep

        def sleep_and_jump(seconds):
            original_sleep(seconds)
            if ros.time - (ros._reloc_requested_at or ros.time) > 1.0:
                ros.move_pose(POSE_JUMP_M + 0.5)
        ros.sleep = sleep_and_jump

        result = instance.relocalize()
        self.assertTrue(result["localized"])
        self.assertEqual(result["evidence"], "pose_jump")

    def test_failure_status_is_not_success(self):
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationFailed")])
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError) as caught:
            instance.relocalize()
        self.assertEqual(caught.exception.code, "RELOCALIZATION_FAILED")

    def test_timeout_is_a_failure_not_an_assumption(self):
        ros = FakeAuroraRos(status_script=[])
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError) as caught:
            instance.relocalize(timeout_s=30.0, use_pose_jump=False)
        self.assertEqual(caught.exception.code, "RELOCALIZATION_TIMEOUT")

    def test_shutdown_during_relocalization_fails(self):
        ros = FakeAuroraRos(status_script=[])
        instance = facade(ros, self.registry)
        original_sleep = ros.sleep

        def sleep_then_shutdown(seconds):
            original_sleep(seconds)
            if ros.time > 505.0:
                ros.shutdown = True
        ros.sleep = sleep_then_shutdown
        with self.assertRaises(AuroraError) as caught:
            instance.relocalize(use_pose_jump=False)
        self.assertEqual(caught.exception.code, "ROS_SHUTDOWN")


class PrepareLeg(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.registry = make_registry(self.temporary.name)

    def test_map_load_clears_localization(self):
        """新圖的座標系與舊圖無關 —— 載入後必須重新定位。"""
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationSucceed")])
        instance = facade(ros, self.registry)
        instance.relocalize()
        self.assertTrue(instance.status()["localized"])
        instance.load_map("A_B")
        self.assertFalse(instance.status()["localized"],
                         "loading a new map must invalidate localization")

    def test_prepare_leg_requires_both_steps(self):
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationSucceed")])
        instance = facade(ros, self.registry)
        result = instance.prepare_leg("A_B")
        self.assertTrue(result["ready"])
        self.assertEqual(ros.load_calls and 1, 1)

    def test_relocalization_failure_means_not_ready(self):
        """★ 重定位失敗絕不能繼續開 —— 位姿還在舊圖的座標系。"""
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationFailed")])
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError):
            instance.prepare_leg("A_B")
        self.assertFalse(instance.status()["localized"])

    def test_map_load_rejection_is_reported(self):
        ros = FakeAuroraRos(load_ok=False)
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError) as caught:
            instance.load_map("A_B")
        self.assertEqual(caught.exception.code, "MAP_LOAD_FAILED")

    def test_pose_never_resuming_after_load_times_out(self):
        ros = FakeAuroraRos(pose_after_load=False)
        instance = facade(ros, self.registry)
        with self.assertRaises(AuroraError) as caught:
            instance.load_map("A_B")
        self.assertEqual(caught.exception.code, "MAP_LOAD_TIMEOUT")

    def test_invalidate_forces_relocalization_again(self):
        ros = FakeAuroraRos(status_script=[(0.5, "RelocalizationSucceed")])
        instance = facade(ros, self.registry)
        instance.prepare_leg("A_B")
        first = len(ros.load_calls)
        instance.invalidate()
        instance.prepare_leg("A_B")
        self.assertGreater(len(ros.load_calls), first,
                           "after invalidate the leg must be prepared again")


if __name__ == "__main__":
    unittest.main(verbosity=2)
