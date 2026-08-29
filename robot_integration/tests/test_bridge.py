#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 1 bridge 測試：deadman watchdog、legId 白名單、CANCEL 並行、單一連線。

全程使用 mock bridge —— 不 import rospy、不碰硬體、不動車。
對應 INTEGRATION_PLAN.md §9 的 #12、#13b、#13c、#13d。
"""

from __future__ import annotations

import os
import socket
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))
sys.path.insert(0, str(REPO_ROOT / "agent"))

from bridge_client import BridgeClient, BridgeHardware  # noqa: E402
from mock_bridge import MockBackend  # noqa: E402
from protocol import valid_leg_id  # noqa: E402
from server import BridgeServer  # noqa: E402

QUIET = lambda *args, **kwargs: None  # noqa: E731


class BridgeFixture:
    """在暫存 socket 上跑一個 mock bridge。"""

    def __init__(self, leg_duration_s=0.4, deadman_timeout_s=0.4, allow_synthetic=True):
        self.directory = tempfile.TemporaryDirectory()
        self.socket_path = os.path.join(self.directory.name, "bridge.sock")
        self.backend = MockBackend(leg_duration_s=leg_duration_s, log=QUIET)
        self.server = BridgeServer(self.backend, self.socket_path, allowed_uids={os.getuid()},
                                   log=QUIET, allow_synthetic_legs=allow_synthetic,
                                   deadman_timeout_s=deadman_timeout_s)
        self.server.start()
        self.thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.thread.start()

    def _accept_loop(self):
        try:
            self.server.serve_forever()
        except OSError:
            pass

    def client(self, keepalive=True):
        client = BridgeClient(self.socket_path, log=QUIET)
        client.connect()
        if keepalive:
            client.start_keepalive()
        return client

    def close(self):
        self.server.close()
        self.directory.cleanup()


class LegWhitelist(unittest.TestCase):
    """★ S-1：start_leg 只收 legId，絕不接受路徑。"""

    def test_path_strings_are_rejected(self):
        for candidate in ("../../etc/passwd",
                          "/home/wheeltec/maps/A_B.stcm",
                          "routes_A_B/plan_A_B.csv",
                          "A_B/../../x"):
            self.assertFalse(valid_leg_id(candidate), candidate)
            self.assertFalse(valid_leg_id(candidate, allow_synthetic=True), candidate)

    def test_only_the_eight_legs_pass(self):
        for leg in ("A_B", "B_A", "B_C", "C_B", "C_D", "D_C", "A_D", "D_A"):
            self.assertTrue(valid_leg_id(leg))
        for leg in ("Z_Q", "a_b", "", None, 42, "A_B_C"):
            self.assertFalse(valid_leg_id(leg))

    def test_synthetic_legs_need_explicit_opt_in(self):
        self.assertFalse(valid_leg_id("SIM_LIBRARY_HSS2"))
        self.assertTrue(valid_leg_id("SIM_LIBRARY_HSS2", allow_synthetic=True))

    def test_server_rejects_a_path_over_the_socket(self):
        fixture = BridgeFixture()
        self.addCleanup(fixture.close)
        client = fixture.client()
        self.addCleanup(client.close)
        response = client.request("start_leg", legId="/home/wheeltec/maps/A_B.stcm")
        self.assertFalse(response["ok"])
        self.assertEqual(response["errorCode"], "LEG_ID_NOT_ALLOWED")

    def test_real_bridge_settings_reject_synthetic_legs(self):
        """實機 bridge（allow_synthetic=False）不得接受 SIM_*。"""
        fixture = BridgeFixture(allow_synthetic=False)
        self.addCleanup(fixture.close)
        client = fixture.client()
        self.addCleanup(client.close)
        response = client.request("start_leg", legId="SIM_LIBRARY_HSS2")
        self.assertFalse(response["ok"])
        self.assertEqual(response["errorCode"], "LEG_ID_NOT_ALLOWED")


class Deadman(unittest.TestCase):
    """★ E-1：agent 死掉時 bridge 絕不能繼續開車。"""

    def test_missing_keepalive_triggers_safe_stop(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.4)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)      # 故意不送 keepalive
        self.addCleanup(client.close)

        client.request("start_leg", legId="A_B")
        self.assertTrue(fixture.backend.status()["running"])

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and fixture.backend.status()["running"]:
            time.sleep(0.05)

        status = fixture.backend.status()
        self.assertFalse(status["running"], "deadman must stop the leg")
        self.assertEqual(status["state"], "safe_stopped")
        self.assertTrue(fixture.server.watchdog.tripped)

    def test_socket_eof_trips_immediately(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=30.0)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)
        client.request("start_leg", legId="A_B")
        self.assertTrue(fixture.backend.status()["running"])

        client.close()                                 # agent 消失

        # trip() 先設旗標才執行 safe-stop，所以要等實際停下來，不能只看旗標。
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (
                not fixture.server.watchdog.tripped or fixture.backend.status()["running"]):
            time.sleep(0.05)
        self.assertTrue(fixture.server.watchdog.tripped, "EOF must trip without waiting for timeout")
        self.assertFalse(fixture.backend.status()["running"])

    def test_start_leg_refused_while_tripped(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)
        self.addCleanup(client.close)
        client.request("start_leg", legId="A_B")

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.server.watchdog.tripped:
            time.sleep(0.05)

        response = client.request("start_leg", legId="A_B")
        self.assertFalse(response["ok"])
        self.assertEqual(response["errorCode"], "BRIDGE_DEADMAN_TRIPPED")

    def test_cancel_acknowledges_and_rearms(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)
        self.addCleanup(client.close)
        client.request("start_leg", legId="A_B")
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.server.watchdog.tripped:
            time.sleep(0.05)

        self.assertTrue(client.request("cancel")["ok"])
        self.assertFalse(fixture.server.watchdog.tripped, "cancel must clear the latch")


class CancelConcurrency(unittest.TestCase):
    """★ 測試矩陣 #12：CANCEL 必須能在長時間 DISPATCH 執行中被接收。"""

    def test_cancel_interrupts_a_long_dispatch(self):
        fixture = BridgeFixture(leg_duration_s=20.0, deadman_timeout_s=10.0)
        self.addCleanup(fixture.close)
        client = fixture.client()
        self.addCleanup(client.close)
        hardware = BridgeHardware(client, log=QUIET)

        dispatch = {
            "commandId": "d0000000-0000-4000-8000-000000000001",
            "type": "DISPATCH",
            "preconditions": {"allowedVehicleStates": ["idle", "at_stop", "safe_stopped"]},
            "payload": {"legId": "A_B"},
        }
        outcome = {}
        worker = threading.Thread(target=lambda: outcome.update(hardware.execute(dispatch)))
        worker.start()

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.backend.status()["running"]:
            time.sleep(0.02)
        self.assertTrue(fixture.backend.status()["running"], "leg should be running")

        # DISPATCH 還在跑的時候送 CANCEL —— 這是整個設計的重點
        cancel_result = hardware.cancel()
        worker.join(timeout=10.0)

        self.assertFalse(worker.is_alive(), "dispatch must return after cancel")
        self.assertEqual(cancel_result["state"], "completed")
        self.assertTrue(cancel_result["evidence"]["safeStop"])
        self.assertEqual(outcome["state"], "failed")
        self.assertEqual(outcome["errorCode"], "COMMAND_CANCELLED_SAFE")

    def test_cancel_is_idempotent(self):
        fixture = BridgeFixture(leg_duration_s=5.0)
        self.addCleanup(fixture.close)
        client = fixture.client()
        self.addCleanup(client.close)
        hardware = BridgeHardware(client, log=QUIET)
        for _ in range(3):
            result = hardware.cancel()
            self.assertEqual(result["state"], "completed")
            self.assertTrue(result["evidence"]["safeStop"])


class UnsupportedCommands(unittest.TestCase):
    """RETURN_TO_BASE 與 OPEN_COMPARTMENT 必須 rejected，不得回 synthetic completed。"""

    def setUp(self):
        self.fixture = BridgeFixture()
        self.addCleanup(self.fixture.close)
        self.client = self.fixture.client()
        self.addCleanup(self.client.close)
        self.hardware = BridgeHardware(self.client, log=QUIET)

    def test_return_to_base_is_rejected(self):
        result = self.hardware.execute({"type": "RETURN_TO_BASE", "payload": {}})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["errorCode"], "COMMAND_TYPE_UNSUPPORTED")

    def test_open_compartment_is_rejected(self):
        result = self.hardware.execute({"type": "OPEN_COMPARTMENT", "payload": {}})
        self.assertEqual(result["state"], "rejected")
        self.assertEqual(result["errorCode"], "COMMAND_TYPE_UNSUPPORTED")


class ConnectionPolicy(unittest.TestCase):
    def test_second_concurrent_agent_is_rejected(self):
        fixture = BridgeFixture(deadman_timeout_s=30.0)
        self.addCleanup(fixture.close)
        first = fixture.client(keepalive=False)
        self.addCleanup(first.close)
        self.assertTrue(first.request("status")["ok"])

        second = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        second.settimeout(3.0)
        second.connect(fixture.socket_path)
        self.addCleanup(second.close)
        # 被丟棄時，對端看到 EOF 或 ECONNRESET 都算正確 —— 兩者都是「連線沒被服務」。
        try:
            second.sendall(b'{"id":1,"op":"status"}\n')
            self.assertEqual(second.recv(4096), b"", "second agent must be dropped")
        except (ConnectionResetError, BrokenPipeError):
            pass


class MockNamingDiscipline(unittest.TestCase):
    """★ 安全規則 5：mock 不得被誤認為實機 adapter。"""

    def test_mock_is_labelled_in_health_and_telemetry(self):
        backend = MockBackend(log=QUIET)
        self.assertTrue(backend.health()["mock"])
        self.assertEqual(backend.health()["adapter"], "mock-bridge")
        self.assertTrue(backend.telemetry()["mock"])
        self.assertEqual(backend.telemetry()["pose"]["frameId"], "mock-bridge",
                         "mock frameId must never look like aurora_map")

    def test_mock_bridge_refuses_production(self):
        import subprocess
        environment = dict(os.environ, GATEWAY_DEPLOY_ENV="production")
        result = subprocess.run(
            [sys.executable, str(REPO_ROOT / "ros_bridge" / "mock_bridge.py")],
            capture_output=True, text=True, timeout=30, env=environment)
        self.assertEqual(result.returncode, 1)
        self.assertIn("forbidden in production", result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
