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


class DeadmanBeforeTheFirstAgent(unittest.TestCase):
    """
    ★ 開機時 agent 是「還沒到」，不是「不見了」。

    真車實測（2026-09-02）：bridge 要先載圖 + 重定位約 65 秒才開 socket，
    agent 之後才連得上。watchdog 若從建構起就計時，開機 3 秒就 latch 一次
    safe-stop，而那個 latch 只有 cancel 解得掉、沒有任何東西會送 cancel ——
    於是開機後的第一次 DISPATCH 必被回 BRIDGE_DEADMAN_TRIPPED，車出不了門。
    """

    def test_a_bridge_nobody_has_connected_to_does_not_latch(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)

        time.sleep(1.5)                      # 遠超過 0.3s 的逾時

        self.assertFalse(fixture.server.watchdog.armed)
        self.assertFalse(fixture.server.watchdog.tripped,
                         "an agent that has not arrived yet has not gone missing")

    def test_the_first_dispatch_after_boot_is_accepted(self):
        """這就是「投遞後出發」在真車上卡住的那一步。"""
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)

        time.sleep(1.5)                      # 模擬 agent 晚到（真車是 65 秒）
        client = fixture.client()
        self.addCleanup(client.close)

        response = client.request("start_leg", legId="A_B")

        self.assertTrue(response["ok"], response.get("errorCode"))

    def test_connecting_arms_it_so_a_lost_agent_still_trips(self):
        """晚武裝不等於不武裝 —— 連上之後的保護必須一模一樣。"""
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)

        time.sleep(1.0)
        client = fixture.client(keepalive=False)
        self.addCleanup(client.close)
        # 送出一個 frame 才算「agent 在」—— 武裝點就在這裡。
        client.request("start_leg", legId="A_B")
        self.assertTrue(fixture.server.watchdog.armed)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.server.watchdog.tripped:
            time.sleep(0.05)

        self.assertTrue(fixture.server.watchdog.tripped)
        self.assertFalse(fixture.backend.status()["running"], "safe-stop must still stop the leg")

    def test_a_probe_that_connects_and_leaves_without_speaking_does_not_latch(self):
        """
        啟動腳本要確認 bridge 開始服務了才起 agent，做法是連連看 —— 只看
        socket 檔案存在會被 kill 後的殘檔騙過。但那個探測連上就關，如果
        「開了 socket」就算 agent 到場，探測本身會 latch 掉 safe-stop，
        車一樣出不了門（2026-09-02 在車上就是這樣被自己的探測擋住的）。
        """
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.3)
        self.addCleanup(fixture.close)

        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        probe.connect(fixture.socket_path)
        probe.close()

        time.sleep(1.5)

        self.assertFalse(fixture.server.watchdog.tripped,
                         "a probe is not a supervisor that went missing")
        client = fixture.client()
        self.addCleanup(client.close)
        self.assertTrue(client.request("start_leg", legId="A_B")["ok"])


class WatchdogDuringLongRequests(unittest.TestCase):
    """★ 一次正常的 cancel 要花數秒，不該被誤判成 agent 失聯。"""

    def test_a_slow_request_does_not_trip_the_deadman(self):
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.5)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)      # 刻意不送 keepalive
        self.addCleanup(client.close)

        original_cancel = fixture.backend.cancel

        def slow_cancel():
            time.sleep(2.0)                           # 遠超過 0.5s 的 deadman 逾時
            return original_cancel()
        fixture.backend.cancel = slow_cancel

        client.request("start_leg", legId="A_B")
        self.assertTrue(client.request("cancel")["ok"])
        self.assertFalse(fixture.server.watchdog.tripped,
                         "an in-flight request proves the agent is alive")

    def test_the_deadman_still_trips_when_the_agent_goes_quiet(self):
        """busy 豁免不能把 deadman 整個關掉。"""
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=0.4)
        self.addCleanup(fixture.close)
        client = fixture.client(keepalive=False)
        self.addCleanup(client.close)
        client.request("start_leg", legId="A_B")

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.server.watchdog.tripped:
            time.sleep(0.05)
        self.assertTrue(fixture.server.watchdog.tripped)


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
        # 必須大於 reconnect grace —— 第一個 agent 還活著，第二個要等寬限期
        # 走完才會被拒絕。慢一點沒關係，重點是它終究被拒絕。
        second.settimeout(fixture.server.reconnect_grace_s + 5.0)
        second.connect(fixture.socket_path)
        self.addCleanup(second.close)
        # 被丟棄時，對端看到 EOF 或 ECONNRESET 都算正確 —— 兩者都是「連線沒被服務」。
        try:
            second.sendall(b'{"id":1,"op":"status"}\n')
            self.assertEqual(second.recv(4096), b"", "second agent must be dropped")
        except (ConnectionResetError, BrokenPipeError):
            pass


class ListeningSocket(unittest.TestCase):
    """★ 車上實測踩到：rospy 設了 default socket timeout，listening socket
    繼承後 accept() 週期性逾時，整個 bridge 就自己退出了。"""

    def test_listening_socket_is_blocking_even_with_a_default_timeout(self):
        previous = socket.getdefaulttimeout()
        socket.setdefaulttimeout(0.5)          # 模擬 rospy 的行為
        try:
            fixture = BridgeFixture(deadman_timeout_s=30.0)
            self.addCleanup(fixture.close)
            self.assertIsNone(fixture.server._server.gettimeout(),
                              "listening socket must not inherit a timeout")
            # 靜置超過 default timeout，server 必須還活著
            time.sleep(1.5)
            client = fixture.client(keepalive=False)
            self.addCleanup(client.close)
            self.assertTrue(client.request("status")["ok"],
                            "the bridge must survive an idle period")
        finally:
            socket.setdefaulttimeout(previous)


class Reconnect(unittest.TestCase):
    """agent 重啟後會立刻重連；比 server 察覺 EOF 更快是常態，不是例外。"""

    def test_immediate_reconnect_is_accepted(self):
        fixture = BridgeFixture(deadman_timeout_s=30.0)
        self.addCleanup(fixture.close)
        first = fixture.client(keepalive=False)
        self.assertTrue(first.request("status")["ok"])
        first.close()

        # 不睡 —— 刻意在 server 可能還沒回收舊連線時就重連
        second = fixture.client(keepalive=False)
        self.addCleanup(second.close)
        self.assertTrue(second.request("status")["ok"],
                        "a restarted agent must not be locked out")

    def test_reconnect_is_not_blocked_by_a_slow_safe_stop(self):
        """
        ★ 連線槽必須在 safe-stop 之前放掉。
        safe-stop 會花數秒；若在那期間仍佔著槽，重啟的 agent 就被鎖在門外。
        """
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=30.0)
        self.addCleanup(fixture.close)

        slow = threading.Event()
        original_cancel = fixture.backend.cancel

        def slow_cancel():
            slow.wait(3.0)            # 模擬耗時的 safe-stop
            return original_cancel()
        fixture.backend.cancel = slow_cancel

        first = fixture.client(keepalive=False)
        first.request("start_leg", legId="A_B")
        first.close()

        # safe-stop 還在進行中就重連
        began = time.monotonic()
        second = fixture.client(keepalive=False)
        self.addCleanup(second.close)
        elapsed = time.monotonic() - began
        self.assertTrue(second.request("status")["ok"])
        self.assertLess(elapsed, 2.5,
                        "reconnect must not wait for safe-stop to finish")
        slow.set()

    def test_reconnect_still_sees_the_deadman_latch(self):
        """重連被接受，但 latch 仍在 —— 必須明確 cancel 才能再啟動 leg。"""
        fixture = BridgeFixture(leg_duration_s=30.0, deadman_timeout_s=30.0)
        self.addCleanup(fixture.close)
        first = fixture.client(keepalive=False)
        first.request("start_leg", legId="A_B")
        first.close()                       # EOF → deadman trip

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fixture.server.watchdog.tripped:
            time.sleep(0.05)

        second = fixture.client(keepalive=False)
        self.addCleanup(second.close)
        refused = second.request("start_leg", legId="A_B")
        self.assertEqual(refused["errorCode"], "BRIDGE_DEADMAN_TRIPPED")
        self.assertTrue(second.request("cancel")["ok"])
        self.assertFalse(fixture.server.watchdog.tripped)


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
