#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Phase 1 契約與 agent 行為測試。不連車、不連 control plane、不送 movement command。

對應 INTEGRATION_PLAN.md §9 的 Phase 1 測試矩陣。
"""

from __future__ import annotations

import copy
import json
import sys
import time
import tempfile
import unittest
import uuid
from datetime import datetime, timedelta, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "vendor" / "gateway" / "python_agent"))
sys.path.insert(0, str(REPO_ROOT / "agent"))
sys.path.insert(0, str(REPO_ROOT / "ros_bridge"))

from agent import Agent, DurableState, assert_clock_sane  # noqa: E402
from contract import ContractError, validate_command  # noqa: E402

FIXTURES = json.loads((REPO_ROOT / "vendor" / "contracts" / "fixtures.json").read_text(encoding="utf-8"))
INVALID = json.loads((REPO_ROOT / "vendor" / "contracts" / "invalid-fixtures.json").read_text(encoding="utf-8"))
VEHICLE_ID = FIXTURES["commands"][0]["vehicleId"]


def fresh(template: dict, **overrides) -> dict:
    """以 fixture 為模板，把時間挪到現在（fixture 的 expiresAt 已是過去式）。"""
    command = copy.deepcopy(template)
    now = datetime.now(timezone.utc)
    command["issuedAt"] = now.isoformat().replace("+00:00", "Z")
    command["expiresAt"] = (now + timedelta(minutes=30)).isoformat().replace("+00:00", "Z")
    command.update(overrides)
    return command


DISPATCH = FIXTURES["commands"][0]
CANCEL = FIXTURES["commands"][1]


class FakeControlPlane:
    def __init__(self, vehicle_id=VEHICLE_ID):
        self.vehicle_id = vehicle_id
        self.events = []
        self.fail_next = 0
        self.queued = []
        self.poll_error = None
        self.polls = 0

    def commands(self):
        self.polls += 1
        if self.poll_error is not None:
            raise self.poll_error
        pending, self.queued = self.queued, []
        return pending

    def post_event(self, event):
        if self.fail_next > 0:
            self.fail_next -= 1
            raise OSError("simulated network failure")
        self.events.append(event)

    def kinds(self):
        return [(e["event"], e.get("errorCode")) for e in self.events]


class FakeHardware:
    """可控的假硬體。不經 socket，用來測 agent 自己的邏輯。"""

    def __init__(self, result=None, raises=None):
        self.result = result or {"state": "completed", "evidence": {"fake": True}}
        self.raises = raises
        self.calls = []

    def execute(self, command):
        self.calls.append(command["commandId"])
        if self.raises:
            raise self.raises
        return self.result


def make_agent(hardware=None, control_plane=None, state_path=None):
    control_plane = control_plane or FakeControlPlane()
    state = DurableState(Path(state_path))
    agent = Agent(control_plane, hardware or FakeHardware(), state, log=lambda *a: None)
    return agent, control_plane, state


# ------------------------------------------------------------------ 契約
class ContractValidation(unittest.TestCase):
    """測試矩陣 #2–#7、#9"""

    def assert_code(self, command, code, vehicle_id=VEHICLE_ID):
        with self.assertRaises(ContractError) as caught:
            validate_command(command, vehicle_id)
        self.assertEqual(caught.exception.code, code)

    def test_unknown_major_version(self):
        self.assert_code(fresh(DISPATCH, schemaVersion=3), "COMMAND_VERSION_UNSUPPORTED")

    def test_wrong_vehicle(self):
        self.assert_code(fresh(DISPATCH), "COMMAND_VEHICLE_MISMATCH",
                         vehicle_id="00000000-0000-4000-8000-00000000ffff")

    def test_wrong_checksum(self):
        command = fresh(DISPATCH)
        command["payload"]["routeGraphChecksum"] = "sha256:" + "0" * 64
        self.assert_code(command, "ROUTE_VERSION_MISMATCH")

    def test_leg_not_in_manifest(self):
        command = fresh(DISPATCH)
        command["payload"]["legId"] = "Z_Q"
        self.assert_code(command, "ROUTE_SEGMENT_NOT_ALLOWED")

    def test_physical_capability_disabled(self):
        """pinned manifest 未核准 → 真實 leg 必須 fail closed。"""
        self.assert_code(fresh(DISPATCH), "PHYSICAL_CAPABILITY_DISABLED")

    def test_expired_command(self):
        now = datetime.now(timezone.utc)
        command = fresh(DISPATCH)
        command["expiresAt"] = (now - timedelta(seconds=1)).isoformat().replace("+00:00", "Z")
        self.assert_code(command, "COMMAND_EXPIRED")

    def test_cancel_must_not_carry_precondition(self):
        invalid = INVALID["commands"][0]["value"]
        command = fresh(invalid, vehicleId=VEHICLE_ID)
        self.assert_code(command, "COMMAND_SCHEMA_INVALID")

    def test_synthetic_leg_bypasses_manifest_gate(self):
        """SIM_* 是合成 leg，不受 physical gate 限制（上游 contract 的既有語意）。"""
        command = fresh(DISPATCH)
        command["payload"]["legId"] = "SIM_LIBRARY_HSS2"
        self.assertEqual(validate_command(command, VEHICLE_ID)["payload"]["legId"],
                         "SIM_LIBRARY_HSS2")


# ------------------------------------------------------------------ clock
class ClockGate(unittest.TestCase):
    """新增的 P0：時鐘不合理必須拒絕啟動。"""

    def test_rejects_1970(self):
        with self.assertRaises(SystemExit) as caught:
            assert_clock_sane(datetime(1970, 1, 9, tzinfo=timezone.utc))
        self.assertIn("implausible", str(caught.exception))

    def test_accepts_present(self):
        assert_clock_sane(datetime(2026, 8, 29, tzinfo=timezone.utc))

    def test_expiry_check_is_defeated_by_a_1970_clock(self):
        """
        說明為什麼要有 clock gate：時鐘在 1970 時，早就過期的 command
        看起來仍然有效 —— COMMAND_EXPIRED 不會觸發。
        """
        command = fresh(DISPATCH)
        command["expiresAt"] = "2026-08-22T02:30:00.000Z"   # 相對於今天已過期
        with self.assertRaises(ContractError) as caught:
            validate_command(command, VEHICLE_ID)           # 用真實時間 → 過期
        self.assertEqual(caught.exception.code, "COMMAND_EXPIRED")

        # 同一個 command，時鐘退回 1970 → 過期檢查靜默失效
        stale_clock = datetime(1970, 1, 9, tzinfo=timezone.utc)
        with self.assertRaises(ContractError) as caught:
            validate_command(command, VEHICLE_ID, now=stale_clock)
        self.assertNotEqual(caught.exception.code, "COMMAND_EXPIRED")


# ------------------------------------------------------------------ agent
class AgentBehaviour(unittest.TestCase):
    """測試矩陣 #1、#8、#10、#11"""

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.state_path = Path(self.temporary.name) / "ledger.json"

    def tearDown(self):
        self.temporary.cleanup()

    def synthetic_dispatch(self, **overrides):
        command = fresh(DISPATCH, **overrides)
        command["payload"]["legId"] = "SIM_LIBRARY_HSS2"
        return command

    def test_accepted_and_completed_are_separate_events(self):
        agent, plane, _ = make_agent(state_path=self.state_path)
        agent.accept(self.synthetic_dispatch())
        agent.executor.shutdown(wait=True)
        self.assertEqual(plane.kinds(), [("accepted", None), ("completed", None)])

    def test_rejected_command_reports_contract_code(self):
        agent, plane, _ = make_agent(state_path=self.state_path)
        agent.accept(fresh(DISPATCH))          # 真實 leg → physical gate 擋下
        agent.executor.shutdown(wait=True)
        self.assertEqual(plane.kinds(), [("rejected", "PHYSICAL_CAPABILITY_DISABLED")])

    def test_duplicate_command_is_not_re_executed(self):
        hardware = FakeHardware()
        agent, plane, _ = make_agent(hardware=hardware, state_path=self.state_path)
        command = self.synthetic_dispatch()
        agent.accept(command)
        agent.executor.shutdown(wait=True)
        agent.accept(command)                   # 再次收到同一個 commandId
        self.assertEqual(len(hardware.calls), 1, "hardware must not run twice")
        self.assertEqual([e["event"] for e in plane.events],
                         ["accepted", "completed", "completed"],
                         "duplicate must replay the stored final event")

    def test_restart_with_unknown_outcome_goes_to_operator_reconciliation(self):
        """★ 上游 Python agent 缺的行為（Node worker.js 有）。"""
        command = self.synthetic_dispatch()
        # 模擬崩潰：ledger 只有 acceptedEvent，沒有 finalEvent
        first, _, state = make_agent(state_path=self.state_path)
        accepted = {"schemaVersion": 2, "commandId": command["commandId"],
                    "eventId": "c0000000-0000-4000-8000-000000000001",
                    "event": "accepted", "observedAt": "2026-08-29T00:00:00Z",
                    "sourceSequence": state.next_sequence(), "evidence": {}}
        state.put(command["commandId"], {"acceptedEvent": accepted})

        # 重新啟動（同一個 ledger 檔）
        agent, plane, _ = make_agent(state_path=self.state_path)
        agent.accept(command)
        agent.executor.shutdown(wait=True)

        self.assertEqual(len(plane.events), 1)
        event = plane.events[0]
        self.assertEqual(event["event"], "failed")
        self.assertEqual(event["errorCode"], "COMMAND_OUTCOME_UNKNOWN")
        self.assertEqual(event["evidence"]["recovery"], "operator_reconciliation_required")

    def test_sequence_survives_restart(self):
        """★ unique(command_id, source_sequence)：restart 後不得從 1 重來。"""
        _, _, state = make_agent(state_path=self.state_path)
        first = [state.next_sequence() for _ in range(3)]
        self.assertEqual(first, [1, 2, 3])

        _, _, reloaded = make_agent(state_path=self.state_path)
        self.assertEqual(reloaded.next_sequence(), 4, "sequence must not reset to 1")

    def test_restart_reconciliation_does_not_collide_with_stored_accepted(self):
        """
        缺陷 1 與缺陷 2 疊加的情境：reconciliation event 的 sourceSequence
        必須大於已存的 accepted，否則會撞 unique 約束而寫不進 DB。
        """
        command = self.synthetic_dispatch()
        _, _, state = make_agent(state_path=self.state_path)
        accepted_sequence = state.next_sequence()
        state.put(command["commandId"], {"acceptedEvent": {
            "schemaVersion": 2, "commandId": command["commandId"],
            "eventId": "c0000000-0000-4000-8000-000000000002", "event": "accepted",
            "observedAt": "2026-08-29T00:00:00Z", "sourceSequence": accepted_sequence,
            "evidence": {}}})

        agent, plane, _ = make_agent(state_path=self.state_path)
        agent.accept(command)
        agent.executor.shutdown(wait=True)
        self.assertGreater(plane.events[0]["sourceSequence"], accepted_sequence)

    def test_hardware_failure_is_terminal_not_completed(self):
        hardware = FakeHardware(raises=RuntimeError("controller exploded"))
        agent, plane, _ = make_agent(hardware=hardware, state_path=self.state_path)
        agent.accept(self.synthetic_dispatch())
        agent.executor.shutdown(wait=True)
        self.assertEqual(plane.kinds()[-1], ("failed", "HARDWARE_EXECUTION_FAILED"))

    def test_ledger_contains_no_secrets_or_precise_pose(self):
        agent, _, _ = make_agent(state_path=self.state_path)
        agent.accept(self.synthetic_dispatch())
        agent.executor.shutdown(wait=True)
        raw = self.state_path.read_text(encoding="utf-8").lower()
        for forbidden in ("token", "authorization", "bearer", "password",
                          "phone", "email", "rawpose"):
            self.assertNotIn(forbidden, raw, "ledger must not contain %r" % forbidden)


class Shutdown(unittest.TestCase):
    """
    ★ 車上實測：SIGINT 之後 agent 仍存活。

    ThreadPoolExecutor 的 worker 不是 daemon，直譯器結束時會 join 它們；
    沒有 shutdown() 就永遠卡住。後果不只是「關不掉」—— 操作者以為關了，
    實際上還在送 telemetry，下一個 agent 起來時兩邊互相退休對方的 boot。
    """

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.state_path = Path(self.temporary.name) / "ledger.json"

    def test_run_returns_after_stop(self):
        import threading
        agent, _, _ = make_agent(state_path=self.state_path)
        finished = threading.Event()

        def run():
            agent.run()
            finished.set()
        threading.Thread(target=run, daemon=True).start()
        time.sleep(0.2)
        agent.stop()
        self.assertTrue(finished.wait(5.0), "run() must return once stop() is called")
        agent.shutdown()

    def test_an_unexpected_poll_error_does_not_kill_the_loop(self):
        """畸形回應不該讓 agent 無聲地停止收命令。"""
        import threading
        plane = FakeControlPlane()
        plane.poll_error = ValueError("malformed response")
        agent, _, _ = make_agent(control_plane=plane, state_path=self.state_path)
        threading.Thread(target=agent.run, daemon=True).start()
        deadline = time.time() + 6.0
        while time.time() < deadline and plane.polls < 2:
            time.sleep(0.05)
        agent.stop()
        agent.shutdown()
        self.assertGreaterEqual(plane.polls, 2,
                                "the loop must keep polling after an unexpected error")

    def _open_compartment(self):
        """寄件人路徑插入的 OPEN_COMPARTMENT（網站 execute_delivery_intent_unlocked 的形狀）。"""
        command = fresh(CANCEL, commandId=str(uuid.uuid4()), correlationId=str(uuid.uuid4()),
                        idempotencyKey="open-%s" % uuid.uuid4().hex[:12],
                        type="OPEN_COMPARTMENT", payload={"actor": "sender"},
                        preconditions={"allowedVehicleStates": ["at_stop"]})
        command["target"] = {"kind": "delivery", "id": str(uuid.uuid4())}
        return command

    def _run_until_polled(self, agent, plane, events=0):
        import threading
        threading.Thread(target=agent.run, daemon=True).start()
        deadline = time.time() + 6.0
        while time.time() < deadline and (plane.polls < 2 or len(plane.events) < events):
            time.sleep(0.05)
        agent.stop()
        agent.shutdown()

    def test_open_compartment_is_left_alone_when_the_esp32_lock_owns_it(self):
        """COMPARTMENT_LOCK=esp32：開鎖指令交給 ESP32，agent 不得回任何事件。"""
        plane = FakeControlPlane()
        hardware = FakeHardware()
        state = DurableState(self.state_path)
        agent = Agent(plane, hardware, state, log=lambda *a: None,
                      leave_types={"OPEN_COMPARTMENT"})
        opener, dispatch = self._open_compartment(), fresh(DISPATCH)
        plane.queued = [opener, dispatch]
        self._run_until_polled(agent, plane, events=2)
        about = {e["commandId"] for e in plane.events}
        self.assertNotIn(opener["commandId"], about, "the ESP32's command must get no event from the agent")
        self.assertNotIn(opener["commandId"], hardware.calls)
        self.assertIsNone(state.get(opener["commandId"]), "nor a ledger entry")
        self.assertIn(dispatch["commandId"], about, "other commands are still handled")

    def test_open_compartment_is_still_rejected_without_a_lock(self):
        """沒有設 COMPARTMENT_LOCK 時行為不變：車上沒有艙門，誠實地拒絕。"""
        plane = FakeControlPlane()
        agent, _, _ = make_agent(control_plane=plane, state_path=self.state_path)
        opener = self._open_compartment()
        plane.queued = [opener]
        self._run_until_polled(agent, plane, events=1)
        mine = [e for e in plane.events if e["commandId"] == opener["commandId"]]
        self.assertTrue(mine, "without the ESP32 the agent answers the command")

    def test_shutdown_releases_the_executor_threads(self):
        import threading
        before = threading.active_count()
        agent, _, _ = make_agent(state_path=self.state_path)
        agent.accept(fresh(DISPATCH, **{}))     # 讓 executor 真的起執行緒
        agent.shutdown()
        deadline = time.time() + 5.0
        while time.time() < deadline and threading.active_count() > before:
            time.sleep(0.05)
        self.assertLessEqual(threading.active_count(), before + 1,
                             "executor threads must not outlive shutdown")


class StartupGates(unittest.TestCase):
    """
    啟動閘門的「順序」也要測。

    背景：第一版把 identity 檢查排在 adapter 之前，於是 PYTHON_AGENT_ADAPTER=aurora-ros
    卻沒帶憑證時，回報的是誤導性的「identity incomplete」，看起來像補個 token 就能跑實機。
    """

    IDENTITY = {
        "CONTROL_PLANE_URL": "https://example.invalid/functions/v1/robot-api",
        "ROBOT_VEHICLE_ID": "a0000000-0000-4000-8000-000000000003",
        "ROBOT_CLIENT_ID": "gbm-01",
        "ROBOT_CLIENT_TOKEN": "not-a-real-token",
    }

    def run_agent(self, **environment):
        import os
        import subprocess
        base = {key: value for key, value in os.environ.items()
                if not key.startswith(("CONTROL_PLANE_", "ROBOT_", "PYTHON_AGENT_", "GATEWAY_"))}
        base.update(environment)
        return subprocess.run([sys.executable, str(REPO_ROOT / "agent" / "agent.py")],
                              capture_output=True, text=True, timeout=60, env=base)

    def test_unimplemented_adapter_reports_adapter_not_identity(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="aurora-ros")
        self.assertEqual(result.returncode, 1)
        self.assertIn("Aurora/ROS adapter is not implemented", result.stderr)
        self.assertNotIn("identity", result.stderr.lower())

    def test_unknown_adapter_is_named(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="totally-made-up")
        self.assertEqual(result.returncode, 1)
        self.assertIn("Unknown PYTHON_AGENT_ADAPTER", result.stderr)

    def test_adapter_check_wins_even_with_full_identity(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="aurora-ros", **self.IDENTITY)
        self.assertEqual(result.returncode, 1)
        self.assertIn("fails closed", result.stderr)

    def test_missing_identity_is_reported_for_a_supported_adapter(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="mock-bridge")
        self.assertEqual(result.returncode, 1)
        self.assertIn("Robot identity/control plane environment is incomplete", result.stderr)

    def test_production_refuses_mock(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="mock-bridge",
                                GATEWAY_DEPLOY_ENV="production", **self.IDENTITY)
        self.assertEqual(result.returncode, 1)
        self.assertIn("forbidden in production", result.stderr)

    def test_unknown_contract_version_fails_closed(self):
        result = self.run_agent(PYTHON_AGENT_ADAPTER="mock-bridge",
                                SUPPORTED_CONTRACT_VERSION="3", **self.IDENTITY)
        self.assertEqual(result.returncode, 1)
        self.assertIn("Unknown major contract version", result.stderr)

    def test_the_real_vehicle_name_for_the_socket_adapter_is_accepted(self):
        """
        真車跑的是同一個 socket 協定，但設定檔上不該寫著 "mock" ——
        看設定的人會以為車在模擬。過了 adapter 這關才輪到 identity。
        """
        result = self.run_agent(PYTHON_AGENT_ADAPTER="bridge-socket")
        self.assertEqual(result.returncode, 1)
        self.assertNotIn("Unknown PYTHON_AGENT_ADAPTER", result.stderr)
        self.assertIn("Robot identity/control plane environment is incomplete", result.stderr)

    def test_production_refuses_the_socket_adapter_under_either_name(self):
        """新名字不能變成繞過 production 閘門的側門。"""
        result = self.run_agent(PYTHON_AGENT_ADAPTER="bridge-socket",
                                GATEWAY_DEPLOY_ENV="production", **self.IDENTITY)
        self.assertEqual(result.returncode, 1)
        self.assertIn("forbidden in production", result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
