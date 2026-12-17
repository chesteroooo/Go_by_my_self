#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
agent.py — 車端 outbound agent（contract v2）

以網站 repo `gateway/python_agent/agent.py` 為基礎，pin commit
acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d，並修掉三個問題：

  1. restart reconciliation（上游 Python 版缺，Node worker.js 有）
     「曾 accepted、結果未知」的 command 必須回 failed +
     COMMAND_OUTCOME_UNKNOWN + operator_reconciliation_required，
     不能只是把舊的 accepted 重送一次然後永遠停在那裡。

  2. sourceSequence 持久化
     DB 約束是 unique(command_id, source_sequence)。restart 後 sequence
     歸零會讓 reconciliation event 撞到既有的 (command, 1) 而寫不進去。
     採 persist-before-send：崩潰只會跳號，跳號是安全的。

  3. clock sanity gate（本輪在 Jetson 上發現時鐘停在 1970）
     contract.validate_command() 用車端本機時間判斷 expiry。時鐘不對時
     COMMAND_EXPIRED 永遠不會觸發，過期的 DISPATCH 會被照常執行。
     因此時間不合理就拒絕啟動，不依賴「有人記得去設時間」。

硬體一律經 ros_bridge，本檔案不知道接的是 mock 還是實機。
"""

from __future__ import annotations

import json
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "vendor" / "gateway" / "python_agent"))
sys.path.insert(0, str(REPO_ROOT / "agent"))

from bridge_client import BridgeClient, BridgeHardware, BridgeUnavailable  # noqa: E402
from contract import ContractError, ROUTE_CHECKSUM, ROUTE_GRAPH, ROUTE_VERSION, command_event, validate_command  # noqa: E402
import contract as _contract  # noqa: E402
from projection import ProgressMonotonic, build_site_projectors  # noqa: E402
from stop_watch import StopWatch  # noqa: E402
from telemetry import (  # noqa: E402
    OutOfOrder,
    RateLimited,
    TelemetryBuilder,
    TelemetrySender,
    new_boot_id,
)

# 時鐘合理性下界。比專案任何可能的部署日期都早，但遠晚於 1970。
MIN_PLAUSIBLE_TIME = datetime(2025, 1, 1, tzinfo=timezone.utc)

POLL_INTERVAL_S = float(os.environ.get("ROBOT_POLL_INTERVAL_S", "2"))
TELEMETRY_INTERVAL_S = float(os.environ.get("ROBOT_TELEMETRY_INTERVAL_S", "1"))


def assert_clock_sane(now: datetime | None = None) -> None:
    """
    時鐘不合理就拒絕啟動。

    這不是潔癖：expiry 檢查、telemetry 的 observedAt、boot/sequence 排序
    全部建立在本機時間上。時間錯了，這些保護會**默默**失效而不是報錯。
    """
    current = now or datetime.now(timezone.utc)
    if current < MIN_PLAUSIBLE_TIME:
        raise SystemExit(
            "System clock is implausible (%s); refusing to start. "
            "Command expiry and telemetry ordering cannot be trusted. "
            "Set the clock (and enable NTP once the vehicle has connectivity)."
            % current.date().isoformat()
        )


class DurableState:
    """
    Command ledger + sourceSequence，原子寫入（tmp + rename，0600）。

    絕不寫入 token、PII 或精準座標 —— 只有 commandId、事件與 sequence。
    """

    def __init__(self, path: Path) -> None:
        self.path = path
        self.lock = threading.Lock()
        self.records: dict[str, Any] = {}
        self.sequence = 0
        if path.exists():
            try:
                stored = json.loads(path.read_text(encoding="utf-8"))
            except ValueError as error:
                # ledger 壞掉 = 失去 dedup 與 sequence 依據，可能重跑已完成的 command。
                # 必須吵鬧地停下來讓人處理，不能靜默當成空白重新開始。
                raise SystemExit(
                    "Command ledger at %s is corrupt (%s); refusing to start. "
                    "Deduplication and sourceSequence cannot be trusted — "
                    "have an operator reconcile before removing it." % (path, error)
                ) from error
            # 兼容上游只存 commands 的舊格式
            if isinstance(stored, dict) and "commands" in stored:
                self.records = stored.get("commands", {})
                self.sequence = int(stored.get("sequence", 0))
            elif isinstance(stored, dict):
                self.records = stored

    def _flush_locked(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.path.with_suffix(".tmp")
        payload = {"commands": self.records, "sequence": self.sequence}
        temporary.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        os.chmod(temporary, 0o600)
        temporary.replace(self.path)

    def get(self, command_id: str) -> Any:
        with self.lock:
            return self.records.get(command_id)

    def put(self, command_id: str, value: Any) -> None:
        with self.lock:
            self.records[command_id] = value
            self._flush_locked()

    def next_sequence(self) -> int:
        """
        persist-before-send：先寫檔再回傳。

        崩潰只會造成跳號（server 只要求同一 command 內唯一），
        反過來 send-then-persist 會重用號碼並撞上 unique 約束。
        """
        with self.lock:
            self.sequence += 1
            self._flush_locked()
            return self.sequence


class ControlPlane:
    def __init__(self, base_url: str, vehicle_id: str, client_id: str, token: str) -> None:
        self.base_url = base_url.rstrip("/")
        self.vehicle_id = vehicle_id
        self.headers = {
            "accept": "application/json",
            "content-type": "application/json",
            "x-robot-client-id": client_id,
            "authorization": "Bearer %s" % token,
        }

    def request(self, path: str, method: str = "GET", body: Any = None) -> Any:
        data = None if body is None else json.dumps(body).encode("utf-8")
        request = urllib.request.Request(self.base_url + path, data=data,
                                         method=method, headers=self.headers)
        with urllib.request.urlopen(request, timeout=10) as response:
            return json.loads(response.read().decode("utf-8"))

    def commands(self) -> list:
        query = urllib.parse.urlencode({"vehicleId": self.vehicle_id})
        envelope = self.request("/api/v1/robot/commands?%s" % query)
        return envelope.get("data", [])

    def post_event(self, event: dict) -> None:
        self.request("/api/v1/robot/commands/%s/events" % event["commandId"], "POST", event)

    def post_fault(self, envelope: dict) -> None:
        """robot-fault.schema.json v2 → 網站的 robot_faults（管理員看得到的異常紀錄）。"""
        self.request("/api/v1/robot/faults", "POST", envelope)

    def post_telemetry(self, envelope: dict) -> None:
        """
        把 HTTP 狀態翻成 sender 認得的例外。

        429 要退讓；409 TELEMETRY_OUT_OF_ORDER 表示退休 boot 或倒退的 sequence
        —— 那只記錄，不重試（重試永遠不會成功，只會製造流量）。
        """
        try:
            self.request("/api/v1/robot/telemetry", "POST", envelope)
        except urllib.error.HTTPError as error:
            if error.code == 429:
                raise RateLimited() from error
            if error.code == 409:
                body = ""
                try:
                    body = error.read().decode("utf-8", "replace")
                except Exception:
                    pass
                if "TELEMETRY_OUT_OF_ORDER" in body:
                    raise OutOfOrder() from error
            raise


class TelemetryLoop:
    """
    每秒把車端物理狀態送出去。與 command polling 分開跑，
    所以一個 3–8 分鐘的 DISPATCH 不會讓 telemetry 靜默。
    """

    def __init__(self, hardware, sender, progress: ProgressMonotonic,
                 interval_s: float = TELEMETRY_INTERVAL_S, log=print, watcher=None) -> None:
        self.watcher = watcher          # StopWatch：送件途中停太久就回報（可為 None）
        self.hardware = hardware
        self.sender = sender
        self.progress = progress
        self.interval_s = interval_s
        self.log = log
        self._stop = threading.Event()
        self._thread = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._loop, name="telemetry", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def tick(self) -> None:
        try:
            physical = self.hardware.telemetry()
        except BridgeUnavailable:
            # bridge 不見了 —— 不猜位置，送一則明確的 invalid
            physical = {"vehicleState": "fault", "localized": False, "pose": None}
        except Exception as error:
            self.log("[telemetry] hardware read failed: %s" % type(error).__name__)
            return

        leg_id = physical.get("legId")
        raw_progress = physical.get("legProgress")
        now = time.monotonic()
        if leg_id and raw_progress is not None:
            physical = dict(physical,
                            legProgress=self.progress.update(leg_id, float(raw_progress), now))
        if self.watcher is not None:
            try:
                self.watcher.observe(physical)
            except Exception as error:      # 警報壞掉不該讓遙測停掉
                self.log("[telemetry] stop watch failed: %s" % type(error).__name__)
        self.sender.publish(physical, settling=self.progress.settling(now))
        self.sender.backfill()

    def _loop(self) -> None:
        while not self._stop.wait(self.interval_s):
            try:
                self.tick()
            except Exception as error:
                self.log("[telemetry] tick failed: %s" % type(error).__name__)


class Agent:
    def __init__(self, control_plane: ControlPlane, hardware, state: DurableState, log=print,
                 leave_types=frozenset()) -> None:
        self.control_plane = control_plane
        # 交給別的 client 處理的指令類型：不接、不拒絕，連 ledger 都不碰。
        # 置物艙電鎖由 ESP32 用自己的身分直連網站（COMPARTMENT_LOCK=esp32），
        # 這裡若照舊回 rejected，會搶在 ESP32 之前把開鎖指令判死。
        self.leave_types = frozenset(leave_types)
        self.hardware = hardware
        self.state = state
        self.log = log
        self.executor = ThreadPoolExecutor(max_workers=4, thread_name_prefix="robot-command")
        self.active: set = set()
        self.running: dict = {}          # commandId -> command，給 StopWatch 判斷「送件中」
        self.lock = threading.Lock()
        self._stop = threading.Event()

    def stop(self) -> None:
        self._stop.set()

    def shutdown(self, wait: bool = True) -> None:
        """
        ★ 一定要關掉 executor。

        ThreadPoolExecutor 的 worker 不是 daemon，直譯器結束時會 join 它們；
        沒有 shutdown() 就永遠等不到工作，process 卡住不退。實測 SIGINT 之後
        agent 會存活 —— 於是操作者以為關掉了，實際上還在送 telemetry，
        下一個 agent 起來時兩邊互相把對方的 boot 退休。
        """
        self._stop.set()
        self.executor.shutdown(wait=wait)

    def next_sequence(self) -> int:
        return self.state.next_sequence()

    def current_command(self):
        """執行中的指令（同時最多一筆在動車）；沒有就 None。"""
        with self.lock:
            return next(iter(self.running.values()), None)

    # ------------------------------------------------------------ 接收
    def accept(self, raw: dict) -> None:
        try:
            command = validate_command(raw, self.control_plane.vehicle_id)
        except ContractError as error:
            if isinstance(raw, dict) and raw.get("commandId"):
                self.post_event_safely(
                    command_event(raw, "rejected", self.next_sequence(), error_code=error.code))
            return

        command_id = command["commandId"]
        prior = self.state.get(command_id)
        with self.lock:
            is_active = command_id in self.active

        if prior:
            if prior.get("finalEvent"):
                self.post_event_safely(prior["finalEvent"])
                return
            if is_active and prior.get("acceptedEvent"):
                # 還在這個 process 裡跑，重送 accepted 即可
                self.post_event_safely(prior["acceptedEvent"])
                return
            # ★ 曾 accepted、不在執行中、也沒有 final —— 結果未知。
            #   不得猜 completed，交給 operator reconciliation。
            unknown = command_event(
                command, "failed", self.next_sequence(),
                evidence={"recovery": "operator_reconciliation_required"},
                error_code="COMMAND_OUTCOME_UNKNOWN")
            self.state.put(command_id, {**prior, "finalEvent": unknown})
            self.log("[agent] %s outcome unknown after restart -> operator reconciliation" % command_id)
            self.post_event_safely(unknown)
            return

        accepted = command_event(command, "accepted", self.next_sequence())
        self.state.put(command_id, {"acceptedEvent": accepted})
        with self.lock:
            self.active.add(command_id)
            self.running[command_id] = command
        accepted_delivery = self.executor.submit(self.post_event_safely, accepted)
        self.executor.submit(self.finish, command, accepted, accepted_delivery)

    def post_event_safely(self, event: dict) -> bool:
        try:
            self.control_plane.post_event(event)
            return True
        except Exception:
            return False

    def finish(self, command: dict, accepted: dict, accepted_delivery: Any) -> None:
        command_id = command["commandId"]
        try:
            try:
                result = self.hardware.execute(command)
                final = command_event(command, result["state"], self.next_sequence(),
                                      result.get("evidence", {}), result.get("errorCode"))
            except BridgeUnavailable as error:
                # bridge 斷線 = 結果未知，一律 failed，不得猜 completed
                final = command_event(command, "failed", self.next_sequence(),
                                      evidence={"recovery": "operator_reconciliation_required"},
                                      error_code=error.code)
            except Exception as error:
                final = command_event(command, "failed", self.next_sequence(),
                                      error_code=getattr(error, "code", "HARDWARE_EXECUTION_FAILED"))
            self.state.put(command_id, {"acceptedEvent": accepted, "finalEvent": final})
            accepted_delivery.result()
            self.post_event_safely(final)
        finally:
            with self.lock:
                self.active.discard(command_id)
                self.running.pop(command_id, None)

    def run(self) -> None:
        while not self._stop.is_set():
            try:
                for command in self.control_plane.commands():
                    if self._stop.is_set():
                        break
                    if isinstance(command, dict) and command.get("type") in self.leave_types:
                        continue
                    self.accept(command)
            except (urllib.error.URLError, TimeoutError):
                pass
            except KeyboardInterrupt:
                self.log("[agent] interrupted; shutting down")
                break
            except Exception as error:
                # 非預期錯誤（例如畸形回應）不該讓 poll loop 無聲地死掉。
                # 記錄後繼續 —— ledger 會擋掉重複執行，所以重試是安全的。
                self.log("[agent] poll failed: %s: %s" % (type(error).__name__, error))
            if self._stop.wait(POLL_INTERVAL_S):
                break


# 這個名字說的是**傳輸方式**（Unix socket 上的 bridge 協定），不是對面那支
# bridge 是真是假 —— mock_bridge.py 與 bridge.py 講同一套協定、走同一個 socket。
# 在真車上把它設成 "mock-bridge" 會讓讀設定的人以為在模擬，所以另外收
# "bridge-socket" 這個同義、給真車用的名字；舊名保留，現場既有的腳本與筆記
# 不會突然失效。
#
# 「這是不是真的車」要看資料而不是看這個名字：mock 的 pose.frameId 是
# "mock-bridge"，真 bridge 是 "aurora_map"。
SOCKET_ADAPTER_NAMES = ("bridge-socket", "mock-bridge")


def assert_adapter_supported(adapter: str) -> None:
    """
    adapter 名稱先驗，且必須排在 identity 檢查**之前**。

    「這個 adapter 根本沒實作」比「你沒給憑證」更根本；順序反了的話，
    把 PYTHON_AGENT_ADAPTER 設成 aurora-ros 卻沒帶憑證時，會看到誤導的
    「identity incomplete」，讓人以為補上 token 就能跑實機。
    """
    if adapter == "aurora-ros":
        raise SystemExit("Aurora/ROS adapter is not implemented; physical capability fails closed.")
    if adapter not in SOCKET_ADAPTER_NAMES:
        raise SystemExit("Unknown PYTHON_AGENT_ADAPTER %r; refusing to start." % adapter)


def build_hardware(adapter: str, log=print):
    """adapter 選擇。名稱已由 assert_adapter_supported 先驗過。"""
    assert_adapter_supported(adapter)
    socket_path = os.environ.get("GBM_BRIDGE_SOCKET", "/run/gbm/ros-bridge.sock")
    client = BridgeClient(socket_path, log=log)
    client.connect()
    client.start_keepalive()
    return BridgeHardware(client, log=log)


def main() -> None:
    assert_clock_sane()

    deploy_environment = os.environ.get("GATEWAY_DEPLOY_ENV", "local")
    adapter = os.environ.get("PYTHON_AGENT_ADAPTER", "mock-bridge")
    if deploy_environment == "production" and adapter != "aurora-ros":
        raise SystemExit("Mock/dry-run adapters are forbidden in production.")
    assert_adapter_supported(adapter)

    required = {name: os.environ.get(name, "")
                for name in ("CONTROL_PLANE_URL", "ROBOT_VEHICLE_ID",
                             "ROBOT_CLIENT_ID", "ROBOT_CLIENT_TOKEN")}
    if not all(required.values()):
        raise SystemExit("Robot identity/control plane environment is incomplete.")

    if os.environ.get("SUPPORTED_CONTRACT_VERSION", "2") != "2":
        raise SystemExit("Unknown major contract version; agent fails closed.")

    control_plane = ControlPlane(required["CONTROL_PLANE_URL"], required["ROBOT_VEHICLE_ID"],
                                 required["ROBOT_CLIENT_ID"], required["ROBOT_CLIENT_TOKEN"])
    state = DurableState(Path(os.environ.get("PYTHON_AGENT_LEDGER",
                                             "state/python-agent-ledger.json")))
    hardware = build_hardware(adapter)

    # 每個場地一張路線圖、一份校正檔（calibration*.json，依 routeGraphVersion 配對）。
    # 舊版 vendored contract 只有一張圖，沒有 ROUTE_GRAPHS —— 那就只投影校園。
    route_graphs = getattr(_contract, "ROUTE_GRAPHS", None) or {ROUTE_VERSION: ROUTE_GRAPH}
    projector = build_site_projectors(REPO_ROOT, route_graphs)
    if not projector.approved:
        print("[agent] physical-to-schematic calibration is %r — physical legs will send "
              "route=null (synthetic SIM_* legs still project)"
              % projector.status()["status"])
    else:
        print("[agent] calibration approved for %d legs; drawing only, physical capability "
              "is gated elsewhere" % len(projector.status()["legs"]))
    builder = TelemetryBuilder(required["ROBOT_VEHICLE_ID"], new_boot_id(), projector=projector,
                               route_version=ROUTE_VERSION, route_checksum=ROUTE_CHECKSUM)
    sender = TelemetrySender(control_plane.post_telemetry, state, builder)
    leave = {"OPEN_COMPARTMENT"} if os.environ.get("COMPARTMENT_LOCK", "") == "esp32" else set()
    if leave:
        print("[agent] OPEN_COMPARTMENT is left to the ESP32 compartment lock (COMPARTMENT_LOCK=esp32)")
    agent = Agent(control_plane, hardware, state, leave_types=leave)
    watcher = StopWatch(required["ROBOT_VEHICLE_ID"], agent.current_command,
                        control_plane.post_fault,
                        alert_file=Path(os.environ.get("GBM_ALERT_FILE",
                                                       str(REPO_ROOT / "state" / "alerts.json"))))
    telemetry = TelemetryLoop(hardware, sender, ProgressMonotonic(), watcher=watcher)
    telemetry.start()

    def handle_signal(signum, _frame):
        print("[agent] signal %d received; stopping" % signum)
        agent.stop()
        telemetry.stop()

    for name in ("SIGTERM", "SIGINT"):
        signal.signal(getattr(signal, name), handle_signal)

    try:
        agent.run()
    except KeyboardInterrupt:
        pass
    finally:
        telemetry.stop()
        # 沒有 shutdown 的話，非 daemon 的 worker 會讓 process 永遠不退
        agent.shutdown(wait=False)


if __name__ == "__main__":
    main()
