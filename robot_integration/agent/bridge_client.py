#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bridge_client.py — agent 這一側的 bridge 連線與 HardwareAdapter

BridgeHardware 實作交接文件 §6.2 的最小介面：

    execute(command) -> {"state": completed|failed|rejected, "evidence": {...}}
    telemetry()      -> 目前物理狀態
    health()         -> controller/定位就緒度
    cancel()         -> idempotent safe-stop，可與 execute 並行

★ 這一層對「接的是 mock 還是實機 bridge」完全無知。
  Phase 2 換成實機 bridge 時，這個檔案一行都不用改。

★ execute() 不阻塞連線。
  start_leg 立刻回，接著用 status() 輪詢。因此 keepalive 照常送得出去、
  CANCEL 也能在 3–8 分鐘的 DISPATCH 中被接收。
"""

from __future__ import annotations

import itertools
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros_bridge"))

from protocol import KEEPALIVE_INTERVAL_S, FrameReader, encode_frame  # noqa: E402

# DISPATCH 輪詢上限。真實最長路段 A_D/D_A 約 432 m @ 0.2–0.6 m/s，
# 加上換圖重定位 60–80 s，取 15 分鐘做為「明顯不對勁」的上界。
LEG_POLL_TIMEOUT_S = float(os.environ.get("LEG_POLL_TIMEOUT_S", "900"))
LEG_POLL_INTERVAL_S = 0.2


class BridgeUnavailable(Exception):
    """bridge 連不上或中途斷線。呼叫端必須當成 failed，不得猜 completed。"""

    code = "BRIDGE_UNAVAILABLE"


class BridgeRejected(Exception):
    """bridge 明確拒絕（例如 legId 不在白名單）。這是 rejected，不是 failed。"""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


class BridgeClient:
    def __init__(self, socket_path: str, log=print) -> None:
        self.socket_path = socket_path
        self.log = log
        self._lock = threading.Lock()
        self._socket = None
        self._reader = FrameReader()
        self._ids = itertools.count(1)
        self._pending = []
        self._keepalive_stop = threading.Event()
        self._keepalive_thread = None

    def connect(self) -> None:
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        connection.settimeout(10.0)
        try:
            connection.connect(self.socket_path)
        except OSError as error:
            raise BridgeUnavailable("cannot connect to %s: %s" % (self.socket_path, error)) from error
        with self._lock:
            self._socket = connection
            self._reader = FrameReader()
            self._pending = []

    def request(self, op: str, **args) -> dict:
        """
        送一個請求並等對應的回應。整段以 lock 序列化，所以回應必然依序抵達。
        """
        message = {"id": next(self._ids), "op": op}
        message.update(args)
        with self._lock:
            if self._socket is None:
                raise BridgeUnavailable("bridge is not connected")
            try:
                self._socket.sendall(encode_frame(message))
                while not self._pending:
                    chunk = self._socket.recv(8192)
                    if not chunk:
                        raise BridgeUnavailable("bridge closed the connection")
                    self._pending.extend(self._reader.feed(chunk))
                return self._pending.pop(0)
            except BridgeUnavailable:
                self._drop_locked()
                raise
            except OSError as error:
                self._drop_locked()
                raise BridgeUnavailable("bridge io error: %s" % error) from error

    def _drop_locked(self) -> None:
        if self._socket is not None:
            try:
                self._socket.close()
            except OSError:
                pass
            self._socket = None

    # ------------------------------------------------------------ keepalive
    def start_keepalive(self) -> None:
        if self._keepalive_thread is not None:
            return
        self._keepalive_thread = threading.Thread(target=self._keepalive_loop,
                                                  name="bridge-keepalive", daemon=True)
        self._keepalive_thread.start()

    def _keepalive_loop(self) -> None:
        while not self._keepalive_stop.wait(KEEPALIVE_INTERVAL_S):
            try:
                self.request("keepalive")
            except BridgeUnavailable:
                # 斷線由 execute()/telemetry() 各自回報成 failed；這裡只是停止喧鬧。
                pass

    def close(self) -> None:
        self._keepalive_stop.set()
        with self._lock:
            self._drop_locked()


class BridgeHardware:
    """HardwareAdapter。thread-safe：execute 在 worker thread，cancel 在 poll thread。"""

    def __init__(self, client: BridgeClient, log=print) -> None:
        self.client = client
        self.log = log

    # ------------------------------------------------------------ helpers
    def _result(self, response: dict) -> dict:
        """ok=False 是 bridge 的明確拒絕，不是連線問題 —— 兩者必須分開。"""
        if not response.get("ok"):
            raise BridgeRejected(response.get("errorCode", "BRIDGE_BACKEND_FAILED"))
        return response.get("result", {})

    def _status(self) -> dict:
        return self._result(self.client.request("status"))

    # ------------------------------------------------------------ adapter API
    def execute(self, command: dict) -> dict:
        command_type = command["type"]

        if command_type == "CANCEL":
            return self.cancel()

        # RETURN_TO_BASE 未經 robot team 證明 → 保持 unsupported
        if command_type == "RETURN_TO_BASE":
            return {"state": "rejected", "errorCode": "COMMAND_TYPE_UNSUPPORTED",
                    "evidence": {"reason": "return_to_base_not_proven"}}

        # 沒有置物艙硬體 → 必須 rejected，絕不回 synthetic completed
        if command_type == "OPEN_COMPARTMENT":
            return {"state": "rejected", "errorCode": "COMMAND_TYPE_UNSUPPORTED",
                    "evidence": {"reason": "no_compartment_hardware"}}

        if command_type != "DISPATCH":
            return {"state": "rejected", "errorCode": "COMMAND_TYPE_UNSUPPORTED", "evidence": {}}

        allowed = (command.get("preconditions") or {}).get("allowedVehicleStates") or []
        current = self._status().get("state")
        if allowed and current not in allowed:
            return {"state": "rejected", "errorCode": "ROBOT_STATE_INVALID",
                    "evidence": {"currentState": current}}

        leg_id = command["payload"]["legId"]
        try:
            started = self._result(self.client.request("start_leg", legId=leg_id))
        except BridgeRejected as rejection:
            return {"state": "rejected", "errorCode": rejection.code,
                    "evidence": {"legId": leg_id}}
        if not started.get("accepted"):
            return {"state": "rejected", "errorCode": started.get("errorCode", "ROBOT_STATE_INVALID"),
                    "evidence": {"legId": leg_id, "currentState": started.get("state")}}

        return self._await_leg(leg_id)

    def _await_leg(self, leg_id: str) -> dict:
        deadline = time.monotonic() + LEG_POLL_TIMEOUT_S
        while True:
            if time.monotonic() > deadline:
                # 逾時不代表完成。先 safe-stop，再回 failed。
                try:
                    self.cancel()
                except BridgeUnavailable:
                    pass
                return {"state": "failed", "errorCode": "LEG_EXECUTION_TIMEOUT",
                        "evidence": {"legId": leg_id}}
            status = self._status()
            if status.get("done"):
                outcome = status.get("outcome")
                evidence = {"legId": leg_id, "resultingVehicleState": status.get("state")}
                if outcome == "completed":
                    return {"state": "completed", "evidence": evidence}
                return {"state": "failed",
                        "errorCode": status.get("errorCode") or "LEG_EXECUTION_FAILED",
                        "evidence": evidence}
            time.sleep(LEG_POLL_INTERVAL_S)

    def cancel(self) -> dict:
        result = self._result(self.client.request("cancel"))
        if not result.get("safeStop"):
            # safe-stop 失敗必須回 failed/fault，不得當成 cancelled success
            return {"state": "failed", "errorCode": result.get("errorCode", "SAFE_STOP_FAILED"),
                    "evidence": {"safeStop": False, "resultingVehicleState": result.get("state")}}
        return {"state": "completed",
                "evidence": {"safeStop": True, "resultingVehicleState": result.get("state")}}

    def telemetry(self) -> dict:
        return self._result(self.client.request("telemetry"))

    def health(self) -> dict:
        try:
            return self._result(self.client.request("health"))
        except (BridgeUnavailable, BridgeRejected) as error:
            return {"connected": False, "error": error.code}
