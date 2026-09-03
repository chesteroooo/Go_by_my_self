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

# ★ 不用總時間上限判斷一段路是否出了問題。
#
# 原本是 15 分鐘。2026-09-03 真車實測：A_D 全長 432.7 m，巡航 0.38 m/s，跑完
# 需要 19 分鐘 —— 車走到 344 m（80%、離行政大樓只剩 89 m）、橫向偏差 0.02 m、
# 全程沒有一筆速度接近零，卻被時鐘砍掉並回報 LEG_EXECUTION_TIMEOUT。
#
# 「這段路很長」和「這段路出事了」是兩回事，總時間分不出來：把上限調大只會
# 讓真正卡住的車多空轉十幾分鐘，調小則砍掉健康的長程。要判斷的是**有沒有在
# 前進**，那正好是遙測裡已經有的東西。
#
# 所以：只在 bridge 說自己 moving、而進度卻不再增加時才判定卡住。preparing /
# localizing（換圖 60–80 s、重定位失敗重試、等位姿收斂）本來就不會有進度，
# 那些狀態下不計時。
LEG_STALL_TIMEOUT_S = float(os.environ.get("LEG_STALL_TIMEOUT_S", "180"))
LEG_PROGRESS_EPSILON = 1e-4     # 小於這個變化量視為沒有前進

# 總時間上限預設關閉（0 = 不設限）。留著只是給「我知道自己在做什麼」的場合，
# 例如在室內用假路徑做煙霧測試。
LEG_POLL_TIMEOUT_S = float(os.environ.get("LEG_POLL_TIMEOUT_S", "0"))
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
            if rejection.code != "BRIDGE_DEADMAN_TRIPPED":
                return {"state": "rejected", "errorCode": rejection.code,
                        "evidence": {"legId": leg_id}}
            # safe-stop 被 latch 住了。協定說得很明白：送 cancel 來確認。
            #
            # latch 的用意是「監督者不見過，別讓任何東西自己接著跑」。而這裡
            # 正是一個活著的 agent 在說「我在，我看到車已經安全停住了」——
            # 確認之後車仍然停著，只有控制平面再派一次車才會動。
            #
            # 沒有這一步的話，agent 只要重啟過一次（或掉線重連一次），派車就
            # 永久被擋，只能重啟 bridge 才能恢復 —— 而重啟 bridge 要重跑一次
            # 換圖＋重定位，那件事今天的成功率是 4/13。
            self.log("[bridge] safe-stop was latched; acknowledging before %s" % leg_id)
            acknowledged = self.cancel()
            if acknowledged.get("state") != "completed":
                return {"state": "rejected", "errorCode": "SAFE_STOP_FAILED",
                        "evidence": {"legId": leg_id, "whileAcknowledging": True}}
            try:
                started = self._result(self.client.request("start_leg", legId=leg_id))
            except BridgeRejected as again:
                return {"state": "rejected", "errorCode": again.code,
                        "evidence": {"legId": leg_id, "afterAcknowledgingSafeStop": True}}
        if not started.get("accepted"):
            return {"state": "rejected", "errorCode": started.get("errorCode", "ROBOT_STATE_INVALID"),
                    "evidence": {"legId": leg_id, "currentState": started.get("state")}}

        return self._await_leg(leg_id)

    def _await_leg(self, leg_id: str) -> dict:
        deadline = (time.monotonic() + LEG_POLL_TIMEOUT_S) if LEG_POLL_TIMEOUT_S > 0 else None
        best_progress = None
        advanced_at = time.monotonic()

        while True:
            if deadline is not None and time.monotonic() > deadline:
                return self._give_up(leg_id, "LEG_EXECUTION_TIMEOUT")

            status = self._status()
            if status.get("done"):
                outcome = status.get("outcome")
                evidence = {"legId": leg_id, "resultingVehicleState": status.get("state")}
                if outcome == "completed":
                    return {"state": "completed", "evidence": evidence}
                return {"state": "failed",
                        "errorCode": status.get("errorCode") or "LEG_EXECUTION_FAILED",
                        "evidence": evidence}

            now = time.monotonic()
            progress = status.get("progress")
            if isinstance(progress, (int, float)):
                if best_progress is None or progress > best_progress + LEG_PROGRESS_EPSILON:
                    best_progress = progress
                    advanced_at = now

            # 只在車宣稱自己在動的時候才計卡住。換圖、重定位、等位姿收斂都會
            # 合理地停在原地，那些不是卡住 —— 而它們自己各有逾時。
            if status.get("state") == "moving":
                if now - advanced_at > LEG_STALL_TIMEOUT_S:
                    return self._give_up(leg_id, "LEG_STALLED",
                                         progress=best_progress,
                                         stalledForS=round(now - advanced_at, 1))
            else:
                advanced_at = now

            time.sleep(LEG_POLL_INTERVAL_S)

    def _give_up(self, leg_id: str, error_code: str, **evidence) -> dict:
        """放棄這一段。**先確實停車再回報** —— 回報 failed 不會讓車停下來。"""
        try:
            self.cancel()
        except BridgeUnavailable:
            pass
        return {"state": "failed", "errorCode": error_code,
                "evidence": dict(evidence, legId=leg_id)}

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
