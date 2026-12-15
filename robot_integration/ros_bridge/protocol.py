#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
protocol.py — agent ↔ ros_bridge 的 Unix socket 協定（兩邊共用）

為什麼要切成兩個 process：
  ROS Noetic 的 rospy 綁在系統 Python 3.8，網站的 contract harness 要求 3.10+，
  兩者不可能在同一個 interpreter 裡共存。切開之後 rospy 崩潰也不會拖垮
  command ledger。

為什麼用 Unix socket 而不是 TCP：
  不開任何監聽埠。這和「瀏覽器禁止直連車輛控制器」是同一條邊界原則。

★ 兩個安全性質寫死在這一層，不是 backend 的選擇：

  1. Deadman watchdog —— agent 死掉時 bridge 絕不能繼續開車。
     agent 每 KEEPALIVE_INTERVAL_S 送一則 keepalive；bridge 連續
     WATCHDOG_TIMEOUT_S 沒收到就自動 safe-stop 並拒絕新的 start_leg。
     socket EOF 立即觸發，不等逾時。

  2. legId 白名單 —— start_leg 只收 legId，**絕不接受路徑字串**。
     plan 與 .stcm 的路徑由 bridge 自己解析。agent 被攻破也不能讓車
     載入任意路線。
"""

from __future__ import annotations

import json
import os
import socket
import struct
import threading
import time

# ---------------------------------------------------------------- 常數
SOCKET_PATH = os.environ.get("GBM_BRIDGE_SOCKET", "/run/gbm/ros-bridge.sock")
SOCKET_MODE = 0o660

KEEPALIVE_INTERVAL_S = 1.0
WATCHDOG_TIMEOUT_S = 3.0

MAX_FRAME_BYTES = 64 * 1024

# 示教路線。這是唯一允許的 leg 集合；不在其中一律拒絕。
#   校園：八段 A–D。
#   花創展場：大門→側門、側門→大門。與校園完全分開，沒有任何一段跨兩個場地。
ALLOWED_LEG_IDS = frozenset({
    "A_B", "B_A", "B_C", "C_B", "C_D", "D_C", "A_D", "D_A",
    "HC_MAIN_SIDE", "HC_SIDE_MAIN",
})

OPS = frozenset({"keepalive", "start_leg", "cancel", "status", "health", "telemetry"})


class ProtocolError(Exception):
    """協定層錯誤（框架、欄位、白名單）。帶 code 以便回報。"""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


def valid_leg_id(value: object, allow_synthetic: bool = False) -> bool:
    """
    legId 必須正好是 ALLOWED_LEG_IDS 其中之一。不做正則寬鬆比對，直接查集合。

    allow_synthetic 只給 mock bridge 用：contract 允許 `SIM_*` 的合成 leg
    （見上游 contract.py 的 synthetic_leg 判斷），但**實機 bridge 絕不能接受**
    —— 合成 leg 沒有對應的 .stcm，放行等於讓車去跑一條不存在的路線。
    """
    if not isinstance(value, str):
        return False
    if value in ALLOWED_LEG_IDS:
        return True
    return allow_synthetic and value.startswith("SIM_") and 3 < len(value) <= 64


# ---------------------------------------------------------------- 框架
def encode_frame(payload: dict) -> bytes:
    data = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if len(data) > MAX_FRAME_BYTES:
        raise ProtocolError("FRAME_TOO_LARGE", "frame exceeds %d bytes" % MAX_FRAME_BYTES)
    return data + b"\n"


class FrameReader:
    """把 byte stream 切成一行一則 JSON。超長的行直接視為協定錯誤。"""

    def __init__(self) -> None:
        self._buffer = b""

    def feed(self, chunk: bytes) -> list:
        self._buffer += chunk
        if len(self._buffer) > MAX_FRAME_BYTES:
            raise ProtocolError("FRAME_TOO_LARGE", "unterminated frame exceeds limit")
        frames = []
        while b"\n" in self._buffer:
            line, _, self._buffer = self._buffer.partition(b"\n")
            if not line.strip():
                continue
            try:
                frames.append(json.loads(line.decode("utf-8")))
            except (ValueError, UnicodeDecodeError) as error:
                raise ProtocolError("FRAME_INVALID", "frame is not valid JSON") from error
        return frames


# ---------------------------------------------------------------- Deadman
class DeadmanWatchdog:
    """
    agent 失聯時觸發 safe-stop。

    on_trigger 必須是 idempotent 的 safe-stop —— 它可能被重複呼叫
    （逾時一次、EOF 再一次），重複執行必須安全。

    ★ 第一個 agent 連上之前不計時。要偵測的是「agent 消失」，而開機當下
      agent 只是**還沒到**，不是不見了 —— 兩者不同。混在一起的後果在真車上
      量到過（2026-09-02）：bridge 開機要先載圖 + 重定位約 65 秒才開 socket，
      agent 接著才連上，而 watchdog 從建構起就在跑，3 秒就 latch 了 safe-stop。
      那個 latch 只有 cancel 解得掉，而沒有任何東西會送 cancel，於是開機後的
      第一次 DISPATCH 必定被回 BRIDGE_DEADMAN_TRIPPED —— 車永遠出不了門。
      連上之後的行為完全不變：失聯照樣 latch。
    """

    def __init__(self, on_trigger, timeout_s: float = WATCHDOG_TIMEOUT_S) -> None:
        self._on_trigger = on_trigger
        self._timeout_s = timeout_s
        self._lock = threading.Lock()
        self._last_seen = time.monotonic()
        self._armed = False
        self._tripped = False
        self._in_flight = 0
        self._stop = threading.Event()
        self._thread = None

    def arm(self) -> None:
        """第一個 agent 連上時呼叫。之後就一直武裝著（失聯是要被抓的事）。"""
        with self._lock:
            self._armed = True
            self._last_seen = time.monotonic()

    @property
    def armed(self) -> bool:
        with self._lock:
            return self._armed

    # -- agent 有回應時呼叫
    def touch(self) -> None:
        with self._lock:
            self._last_seen = time.monotonic()

    @property
    def timeout_s(self) -> float:
        return self._timeout_s

    @property
    def tripped(self) -> bool:
        with self._lock:
            return self._tripped

    def trip(self, reason: str) -> None:
        """立即觸發（例如 socket EOF），不等逾時。"""
        with self._lock:
            already = self._tripped
            self._tripped = True
        if not already:
            self._on_trigger(reason)

    def begin_request(self) -> None:
        """
        ★ 正在處理 agent 的請求時不得觸發。

        cancel 在真機要跑 2–5 秒（持續發零速 + odom 驗證），期間 keepalive
        排在後面處理不到。若照樣計時，一次**正常**的 cancel 就會誤觸發 deadman。
        但「正在執行 agent 送來的請求」本身就證明 agent 還活著 —— deadman
        要偵測的是 agent 消失，不是它慢。
        """
        with self._lock:
            self._in_flight += 1
            self._last_seen = time.monotonic()

    def end_request(self) -> None:
        with self._lock:
            self._in_flight = max(0, self._in_flight - 1)
            self._last_seen = time.monotonic()

    def rearm(self) -> None:
        """agent 重新連上且明確重送指令後才可解除。"""
        with self._lock:
            self._tripped = False
            self._last_seen = time.monotonic()

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._loop, name="deadman", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.wait(0.25):
            with self._lock:
                idle = time.monotonic() - self._last_seen
                already = self._tripped
                busy = self._in_flight > 0
                armed = self._armed
            if armed and idle > self._timeout_s and not already and not busy:
                self.trip("keepalive timeout after %.1fs" % idle)


# ---------------------------------------------------------------- 對端驗證
def peer_uid(connection: socket.socket):
    """
    以 SO_PEERCRED 取得對端 uid。縱深防禦：socket 權限之外再確認一次。
    取不到（平台不支援）時回 None，由呼叫端決定策略。
    """
    try:
        raw = connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
        _pid, uid, _gid = struct.unpack("3i", raw)
        return uid
    except (OSError, AttributeError):
        return None
