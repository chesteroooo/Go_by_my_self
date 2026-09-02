#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
server.py — bridge 的 socket 外殼（mock 與實機共用）

backend 只需要實作五個方法，全部必須 thread-safe：

    start_leg(leg_id) -> dict     啟動單一已核准的示教路線
    cancel()          -> dict     idempotent safe-stop，任何時刻可呼叫
    status()          -> dict     目前 leg 執行狀態
    health()          -> dict     controller/定位就緒度（不含 secret、不含精準位姿）
    telemetry()       -> dict     組 telemetry v2 所需的物理狀態

server 自己負責的安全性質（backend 不能繞過）：
  - deadman watchdog：agent 失聯 → 自動 safe-stop，並拒絕新的 start_leg
  - legId 白名單：只收八段之一，不收路徑
  - 單一連線：同時只允許一個 agent，避免兩個來源同時下令
  - SO_PEERCRED：對端 uid 必須在允許清單內
"""

from __future__ import annotations

import os
import socket
import stat
import threading
import time

from protocol import (
    KEEPALIVE_INTERVAL_S,
    SOCKET_MODE,
    WATCHDOG_TIMEOUT_S,
    DeadmanWatchdog,
    FrameReader,
    ProtocolError,
    encode_frame,
    peer_uid,
    valid_leg_id,
)


class BridgeServer:
    def __init__(self, backend, socket_path: str, allowed_uids=None, log=print,
                 allow_synthetic_legs: bool = False, deadman_timeout_s: float = None) -> None:
        self.backend = backend
        self.socket_path = socket_path
        self.allowed_uids = allowed_uids
        self.log = log
        # 只有 mock bridge 該打開這個。實機放行 SIM_* 等於允許跑不存在的路線。
        self.allow_synthetic_legs = allow_synthetic_legs
        self.watchdog = DeadmanWatchdog(
            self._on_deadman,
            timeout_s=WATCHDOG_TIMEOUT_S if deadman_timeout_s is None else deadman_timeout_s)
        self._connection_lock = threading.Lock()
        self._has_connection = False
        self._server = None
        # agent 重啟後可能比 server 察覺舊連線 EOF 更快重連。
        # 直接拒絕會把重啟的 agent 鎖在外面，所以先給舊連線一小段時間被回收。
        # 這不違反「同時只有一個 agent」——寬限期間並沒有服務兩個。
        self.reconnect_grace_s = 5.0

    # ------------------------------------------------------------ deadman
    def _on_deadman(self, reason: str) -> None:
        self.log("[bridge] DEADMAN TRIPPED (%s) -> safe-stop" % reason)
        try:
            self.backend.cancel()
        except Exception as error:  # safe-stop 失敗是嚴重事實，必須留下來
            self.log("[bridge] safe-stop FAILED during deadman: %r" % (error,))

    # ------------------------------------------------------------ dispatch
    def handle_request(self, message: dict) -> dict:
        if not isinstance(message, dict):
            raise ProtocolError("FRAME_INVALID", "message must be an object")
        op = message.get("op")
        request_id = message.get("id")

        if op == "keepalive":
            self.watchdog.touch()
            return {"id": request_id, "ok": True, "deadman": self.watchdog.tripped}

        if op == "start_leg":
            # ★ 只收 legId。路徑字串一律忽略，不做任何檔案名稱解析。
            leg_id = message.get("legId")
            if not valid_leg_id(leg_id, allow_synthetic=self.allow_synthetic_legs):
                return {"id": request_id, "ok": False, "errorCode": "LEG_ID_NOT_ALLOWED",
                        "message": "legId must be one of the eight approved legs"}
            if self.watchdog.tripped:
                return {"id": request_id, "ok": False, "errorCode": "BRIDGE_DEADMAN_TRIPPED",
                        "message": "safe-stop is latched; send cancel to acknowledge first"}
            return {"id": request_id, "ok": True, "result": self.backend.start_leg(leg_id)}

        if op == "cancel":
            # cancel 同時是「acknowledge safe-stop」——做完才解除 deadman latch。
            result = self.backend.cancel()
            self.watchdog.rearm()
            return {"id": request_id, "ok": True, "result": result}

        if op in ("status", "health", "telemetry"):
            return {"id": request_id, "ok": True, "result": getattr(self.backend, op)()}

        return {"id": request_id, "ok": False, "errorCode": "OP_UNSUPPORTED",
                "message": "unknown op"}

    # ------------------------------------------------------------ connection
    def _serve_connection(self, connection) -> None:
        reader = FrameReader()
        # 新連線先 touch，避免上一次失聯的殘留時間立刻再觸發一次；
        # 但 tripped latch 不在這裡解除 —— 必須由 agent 明確 cancel。
        # （武裝在 serve_forever 拿到連線槽時就做了，不在這裡。）
        self.watchdog.touch()
        try:
            while True:
                chunk = connection.recv(8192)
                if not chunk:
                    raise ConnectionResetError("agent closed the socket")
                for message in reader.feed(chunk):
                    # 收到 frame 就代表 agent 活著；長時間的 cancel 期間
                    # keepalive 排不進來，所以要在這裡明確標記「處理中」。
                    #
                    # 這裡也是 deadman 的武裝點：「有 agent 在」的證據是它
                    # **說話**，不是它開了一個 socket。連上又立刻關掉、一個
                    # frame 都沒送的對端（健康檢查、啟動腳本的探測）不是
                    # 失聯的 agent，不該讓它 latch 掉 safe-stop。
                    self.watchdog.arm()
                    self.watchdog.begin_request()
                    try:
                        response = self.handle_request(message)
                    except ProtocolError as error:
                        response = {"id": message.get("id") if isinstance(message, dict) else None,
                                    "ok": False, "errorCode": error.code, "message": str(error)}
                    except Exception as error:
                        self.log("[bridge] backend error: %r" % (error,))
                        response = {"id": message.get("id") if isinstance(message, dict) else None,
                                    "ok": False, "errorCode": "BRIDGE_BACKEND_FAILED",
                                    "message": type(error).__name__}
                    finally:
                        self.watchdog.end_request()
                    connection.sendall(encode_frame(response))
        except (ConnectionResetError, BrokenPipeError, OSError, ProtocolError) as error:
            # ★ 先放掉連線槽，再觸發 deadman。
            #   safe-stop 要花數秒（持續發零速 + odom 驗證），期間連線槽若還被
            #   佔著，重啟的 agent 就會被鎖在門外 —— 但連線在 recv 失敗那一刻
            #   就已經死了，沒有理由繼續佔著它。
            self._release_connection_slot()
            # 沒武裝表示這個連線一個 frame 都沒送過 —— 它從來不是 agent，
            # 斷掉不構成「監督者消失」。
            if self.watchdog.armed:
                self.watchdog.trip("connection lost: %s" % type(error).__name__)
        finally:
            try:
                connection.close()
            except OSError:
                pass
            self._release_connection_slot()

    # ------------------------------------------------------------ lifecycle
    def start(self) -> None:
        directory = os.path.dirname(self.socket_path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        if os.path.exists(self.socket_path):
            os.unlink(self.socket_path)
        self._server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        # ★ rospy 會設 socket.setdefaulttimeout()，新建的 socket 會繼承它。
        #   listening socket 若帶著 timeout，accept() 會週期性丟 socket.timeout，
        #   整個 bridge 就在「一段時間沒有新連線」之後自己退出 —— 車端服務
        #   絕不能這樣消失。明確設回阻塞。
        self._server.settimeout(None)
        self._server.bind(self.socket_path)
        os.chmod(self.socket_path, SOCKET_MODE)
        self._server.listen(4)
        self.watchdog.start()
        mode = stat.S_IMODE(os.stat(self.socket_path).st_mode)
        self.log("[bridge] listening on %s (mode %o, deadman %.1fs, keepalive %.1fs)"
                 % (self.socket_path, mode, self.watchdog.timeout_s, KEEPALIVE_INTERVAL_S))
        if self.allow_synthetic_legs:
            self.log("[bridge] WARNING: synthetic SIM_* legs are ACCEPTED "
                     "(mock only — must never be enabled on a real vehicle)")

    def serve_forever(self) -> None:
        while True:
            try:
                connection, _ = self._server.accept()
            except socket.timeout:
                continue          # 縱深防禦：即使 timeout 仍不得結束服務
            except OSError:
                if self._server is None:
                    return
                raise
            uid = peer_uid(connection)
            if self.allowed_uids is not None and uid not in self.allowed_uids:
                self.log("[bridge] rejected peer uid=%r (not in allow-list)" % (uid,))
                connection.close()
                continue
            if not self._claim_connection_slot():
                self.log("[bridge] rejected second concurrent agent")
                connection.close()
                continue
            threading.Thread(target=self._serve_connection, args=(connection,),
                             name="bridge-conn", daemon=True).start()

    def _release_connection_slot(self) -> None:
        """Idempotent —— 連線死亡路徑與 finally 都會呼叫。"""
        with self._connection_lock:
            self._has_connection = False

    def _claim_connection_slot(self) -> bool:
        deadline = time.monotonic() + self.reconnect_grace_s
        while True:
            with self._connection_lock:
                if not self._has_connection:
                    self._has_connection = True
                    return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    def close(self) -> None:
        self.watchdog.stop()
        if self._server is not None:
            try:
                self._server.close()
            except OSError:
                pass
        if os.path.exists(self.socket_path):
            try:
                os.unlink(self.socket_path)
            except OSError:
                pass
