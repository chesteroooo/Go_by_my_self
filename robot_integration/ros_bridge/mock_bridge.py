#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mock_bridge.py — 假的 ros_bridge。**不 import rospy、不碰任何硬體。**

存在的理由：車端開發不能被「有沒有接到車」卡住。它實作與實機 bridge
完全相同的 socket 協定（含 deadman watchdog、legId 白名單），
所以 agent 那一側的程式碼在 Phase 2 換成實機 bridge 時一行都不用改。

★ 命名紀律（安全規則 5：不得把 dry-run 改名後當實機 adapter）：
  - 檔名、class 名、log 前綴、health()/telemetry() 的回傳值都明寫 mock
  - GATEWAY_DEPLOY_ENV=production 時**拒絕啟動**
  - telemetry 的 frameId 是 "mock-bridge"，絕不會被誤認成 aurora_map

★ start_leg 是非阻塞的。
  真實路線要跑 3–8 分鐘；如果 start_leg 阻塞住連線，keepalive 就送不出去、
  deadman 會誤觸發，CANCEL 也進不來。所以 start_leg 立刻回，agent 改用
  status() 輪詢。實機 bridge 必須維持同樣的語意。
"""

from __future__ import annotations

import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from protocol import SOCKET_PATH  # noqa: E402
from server import BridgeServer  # noqa: E402

# 假路線長度。測試用短值，手動驗證 CANCEL 時可調長。
LEG_DURATION_S = float(os.environ.get("MOCK_LEG_DURATION_S", "8.0"))
TICK_S = 0.05


class MockBackend:
    """假的循跡後端。狀態機刻意比照 ros_move_follow_route.py 的階段。"""

    def __init__(self, leg_duration_s: float = LEG_DURATION_S, log=print) -> None:
        self.leg_duration_s = leg_duration_s
        self.log = log
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._thread = None
        self._state = "idle"          # idle|preparing|localizing|moving|at_stop|safe_stopped|fault
        self._leg_id = None
        self._progress = 0.0
        self._outcome = None          # None|completed|failed
        self._error_code = None

    # ------------------------------------------------------------ 內部
    def _run_leg(self, leg_id: str) -> None:
        try:
            for phase, seconds in (("preparing", 0.1), ("localizing", 0.2)):
                with self._lock:
                    self._state = phase
                if self._cancel.wait(seconds):
                    return self._finish_cancelled()
            deadline = time.monotonic() + self.leg_duration_s
            started = time.monotonic()
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                if self._cancel.wait(min(TICK_S, remaining)):
                    return self._finish_cancelled()
                with self._lock:
                    self._state = "moving"
                    self._progress = min(1.0, (time.monotonic() - started) / self.leg_duration_s)
            with self._lock:
                self._state = "at_stop"
                self._progress = 1.0
                self._outcome = "completed"
                self._error_code = None
            self.log("[mock-bridge] leg %s completed" % leg_id)
        except Exception as error:  # 失敗必須是終局事實，不能被吞掉
            with self._lock:
                self._state = "fault"
                self._outcome = "failed"
                self._error_code = "MOCK_BRIDGE_EXECUTION_FAILED"
            self.log("[mock-bridge] leg %s raised %r" % (leg_id, error))

    def _finish_cancelled(self) -> None:
        with self._lock:
            self._state = "safe_stopped"
            self._outcome = "failed"
            self._error_code = "COMMAND_CANCELLED_SAFE"
        self.log("[mock-bridge] leg cancelled -> safe_stopped")

    # ------------------------------------------------------------ backend API
    def start_leg(self, leg_id: str) -> dict:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return {"accepted": False, "errorCode": "LEG_ALREADY_RUNNING",
                        "state": self._state, "legId": self._leg_id}
            self._cancel.clear()
            self._leg_id = leg_id
            self._progress = 0.0
            self._outcome = None
            self._error_code = None
            self._state = "preparing"
            self._thread = threading.Thread(target=self._run_leg, args=(leg_id,),
                                            name="mock-leg", daemon=True)
            thread = self._thread
        thread.start()
        self.log("[mock-bridge] leg %s started (%.1fs)" % (leg_id, self.leg_duration_s))
        return {"accepted": True, "legId": leg_id, "state": "preparing", "mock": True}

    def cancel(self) -> dict:
        """Idempotent safe-stop。重複呼叫必須安全 —— deadman 可能已經先叫過一次。"""
        self._cancel.set()
        with self._lock:
            thread = self._thread
        if thread is not None:
            thread.join(timeout=5.0)
            if thread.is_alive():
                # 停不下來是嚴重事實，回 failed，不得謊報 cancelled success
                with self._lock:
                    self._state = "fault"
                    self._outcome = "failed"
                    self._error_code = "SAFE_STOP_FAILED"
                return {"safeStop": False, "state": "fault", "errorCode": "SAFE_STOP_FAILED",
                        "mock": True}
        with self._lock:
            if self._state not in ("safe_stopped", "fault"):
                self._state = "safe_stopped"
            state = self._state
        return {"safeStop": True, "state": state, "mock": True}

    def status(self) -> dict:
        with self._lock:
            running = self._thread is not None and self._thread.is_alive()
            return {
                "state": self._state,
                "legId": self._leg_id,
                "progress": round(self._progress, 4),
                "running": running,
                "done": (not running) and self._outcome is not None,
                "outcome": self._outcome,
                "errorCode": self._error_code,
                "mock": True,
            }

    def health(self) -> dict:
        return {"connected": True, "adapter": "mock-bridge", "controller": "mock",
                "localization": "mock", "mock": True}

    def telemetry(self) -> dict:
        with self._lock:
            # 只有在真的執行 leg 時才回報 legId。leg 結束後繼續回報它，agent 就會
            # 一直送 route.legId 給一個已經結束的 route job，伺服器比對不符會丟
            # ROUTE_SEGMENT_NOT_ALLOWED，Edge 一律回 409 —— 遙測從此永久失效，
            # 而且從 log 上看起來只是「送不出去」。實機 bridge 由循跡器的狀態決定，
            # 這裡要比照：沒有在跑就沒有 leg。
            running = self._thread is not None and self._thread.is_alive()
            leg_id = self._leg_id if running else None
            progress = round(self._progress, 4) if running else None
            return {
                "vehicleState": self._state if self._state != "idle" else "idle",
                "speedMps": 0.55 if self._state == "moving" else 0.0,
                "pose": {"frameId": "mock-bridge", "x": 0.0, "y": 0.0, "heading": 0.0},
                "batteryVoltageV": None,
                # 這個鍵決定 quality：少了它，agent 會把每一則遙測判成 invalid，
                # 於是不投影、網站上的車永遠不出現。mock 有確定的位姿，
                # 說自己沒定位是錯的。實機由 Aurora 狀態決定（bridge.py）。
                "localized": True,
                "legId": leg_id,
                "legProgress": progress,
                "lateralM": 0.0,
                "localizationQuality": "mock",
                "mock": True,
            }


def main() -> int:
    deploy_environment = os.environ.get("GATEWAY_DEPLOY_ENV", "local")
    if deploy_environment == "production":
        sys.stderr.write("Mock bridge is forbidden in production; physical capability fails closed.\n")
        return 1

    socket_path = os.environ.get("GBM_BRIDGE_SOCKET", SOCKET_PATH)
    backend = MockBackend()
    server = BridgeServer(backend, socket_path, allowed_uids={os.getuid()},
                          allow_synthetic_legs=True)
    sys.stdout.write("[mock-bridge] MOCK backend — no rospy, no hardware, no vehicle motion.\n")
    sys.stdout.flush()
    server.start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
