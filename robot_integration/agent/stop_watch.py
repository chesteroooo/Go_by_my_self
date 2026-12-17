"""
送件途中停車過久 → 回報管理員。

「停下來」本身不是錯：safety gate 會為了行人煞停、bypass 會倒車調角、重定位要
等位姿收斂。但送件途中停著超過 STOP_ALERT_S（預設 30 秒）就該有人知道 ——
車可能卡在障礙物前、定位丟了、或底盤沒反應。這裡**只回報、不動車**：要不要
取消由管理員決定；真正卡死的情況另有 bridge_client 的 LEG_STALLED（180 s 放棄）。

判定（每秒由 TelemetryLoop 餵一次車端狀態）：
  - agent 手上有執行中的送件指令；
  - vehicleState 不是 preparing（換圖＋重定位本來就要 60–80 s 停在原地）、
    也不是 at_stop / idle（已經到站或沒在跑）；
  - speedMps < STOP_SPEED_MPS。
連續成立 STOP_ALERT_S 秒 → 送一筆 robot-fault（warning，可恢復），同一次停車
只送一次；車重新動起來或指令結束就解除，下一次停車會再計時。

同一份警報也寫到本機 alerts.json，後台頁面讀它顯示紅色橫幅 —— 網站還沒有
顯示 robot_faults 的頁面時，現場的人也看得到。
"""

from __future__ import annotations

import json
import os
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

STOP_ALERT_S = float(os.environ.get("STOP_ALERT_S", "30"))
STOP_SPEED_MPS = 0.05
FAULT_TYPE = "VEHICLE_STOPPED_TOO_LONG"
QUIET_STATES = {"preparing", "at_stop", "idle"}
REPORT_RETRIES = 5
REPORT_RETRY_S = 5.0


def _utc_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def build_fault(vehicle_id: str, command: dict, physical: dict, stopped_s: float) -> dict:
    """robot-fault.schema.json v2 的信封。evidence 只放 schema 允許的欄位。"""
    target = command.get("target") or {}
    envelope = {
        "schemaVersion": 2,
        "vehicleId": vehicle_id,
        "type": FAULT_TYPE,
        "severity": "warning",
        "observedAt": _utc_iso(),
        "evidence": {
            "code": "STOPPED_OVER_%dS" % int(STOP_ALERT_S),
            "component": "drive",
            "recoverable": True,
            "safeStop": True,
            "commandId": command["commandId"],
        },
    }
    if target.get("kind") == "delivery":
        envelope["deliveryId"] = target["id"]
    elif target.get("kind") == "route_job":
        envelope["routeJobId"] = target["id"]
    state = physical.get("vehicleState")
    if state in {"idle", "preparing", "localizing", "moving", "at_stop",
                 "safe_stopped", "returning_to_base", "fault"}:
        envelope["evidence"]["vehicleState"] = state
    leg = physical.get("legId")
    if isinstance(leg, str) and 3 <= len(leg) <= 64:
        envelope["evidence"]["legId"] = leg
    return envelope


class StopWatch:
    def __init__(self, vehicle_id: str, current_command, post_fault,
                 alert_file: Path | None = None, threshold_s: float = STOP_ALERT_S,
                 clock=time.monotonic, log=print, background: bool = True) -> None:
        self.vehicle_id = vehicle_id
        self.current_command = current_command      # () -> 執行中的 command dict 或 None
        self.post_fault = post_fault                # (envelope) -> None，失敗就丟例外
        self.alert_file = alert_file
        self.threshold_s = threshold_s
        self.clock = clock
        self.log = log
        self.background = background
        self.stopped_since = None
        self.alerted = False
        self.reported = []                          # 測試與後台用：送出去的信封
        self._write_alert(None)

    def observe(self, physical: dict) -> None:
        now = self.clock()
        command = self.current_command()
        state = physical.get("vehicleState")
        speed = physical.get("speedMps")
        stopped = isinstance(speed, (int, float)) and abs(speed) < STOP_SPEED_MPS
        watching = command is not None and state not in QUIET_STATES

        if not (watching and stopped):
            if self.alerted:
                self.log("[stopwatch] vehicle moving again / command finished — alert cleared")
                self._write_alert(None)
            self.stopped_since, self.alerted = None, False
            return

        if self.stopped_since is None:
            self.stopped_since = now
        stopped_s = now - self.stopped_since
        if self.alerted:
            self._write_alert(self._alert_body(physical, stopped_s, command))   # 秒數持續更新
            return
        if stopped_s >= self.threshold_s:
            self.alerted = True
            envelope = build_fault(self.vehicle_id, command, physical, stopped_s)
            self.reported.append(envelope)
            self.log("[stopwatch] stopped %.0f s during %s (state %s) -> reporting %s"
                     % (stopped_s, command["commandId"], state, FAULT_TYPE))
            self._write_alert(self._alert_body(physical, stopped_s, command))
            if self.background:
                threading.Thread(target=self._report, args=(envelope,), daemon=True).start()
            else:
                self._report(envelope)

    def _report(self, envelope: dict) -> None:
        for attempt in range(REPORT_RETRIES):
            try:
                self.post_fault(envelope)
                self.log("[stopwatch] fault reported to the website")
                return
            except Exception as error:
                detail = type(error).__name__
                code = getattr(error, "code", None)
                if code is not None:
                    detail += " %s" % code
                self.log("[stopwatch] fault report failed (%s), attempt %d/%d"
                         % (detail, attempt + 1, REPORT_RETRIES))
                if attempt + 1 < REPORT_RETRIES:
                    time.sleep(REPORT_RETRY_S)

    @staticmethod
    def _alert_body(physical: dict, stopped_s: float, command: dict) -> dict:
        return {
            "type": FAULT_TYPE,
            "message": "送件途中停車 %d 秒" % int(stopped_s),
            "stoppedForS": round(stopped_s, 1),
            "vehicleState": physical.get("vehicleState"),
            "legId": physical.get("legId"),
            "commandId": command.get("commandId"),
            "since": time.time() - stopped_s,
        }

    def _write_alert(self, alert: dict | None) -> None:
        if self.alert_file is None:
            return
        try:
            self.alert_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.alert_file.with_suffix(".tmp")
            tmp.write_text(json.dumps({"alerts": [alert] if alert else [], "updatedAt": time.time()},
                                      ensure_ascii=False), encoding="utf-8")
            os.replace(tmp, self.alert_file)
        except OSError as error:
            self.log("[stopwatch] cannot write %s: %s" % (self.alert_file, error))
