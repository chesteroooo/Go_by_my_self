#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
telemetry.py — telemetry v2 的組裝與送出

規則來自交接文件 §6.3 與審查 E-2／E-3／S-3：

  - `bootId` 每次 process boot 產生一次並固定
  - `sequence` 同一 boot 內單調遞增，**先寫檔再送出**
  - `receivedAt` **絕不由車端送**，由 server 產生
  - `battery.percent` 在放電曲線校正前**一律 null**（voltageV 可送）
  - `route` 在校正未簽核時送 `null`，不猜數字
  - 離線緩衝有上限，回補限速，429 要退讓
  - **raw pose 只進 envelope，絕不進 log**

`pose` 是真實 SLAM 座標。它只走到受信任的 server（公開 projection 不含它），
而本模組的 log 一律經過遮蔽。
"""

from __future__ import annotations

import json
import time
import uuid
from collections import deque
from datetime import datetime, timezone

VEHICLE_STATES = {
    "idle", "preparing", "localizing", "moving", "at_stop",
    "safe_stopped", "returning_to_base", "fault",
}
QUALITIES = {"valid", "degraded", "invalid", "off_route"}

# 離線緩衝：上限與回補速率（審查 E-3）。
# robot-api 的 telemetry 上限是 180/min，斷線十分鐘就會累積數百則，
# 一次沖出必然 429。
BUFFER_LIMIT = 300
BACKFILL_PER_SECOND = 2.0

# 橫向誤差超過這個值視為偏離路線。與 route_follower 的 MAX_LATERAL 一致。
OFF_ROUTE_LATERAL_M = 3.0
DEGRADED_LATERAL_M = 1.0

REDACT_KEYS = {"pose", "x", "y", "heading", "token", "authorization", "rawPose"}


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def redact(payload: dict) -> dict:
    """log 專用。精準座標與憑證絕不落到 log（安全規則 9）。"""
    safe = {}
    for key, value in payload.items():
        if key in REDACT_KEYS:
            safe[key] = "<redacted>"
        elif isinstance(value, dict):
            safe[key] = redact(value)
        else:
            safe[key] = value
    return safe


class TelemetryBuilder:
    """把 bridge 的物理狀態組成 telemetry v2 envelope。純函式，好測。"""

    def __init__(self, vehicle_id: str, boot_id: str, projector=None,
                 route_version: str = "", route_checksum: str = "") -> None:
        self.vehicle_id = vehicle_id
        self.boot_id = boot_id
        self.projector = projector
        self.route_version = route_version
        self.route_checksum = route_checksum

    # ------------------------------------------------------------ quality
    def quality_for(self, physical: dict, settling: bool = False) -> str:
        state = physical.get("vehicleState")
        if not physical.get("localized") or physical.get("pose") is None:
            return "invalid"
        if state in ("preparing", "localizing"):
            return "invalid"
        lateral = physical.get("lateralM")
        if lateral is not None and lateral > OFF_ROUTE_LATERAL_M:
            return "off_route"
        if settling:
            return "degraded"
        if lateral is not None and lateral > DEGRADED_LATERAL_M:
            return "degraded"
        return "valid"

    # ------------------------------------------------------------ route
    def route_for(self, physical: dict, quality: str, allowed_segment_ids=None):
        """
        投影不出來就回 None —— 送 `route: null`。

        校正未簽核（現況）時本來就一律 None；即使簽核後，`invalid`／`off_route`
        也不投影，因為那時的位姿本來就不可信。
        """
        if self.projector is None or quality in ("invalid", "off_route"):
            return None
        leg_id = physical.get("legId")
        progress = physical.get("legProgress")
        if not leg_id or progress is None:
            return None
        try:
            projected = self.projector.project(leg_id, progress, allowed_segment_ids)
        except Exception:
            return None
        lateral = physical.get("lateralM")
        return {
            "legId": leg_id,
            "segmentId": projected["segmentId"],
            "progress": projected["progress"],
            "lateralM": abs(float(lateral)) if lateral is not None else 0.0,
            # 多場地時由投影器告訴我們這一段屬於哪張圖；單一場地的舊投影器沒有
            # 這兩個欄位，就沿用建構時給的版本。
            "routeGraphVersion": projected.get("routeGraphVersion", self.route_version),
            "routeGraphChecksum": projected.get("routeGraphChecksum", self.route_checksum),
        }

    # ------------------------------------------------------------ envelope
    def build(self, physical: dict, sequence: int, settling: bool = False,
              allowed_segment_ids=None) -> dict:
        state = physical.get("vehicleState")
        if state not in VEHICLE_STATES:
            state = "fault"
        quality = self.quality_for(physical, settling=settling)
        pose = physical.get("pose") or {"frameId": "unknown", "x": 0.0, "y": 0.0, "heading": 0.0}
        voltage = physical.get("batteryVoltageV")

        return {
            "schemaVersion": 2,
            "vehicleId": self.vehicle_id,
            "bootId": self.boot_id,
            "sequence": sequence,
            "messageId": str(uuid.uuid4()),
            "observedAt": utc_now_iso(),
            "vehicleState": state,
            "pose": {
                "frameId": str(pose.get("frameId", "unknown"))[:64] or "unknown",
                "x": float(pose.get("x", 0.0)),
                "y": float(pose.get("y", 0.0)),
                "heading": float(pose.get("heading", 0.0)),
            },
            "speedMps": abs(float(physical.get("speedMps") or 0.0)),
            "battery": {
                "voltageV": None if voltage is None else float(voltage),
                # ★ 放電曲線未校正 —— 百分比永遠是 null，不得猜
                "percent": None,
            },
            "quality": quality,
            "route": self.route_for(physical, quality, allowed_segment_ids),
        }


class TelemetrySender:
    """
    緩衝、限速、退讓。

    網路中斷時緩衝；恢復後**優先送最新一則**讓 marker 最快恢復，
    再以受限速率回補舊的。退休 boot 或倒退 sequence 被 server 拒絕時
    只記錄，不重試風暴。
    """

    def __init__(self, post, state, builder, log=print,
                 buffer_limit: int = BUFFER_LIMIT,
                 backfill_per_second: float = BACKFILL_PER_SECOND,
                 clock=time.monotonic) -> None:
        self.post = post
        self.state = state
        self.builder = builder
        self.log = log
        self.buffer = deque(maxlen=buffer_limit)
        self.backfill_interval = 1.0 / backfill_per_second if backfill_per_second else 0.0
        self.clock = clock
        self._next_backfill_at = 0.0
        self._backoff_until = 0.0
        self._backoff_s = 1.0
        self.dropped = 0
        self.sent = 0
        self.rejected = 0

    # ------------------------------------------------------------ 送出
    def publish(self, physical: dict, settling: bool = False, allowed_segment_ids=None) -> bool:
        # ★ persist-before-send：崩潰只會跳號，跳號是安全的
        sequence = self.state.next_sequence()
        envelope = self.builder.build(physical, sequence, settling=settling,
                                      allowed_segment_ids=allowed_segment_ids)
        return self._deliver(envelope, newest=True)

    def _deliver(self, envelope: dict, newest: bool) -> bool:
        now = self.clock()
        if now < self._backoff_until:
            self._buffer(envelope)
            return False
        try:
            self.post(envelope)
            self.sent += 1
            self._backoff_s = 1.0
            return True
        except RateLimited:
            self._backoff_until = now + self._backoff_s
            self._backoff_s = min(self._backoff_s * 2.0, 60.0)
            self._buffer(envelope)
            return False
        except OutOfOrder:
            # server 拒絕退休 boot 或倒退的 sequence。只記錄，不重試、不重設。
            self.rejected += 1
            self.log("[telemetry] server rejected sequence %d as out of order"
                     % envelope["sequence"])
            return False
        except Exception as error:
            # 只印例外類別，等於把診斷所需的資訊丟掉：一個重複發生的 HTTPError
            # 從 log 上看不出是 401、409 還是 500，只能靠猜或另外重現。
            # 狀態碼與伺服器回的 error code 都要留下；body 只取前 200 字，
            # 且不會含 token —— 這條路徑上的回應是伺服器產生的錯誤信封。
            detail = type(error).__name__
            code = getattr(error, "code", None)
            if code is not None:
                detail += " %s" % code
                read = getattr(error, "read", None)
                if callable(read):
                    try:
                        body = read().decode("utf-8", "replace")[:200]
                        if body:
                            detail += " %s" % body
                    except Exception:
                        pass
            self.log("[telemetry] send failed: %s" % detail)
            self._buffer(envelope)
            return False

    def _buffer(self, envelope: dict) -> None:
        if len(self.buffer) == self.buffer.maxlen:
            self.dropped += 1          # 丟最舊的；緩衝不得無限成長
        self.buffer.append(envelope)

    # ------------------------------------------------------------ 回補
    def backfill(self) -> int:
        """
        以受限速率回補。每次呼叫最多送一則，避免恢復瞬間沖爆 180/min 的上限。
        """
        if not self.buffer:
            return 0
        now = self.clock()
        if now < self._backoff_until or now < self._next_backfill_at:
            return 0
        envelope = self.buffer.popleft()
        self._next_backfill_at = now + self.backfill_interval
        return 1 if self._deliver(envelope, newest=False) else 0

    def stats(self) -> dict:
        return {"sent": self.sent, "buffered": len(self.buffer),
                "dropped": self.dropped, "rejected": self.rejected}


class RateLimited(Exception):
    """HTTP 429。"""


class OutOfOrder(Exception):
    """HTTP 409 TELEMETRY_OUT_OF_ORDER。"""


def new_boot_id() -> str:
    return str(uuid.uuid4())


def dumps_for_log(envelope: dict) -> str:
    return json.dumps(redact(envelope), ensure_ascii=False, sort_keys=True)
