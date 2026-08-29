#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
projection.py — 實體 leg 進度 → 示意圖 segmentId + progress

★ 為什麼需要校正資料（審查 E-4）

  `route-graph.v4.json` 的座標是 **viewBox 1000×650 的示意圖**，邊長是畫面
  像素，與實體公尺**沒有任何換算關係**。所以「A→B 這 164.7 m 對應到哪幾條
  示意邊、切分點落在第幾公尺」，示意圖本身完全不知道。

  用像素比例分配，marker 的移動速度就會與真實進度脫節。因此切分點是
  交接文件 §7 明列的 **calibration 資料**：必須實地量測、記錄誤差、由 owner
  簽核。**簽核前一律不投影**，telemetry 的 `route` 送 `null`。

  這不是保守，是誠實：投影出一個沒人量過的數字，網站上的車就會停在錯的地方。

★ 幾何不在這裡重算

  橫向誤差與 leg 進度由 `route_follower` 的 PurePursuit 產生（它與手動工具
  共用同一份實作）。這個模組只負責把 leg 進度換算成示意圖座標。
"""

from __future__ import annotations

import json
from pathlib import Path

CALIBRATION_STATUS_APPROVED = "approved"


class ProjectionUnavailable(Exception):
    """無法投影。呼叫端必須送 `route: null`，不得猜一個數字。"""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code


class SegmentProjector:
    """
    把 (legId, legProgress) 換算成 (segmentId, progress)。

    校正檔格式：

        {
          "status": "approved" | "unapproved",
          "routeGraphVersion": "ndhu-four-stop-route-v4",
          "routeGraphChecksum": "sha256:...",
          "legs": {
            "A_B": {
              "segments": [
                {"segmentId": "edge-...", "fromProgress": 0.0, "toProgress": 0.43},
                {"segmentId": "edge-...", "fromProgress": 0.43, "toProgress": 1.0}
              ]
            }
          }
        }

    `fromProgress`/`toProgress` 是**實體弧長**的比例，不是示意圖長度的比例。
    """

    def __init__(self, calibration: dict | None, route_version: str, route_checksum: str) -> None:
        self.calibration = calibration or {}
        self.route_version = route_version
        self.route_checksum = route_checksum

    # ------------------------------------------------------------ 建構
    @classmethod
    def from_path(cls, path, route_version: str, route_checksum: str) -> "SegmentProjector":
        path = Path(path)
        if not path.exists():
            return cls(None, route_version, route_checksum)
        return cls(json.loads(path.read_text(encoding="utf-8")), route_version, route_checksum)

    # ------------------------------------------------------------ 狀態
    @property
    def approved(self) -> bool:
        return self.calibration.get("status") == CALIBRATION_STATUS_APPROVED

    def status(self) -> dict:
        return {
            "approved": self.approved,
            "status": self.calibration.get("status", "absent"),
            "legs": sorted(self.calibration.get("legs", {})),
        }

    # ------------------------------------------------------------ 投影
    def project(self, leg_id: str, leg_progress: float, allowed_segment_ids=None) -> dict:
        """
        回傳 {"segmentId": ..., "progress": ...}。

        任何一項不成立就丟 ProjectionUnavailable —— 呼叫端送 `route: null`。
        """
        if not self.approved:
            raise ProjectionUnavailable(
                "CALIBRATION_UNAPPROVED",
                "physical-to-schematic calibration is %r; refusing to project"
                % self.calibration.get("status", "absent"))

        if self.calibration.get("routeGraphVersion") != self.route_version \
                or self.calibration.get("routeGraphChecksum") != self.route_checksum:
            raise ProjectionUnavailable(
                "ROUTE_VERSION_MISMATCH",
                "calibration was signed against a different route graph")

        leg = self.calibration.get("legs", {}).get(leg_id)
        if not leg:
            raise ProjectionUnavailable("LEG_NOT_CALIBRATED",
                                        "leg %r has no calibration" % leg_id)

        if not isinstance(leg_progress, (int, float)) or leg_progress != leg_progress:
            raise ProjectionUnavailable("PROGRESS_INVALID", "leg progress is not a number")
        clamped = max(0.0, min(1.0, float(leg_progress)))

        for span in leg.get("segments", []):
            start = float(span["fromProgress"])
            end = float(span["toProgress"])
            if end <= start:
                raise ProjectionUnavailable("CALIBRATION_INVALID",
                                            "segment span is not increasing")
            # 最後一段要含 1.0，否則進度剛好 1.0 時會落在所有區間之外
            last = span is leg["segments"][-1]
            if start <= clamped < end or (last and clamped <= end):
                segment_id = span["segmentId"]
                if allowed_segment_ids is not None and segment_id not in allowed_segment_ids:
                    raise ProjectionUnavailable(
                        "ROUTE_SEGMENT_NOT_ALLOWED",
                        "segment %r is not allowed on leg %r" % (segment_id, leg_id))
                return {"segmentId": segment_id,
                        "progress": round((clamped - start) / (end - start), 4)}

        raise ProjectionUnavailable("CALIBRATION_INCOMPLETE",
                                    "leg %r does not cover progress %.3f" % (leg_id, clamped))


class ProgressMonotonic:
    """
    進度只往前，除非明確重新對線。

    重定位收斂的瞬間位姿會跳（實測可達 ~2 m），若直接反映到公開 marker，
    網站上的車就會往回跳。resnap 之後也一樣 —— 所以 resnap 期間降級為
    `degraded` 且不送 route，等穩定再恢復（審查 E-5）。
    """

    def __init__(self, settle_s: float = 2.0) -> None:
        self.settle_s = settle_s
        self._leg_id = None
        self._highest = 0.0
        self._settling_until = None

    def reset(self, leg_id=None) -> None:
        self._leg_id = leg_id
        self._highest = 0.0
        self._settling_until = None

    def note_resnap(self, now: float) -> None:
        self._settling_until = now + self.settle_s

    def settling(self, now: float) -> bool:
        return self._settling_until is not None and now < self._settling_until

    def update(self, leg_id: str, progress: float, now: float) -> float:
        if leg_id != self._leg_id:
            self.reset(leg_id)
        if progress + 1e-9 < self._highest:
            # 倒退代表位姿跳了 —— 進入沉澱期，期間不對外投影
            self.note_resnap(now)
        else:
            self._highest = progress
        return self._highest
