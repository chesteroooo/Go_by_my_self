#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
projection.py — 實體 leg 進度 → 示意圖 segmentId + progress

★ 為什麼需要校正資料（審查 E-4）

  v4 時代的示意圖座標是憑空畫的，邊長是畫面像素，與實體公尺沒有換算關係，
  所以切分點只能實地量測、由 owner 簽核，簽核前一律送 `route: null`。

  **v5 起這個前提改變了**：示意圖就是實測道路中心線
  （`routes_site/pass_spine.csv`，八段示教路線共用）等比例縮放的結果，
  所以示意邊的弧長與實體弧長是同一條曲線的兩種尺度。切分點不再需要另外量，
  直接由那條中心線推得（見 `calibration.json` 的 `source` 欄位）。

  閘門本身保留：`status` 不是 `approved` 就不投影。它現在把關的是
  「這份校正是否對應當前的 route graph」，而不是「有沒有人下去量過」。

  ★ 這個閘門只管**畫車**。實車行駛的授權完全另外一套（manifest 的
  `capabilityEnabled` 與資料庫的 `route_validation_enabled`），本模組碰不到。

★ 合成 leg 不需要校正

  網站的模擬流程送的是 `SIM_<FROM>_<TO>`，那是純示意圖上的路線，沒有對應的
  實體地圖，也就沒有東西可量。這種 leg 直接依示意邊的弧長分配進度。

★ 幾何不在這裡重算

  橫向誤差與 leg 進度由 `route_follower` 的 PurePursuit 產生（它與手動工具
  共用同一份實作）。這個模組只負責把 leg 進度換算成示意圖座標。
"""

from __future__ import annotations

import json
from pathlib import Path

CALIBRATION_STATUS_APPROVED = "approved"
SYNTHETIC_LEG_PREFIX = "SIM_"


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

    def __init__(self, calibration: dict | None, route_version: str, route_checksum: str,
                 route_graph: dict | None = None) -> None:
        self.calibration = calibration or {}
        self.route_version = route_version
        self.route_checksum = route_checksum
        # 合成 leg 用得到；實體 leg 完全不看它。明確注入而不在模組內 import，
        # 這樣測試不必把 vendor/ 掛進 sys.path。
        self.route_graph = route_graph or {}

    # ------------------------------------------------------------ 建構
    @classmethod
    def from_path(cls, path, route_version: str, route_checksum: str,
                  route_graph: dict | None = None) -> "SegmentProjector":
        path = Path(path)
        if not path.exists():
            return cls(None, route_version, route_checksum, route_graph)
        return cls(json.loads(path.read_text(encoding="utf-8")), route_version, route_checksum, route_graph)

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

    # ------------------------------------------------------- 合成 leg
    def _edge_lengths(self) -> dict:
        """示意邊的折線長度。v5 的邊帶形狀點，弦長會低估。"""
        nodes = {n["id"]: n for n in self.route_graph.get("nodes", [])}
        lengths = {}
        for edge in self.route_graph.get("edges", []):
            a, b = nodes.get(edge["fromNodeId"]), nodes.get(edge["toNodeId"])
            if not a or not b:
                continue
            points = [(a["x"], a["y"])] + [tuple(p) for p in edge.get("points", [])] + [(b["x"], b["y"])]
            total = 0.0
            for i in range(1, len(points)):
                total += ((points[i][0] - points[i - 1][0]) ** 2
                          + (points[i][1] - points[i - 1][1]) ** 2) ** 0.5
            lengths[edge["id"]] = total
        return lengths

    def _synthetic_path(self, from_code: str, to_code: str):
        """示意圖上 from→to 的邊序列，附帶是否與該邊的正向同向。"""
        adjacency = {}
        for edge in self.route_graph.get("edges", []):
            adjacency.setdefault(edge["fromNodeId"], []).append((edge["toNodeId"], edge["id"], True))
            adjacency.setdefault(edge["toNodeId"], []).append((edge["fromNodeId"], edge["id"], False))
        queue, seen = [(from_code, [])], {from_code}
        while queue:
            node, path = queue.pop(0)
            if node == to_code:
                return path
            for nxt, edge_id, forward in adjacency.get(node, []):
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append((nxt, path + [(edge_id, forward)]))
        return []

    def _project_synthetic(self, leg_id: str, leg_progress: float, allowed_segment_ids=None) -> dict:
        """
        `SIM_<FROM>_<TO>` 完全定義在示意圖上，沒有對應的實體地圖，
        因此不需要、也不可能有校正資料。進度依示意邊的弧長分配。
        """
        if not self.route_graph:
            raise ProjectionUnavailable("ROUTE_GRAPH_UNAVAILABLE",
                                        "synthetic legs need the pinned route graph")
        parts = str(leg_id).split("_")
        if len(parts) != 3:
            raise ProjectionUnavailable("LEG_ID_INVALID", "cannot read stops from %r" % leg_id)
        path = self._synthetic_path(parts[1], parts[2])
        if not path:
            raise ProjectionUnavailable("ROUTE_SEGMENT_NOT_ALLOWED",
                                        "no schematic path for %r" % leg_id)
        lengths = self._edge_lengths()
        total = sum(lengths.get(edge_id, 0.0) for edge_id, _ in path)
        if total <= 0:
            raise ProjectionUnavailable("CALIBRATION_INVALID", "schematic path has no length")

        clamped = max(0.0, min(1.0, float(leg_progress)))
        travelled = clamped * total
        walked = 0.0
        for index, (edge_id, forward) in enumerate(path):
            span = lengths.get(edge_id, 0.0)
            if walked + span >= travelled or index == len(path) - 1:
                if allowed_segment_ids is not None and edge_id not in allowed_segment_ids:
                    raise ProjectionUnavailable(
                        "ROUTE_SEGMENT_NOT_ALLOWED",
                        "segment %r is not allowed on leg %r" % (edge_id, leg_id))
                local = 0.0 if span <= 0 else max(0.0, min(1.0, (travelled - walked) / span))
                return {"segmentId": edge_id,
                        "progress": round(local if forward else 1.0 - local, 4)}
            walked += span
        raise ProjectionUnavailable("CALIBRATION_INCOMPLETE", "synthetic path does not cover progress")

    # ------------------------------------------------------------ 投影
    def project(self, leg_id: str, leg_progress: float, allowed_segment_ids=None) -> dict:
        """
        回傳 {"segmentId": ..., "progress": ...}。

        任何一項不成立就丟 ProjectionUnavailable —— 呼叫端送 `route: null`。
        """
        if not isinstance(leg_progress, (int, float)) or leg_progress != leg_progress:
            raise ProjectionUnavailable("PROGRESS_INVALID", "leg progress is not a number")

        if str(leg_id).startswith(SYNTHETIC_LEG_PREFIX):
            return self._project_synthetic(leg_id, leg_progress, allowed_segment_ids)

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
                local = (clamped - start) / (end - start)
                # edgeFrom/edgeTo 是這一段在該示意邊上的起訖位置（邊的正向比例）。
                # 反向行駛時 edgeFrom=1、edgeTo=0，marker 才會沿著邊往回走。
                edge_from = float(span.get("edgeFrom", 0.0))
                edge_to = float(span.get("edgeTo", 1.0))
                return {"segmentId": segment_id,
                        "progress": round(edge_from + (edge_to - edge_from) * local, 4)}

        raise ProjectionUnavailable("CALIBRATION_INCOMPLETE",
                                    "leg %r does not cover progress %.3f" % (leg_id, clamped))


class SiteProjectors:
    """
    每個場地一個 SegmentProjector，依 leg 挑對的那一個。

    校園與花創展場是兩張互不相連的路線圖。車子回報位置時，路線圖版本必須是
    **這一段 leg 所屬的那張圖** —— 花創的 leg 若標成校園的版本，伺服器會以
    ROUTE_VERSION_MISMATCH 整包拒絕；更糟的是，若剛好對得上，車會被畫在
    另一個場地上。

    * 實體 leg：看哪個場地的校正檔登錄了它。
    * 合成 SIM_<FROM>_<TO>：看哪張圖同時有這兩個站。

    回傳的 dict 多帶 routeGraphVersion / routeGraphChecksum，由呼叫端放進遙測。
    """

    def __init__(self, projectors) -> None:
        self.projectors = list(projectors)
        if not self.projectors:
            raise ValueError("at least one site projector is required")

    @property
    def approved(self) -> bool:
        return any(projector.approved for projector in self.projectors)

    def status(self) -> dict:
        per_site = {projector.route_version: projector.status() for projector in self.projectors}
        return {
            "approved": self.approved,
            "status": ",".join("%s=%s" % (version, item["status"]) for version, item in per_site.items()),
            "legs": sorted(leg for item in per_site.values() for leg in item["legs"]),
            "sites": per_site,
        }

    def _for_leg(self, leg_id: str) -> "SegmentProjector":
        if str(leg_id).startswith(SYNTHETIC_LEG_PREFIX):
            parts = str(leg_id).split("_")
            stops = set(parts[1:3]) if len(parts) == 3 else set()
            for projector in self.projectors:
                nodes = {node["id"] for node in projector.route_graph.get("nodes", [])}
                if stops and stops <= nodes:
                    return projector
            raise ProjectionUnavailable("ROUTE_SEGMENT_NOT_ALLOWED",
                                        "no site has both stops of %r" % leg_id)
        for projector in self.projectors:
            if leg_id in projector.calibration.get("legs", {}):
                return projector
        raise ProjectionUnavailable("LEG_NOT_CALIBRATED", "no site calibrates leg %r" % leg_id)

    def project(self, leg_id: str, leg_progress: float, allowed_segment_ids=None) -> dict:
        projector = self._for_leg(leg_id)
        projected = projector.project(leg_id, leg_progress, allowed_segment_ids)
        return {**projected,
                "routeGraphVersion": projector.route_version,
                "routeGraphChecksum": projector.route_checksum}


def build_site_projectors(calibration_dir, route_graphs: dict) -> SiteProjectors:
    """
    route_graphs：{version: graph}，來自 vendored contract。每張圖配上
    calibration_dir 裡 routeGraphVersion 相符的 calibration*.json；找不到就是
    「沒有校正」—— 實體 leg 送 route: null，合成 leg 照樣能投影。
    """
    calibrations = {}
    for path in sorted(Path(calibration_dir).glob("calibration*.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        version = data.get("routeGraphVersion")
        if version in calibrations:
            raise ValueError("two calibration files claim route graph %r" % version)
        calibrations[version] = data
    return SiteProjectors(
        SegmentProjector(calibrations.get(version), version, graph["checksum"], graph)
        for version, graph in route_graphs.items()
    )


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
