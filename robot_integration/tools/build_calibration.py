#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
build_calibration.py — 由實測中心線產生 calibration.json

route graph v5 的示意圖就是 `routes_site/pass_spine.csv`（八段示教路線共用的
去重道路中心線）等比例縮放的結果，所以示意邊的弧長與實體弧長是同一條曲線的
兩種尺度。切分點因此可以直接算出來，不需要另外派人下去量。

v4 時代不是這樣：那時的座標是憑空畫的，像素與公尺沒有換算關係。

    python3 robot_integration/tools/build_calibration.py            # 寫入 calibration.json
    python3 robot_integration/tools/build_calibration.py --check    # 只比對，不寫入

`--check` 用於確認出貨的 calibration.json 與現在的中心線一致；CI 或改動路線
之後跑一次，可以抓出「有人手改了校正」或「重新示教後忘了重算」。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = REPO_ROOT.parent
SPINE = "Detect/new_detect/route/routes_site/pass_spine.csv"
STATIONS = "Detect/new_detect/route/routes_site/stations.yaml"

# 站點在 spine 上的索引，來自 routes_site/stations.yaml 的座標比對。
STATION_INDEX = {"A": 0, "B": 285, "C": 513, "D": 751}
# 實體站點 → 網站站點代碼。來源見 Detect/new_detect/route/site_edges.yaml。
STATION_CODE = {"A": "LIBRARY", "B": "HSS2", "C": "HSS1", "D": "ADMIN"}


def arc_fractions() -> tuple[dict, float]:
    points = []
    for row in (PROJECT_ROOT / SPINE).read_text(encoding="utf-8").splitlines():
        if row.startswith("#") or not row.strip():
            continue
        x, y, _ = row.split(",")
        points.append((float(x), float(y)))
    cumulative = [0.0]
    for index in range(1, len(points)):
        cumulative.append(cumulative[-1] + math.hypot(points[index][0] - points[index - 1][0],
                                                      points[index][1] - points[index - 1][1]))
    total = cumulative[-1]
    return {name: cumulative[i] / total for name, i in STATION_INDEX.items()}, total


def build() -> dict:
    fractions, total = arc_fractions()
    graph = json.loads((REPO_ROOT / "vendor" / "contracts" / "route-graph.v5.json")
                       .read_text(encoding="utf-8"))
    edge_between = {}
    for edge in graph["edges"]:
        edge_between[(edge["fromNodeId"], edge["toNodeId"])] = edge["id"]
        edge_between[(edge["toNodeId"], edge["fromNodeId"])] = edge["id"]

    order = ["A", "B", "C", "D"]

    def span(edge_id, start, end, forward):
        return {"segmentId": edge_id, "fromProgress": round(start, 4), "toProgress": round(end, 4),
                "edgeFrom": 0.0 if forward else 1.0, "edgeTo": 1.0 if forward else 0.0}

    def leg_spans(origin: str, destination: str) -> list:
        """走廊上 origin→destination 之間，每一段示意邊佔的實體弧長比例。"""
        low, high = sorted((order.index(origin), order.index(destination)))
        stops = order[low:high + 1]
        forward = order.index(origin) < order.index(destination)
        if not forward:
            stops = list(reversed(stops))
        # 這一段路線自身的弧長比例：把走廊上的絕對比例重新正規化到 0–1。
        anchors = [fractions[name] for name in stops]
        base, reach = anchors[0], anchors[-1] - anchors[0]
        spans = []
        for index in range(len(stops) - 1):
            a, b = stops[index], stops[index + 1]
            edge_id = edge_between[(STATION_CODE[a], STATION_CODE[b])]
            start = (anchors[index] - base) / reach
            end = (anchors[index + 1] - base) / reach
            edge_forward = (STATION_CODE[a], STATION_CODE[b]) in {
                (e["fromNodeId"], e["toNodeId"]) for e in graph["edges"]}
            spans.append(span(edge_id, start, end, edge_forward))
        return spans

    taught = json.loads((REPO_ROOT / "legs.json").read_text(encoding="utf-8"))["legs"]
    # legs.json 也列了花創展場的路段（HC_MAIN_SIDE…），它們有自己的
    # calibration.huachuang.json；這裡只算校園 A–D 之間的八段。
    campus = [leg_id for leg_id in taught
              if len(leg_id.split("_")) == 2 and all(s in order for s in leg_id.split("_"))]
    legs = {leg_id: {"segments": leg_spans(*leg_id.split("_"))} for leg_id in campus}

    return {
        "_comment": [
            "示意圖 segmentId + progress 的校正資料。由 tools/build_calibration.py 產生，不要手改。",
            "",
            "route graph v5 的示意圖就是實測道路中心線（routes_site/pass_spine.csv，八段共用）",
            "等比例縮放後的結果，所以示意邊的弧長與實體弧長是同一條曲線的兩種尺度。",
            "v4 時代不是這樣：那時的座標是憑空畫的示意圖，像素與公尺沒有換算關係，",
            "所以切分點只能實地量。現在切分點直接來自那條中心線。",
            "",
            "單段路線（A_B、B_C、C_D 及其反向）整條對應一條示意邊，沒有切分點可言。",
            "A_D／D_A 跨三條邊，切分點取自 B、C 兩站在 spine 上的弧長比例。",
            "",
            "★ status=approved 只授權『在地圖上畫車』。實車行駛的授權完全另外一套：",
            "  contracts/physical-route-manifest.v1.json 的 capabilityEnabled 與",
            "  資料庫的 route_validation_enabled，兩者皆為 false，本檔案不影響它們。",
        ],
        "status": "approved",
        "routeGraphVersion": graph["version"],
        "routeGraphChecksum": graph["checksum"],
        "source": {
            "spine": SPINE,
            "stations": STATIONS,
            "spineLengthM": round(total, 1),
            "stationIndices": STATION_INDEX,
            "stationArcFractions": {k: round(v, 4) for k, v in fractions.items()},
            "generatedAt": "2026-08-31",
        },
        "legs": legs,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("--check", action="store_true",
                        help="只比對出貨的 calibration.json，不寫入")
    args = parser.parse_args()

    built = build()
    target = REPO_ROOT / "calibration.json"

    if args.check:
        if not target.exists():
            sys.stderr.write("calibration.json is missing\n")
            return 1
        shipped = json.loads(target.read_text(encoding="utf-8"))
        if shipped.get("legs") != built["legs"] or shipped.get("source") != built["source"]:
            sys.stderr.write("calibration.json does not match the surveyed centreline; "
                             "rerun without --check\n")
            return 1
        print("calibration.json matches the surveyed centreline (%d legs)." % len(built["legs"]))
        return 0

    target.write_text(json.dumps(built, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("Wrote %s (%d legs, spine %.1f m)."
          % (target.name, len(built["legs"]), built["source"]["spineLengthM"]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
