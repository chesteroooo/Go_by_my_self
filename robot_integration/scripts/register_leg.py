#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
register_leg.py — 錄好地圖、抽好路線之後，把該段的 checksum 寫進 legs.json。

bridge 只載入 legs.json 裡登錄過、而且 sha256 對得上的 .stcm。新開的路段
（例如花創展場的 HC_MAIN_SIDE、HC_SIDE_MAIN）一開始 sha256 是 null，bridge 會以
MAP_NOT_REGISTERED 拒絕。這支腳本算出地圖的 SHA-256、plan 的長度與 waypoint 數，
寫回去。

    python3 scripts/register_leg.py HC_MAIN_SIDE HC_SIDE_MAIN            # 寫入
    python3 scripts/register_leg.py --dry-run HC_MAIN_SIDE               # 只顯示
    python3 scripts/register_leg.py --replace HC_MAIN_SIDE               # 重新示教後覆寫

規則：
  * 只能登錄 legs.json 裡已經有名字的路段 —— 名字由程式碼決定（bridge 的
    ALLOWED_LEG_IDS），不是這支腳本。
  * 已經有 checksum 的路段預設不覆寫：換一張圖就是換一條路線，要明確 --replace。
  * 車上若有 legs.json.orig（supervised_manifest.py enable 留下的備份），兩份一起
    更新 —— 否則之後 revert 會把登錄還原掉。
  * mappingStatus、capabilityEnabled 等授權欄位一律不碰。
"""

from __future__ import print_function

import argparse
import csv
import hashlib
import json
import math
import os
import sys
from collections import OrderedDict

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_LEGS = os.path.join(os.path.dirname(HERE), "legs.json")


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def plan_stats(path):
    """回傳 (長度 m, waypoint 數)。plan 是 x,y,yaw_rad，# 開頭的是註解。"""
    points = []
    with open(path, encoding="utf-8") as handle:
        for row in csv.reader(handle):
            if not row or row[0].lstrip().startswith("#"):
                continue
            points.append((float(row[0]), float(row[1])))
    if len(points) < 2:
        raise ValueError("%s has fewer than two waypoints" % path)
    length = sum(math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
                 for i in range(1, len(points)))
    # 與既有登錄一致：waypoint 數就是點數（A_B：281 點、164.7 m）。
    return round(length, 1), len(points)


def load(path):
    with open(path, encoding="utf-8") as handle:
        return json.load(handle, object_pairs_hook=OrderedDict)


def save(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    os.replace(tmp, path)


def measure(registry, leg_id):
    entry = registry["legs"][leg_id]
    map_path = os.path.join(os.path.expanduser(registry["mapDirectory"]), entry["map"])
    plan_path = os.path.join(os.path.expanduser(registry["planDirectory"]), entry["plan"])
    for label, path in (("地圖", map_path), ("plan", plan_path)):
        if not os.path.exists(path):
            raise SystemExit("✗ %s：找不到%s %s" % (leg_id, label, path))
    length, waypoints = plan_stats(plan_path)
    return {"sha256": sha256_file(map_path), "lengthM": length, "waypoints": waypoints}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("legs", nargs="+", help="要登錄的 legId，例如 HC_MAIN_SIDE")
    parser.add_argument("--registry", default=DEFAULT_LEGS, help="legs.json 路徑")
    parser.add_argument("--replace", action="store_true", help="覆寫已經登錄過的 checksum（重新示教時）")
    parser.add_argument("--dry-run", action="store_true", help="只計算、不寫檔")
    args = parser.parse_args(argv)

    registry = load(args.registry)
    unknown = [leg for leg in args.legs if leg not in registry["legs"]]
    if unknown:
        raise SystemExit("✗ legs.json 沒有這些路段：%s（名字要先加進程式碼與 legs.json）" % ", ".join(unknown))

    results = OrderedDict()
    for leg in args.legs:
        current = registry["legs"][leg].get("sha256")
        measured = measure(registry, leg)
        if current and current != measured["sha256"] and not args.replace:
            raise SystemExit("✗ %s 已經登錄過另一張圖（%s…）。重新示教要加 --replace。" % (leg, current[:12]))
        results[leg] = measured
        print("%s  %.1f m  %d waypoints  sha256 %s" % (leg, measured["lengthM"], measured["waypoints"], measured["sha256"]))

    if args.dry_run:
        print("（--dry-run：沒有寫檔）")
        return 0

    targets = [args.registry]
    if os.path.exists(args.registry + ".orig"):
        targets.append(args.registry + ".orig")
    for target in targets:
        data = registry if target == args.registry else load(target)
        for leg, measured in results.items():
            if leg not in data["legs"]:
                raise SystemExit("✗ %s 沒有 %s，兩份 legs 不一致，先人工確認" % (target, leg))
            data["legs"][leg].update(measured)
        save(target, data)
        print("已寫入 %s" % target)
    return 0


if __name__ == "__main__":
    sys.exit(main())
