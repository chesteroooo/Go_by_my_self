#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
avoid_sweep.py — 沿整條路線每隔一段距離放一個障礙物，確認每個位置都繞得過去。

以前 hc_onboard 只在路線中點放一個障礙物，模擬整條 130 m（車上 ~40 s）。
但「整條循跡」build_routes.py 已經模擬過了，避障模擬真正要回答的是
「這條路線的這個位置有東西擋著，車繞不繞得過去」—— 只需要障礙物前後那一段。

所以這裡把 plan 切成以障礙物為中心的短段（前 BEFORE_M、後 AFTER_M），
每段丟給**原封不動的** straight_bypass.py --sim（同一套程式碼路徑，只是路線短），
多段並行。結果：更快，而且從「一個中點」變成「每 20 m 一個點，含轉角」。

  python3 avoid_sweep.py routes_HC_MAIN_SIDE/plan_MAIN_SIDE.csv            # 每 20 m 一點
  python3 avoid_sweep.py plan.csv --every 10 --lat 0.3 -j 4
  python3 avoid_sweep.py plan.csv --mid-only                               # 快速：只測中點

通過條件（每一點）：到達該段終點，且車身與障礙物最小距離 ≥ --min-gap。
任一點沒過 → exit 1，並印出那一點的模擬尾巴。
"""

import argparse
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(os.path.dirname(HERE), "avoid", "straight_bypass.py")

BEFORE_M = 15.0     # 障礙物前留多少路：起步、偵測、觸發（觸發距離 ~3 m）
AFTER_M = 15.0      # 障礙物後留多少路：繞過、回到原路線（實測 ~7 m 內回正）
EDGE_M = 8.0        # 離路線頭尾這麼近的位置不放（前後空間不夠，模擬不出真實情況）


def read_plan(path):
    header, rows = [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            if line.startswith("#"):
                header.append(line)
            elif line.strip():
                rows.append(line)
    pts = [tuple(float(v) for v in r.split(",")[:2]) for r in rows]
    cum = [0.0]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    return header, rows, cum


def run_one(plan, s_obs, args, header, rows, cum):
    lo = max(0.0, s_obs - BEFORE_M)
    hi = s_obs + AFTER_M
    keep = [r for r, c in zip(rows, cum) if lo <= c <= hi]
    first = next(i for i, c in enumerate(cum) if c >= lo)
    with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False, encoding="utf-8") as f:
        f.writelines(header)
        f.writelines(keep)
        sub = f.name
    try:
        at = s_obs - cum[first]           # 障礙物在這一小段上的位置
        cmd = [sys.executable, SIM, "--sim", "--plan", sub,
               "--obstacle", "%.2f:%.2f:%.2f:%.2f" % (at, args.lat, args.width, args.depth)]
        r = subprocess.run(cmd, cwd=os.path.dirname(HERE), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True, timeout=600)
        out = r.stdout
    finally:
        os.unlink(sub)
    m = re.search(r"最小距離 ([0-9.]+|inf)", out)
    gap = float(m.group(1)) if m else None
    ok = "到達終點" in out and gap is not None and gap >= args.min_gap
    return s_obs, ok, gap, out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument("plan")
    ap.add_argument("--every", type=float, default=20.0, help="每隔幾公尺放一個障礙物")
    ap.add_argument("--mid-only", action="store_true",
                    help="只在路線中點放一個（快速檢查，等同舊的中點模擬，只是只模擬那一段）")
    ap.add_argument("--lat", type=float, default=0.0, help="障礙物偏右 m")
    ap.add_argument("--width", type=float, default=0.5)
    ap.add_argument("--depth", type=float, default=0.4)
    ap.add_argument("--min-gap", type=float, default=0.05, help="車身與障礙物最小距離下限 m")
    ap.add_argument("-j", "--jobs", type=int, default=max(1, min(4, (os.cpu_count() or 2) - 2)),
                    help="並行數（車上留核心給 SLAM/感測器）")
    args = ap.parse_args()

    header, rows, cum = read_plan(args.plan)
    length = cum[-1]
    if length < 2 * EDGE_M:
        sys.exit("路線只有 %.1f m，太短不能做沿線避障" % length)
    if args.mid_only:
        spots = [length / 2]
    else:
        n = max(1, int((length - 2 * EDGE_M) // args.every) + 1)
        span = length - 2 * EDGE_M
        spots = [EDGE_M + span * (k + 0.5) / n for k in range(n)]   # 均勻分布、不貼頭尾

    with ThreadPoolExecutor(args.jobs) as pool:
        results = list(pool.map(lambda s: run_one(args.plan, s, args, header, rows, cum), spots))

    bad = 0
    for s_obs, ok, gap, out in results:
        gap_txt = "—" if gap is None else "%.2f m" % gap
        print("  %s 障礙物在 %6.1f m：最小距離 %s" % ("✓" if ok else "✗", s_obs, gap_txt))
        if not ok:
            bad += 1
            print("    " + "\n    ".join(out.strip().splitlines()[-6:]))
    print("%s：%.1f m 路線，%d 個位置，%d 個沒過" % (os.path.basename(args.plan), length, len(spots), bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
