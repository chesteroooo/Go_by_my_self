#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
extract_straight.py — 從既有的 plan_X_Y.csv 切出**一段直線**，產生獨立的路線資料夾。

為什麼不是用 extract_oneway.py：那支是從 .stcm 用 keyframe id 切，而且 .stcm 只在
Jetson 上（A_D 是 278 MB）。這支直接吃已經清理過的 plan（min-step 抽稀、擺動排除、
起點修剪都做過了），所以切出來的品質直接繼承母路線，不用重跑一次清理。

**邊界用「原始相鄰位移航向」決定，不用平滑值。** 平滑（滑動中位數）會把轉彎的起點
往後抹，實測在 A_D 上差了 2 個 waypoint —— 那剛好是 89° 急彎的前兩點，收進來就不是
直線了。所以找邊界時用未平滑的 per-segment 航向，平滑值只拿來當初始猜測。

兩道驗收，兩道都要過：
  1. 每一段的航向都要落在整段中位航向的 ±--tol-deg 內
  2. 每個點離「全段總體最小平方擬合直線」的垂距 <= --tol-off

輸出與 extract_oneway.py 同格式，plan_*.csv 可直接餵 ros_move_follow_route.py 和
preflight.py（兩者都是 np.loadtxt(comments="#")[:, :2]）。

用法：
  python3 extract_straight.py --plan routes_A_D/plan_A_D.csv --out routes_A_D_leg1 \\
          --window 0:60 --names A P1
  python3 extract_straight.py --plan routes_A_D/plan_A_D.csv --list   # 只列出所有直線段
"""
import argparse
import os
import sys

import numpy as np


def parent_source(plan_path):
    """母路線資料夾的 index.yaml 裡的 .stcm 來源。

    field_test.sh 啟動時會比對 index.yaml 的 `source:` 檔名與要載入的 MAP：
        PLAN_SRC != basename(MAP)  ->  die「座標系不通用」
    所以這裡必須把**原始 .stcm** 傳下去，而不是母路線的 csv，否則切出來的路線
    會在現場被擋下。切出來的座標本來就還在同一張圖的座標系裡，繼承是正確的。
    """
    d = os.path.dirname(os.path.abspath(plan_path))
    idx = os.path.join(d, "index.yaml")
    if os.path.exists(idx):
        for line in open(idx, encoding="utf-8"):
            if line.startswith("source:"):
                return line.split(":", 1)[1].strip()
    return None


def load(path):
    rows = np.loadtxt(path, delimiter=",", comments="#", encoding="utf-8")
    xy = rows[:, :2]
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
    return rows, xy, cum


def seg_headings(xy):
    """每一段的航向（度）。未平滑 —— 邊界判定要用這個。"""
    d = np.diff(xy, axis=0)
    return np.degrees(np.arctan2(d[:, 1], d[:, 0]))


def angdiff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def line_fit(xy):
    """總體最小平方（TLS）擬合，回傳 (中心, 方向單位向量, 每點垂距)。"""
    c = xy.mean(axis=0)
    _, _, vt = np.linalg.svd(xy - c, full_matrices=False)
    dirv = vt[0] / np.linalg.norm(vt[0])
    perp = np.array([-dirv[1], dirv[0]])
    return c, dirv, (xy - c) @ perp


def find_runs(xy, tol_deg, tol_off, min_len, cum):
    """所有同時通過「航向一致」與「離擬合直線夠近」的連續段。"""
    hd = seg_headings(xy)
    runs = []
    i = 0
    n = len(hd)
    while i < n:
        j = i
        while j + 1 < n:
            med = np.median(hd[i:j + 2])
            if np.abs(angdiff(hd[i:j + 2], med)).max() > tol_deg:
                break
            j += 1
        # hd[k] 連結 xy[k] 與 xy[k+1]，所以點的範圍是 i..j+1
        lo, hi = i, j + 1
        if cum[hi] - cum[lo] >= min_len:
            _, dirv, off = line_fit(xy[lo:hi + 1])
            # 擬合後兩端可能略超標，往內收到全部合格為止
            while hi > lo and abs(off[hi - lo]) > tol_off:
                hi -= 1
                _, dirv, off = line_fit(xy[lo:hi + 1])
            while lo < hi and abs(off[0]) > tol_off:
                lo += 1
                _, dirv, off = line_fit(xy[lo:hi + 1])
            if cum[hi] - cum[lo] >= min_len:
                runs.append({
                    "lo": lo, "hi": hi,
                    "m0": cum[lo], "m1": cum[hi], "length": cum[hi] - cum[lo],
                    "heading": float(np.degrees(np.arctan2(dirv[1], dirv[0]))),
                    "rms": float(np.sqrt((off ** 2).mean())),
                    "max_off": float(np.abs(off).max()),
                })
        i = j + 1
    return runs


def write_route(rows, xy, cum, run, out, names, src_plan, png=True, reverse=False):
    """reverse=True 時寫回程：同一組 waypoint 反向，yaw 加 180°。

    直線段的回程可以這樣合成，因為反向走過同一條直線在幾何上就是同一條路徑。
    A_D 這張圖**實際錄到的回程是壞的**（見 routes_A_D/README.md 的診斷），所以也只能
    這樣生 —— 但要知道這只保證幾何正確：Aurora 是視覺 SLAM，反向行駛看到的景象完全
    不同，重定位表現沒有被驗證過，而那正是原本回程壞掉的原因。第一次跑回程要當成
    全新路線看待。
    """
    lo, hi = run["lo"], run["hi"]
    seg = rows[lo:hi + 1]
    if reverse:
        seg = seg[::-1].copy()
        if seg.shape[1] > 2:
            seg[:, 2] = (seg[:, 2] + np.pi + np.pi) % (2 * np.pi) - np.pi
    sp = np.linalg.norm(np.diff(xy[lo:hi + 1], axis=0), axis=1)
    os.makedirs(out, exist_ok=True)
    tag = "%s_%s" % tuple(names)
    plan = os.path.join(out, "plan_%s.csv" % tag)
    with open(plan, "w", encoding="utf-8") as f:
        f.write("# 路線 %s→%s, %.1f m  (x,y,yaw_rad)  由 extract_straight.py 從 %s "
                "切出里程 %.1f–%.1f m%s\n" % (names[0], names[1], run["length"],
                                              os.path.basename(src_plan),
                                              run["m0"], run["m1"],
                                              "（回程：反向，yaw+180°）" if reverse else ""))
        for r in seg:
            f.write("%.4f,%.4f,%.4f\n" % (r[0], r[1], r[2] if len(r) > 2 else 0.0))

    stcm = parent_source(src_plan)
    idx_path = os.path.join(out, "index.yaml")
    existing = open(idx_path, encoding="utf-8").read() if os.path.exists(idx_path) else ""
    with open(idx_path, "a" if existing else "w", encoding="utf-8") as f:
        if not existing:
            f.write("source: %s\n" % (stcm or src_plan))
            f.write("derived_from: %s\n" % src_plan)
            # route_monitor.py --leg 要用 routes_site/transforms.yaml 把位姿換算到
            # 八段整合地圖的座標。切出來的路線不是那八段之一，但它還在**母路線的
            # 座標系**裡，所以該用母路線的 leg 名字。field_test.sh 讀這個欄位。
            parent_leg = os.path.basename(os.path.dirname(os.path.abspath(src_plan)))
            f.write("site_leg: %s\n" % parent_leg.replace("routes_", "", 1))
            f.write("derived_from_mileage_m: [%.2f, %.2f]\n" % (run["m0"], run["m1"]))
            f.write("passes:\n")
        f.write("- file: plan_%s.csv\n  n_wp: %d\n  length_m: %.1f\n"
                % (tag, len(seg), run["length"]))
        f.write("  start: [%.2f, %.2f]\n  end: [%.2f, %.2f]\n"
                % (seg[0][0], seg[0][1], seg[-1][0], seg[-1][1]))
        f.write("  heading_deg: %.1f\n  straight_rms_m: %.3f\n  straight_max_off_m: %.3f\n"
                % (run["heading"], run["rms"], run["max_off"]))

    st_path = os.path.join(out, "stations.yaml")
    if not os.path.exists(st_path):
        with open(st_path, "w", encoding="utf-8") as f:
            f.write("# 由 extract_straight.py 產生：直線段的兩端\n")
            f.write("snap_radius: 3.0\nstations:\n")
            f.write("  %s: {x: %.2f, y: %.2f}\n" % (names[0], seg[0][0], seg[0][1]))
            f.write("  %s: {x: %.2f, y: %.2f}\n" % (names[1], seg[-1][0], seg[-1][1]))

    if png:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            # 兩個面板：左邊看它落在母路線的哪裡，右邊放大看它到底直不直。
            # 只畫全圖的話，40 m 的段落在 432 m 的路線上細得看不出彎曲。
            fig, (axo, ax) = plt.subplots(1, 2, figsize=(13, 6.5))
            a, b = (hi, lo) if reverse else (lo, hi)
            axo.plot(xy[:, 0], xy[:, 1], color="#bbbbbb", lw=1, label="parent route")
            axo.plot(xy[lo:hi + 1, 0], xy[lo:hi + 1, 1], color="#1f77b4", lw=3)
            axo.plot(*xy[a], "o", color="#2ca02c", ms=8)
            axo.plot(*xy[b], "s", color="#d62728", ms=8)
            axo.set_aspect("equal"); axo.grid(alpha=0.3)
            axo.set_title("in the parent route (%.0f m)" % cum[-1], fontsize=10)
            axo.legend(loc="best", fontsize=8)

            sub = xy[lo:hi + 1]
            c2, dirv2, off2 = line_fit(sub)
            ends = np.array([c2 + dirv2 * (sub - c2 @ np.eye(2)).dot(dirv2).min(),
                             c2 + dirv2 * (sub - c2 @ np.eye(2)).dot(dirv2).max()])
            t = (sub - c2) @ dirv2
            ends = np.array([c2 + dirv2 * t.min(), c2 + dirv2 * t.max()])
            ax.plot(ends[:, 0], ends[:, 1], color="#999999", lw=1, ls="--",
                    label="fitted line")
            ax.plot(sub[:, 0], sub[:, 1], ".-", color="#1f77b4", lw=1.5, ms=4,
                    label="%d waypoints" % len(sub))
            ax.annotate("", xy=xy[b], xytext=xy[a],
                        arrowprops=dict(arrowstyle="-|>", color="#1f77b4", lw=2))
            ax.plot(*xy[a], "o", color="#2ca02c", ms=10, label="start %s" % names[0])
            ax.plot(*xy[b], "s", color="#d62728", ms=10, label="end %s" % names[1])
            ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(loc="best", fontsize=8)
            ax.set_title("zoom: max offset %.3f m" % run["max_off"], fontsize=10)
            fig.suptitle("%s -> %s   %.1f m   heading %.1f deg   RMS %.3f m%s"
                         % (names[0], names[1], run["length"],
                            run["heading"] + (180.0 if reverse else 0.0),
                            run["rms"], "  (return)" if reverse else ""))
            fig.tight_layout()
            fig.savefig(os.path.join(out, "preview_%s.png" % tag), dpi=110)
            plt.close(fig)
        except Exception as e:
            print("  (preview.png 產生失敗: %s)" % e)

    with open(os.path.join(out, "README.md"), "w", encoding="utf-8") as f:
        f.write("# %s — 從 `%s` 切出的直線段\n\n" % (os.path.basename(out),
                                                      os.path.basename(src_plan)))
        f.write("由 `extract_straight.py` 自動切出，**沒有轉彎**。\n\n")
        f.write("| | |\n|---|---|\n")
        f.write("| 母路線里程 | %.1f – %.1f m |\n" % (run["m0"], run["m1"]))
        f.write("| 長度 | **%.1f m**，%d 個 waypoint |\n" % (run["length"], len(seg)))
        f.write("| 航向 | %.1f° |\n" % run["heading"])
        f.write("| 起點 | (%.2f, %.2f) |\n" % (seg[0][0], seg[0][1]))
        f.write("| 終點 | (%.2f, %.2f) |\n" % (seg[-1][0], seg[-1][1]))
        f.write("| 離擬合直線 | RMS **%.3f m**，最大 %.3f m |\n" % (run["rms"], run["max_off"]))
        f.write("| waypoint 間距 | 中位 %.3f m，最大 %.3f m |\n" % (np.median(sp), sp.max()))
        f.write("| 跳點 (>1.5 m) | **%d** |\n\n" % int((sp > 1.5).sum()))
        f.write("座標系與母路線相同（`aurora_map`），所以**沿用同一張 `.stcm` 地圖**，"
                "不需要重新示教。\n\n```bash\npython3 preflight.py --plan %s/plan_%s.csv\n"
                "python3 ros_move_follow_route.py --plan %s/plan_%s.csv\n```\n"
                % (os.path.basename(out), tag, os.path.basename(out), tag))
    return plan, len(seg), sp


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plan", required=True, help="母路線 plan_X_Y.csv")
    ap.add_argument("--out", help="輸出資料夾；不給就只列出不寫檔")
    ap.add_argument("--names", nargs=2, default=["S", "E"], metavar=("SRC", "DST"))
    ap.add_argument("--window", metavar="M0:M1",
                    help="只在這個里程區間裡找，例如 0:60")
    ap.add_argument("--tol-deg", type=float, default=12.0,
                    help="航向一致容差，度（預設 %(default)s）")
    ap.add_argument("--tol-off", type=float, default=0.40,
                    help="離擬合直線的最大垂距，公尺（預設 %(default)s）")
    ap.add_argument("--min-len", type=float, default=10.0,
                    help="最短長度，公尺（預設 %(default)s）")
    ap.add_argument("--pick", type=int, default=None,
                    help="選第幾段（--list 的編號）；預設選區間內最長的")
    ap.add_argument("--list", action="store_true", help="只列出所有直線段")
    ap.add_argument("--no-png", dest="png", action="store_false")
    ap.add_argument("--reverse", action="store_true",
                    help="一併產生回程（同 waypoint 反向、yaw+180°），"
                         "寫到同層的 routes_<DST>_<SRC>")
    args = ap.parse_args()

    rows, xy, cum = load(args.plan)
    print("母路線 %s：%.1f m，%d 個 waypoint" % (args.plan, cum[-1], len(xy)))
    runs = find_runs(xy, args.tol_deg, args.tol_off, args.min_len, cum)

    if args.window:
        m0, m1 = (float(v) for v in args.window.split(":"))
        runs = [r for r in runs if r["m0"] >= m0 - 1e-6 and r["m1"] <= m1 + 1e-6]
        print("里程區間 %.1f–%.1f m 內的直線段：" % (m0, m1))
    else:
        print("全線的直線段（航向 ±%.0f°，垂距 <= %.2f m，>= %.0f m）："
              % (args.tol_deg, args.tol_off, args.min_len))
    if not runs:
        sys.exit("找不到符合條件的直線段 —— 放寬 --tol-deg / --tol-off / --min-len 再試")
    for n, r in enumerate(runs):
        print("  [%d] 里程 %6.1f–%6.1f m  長 %6.1f m  航向 %+7.1f°  "
              "RMS %.3f  最大 %.3f  (idx %d..%d)"
              % (n, r["m0"], r["m1"], r["length"], r["heading"],
                 r["rms"], r["max_off"], r["lo"], r["hi"]))

    if args.list or not args.out:
        return
    run = runs[args.pick] if args.pick is not None else max(runs, key=lambda r: r["length"])
    print("\n選用 idx %d..%d（里程 %.1f–%.1f m）" % (run["lo"], run["hi"], run["m0"], run["m1"]))
    plan, n_wp, sp = write_route(rows, xy, cum, run, args.out, args.names,
                                 args.plan, png=args.png)
    print("寫出 %s" % args.out)
    print("  plan: %s  (%d 個 waypoint)" % (plan, n_wp))
    print("  間距 中位 %.3f m 最大 %.3f m，跳點(>1.5 m) %d"
          % (np.median(sp), sp.max(), int((sp > 1.5).sum())))

    if args.reverse:
        # 回程寫進**同一個資料夾**：field_test.sh 的行駛選單是從
        # $PLANS/plan_*.csv 自動長出來的，兩個方向放一起才能在同一次現場測試
        # （同一次載圖、同一次重定位、同一個 rosbag）裡來回跑。
        rev_names = [args.names[1], args.names[0]]
        plan_r, n_r, sp_r = write_route(rows, xy, cum, run, args.out, rev_names,
                                        args.plan, png=args.png, reverse=True)
        print("回程寫進同一個資料夾")
        print("  plan: %s  (%d 個 waypoint)" % (plan_r, n_r))


if __name__ == "__main__":
    main()
