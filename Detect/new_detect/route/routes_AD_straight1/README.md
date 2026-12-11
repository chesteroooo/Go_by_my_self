# routes_AD_straight1 — 從 `plan_A_D.csv` 切出的直線段

由 `extract_straight.py` 自動切出，**沒有轉彎**。

| | |
|---|---|
| 母路線里程 | 8.5 – 49.3 m |
| 長度 | **40.8 m**，77 個 waypoint |
| 航向 | -67.6° |
| 起點 | (7.13, -41.23) |
| 終點 | (-8.34, -3.50) |
| 離擬合直線 | RMS **0.120 m**，最大 0.290 m |
| waypoint 間距 | 中位 0.653 m，最大 0.848 m |
| 跳點 (>1.5 m) | **0** |

座標系與母路線相同（`aurora_map`），所以**沿用同一張 `.stcm` 地圖**，不需要重新示教。

```bash
python3 preflight.py --plan routes_AD_straight1/plan_E1_S1.csv
python3 ros_move_follow_route.py --plan routes_AD_straight1/plan_E1_S1.csv
```
