# 花創展場：第二個場地

花創展場和校園是**兩個互不相連的場地**。兩站、兩段路線：

| 公開站點（網站） | 車端實體站 | 路段 legId | 地圖 | plan |
|---|---|---|---|---|
| 大門 `MAIN_GATE` → 側門 `SIDE_GATE` | `HC_MAIN` → `HC_SIDE` | `HC_MAIN_SIDE` | `~/maps/HC_MAIN_SIDE.stcm` | `routes_HC_MAIN_SIDE/plan_MAIN_SIDE.csv` |
| 側門 `SIDE_GATE` → 大門 `MAIN_GATE` | `HC_SIDE` → `HC_MAIN` | `HC_SIDE_MAIN` | `~/maps/HC_SIDE_MAIN.stcm` | `routes_HC_SIDE_MAIN/plan_SIDE_MAIN.csv` |

路線圖版本是 `huachuang-two-stop-route-v1`，只有一條示意邊 `edge-main-gate-side-gate`
（大門 → 展場右側 → 側門）。網站與資料庫的部分是網站 repo 的 PR #75（`main` 的
`aebe7b3`），已同步到 staging，migration 已套用到 hosted staging。

## 程式碼已經準備好的部分

- bridge 認得這兩個 legId（`ros_bridge/protocol.py` 的 `ALLOWED_LEG_IDS`）。
- `legs.json` 已登錄兩段，但 `sha256` 是 `null`：bridge 會以 `MAP_NOT_REGISTERED`
  拒絕，直到現場錄圖並登錄為止。
- `calibration.huachuang.json`：兩段各自對應那一條示意邊（去程正向、回程反向）。
  agent 會依 leg 所屬的場地回報對應的路線圖版本（`agent/projection.py` 的
  `SiteProjectors`），所以花創的車會畫在花創的地圖上。
- `build_routes.py` 能處理 `HC_MAIN_SIDE` 這種三段式名稱（站名取最後兩段）。
- `scripts/register_leg.py`：錄好之後寫入 checksum，不必手改 `legs.json`。

## 還沒做、要依序完成的

### 1. ✅ 更新 vendored contract（2026-12-16 完成）

網站 PR #75 合併為 `main` 的 `aebe7b3` 之後，pin 已改成
`aebe7b39847ca9292d6191a0a3e6c381f20ee31f`（commit `2e94411`）：`vendor/` 重新複製
（新增 `route-graph.huachuang-v1.json` 與 `physical-route-manifest.huachuang.v1.json`），
`vendor/MANIFEST.sha256` 已更新，`verify_contract.py --remote` 通過，安全審查記錄在
`PINNED_CONTRACT.md`。

同一天也部署到車上：程式與 contract 已更新，HC 兩段已併入車上的 `legs.json`
（`sha256` 仍為 `null`），bridge／agent 已重啟。部署前的備份在車上
`~/Go_by_my_self/.deploy-backup-20261216-huachuang.tar`。

### 2. 現場錄圖與示教（每段一張圖，跟校園一樣）

每一段都從起站出發、單程開到終站，一段一張 `.stcm`：

```bash
# 在車上（Aurora SLAM 已在跑：gbm-aurora.service）
bash ~/Go_by_my_self/Detect/new_detect/aurora/aurora_map.sh reset        # 清掉板上地圖
#   → 用遙控面板從「大門」慢慢開到「側門」，沿展場右側那條路
bash ~/Go_by_my_self/Detect/new_detect/aurora/aurora_map.sh save ~/maps/HC_MAIN_SIDE.stcm
#   → 再 reset 一次，從「側門」開回「大門」
bash ~/Go_by_my_self/Detect/new_detect/aurora/aurora_map.sh save ~/maps/HC_SIDE_MAIN.stcm
```

開的時候要注意：

- **轉角不要開太急。** 自駕巡航 0.85 m/s 時最小轉彎半徑是 1.42 m（`ros_bridge/bridge.py`
  的說明），校園最急的轉角是 1.63 m。展場右側兩個直角轉角請畫大弧，半徑至少 1.6 m。
- 起點、終點就停在網站上那兩個站的實際位置，停一下再存。頭尾原地停留的部分
  `build_routes.py` 會自動修掉。
- 開放、自相似的環境（大片空地、重複的牆面）對視覺 SLAM 不友善。錄完先在現場
  `aurora_map.sh load` + `reloc` 試一次重定位，確認抓得到再走。

### 3. 抽出 plan 並登錄

```bash
cd ~/Go_by_my_self/Detect/new_detect/route
mkdir -p ~/kf
python3 extract_oneway.py ~/maps/HC_MAIN_SIDE.stcm --dump-kf ~/kf/HC_MAIN_SIDE_kf.csv
python3 extract_oneway.py ~/maps/HC_SIDE_MAIN.stcm --dump-kf ~/kf/HC_SIDE_MAIN_kf.csv
python3 build_routes.py --kf-dir ~/kf HC_MAIN_SIDE HC_SIDE_MAIN     # 產生 routes_HC_*/plan_*.csv 並驗證

cd ~/Go_by_my_self/robot_integration
python3 scripts/register_leg.py --dry-run HC_MAIN_SIDE HC_SIDE_MAIN   # 先看數字
python3 scripts/register_leg.py HC_MAIN_SIDE HC_SIDE_MAIN             # 寫入 legs.json（含 .orig）
sudo systemctl restart gbm-bridge gbm-agent
```

`build_routes.py` 的驗證（waypoint 間距、前視塌陷、離線模擬）沒過就不要登錄。

### 4. 安全開關（刻意保留給人決定）

登錄之後車端已經「認得」這兩段，但實車仍然不會動，因為：

- 資料庫 `physical_route_legs` 的 `HC_MAIN_SIDE`／`HC_SIDE_MAIN` 尚未簽核（站點對應、
  allowed segments、簽核人）；
- 車輛的 `route_validation_enabled = false`；
- `physical-route-manifest.huachuang.v1.json` 的 `capabilityEnabled = false`。

這三道要在確認現場有人、有實體急停、先空載驗證之後才打開 —— 跟校園一樣，不因為
是測試場地就跳過。
