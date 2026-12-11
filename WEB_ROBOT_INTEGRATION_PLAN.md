# 網站 ↔ 自走車 整合計畫書

**版本** v1（規劃版，尚未實作）　**日期** 2026-08-27
**對象** 機器人端（本 repo）與網站端（`ericchen2023/go-by-myself-website`）雙方
**目標** 網站能（1）在地圖上看到車子的即時位置、（2）從網頁下指令讓車子跑指定路線

> 本文件所有「實測」數字都是 2026-08-27 當天在 Jetson（`wheeltec@10.0.11.2`）與網站 repo
> （`git clone` 後靜態閱讀）上量到的，指令與原始輸出附在 §12。沒有量到的一律標成「未知／待確認」，
> 不用推測填空。

---

## 0. 一頁結論

| 問題 | 結論 |
|---|---|
| 現有資源夠不夠？ | **夠**。網站端已定義好完整的機器人契約（command / event / telemetry / faults 四個 HTTP 端點＋JSON Schema），車端已有位姿、路線、循跡、進度計算與網頁儀表板。缺的是**中間那一層 agent**，不是缺基礎建設。 |
| 建議架構 | **車端主動外連（outbound-only）的 Python agent**：向雲端 control plane 輪詢指令、回報事件、推送遙測。**不要**讓瀏覽器直連 rosbridge。 |
| 地圖怎麼串 | 三層座標轉換：`Aurora 單段地圖座標` →（`routes_site/transforms.yaml`）→ `整合座標` →（新增校正檔 `site_edges.yaml`）→ 網站示意圖的 `segmentId + progress`。**前兩層已經做完並驗證過**，只缺第三層校正檔。 |
| 最大阻塞 | **Jetson 現在完全沒有外網**（實測 DNS 失敗、預設路由是死路）。這是唯一會讓整個方案卡死的項目，必須先解決。 |
| 最快能看到東西的路徑 | Phase 0（區網唯讀地圖）**約 1 天**就能在手機瀏覽器上看到車子跑；完整雲端版 Phase 1–3 約 **12–18 人日**。 |
| 不建議做的事 | 不要為了趕進度讓瀏覽器直接發 `/cmd_vel`；不要把 Jetson 開 port 到公網；不要在置物艙硬體到位前宣稱「投遞完成」。 |

---

## 1. 現況盤點（實測）

### 1.1 網站端 —— 契約已經齊全，而且比想像中完整

`go-by-myself-website` 不是一個等著被接的空殼，它已經把**機器人這一側的介面定死了**：

**四個 HTTP 端點**（`supabase/functions/robot-api/index.ts`，Supabase Edge Function）

| 方法 | 路徑 | 用途 |
|---|---|---|
| GET | `/api/v1/robot/commands?vehicleId=&after=` | 取待執行指令（狀態 `queued`/`accepted`，最多 20 筆，依 `issued_at` 排序） |
| POST | `/api/v1/robot/commands/{commandId}/events` | 回報 `accepted` / `rejected` / `completed` / `failed` |
| POST | `/api/v1/robot/telemetry` | 推送位姿／電量／品質 |
| POST | `/api/v1/robot/faults` | 回報故障 |

**認證**：HTTP header `authorization: Bearer <ROBOT_GATEWAY_TOKEN>` ＋ `x-robot-client-id: <clientId>`。
Edge function 用 constant-time 比對，並由 `ROBOT_<CLIENTID>_VEHICLE_ID` 環境變數決定這個 client 能操作哪一台車，
`vehicleId` 對不上直接 403。**全部都是車端主動連出去，雲端不需要連進車裡。**

**三份 JSON Schema**（`contracts/`，`additionalProperties: false`，欄位動不了）

- `delivery-command.schema.json`：`schemaVersion=1`, `commandId`, `correlationId`, `idempotencyKey`,
  `vehicleId`, `deliveryId`, `type ∈ {DISPATCH, OPEN_COMPARTMENT, CANCEL, RETURN_TO_BASE}`,
  `issuedAt`, `expiresAt`, `expectedVehicleState`, `payload`
- `command-event.schema.json`：`event ∈ {accepted, rejected, completed, failed}`, `sourceSequence`,
  `errorCode`, `evidence`
- `telemetry.schema.json`：`bootId`, `sequence`, `messageId`, `observedAt`,
  `pose{frameId, x, y, heading}`, `speed`, `battery(0–100)`, `quality ∈ {valid, degraded, invalid}`

**參考 gateway**（`gateway/`，Node ESM）已經實作：schema/版本/過期/車輛比對、持久化 command ledger、
重開機 fail-closed、accepted 與 completed 分離。**但它的 `config.js` 寫死了兩道閘**：
`GATEWAY_HARDWARE_ADAPTER !== 'simulator'` 直接 throw、`GATEWAY_DEPLOY_ENV === 'production'` 直接 throw。
也就是說**實機 adapter 必須由網站端解鎖**，這是他們刻意設計的安全閘門（見 `gateway/README.md`、
`docs/ROBOT_QUESTIONNAIRE.md`），不是 bug，我們不要繞過。

**地圖是示意圖不是地理圖**（`src/map/route-graph.js`）：11 個節點、10 條邊的 SVG 圖，
四個公開站點 `LIBRARY 圖資中心`／`HSS2 人社二館`／`HSS1 人社一館`／`ADMIN 行政大樓`，
其餘是轉折點且**不得顯示成站點**。`CLAUDE.md` 與 `DESIGN.md` 明文規定：
**車輛位置只能由 `segmentId + progress` 計算，不得直接內插 x/y 座標**（會在轉彎處抄近路），
而且不得在畫面上重複標出座標。

### 1.2 機器人端 —— 位置與路線這一半已經做完了

| 現有資源 | 檔案 | 對本案的意義 |
|---|---|---|
| 視覺 SLAM 位姿 | Aurora S → `/slamware_ros_sdk_server_node/robot_pose`（~15 Hz） | telemetry 的 `pose` 來源 |
| SLAM 狀態 | `.../system_status`、`.../relocalization_status` | telemetry 的 `quality` 來源 |
| 八段示教路線 | `Detect/new_detect/route/routes_*/plan_*.csv` | 車子能自己走的實體路線 |
| 跨段整合座標 | `routes_site/transforms.yaml`（每段 rot/tx/ty ＋配準殘差） | 把八個獨立座標系接成一張圖，**這是地圖串接的關鍵** |
| 循跡控制器 | `route/ros_move_follow_route.py`（pure pursuit） | DISPATCH 的執行器 |
| 出發前檢查 | `route/preflight.py` | 判斷「能不能接受這道 DISPATCH」 |
| 重定位等待 | `aurora/reloc_wait.py` | 換圖後確認真的定位上了 |
| 地圖載入 | `aurora/aurora_map.sh load` | 換段必經（實測 60–80 秒） |
| **即時狀態計算** | `route/route_monitor.py` 的 `build_state()` | **已經算好** lateral（橫向誤差）、progress（沿線里程）、on_route、SLAM 狀態、最近站點、v/w，並用 `GET /state` 吐 JSON |
| 電池電壓 | `/PowerVoltage`（`std_msgs/Float32`，單位伏特，`turn_on_wheeltec_robot`） | telemetry 的 `battery` 來源（需換算成 %） |
| 一鍵流程 | `autopilot_test.sh` | 已經把「選路線→開底盤→開 SLAM→載圖→等重定位→preflight→跑」串成一條，是 DISPATCH 的腳本雛型 |

**`route_monitor.py` 幾乎就是 telemetry provider 的原型**：它訂閱的 topic、算出來的欄位、
輸出的 JSON，跟網站要的 telemetry 高度重疊。新的 agent 應該**沿用它的 `nearest_on_polyline()`
與 `build_state()`**，不要重寫一份會漂移的實作。

### 1.3 現場環境（2026-08-27 實測）

| 項目 | 實測值 | 影響 |
|---|---|---|
| SSH | `wheeltec@10.0.11.2` 金鑰登入正常，開機 6 天 | 開發沒問題 |
| Ping | 0% 掉包，但 RTT 90–644 ms、抖動大（走 USB RNDIS） | 開發可接受；不要拿這條當營運鏈路 |
| Python | 3.8.10、numpy 1.17.4、requests 2.22.0、PyYAML 有 | **agent 用 Python 寫沒問題**；注意 3.8 沒有 `match`、`X \| Y` 型別語法 |
| Node.js | **未安裝** | 參考 gateway（Node ESM）**不能直接跑**；要嘛裝 Node 22+（ARM64），要嘛用 Python 重寫（建議後者） |
| rosbridge_suite | **未安裝**（只有 `async_web_server_cpp`） | 瀏覽器直連 ROS 這條路要先 `apt install`；本計畫不建議走 |
| 記憶體 | 3425 MB 總量，可用 1923 MB | agent 必須輕量（目標 < 80 MB RSS） |
| 磁碟 | `/` 116 G，已用 86 G，剩 25 G | 夠，但 `.stcm` 很吃空間（單張 65–661 MB） |
| **外網** | **完全不通**：DNS 解析失敗、`ping 8.8.8.8` 100% 掉包、`curl https://github.com` DNS 失敗 | **這是頭號阻塞項**，詳見下 |
| roscore | 目前沒在跑 | 正常，要跑再開 |
| 車上 repo | `~/Go_by_my_self` 存在但**不是 git repo**（用複製的） | 部署方式要決定（見 §9） |

**外網不通的根因（實測）**：Jetson 有兩條預設路由 ——
`default via 10.0.11.254 dev usb0 metric 20100` 與 `default via 192.168.0.1 dev wlan0 metric 20600`。
usb0 那條 metric 較低會搶贏，但 `10.0.11.254` 這個閘道不存在 → 所有外網流量掉進黑洞。
而且 wlan0 雖然顯示 activated（192.168.0.100），**連自己的閘道 192.168.0.1 都 ping 不到**
（`+2 errors`），代表那個 AP 已經不在了 —— 與 `JETSON_STRUCTURE.md:184` 記載的
「WiFi router dead；先前是用手機熱點 `gugu` 解決」一致。

---

## 2. 落差分析（Gap）

| # | 落差 | 嚴重度 | 說明 |
|---|---|---|---|
| G1 | **Jetson 沒有外網** | ★★★ 阻塞 | 沒有上行鏈路，雲端方案完全無法運作 |
| G2 | **沒有人把 pose 換算成 `segmentId + progress`** | ★★★ 核心 | 網站 DB 有 `delivery_progress_current` 表（含 `segment_id`/`progress`/`position_quality`），但**全 repo 沒有任何一行程式寫入它**。這層投影是本案最主要的新開發 |
| G3 | **telemetry schema 塞不下路線進度** | ★★★ 需協調 | schema 是 `additionalProperties:false`，只能送 `pose.x/y/heading`。要嘛擴充契約，要嘛在雲端重算（雲端沒有路線折線資料）。建議擴充，見 §4.4 |
| G4 | **A/B/C/D 到底是哪四個地點沒有文件** | ★★★ 待確認 | repo 裡完全沒寫 A/B/C/D 的實體位置，網站那邊是 圖資／人社二／人社一／行政。對應關係**必須由使用者確認**，對錯了車就開去別的地方 |
| G5 | **六組站點配對只教了四組** | ★★☆ | 已有 A↔B、B↔C、C↔D、A↔D；**缺 A↔C 與 B↔D**。網站的最短路徑會產生這兩種需求，車端只能用「A→B→C」兩段接力（中間要換圖＋重定位，多花 2–5 分鐘），或另外去示教兩段 |
| G6 | **換段就要換地圖座標系** | ★★☆ | 每張 `.stcm` 各自獨立，跑完一段要載下一張圖（60–80 秒）＋重定位（最長 180 秒）。**DISPATCH 不可能是「幾秒內完成」的指令**，agent 的執行模型要為此設計 |
| G7 | **沒有置物艙硬體** | ★★☆ | 網站有 `OPEN_COMPARTMENT` 指令與「取件碼→開艙」的完整流程，車上目前沒有艙門／鎖／感測器。只能先回 `rejected`，或改成「人工確認」流程 |
| G8 | **e-stop 只有實體鍵盤** | ★★☆ 安全 | `ros_move_follow_route.py` 的緊急停止是 SPACE 鍵。遠端下指令的車必須有**遠端／自動**的停止路徑（`CANCEL` 指令、失聯自停、心跳逾時自停） |
| G9 | **電壓→電量沒有校正曲線** | ★☆☆ | telemetry 的 `battery` 是必填 0–100，車上只有伏特數。需要電池規格與放電曲線 |
| G10 | **網站端的 production gate 是關的** | ★★☆ 需協調 | `gateway/config.js` 對非 simulator adapter 直接 throw；`docs/IMPLEMENTATION_STATUS.md` 明列 Supervised Robot Integration = NO-GO。要走完 `ROBOT_QUESTIONNAIRE.md` 30 題才會開（本文件 §13 已先答完 24 題） |
| G11 | 車上 repo 不是 git、Node 未裝、rosbridge 未裝 | ★☆☆ | 純施工項目 |

---

## 3. 架構選項比較

### 選項 A：雲端 control plane ＋ 車端外連 agent（**建議**）

```
瀏覽器 ──HTTPS──▶ Supabase（DB + Edge Function + Realtime）
   ▲                        ▲   │
   │ Realtime Broadcast     │   │ 車端主動輪詢／推送（全部 outbound）
   │（只送 segmentId+progress）  │   ▼
   └────────────────────  gbm_agent.py（Jetson）
                                 │ rospy
                                 ▼
                    roscore ─ Aurora SLAM ─ follow_route ─ 底盤
```

- **優點**：完全不需要對外開 port、不需要固定 IP、不需要 VPN；車子換 4G/5G/Wi-Fi 都能用；
  網站已經照這個模型設計好了（照抄即可）；權限、稽核、冪等、RLS 都是現成的。
- **缺點**：延遲取決於輪詢間隔（預設 2 秒）；需要外網；需要 Supabase 專案。
- **延遲實測預期**：指令下達 → 車端收到，約 0–2 秒（可調到 1 秒）；遙測 1–2 Hz。
  對「派車、取消、回基地」這種等級的指令**完全足夠**。

### 選項 B：瀏覽器經 rosbridge 直連 ROS

- **優點**：延遲最低，可以做即時搖桿。
- **缺點**：`rosbridge_suite` 沒裝；websocket 要從公網連進車裡 → 得開 port 或架 VPN；
  **rosbridge 預設沒有認證**，等於把 `/cmd_vel` 開放給任何連得上的人；
  跟網站既有的 intent/RLS/稽核架構完全不相容（等於另開一套後門）。
- **判定**：**不採用**為主要路徑。只在「現場工程師遙控」這個場景，於區網內臨時使用
  （而且現成的 `ros_teleop_panel.py --web`（:8765）已經能做這件事，不需要 rosbridge）。

### 選項 C：區網面板 ＋ 反向隧道（Tailscale / Cloudflare Tunnel）

- **優點**：**今天就能動**。`route_monitor.py --web`（:8770）已經是完整的即時地圖網頁，
  掛個 Tailscale 就能遠端看。
- **缺點**：那是唯讀的工程師儀表板，不是給收送件使用者的產品；沒有帳號、沒有訂單概念。
- **判定**：當作 **Phase 0 的過渡與備援**，不是最終架構。

**結論：主線走 A，Phase 0 先用 C 拿到即時回饋，B 只留作現場遙控。**

---

## 4. 地圖串接設計（本案技術核心）

### 4.1 三層座標

```
① Aurora 單段地圖座標                 ② 整合座標（= routes_A_D 的座標系）        ③ 網站示意圖
   /robot_pose (x,y,yaw)                pass_spine.csv / stations.yaml            segmentId + progress
   每張 .stcm 各自獨立                    A(0,0) B(109.8,-1.0)                      edge-trunk-north 等 10 條邊
        │                                 C(226.6,44.4) D(329.0,112.8)                     ▲
        │  transforms.yaml                        │                                        │
        │  （已完成、已驗證）                       │  site_edges.yaml                        │
        └────── rot_deg / tx / ty ────────▶       └────── 新增校正檔（本案要做）──────────────┘
           殘差中位 0.34–1.20 m                        里程 → 邊 + 邊內比例
```

**①→② 已經做完**：`merge_site_map.py` 產出的 `transforms.yaml` 內含每段的 `rot_deg/tx/ty`
與配準殘差（A_B 0.34 m、B_C 0.82 m、C_D 1.20 m、A_D 0）。`route_monitor.py` 的
`load_site_transform()` 已經在用它。**這層直接沿用，不要重做。**

**②→③ 是新開發**。不能用「等比例把整段路線攤到示意圖的邊上」——
因為示意圖的邊長是排版用的 SVG 像素，跟實體公尺完全沒有比例關係
（例如 `edge-admin` 是 185 px，實體可能是 60 m 也可能是 200 m）。

### 4.2 校正檔設計：`route/site_edges.yaml`

對每一段實體路線，記下**網站示意圖的節點落在這段路線的第幾公尺**：

```yaml
# 由 site_edges_mark.py 產生 —— 車子跑一趟，人在節點處按一次鍵記錄里程
version: site-edges-v1
route_graph_version: ndhu-four-stop-route-v4   # 必須與網站 ROUTE_GRAPH_VERSION 一致
legs:
  A_B:                       # 實體路線 plan_A_B.csv，總長 164.7 m
    from_node: LIBRARY       # ← 待 §4.5 確認
    to_node: HSS2
    node_marks:              # 沿線里程 (m) → 示意圖節點
      - {s: 0.0,   node: LIBRARY}
      - {s: 62.4,  node: TRUNK_NORTH}
      - {s: 118.9, node: TRUNK_HSS}
      - {s: 141.2, node: HSS_JUNCTION}
      - {s: 152.0, node: HSS2_TURN}
      - {s: 164.7, node: HSS2}
```

**投影演算法**（車端執行，約 40 行）：

1. 用 `nearest_on_polyline(plan, plan_cum, x, y)` 取得 `(lateral, s, idx)` —— **`route_monitor.py` 已經有這個函式**
2. 在 `node_marks` 中找到 `s` 落在哪兩個相鄰節點之間 → 得到 `from_node`/`to_node`
3. 由 `ROUTE_EDGES` 反查 `edgeId`，並判斷行進方向與該邊的 canonical 方向是否同向
4. `local = (s - s_from) / (s_to - s_from)`；`progress = local if forward else 1 - local`
5. 輸出 `{segmentId, progress}`，`progress` 夾在 [0,1]

這與網站 `route-graph.js` 的 `positionAlongRoute()` 語意完全一致（含反向邊 `1 - local` 的處理），
所以畫出來的車子位置會落在正確的邊上、正確的比例。

**校正工具 `site_edges_mark.py`**：跑一趟路線，操作者在每個示意圖節點的實體位置按一次 Enter，
工具記下當下的 `s` 並寫進 YAML。八段各跑一次即可，**可以跟既有的路線測試一起做，不用額外出隊**。
精度只要 ±2 m，因為它只影響「車子畫在示意圖的哪個位置」，不影響實際行駛。

### 4.3 位置品質（quality / position_quality）判定規則

**修正（2026-08-27 查證）**：網站其實有**兩套**詞彙，不是一套 ——
telemetry 契約的 `quality` 是 `valid | degraded | invalid`，但資料庫
`delivery_progress_current.position_quality` 的 enum 是 `valid | pending | off_route`，
而且 `safe_delivery_projection()` **只有在 `position_quality = 'valid'` 時才會把座標吐給瀏覽器**。
所以「degraded 時畫車但標示不準」目前的 SQL 做不到 —— 兩套詞彙的對應必須雙方談定
（見 `WEB_INTEGRATION_FOR_WEBSITE.md` 的 W7）。車端判定建議：

| 條件 | quality | 網站行為 |
|---|---|---|
| SLAM `TRACKING` 且 `lateral ≤ 1.5 m` 且位姿 age < 1.0 s | `valid` | 正常畫車 |
| `RELOC` 中、或 `1.5 m < lateral ≤ 3.0 m`、或位姿 age 1.0–3.0 s | `degraded` | 畫車但標示「位置可能不準」 |
| `LOST`、位姿逾時 > 3.0 s、`lateral > 3.0 m`、或不在任何已知路段上 | `invalid` | **不畫車**，顯示最後可信位置＋時間 |

門檻直接沿用車端既有常數（`route_monitor.py` 的 `ON_ROUTE_M=1.5`、`POSE_STALE_S=1.0`；
`ros_move_follow_route.py` 的 `MAX_LATERAL=3.0`、`POSE_TIMEOUT=1.5`），
**兩邊用同一組數字，避免「網站說在路上、車子說偏離」的矛盾**。

### 4.4 需要與網站端協調的契約擴充（G3）

`telemetry.schema.json` 是 `additionalProperties: false`，沒地方放路線進度。三個選項：

| 方案 | 做法 | 評價 |
|---|---|---|
| **T1（建議）** | 契約升到 `schemaVersion: 2`，telemetry 新增選填物件 `route: {legId, sMeters, segmentId, progress, lateral}` | 語意乾淨、雲端不用算幾何、可回溯稽核。需網站端改 schema＋Edge Function＋一個 `delivery_progress_current` 的 upsert |
| T2 | 把 `segmentId`/`progress` 硬塞進 `pose.frameId` 字串（如 `"edge-hss2@0.42"`） | 不用改契約，但是把兩件事塞一個欄位，之後一定會後悔。**不建議** |
| T3 | 只送 x/y，雲端存一份路線折線再重算 | 幾何邏輯散在兩邊、要維護兩份路線資料、DB 做幾何運算很貴。**不建議** |

**T1 需要網站端做的最小改動**（可以直接把這段交給網站作者）：

1. `contracts/telemetry.schema.json` 加 `route` 物件（選填，維持向下相容）
2. `supabase/functions/robot-api/index.ts` 的 telemetry 分支：收到 `route` 時，
   對 `delivery_progress_current` 做 upsert（`segment_id`, `progress`, `position_quality`,
   `connectivity`, `observed_at`, `version+1`），並發 Realtime Broadcast
3. 新增 migration：`vehicle_state_current` 加 `segment_id`/`progress`（或另開 `vehicle_route_current` 表）

**若網站端暫時不想動契約**：Phase 1 可以先只送 `pose`，網站顯示「車輛在線／電量／最後更新時間」，
地圖上的車子先不畫。這樣兩邊可以平行推進，不互相卡住。

### 4.5 站點對應（G4，**必須先確認**）

| 車端 | 網站 code | 網站名稱 | 狀態 |
|---|---|---|---|
| A | ? | ? | **待確認** |
| B | ? | ? | **待確認** |
| C | ? | ? | **待確認** |
| D | ? | ? | **待確認** |

已知的側面線索：實體里程 A→B 164.7 m、B→C 129.2 m、C→D 151.8 m、A→D 432.7 m（一次開完），
且 A→B→C→D 三段合計 445.7 m 與整段 432.7 m 差 3%。也就是**四站大致排在一條線上、
A 和 D 是兩端**。網站示意圖則是 LIBRARY 在北端、ADMIN 在南端、HSS1/HSS2 掛在中間分支上。
這暗示 `A=LIBRARY, D=ADMIN`，中間兩站對應 HSS2/HSS1 —— 但**這只是推測，不能當事實用**，
請使用者直接確認四個字母各是哪一棟。

### 4.6 順帶說明：網站顯示的是示意圖，不是真實地圖

`DESIGN.md` 明確規定路線圖只顯示四個中文站名、不畫建築／河流／道路紋理、
不顯示 P 或內部節點代號、不重複標出座標。所以：

- **給使用者看的**：示意圖 ＋ 珊瑚橘車輛 ＋ 深綠已行駛／黃綠待行駛
- **給工程師／營運看的**：另開一個 operator console，顯示 `routes_site/` 的真實座標地圖
  （直接沿用 `route_monitor.py --web`，或把它的 `/state` 接到一個內部頁面）

兩者資料源相同、用途分離。不要為了讓使用者看到「真實地圖」而違反網站的設計規範。

---

## 5. 指令下行設計（網頁怎麼操控車子）

### 5.1 完整鏈路

```
使用者按下「派車」
  └▶ 瀏覽器只送 intent：{schemaVersion, intent:"REQUEST_DISPATCH", expectedVersion, idempotencyKey, deliveryId}
       └▶ Postgres RPC execute_delivery_intent()：單一交易內驗證 sender／版本／前置條件／車輛預約／
          寫 history／寫 outbox／寫稽核／冪等 → 建立 vehicle_commands 一列 (status=queued)
            └▶ 車端 agent 每 2 秒 GET /api/v1/robot/commands
                 └▶ 驗 schema／版本／expiresAt／vehicleId／查 ledger 是否處理過
                      ├▶ 立刻 POST event: accepted
                      └▶ 交給執行緒執行（可能跑好幾分鐘）
                           └▶ 結束後 POST event: completed / failed（附 evidence）
```

**注意瀏覽器永遠不送目標狀態**（ADR-002），也不直接碰 `/cmd_vel`。這一層是網站作者刻意設計的
安全邊界，我們照著用就好。

### 5.2 車端狀態機

```
idle ──DISPATCH──▶ preparing ──▶ localizing ──▶ moving_to_pickup ──▶ at_pickup
                     │              │                │
                     └─ 失敗 ───────┴────────────────┴──▶ fault ──▶（人工介入）
at_pickup ──▶ moving_to_dropoff ──▶ arrived_dropoff ──▶（等取件）──▶ idle
任一狀態 ──CANCEL──▶ safe_stopping ──▶ safe_stopped
任一狀態 ──RETURN_TO_BASE──▶ returning_to_base ──▶ idle
```

`expectedVehicleState` 對不上就回 `rejected` + `VEHICLE_STATE_MISMATCH`（與參考 simulator 一致）。

### 5.3 四種指令的具體行為

| 指令 | 車端動作 | `accepted` 條件 | `completed` 條件 | 典型耗時 | 失敗碼 |
|---|---|---|---|---|---|
| **DISPATCH** | 1. 由 payload 的 pickup/dropoff 解出 leg 序列<br>2. `aurora_map.sh load <leg>.stcm`<br>3. `reloc_wait.py --timeout 180`<br>4. `preflight.py --plan`<br>5. 啟動 `ros_move_follow_route.py`<br>6. 到點停車 | 指令合法＋車在 `idle`＋leg 存在＋地圖檔存在 | 位姿進入終點 `GOAL_TOL=0.3 m` 內且速度歸零 | **3–8 分鐘／段**（載圖 60–80 s＋重定位 0–180 s＋行駛 165 m@0.6 m/s≈275 s） | `MAP_NOT_FOUND` / `RELOC_TIMEOUT` / `PREFLIGHT_FAILED` / `POSE_LOST` / `OFF_ROUTE` |
| **CANCEL** | 發零速 `/cmd_vel`、SIGTERM 循跡節點、狀態轉 `safe_stopped` | 一律接受 | 車速歸零並確認節點已退出 | < 2 秒 | `STOP_UNCONFIRMED` |
| **RETURN_TO_BASE** | 同 DISPATCH，但目的地固定為基地站 | 車在 `idle`/`safe_stopped` | 同 DISPATCH | 同 DISPATCH | 同上 |
| **OPEN_COMPARTMENT** | **目前無硬體** | — | — | — | 一律回 `rejected` + `COMPARTMENT_UNAVAILABLE`（見 G7） |

**關鍵設計：不要學參考 gateway 在輪詢迴圈裡 `await hardware.execute()`。**
參考版的 `worker.js` 是同步等執行完才繼續輪詢 —— 對 simulator（毫秒級）沒問題，
對我們 3–8 分鐘的 DISPATCH 會**整整幾分鐘不收指令、也就收不到 CANCEL**，這是安全問題。
Python agent 必須：主執行緒只負責輪詢與遙測，指令丟給 worker thread，`CANCEL` 走獨立快速路徑。

### 5.4 多段接力與缺線問題（G5、G6）

網站的最短路徑可能要求「人社二館 → 行政大樓」，若對應到車端是 B→D，而 B_D 這段**沒有示教過**。
處理方式（擇一，建議 1）：

1. **agent 內建 leg 圖搜尋**：用現有的四組雙向段組合出 B→C→D，中間在 C 站換圖＋重定位。
   代價是每個轉接點多 2–5 分鐘、且重定位失敗風險加倍。現成的 `route/route_graph.py` 有圖搜尋
   雛型可以參考（雖然它是為舊的多-pass 圖寫的）。
2. **補示教 A_C、B_D 兩段**（雙向共四段）：出隊各跑一趟建圖＋`build_routes.py` 抽路線。
   一次投入換來永久的單段直達，**若最終要營運，這才是正解**。
3. **限制網站只開放已教過的配對**：最省事但等於砍掉一半的收送件組合。

**Phase 1/2 先用方案 1 跑通流程，Phase 3 出隊補方案 2。**

### 5.5 安全設計（G8）

| 機制 | 觸發 | 動作 | 現況 |
|---|---|---|---|
| 遠端停止 | 網站送 `CANCEL` | 零速＋殺循跡節點 | **要新增**（agent 實作） |
| 心跳逾時自停 | agent 連續 N 秒（建議 30 s）連不上 control plane | 主動停車、進 `safe_stopped`、恢復連線後回報 | **要新增**（網站 questionnaire 第 21 題就是問這個） |
| 位姿逾時自停 | `POSE_TIMEOUT=1.5 s` 沒有新位姿 | 停車 | **已有**（`ros_move_follow_route.py`） |
| 偏離路線自停 | `lateral > 3.0 m` 持續 1.0 s | 停車 | **已有** |
| 實體 e-stop | 車上按鈕／SPACE 鍵 | 停車 | **已有**（但只在有鍵盤時） |
| 現場人員隨車 | 全程 | 人工介入 | **營運規定**，不是程式 |

**在置物艙、遠端 e-stop 與實地演練完成前，一律要求現場人員隨車。**
這也是網站端 `IMPLEMENTATION_STATUS.md` 把 Supervised Robot Integration 標成 NO-GO 的原因。

---

## 6. 遙測上行設計

### 6.1 欄位對應表

| telemetry 欄位 | 來源 | 換算 |
|---|---|---|
| `schemaVersion` | 固定 | `1`（或協調後的 `2`） |
| `vehicleId` | 設定檔 | 由網站／DB 配發的 UUID |
| `bootId` | agent 啟動時 `uuid4()` | 每次啟動換新（questionnaire 第 24 題） |
| `sequence` | 記憶體計數器 | 每則 +1，重開歸零（靠 `bootId` 區分） |
| `messageId` | `uuid4()` | DB 有 unique 約束，重送會被 23505 吸收＝天然冪等 |
| `observedAt` | `PoseStamped.header.stamp` | → ISO 8601 UTC |
| `pose.frameId` | 固定字串 | 建議 `"site-v1"`（已換算成整合座標）；若送單段座標則 `"aurora_map:A_B"` |
| `pose.x` / `pose.y` | `/robot_pose` → `transforms.yaml` 換算 | 公尺 |
| `pose.heading` | 四元數 → yaw → 度 | `-180..180`（schema 允許 `-360..360`） |
| `speed` | `/odom` 的 `twist.linear.x`（優先）或 `/cmd_vel` | **取絕對值**（schema 要求 ≥ 0） |
| `battery` | `/PowerVoltage`（伏特） | **需要電壓→% 曲線，見 G9**。校正前先送保守線性值並在 `evidence` 標注未校正 |
| `quality` | SLAM 狀態 ＋ lateral ＋ age | 依 §4.3 的表 |
| `route`（擴充） | `nearest_on_polyline()` ＋ `site_edges.yaml` | `{legId, sMeters, segmentId, progress, lateral}` |

### 6.2 頻率與流量

- 建議 **1 Hz**（移動中）／ **0.2 Hz**（靜止中）。
- 單則 JSON 約 350 bytes → 1 Hz ≈ 1.26 MB/小時，4G/5G 完全無壓力。
- 網站 DB 的 `vehicle_telemetry` 有 `delete_after = now() + 7 days`，保留 7 天，不會爆。
- **離線緩衝**：斷線時把遙測寫進本地環形佇列（建議上限 3600 則＝1 小時），
  恢復後補送（`messageId` 冪等保證不會重複計入）。questionnaire 第 23 題問的就是這個。

---

## 7. 要新增的程式（檔案清單）

全部放在新資料夾 `Detect/new_detect/web/`，**不動既有檔案**（既有節點都是獨立可跑的，
維持這個性質）：

| 檔案 | 職責 | 估計行數 | 相依 |
|---|---|---|---|
| `gbm_agent.py` | 主程式：輪詢指令、回報事件、推送遙測、心跳、離線緩衝、systemd 友善 | ~450 | `requests`, `rospy` |
| `agent_config.py` | 讀 `/etc/gbm-agent.env`（token、vehicleId、URL、輪詢間隔） | ~60 | — |
| `command_ledger.py` | 持久化已處理的 `commandId`（SQLite 或 JSON+fsync），重開機 fail-closed | ~90 | `sqlite3` |
| `telemetry_source.py` | 訂閱 ROS topic，組出 telemetry 物件（**沿用 `route_monitor.build_state`**） | ~200 | `rospy`, `numpy` |
| `site_projection.py` | ②→③ 投影：里程 → `segmentId + progress` | ~120 | `numpy`, `yaml` |
| `leg_planner.py` | 站點對 → leg 序列（含 A↔C / B↔D 接力） | ~130 | `yaml` |
| `mission_runner.py` | DISPATCH 執行器：載圖→重定位→preflight→循跡→到點；可被 CANCEL 中斷 | ~280 | `subprocess`, `rospy` |
| `site_edges_mark.py` | 校正工具：跑一趟路線，人工標記節點里程 → `site_edges.yaml` | ~150 | `rospy` |
| `route/site_edges.yaml` | 校正資料（八段） | 資料 | — |
| `gbm-agent.service` | systemd unit（`Restart=always`、`After=network-online.target`） | ~25 | — |
| `README.md` | 部署與操作說明 | 文件 | — |

**合計約 1500 行 Python ＋ 一份校正資料。** 全部是新檔案，對既有自駕流程零侵入。

### 網站端要做的（交給網站作者）

| 項目 | 檔案 | 說明 |
|---|---|---|
| telemetry 契約擴充 | `contracts/telemetry.schema.json` | 加選填 `route` 物件（§4.4 T1） |
| Edge Function | `supabase/functions/robot-api/index.ts` | telemetry 分支 upsert `delivery_progress_current` ＋ 發 Broadcast |
| Migration | `supabase/migrations/…` | `vehicle_state_current` 加路線欄位 |
| 解鎖實機 adapter | `gateway/src/config.js` | 目前對非 simulator 直接 throw；需在 questionnaire 完成後開 |
| 站點對應 | `src/map/route-graph.js` | 確認 A/B/C/D ↔ 四站 code（可能不用改碼，只要對照表） |

---

## 8. 技術可行性與便利性評估

| 面向 | 評分 | 依據 |
|---|---|---|
| **契約完整度** | ★★★★★ | 網站端已經把 schema、端點、認證、冪等、狀態語意全部定死，車端不需要設計協定，照實作即可 |
| **位置資料成熟度** | ★★★★☆ | 位姿、路線、進度、橫向誤差、SLAM 狀態全部現成且已在現場驗證過（八段離線模擬橫向誤差中位 0.15 m）。只差示意圖投影 |
| **指令執行成熟度** | ★★★☆☆ | 循跡、preflight、重定位、載圖都有，且 `autopilot_test.sh` 已串成一條；但目前是「人在終端機前互動選單」，要改成無人值守的程式介面 |
| **網路可行性** | ★★☆☆☆ | 架構本身（outbound-only）對 NAT/防火牆完全免疫，**但 Jetson 現在沒有外網**，且校園 Wi-Fi 漫遊行為未知 |
| **運算資源** | ★★★★☆ | agent 目標 < 80 MB RSS、CPU < 5%；Jetson 可用記憶體 1.9 GB，跟 SLAM＋循跡共存沒問題 |
| **開發便利性** | ★★★★☆ | 車端全 Python 3.8，SSH 開發順暢；不需要在 Jetson 裝 Node（改寫 Python）；不需要 Docker |
| **安全成熟度** | ★★☆☆☆ | 遠端停止、心跳自停、置物艙都還沒有；營運前必須補齊並演練 |
| **整體可行性** | **高** | 沒有任何一項需要新研究或新硬體（置物艙除外，而那不影響「看位置＋派車」這兩個核心需求） |

### 為什麼這件事比看起來容易

1. **兩邊都已經把最難的部分做完了** —— 網站做完了訂單狀態機與安全邊界，車子做完了 SLAM 定位與循跡。
   本案是「接線」，不是「造零件」。
2. **`route_monitor.py` 幾乎就是答案** —— 它已經在算 telemetry 要的每一個欄位，
   還已經有一個 HTTP `/state` 端點。把輸出改成往外推，就是 agent 的一半。
3. **outbound-only 架構讓網路問題消失** —— 不用固定 IP、不用開 port、不用 VPN、不用管 NAT。
   車子插手機熱點就能上線。

### 為什麼會踩到坑

1. **長時間指令**（G6）—— DISPATCH 要 3–8 分鐘，天真的實作會在這段時間聾掉。
2. **座標系陷阱**（G6）—— 八段各自獨立，路線配錯地圖車會照別張圖的座標開出去
   （`autopilot_test.sh` 的註解記著 0706 那次失敗）。agent 選 leg 時**必須**用
   `index.yaml` 的 `source:` 自動配對地圖，不能讓人選。
3. **示意圖 ≠ 真實地圖**（§4.6）—— 想直接把 x/y 畫上去會違反網站設計規範，也會在轉彎處抄近路。

---

## 9. 前置條件與阻塞項

| # | 項目 | 誰負責 | 阻塞什麼 |
|---|---|---|---|
| P1 | **給 Jetson 一條能上網的鏈路**（手機熱點／校園 Wi-Fi／4G-5G dongle） | 使用者 | Phase 1 以後全部 |
| P2 | 移除 usb0 那條死掉的 default route（或提高 metric） | 可由本專案處理 | P1 |
| P3 | 確認 A/B/C/D ↔ 四個站名 | **使用者** | 地圖投影、leg 規劃 |
| P4 | 取得 Supabase 專案 URL、`ROBOT_GATEWAY_TOKEN`、`vehicleId`、`clientId` | 網站作者 | Phase 1 |
| P5 | 網站端同意並實作 telemetry `route` 擴充 | 網站作者 | 地圖上畫出車子 |
| P6 | 網站端解鎖實機 gateway adapter | 網站作者 | Phase 2 |
| P7 | 電池規格（cell 數、滿電／低電電壓） | 使用者 | `battery` 欄位準確度 |
| P8 | 置物艙硬體決策（做／不做／人工替代） | 使用者 | `OPEN_COMPARTMENT`、投遞閉環 |
| P9 | 車上 `~/Go_by_my_self` 改成 git clone（或訂一套 rsync 部署流程） | 可由本專案處理 | 部署一致性 |
| P10 | ROS 環境建議改成 `ROS_MASTER_URI=http://localhost:11311` / `ROS_IP=127.0.0.1` | 可由本專案處理 | 現在寫死 `10.0.11.2`，拔掉 USB 網卡 ROS 就掛；但東西全在車上跑，本來就不需要對外 |

---

## 10. 分階段實施計畫

### Phase 0 — 區網即時地圖（**1 天**，不需外網、不需網站端配合）

- 用現成的 `route_monitor.py --web`（:8770）在區網手機／平板上看車子跑
- 寫 `site_edges_mark.py`，趁下一次路線測試把八段的節點里程標出來
- **驗收**：手機瀏覽器能看到車子在整合地圖上移動；`site_edges.yaml` 八段齊全
- **價值**：立刻拿到可展示的東西，而且校正資料是後面每個 Phase 的前提

### Phase 1 — 遙測上行（**3–4 天**，需要 P1、P3、P4）

- 解決 Jetson 外網（P1/P2）
- 實作 `gbm_agent.py` 的遙測路徑 ＋ `telemetry_source.py` ＋ `site_projection.py` ＋ 離線緩衝
- 先對「本機假 control plane」（一支 30 行的 Flask/http.server mock）測，再接真的 Supabase
- **驗收**：車子跑一段，網站 DB 的 `vehicle_telemetry` 有連續資料、
  `delivery_progress_current` 的 `segment_id`/`progress` 隨車前進；斷網 5 分鐘後補送成功且沒有重複列

### Phase 2 — 指令下行（**4–5 天**，需要 P6）

- `command_ledger.py`、`mission_runner.py`、`leg_planner.py`
- CANCEL 快速路徑、心跳逾時自停
- 先全程用**假指令**（本機 mock control plane）在空地測，人隨車、手放 e-stop
- **驗收**：從網頁按「派車」，車子完成一整段 A→B 並回報 `completed`；
  途中按「取消」，車子 2 秒內停住並回報；拔網路 30 秒，車子自己停住

### Phase 3 — 補齊與硬化（**3–5 天**）

- 補示教 A↔C、B↔D（或確定用接力）
- 電池曲線校正、systemd 服務化、log 輪替、故障回報 `/faults`
- operator console（內部用真實地圖頁）
- 回答並簽核 `ROBOT_QUESTIONNAIRE.md` 全部 30 題（§13 已先答完 24 題）
- **驗收**：連續三趟不同路線全部成功；重開機後 agent 自動上線且不重複執行舊指令

### Phase 4 — 置物艙與正式試營運（**視硬體而定**）

- 艙門／鎖／物品感測器，`OPEN_COMPARTMENT` 才有意義
- 監護演練、事故處理人、校方核准（這些是網站端 `IMPLEMENTATION_STATUS.md` 列的 gate，不是程式）

**總計 Phase 0–3 約 11–15 人日**（不含出隊示教與外網取得的等待時間）。

---

## 11. 開放問題（需要使用者／網站作者決定）

1. **A/B/C/D 分別是哪四個地點？**（最重要，會影響每一段路線的用途）
2. Supabase 專案是使用者自己開，還是網站作者已經有了？憑證由誰保管？
3. 車子的「基地」（`RETURN_TO_BASE` 的目的地）是四站之一，還是另一個地方？
4. 要不要補示教 A↔C、B↔D？（影響能開放哪些收送件組合）
5. 置物艙要做嗎？若短期不做，投遞流程的「取件」要怎麼替代（人工交付？）
6. 車子的網路要用什麼？（手機熱點／校園 Wi-Fi／獨立 4G-5G SIM）—— 影響漫遊與斷線頻率
7. 電池規格（幾 S 鋰電？滿電／低電截止電壓？）
8. 網站的 demo 模式要不要接一個「假車」讓成果展不依賴實車？（成本低、風險保險）

---

## 12. 附錄 A — 本文件依據的實測記錄（2026-08-27）

```
# 連線
ssh wheeltec@10.0.11.2  → hostname=wheeltec, kernel=5.10.216-tegra, up 6 days
ping 10.0.11.2          → 0% loss, rtt 90.6–643.9 ms (USB RNDIS)

# 車端環境
python3 -V              → Python 3.8.10
numpy 1.17.4 / requests 2.22.0 / PyYAML 有
node -v / npm -v        → NOT INSTALLED
ls /opt/ros/noetic/share | grep rosbridge → 無（只有 async_web_server_cpp）
free -m                 → total 3425, available 1923
df -h /                 → 116G total, 86G used, 25G avail
roscore                 → not running

# 網路（關鍵）
ip route → default via 10.0.11.254 dev usb0 metric 20100
           default via 192.168.0.1 dev wlan0 metric 20600
getent hosts supabase.com     → DNS FAIL
ping -c2 8.8.8.8              → 100% packet loss
ping -I wlan0 192.168.0.1     → 100% loss, +2 errors   ← AP 已不存在
curl https://github.com       → Could not resolve host
nmcli con show --active       → "Wi-Fi connection 1":wlan0:activated（但無法通訊）

# 車端資產
~/maps/*.stcm → A_B 82M, A_D 266M, A_D-2 188M, B_A 79M, B_C 65M,
                C_B 65M, C_D 80M, D_A 173M, D_C 77M, compus5.2 661M
~/Go_by_my_self → 存在，但不是 git repo
~/.bashrc → ROS_MASTER_URI=http://10.0.11.2:11311, ROS_IP=10.0.11.2
電池 → turn_on_wheeltec_robot 發布 std_msgs/Float32 到 "PowerVoltage"（單位：伏特）
```

---

## 13. 附錄 B — `ROBOT_QUESTIONNAIRE.md` 30 題預先作答

網站端規定：這 30 題沒有全部回答、文件化並經 robot/safety owner 簽核前，
gateway 只能用 `SimulatorHardware`。以下是**今天能確定回答的 24 題**，
剩下 6 題標記為待決定。可以直接把這一節交給網站作者。

| # | 題目 | 回答 |
|---|---|---|
| 1 | Controller platform / onboard compute | NVIDIA Jetson Orin Nano（wheeltec 底盤 ＋ STM32 馬達控制板） |
| 2 | OS / CPU architecture | Ubuntu 20.04, ARM64, kernel `5.10.216-tegra` (L4T R35.6.0) |
| 3 | ROS / ROS2 / none | **ROS 1 Noetic**，`/opt/ros/noetic` |
| 4 | Localization source | **SLAMTEC Aurora S 視覺 SLAM**（Ethernet `192.168.11.1`），輔以輪速里程計 |
| 5 | 座標系 / 原點 / 單位 / 方向 | 公尺、右手系、yaw 逆時針為正。**每張 `.stcm` 有自己的原點（該段起站）**；另有整合座標系（= `routes_A_D` 座標）供跨段顯示 |
| 6 | GPS | **無**。純視覺 SLAM，室外亦然 |
| 7 | map/odom/base frames | Aurora 自成一棵 TF 樹：`aurora_map → aurora_odom → aurora_base_link`（刻意與 wheeltec 的 `map→odom→base_link` 分離） |
| 8 | Pose 頻率 / 精度 / 抖動 | ~15 Hz。八段離線模擬橫向誤差中位 0.15 m、最大 0.62 m。重定位收斂瞬間位姿可跳 ~2 m |
| 9 | 現有 route representation | CSV 折線 `plan_X_Y.csv`（`x,y,yaw_rad`），八段：A→B 164.7 m/281 wp、B→C 129.2 m、C→D 151.8 m、D→A 432.7 m、及四段反向 |
| 10 | Command transport / API | **待建**。本計畫採 HTTPS outbound polling（沿用貴方 `/api/v1/robot/*`） |
| 11 | 網路條件 | 現在 **無外網**（P1）。目標：手機熱點或校園 Wi-Fi。架構全 outbound，不需 inbound、不需固定 IP |
| 12 | Vehicle id / credential owner | **待網站端配發**（P4） |
| 13 | Battery data / low-battery 行為 | `/PowerVoltage`（Float32, 伏特）。**電量百分比曲線未校正**（P7）。低電行為未定義 |
| 14 | Emergency stop owner / trigger / 復原 | 現有：SPACE 鍵、位姿逾時 1.5 s、橫向 >3.0 m 持續 1.0 s。**遠端 e-stop 待建**（G8） |
| 15 | Compartment API | **無此硬體**（G7） |
| 16 | Door / lock / item-present 感測器 | **無** |
| 17 | Obstacle / fault states | 現有：`POSE_LOST`、`OFF_ROUTE`、`RELOC_FAIL`、`MAP_LOAD_FAIL`。障礙物偵測有分割與深度（TANET 論文那套），但**尚未接進自駕安全鏈** |
| 18 | Heartbeat 頻率 | 規劃 1 Hz 遙測即為心跳；逾時 30 s 車端自停 |
| 19 | accepted / completed 語意 | accepted = agent 收下並通過驗證；completed = 位姿進入終點 0.3 m 內且速度歸零。兩者嚴格分離 |
| 20 | 認證 / TLS / 憑證輪替 | HTTPS ＋ Bearer token（貴方 Edge Function 既有機制）。輪替流程待訂 |
| 21 | 斷線時車端行為 | 連續 30 s 無法連上 control plane → 主動停車、進 `safe_stopped`、緩衝遙測、恢復後補送 |
| 22 | 可接受的最大指令延遲 | 派車類 ≤ 5 s（輪詢 2 s）；停止類需 ≤ 2 s（走獨立快速路徑） |
| 23 | Telemetry buffer / replay | 本地環形佇列 3600 則（≈1 小時）；`messageId` 唯一，重送冪等 |
| 24 | Reboot 後 bootId / sequence | 每次啟動新 `bootId`（uuid4），`sequence` 歸零；command ledger 持久化，重開機 fail-closed 不重複執行 |
| 25 | Return-to-base / safe-stop | RETURN_TO_BASE 走與 DISPATCH 相同的循跡流程；safe-stop = 零速 ＋ 殺循跡節點 |
| 26 | 取消運送的 safety decision owner | **待決定**（建議：現場隨車人員） |
| 27 | 現有 API / topic 文件 | 本 repo `CLAUDE.md`、`Detect/new_detect/route/README.md`、本文件 |
| 28 | QR scanner / display | **無**（與 G7 同批決策） |
| 29 | UI 可辨識的車輛名稱／顏色／標記 | **待決定** |
| 30 | Physical test / incident contact owner | **待決定**（使用者指派） |

**另需提供的附件**：route calibration samples（Phase 0 的 `site_edges.yaml` 就是）、
normal/edge-case telemetry fixtures（Phase 1 產出）、door/sensor evidence semantics（無硬體，暫缺）、
credential provisioning runbook（P4 後補）、supervised drill signoff（Phase 3）。

---

## 14. 下一步（等使用者裁示）

1. 回答 §11 的開放問題，至少先回答 **Q1（A/B/C/D 是哪四個地點）** 與 **Q6（車子的網路）**
2. 決定是否照 §10 的 Phase 0 先做（**不需要外網、不需要網站端配合，一天內能看到成果**）
3. 若同意 §4.4 的 T1 契約擴充，我可以直接把 §7 的「網站端要做的」整理成一份 issue 交給網站作者

