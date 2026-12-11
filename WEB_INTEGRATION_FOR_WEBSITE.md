# 給網站端：自走車這一側是什麼、你們要做什麼

**寫給** `go-by-myself-website` 的開發者
**寫的人** 自走車端（`Go_by_my_self` repo）
**日期** 2026-08-27　**狀態** 提案，尚未實作，等你們回覆後開工

這份文件假設你**完全沒看過機器人那一側**。看完之後你應該能回答三件事：
這台車實際上能做什麼、你們要改哪幾個地方、以及地圖上那台車的位置是怎麼來的。

---

## 1. 機器人這一側是什麼

一台 **wheeltec 四輪底盤 ＋ NVIDIA Jetson Orin Nano** 的自走車，跑 ROS 1 Noetic。
定位靠 **SLAMTEC Aurora S 視覺 SLAM**（立體相機，**沒有 GPS**，室外也是純視覺）。

它**不是**一台「給座標就會自己規劃路徑過去」的車。它的運作方式是**示教重現**：

1. 人先開著車跑一趟，Aurora 邊跑邊建圖，存成一個 `.stcm` 地圖檔
2. 離線從地圖的關鍵影格抽出一條路線（一串 `x, y, yaw` 的折線，CSV）
3. 之後車子**只能沿著這條教過的路線走**，用 pure pursuit 循跡

目前教好了 **四個站點之間的八段路線**（去程回程各四段），都在校園實地跑過：

| 路線 | 長度 | 路點數 | 離線模擬橫向誤差（中位／最大） |
|---|---|---|---|
| A→B | 164.7 m | 281 | 0.153 / 0.612 m |
| B→C | 129.2 m | 219 | 0.155 / 0.602 m |
| C→D | 151.8 m | 259 | 0.156 / 0.600 m |
| A→D | 432.7 m | 752 | 0.148 / 0.623 m |
| （及 B→A、C→B、D→C、D→A 四段反向） | | | |

**A / B / C / D 就是你們的四個站點**（圖資中心 / 人社二館 / 人社一館 / 行政大樓），
確切對應我們正在跟使用者確認，確認後會給你們一張對照表。

### 三個你們一定要知道的物理限制

**① 每一段路線有自己的座標系。**
每張 `.stcm` 的原點就是那一段的起站，所以 `A_B.stcm` 裡的 B 和 `B_C.stcm` 裡的 B
**不是同一組座標**。跑完一段要換下一段時，車子必須：載入新地圖（60–80 秒）→
重定位（0–180 秒）→ 才能開下一段。**不能把三段接起來連續開。**

**② 因此 DISPATCH 是一道要跑 3–8 分鐘的指令**，不是幾秒。
（載圖 60–80 s ＋ 重定位 0–180 s ＋ 行駛 165 m @0.6 m/s ≈ 275 s）
你們的 `gateway/src/worker.js` 是 `await hardware.execute(command)` 同步等 ——
那個結構在我們這裡會讓車子**在整段行駛期間收不到 CANCEL**，所以我們的 agent 會改成
非同步執行。`accepted` 和 `completed` 之間相隔好幾分鐘是正常的，不是掛掉。

**③ 六組站點配對，只教了四組。**
有 A↔B、B↔C、C↔D、A↔D；**缺 A↔C 和 B↔D**。這兩組我們會用兩段接力完成
（中間在轉接站換圖＋重定位，多花 2–5 分鐘），或之後補示教。
**請不要假設任意兩站之間都是一條直達路線。**

### 車子現在有什麼、沒有什麼

| 有 | 沒有 |
|---|---|
| 6DOF 位姿（~15 Hz） | GPS |
| SLAM 狀態 / 重定位狀態 | **置物艙、艙門、鎖、物品感測器** |
| 電池電壓（伏特） | 電量百分比（曲線未校正） |
| 循跡自駕、到點停車 | 遠端緊急停止（我們會做） |
| 位姿逾時自停、偏離路線自停 | 任意點對點路徑規劃 |
| 沿線里程 / 橫向誤差即時計算 | QR 掃描器 / 顯示器 |

**沒有置物艙這件事影響你們的流程**：`OPEN_COMPARTMENT` 我們**只能回 `rejected` +
`COMPARTMENT_UNAVAILABLE`**。你們的第 7、8 步（取件、custody）在硬體到位前無法閉環，
需要一個人工交付的替代路徑。

---

## 2. 你們已經做對的、不用改的

先講清楚範圍，避免你們以為要重寫：

- **outbound-only 的架構是對的。** 車子在校園裡會換網路、在 NAT 後面、沒有固定 IP。
  「車端主動輪詢 + 主動推送」正好完全避開這些問題。我們照用。
- **四個端點的切分是對的**（commands / events / telemetry / faults），我們不需要新端點。
- **`accepted` 與 `completed` 嚴格分離是對的**，而且對我們特別重要（見上面的限制②）。
- **瀏覽器只送 intent、不送目標狀態**是對的，我們不會去碰那一層。
- **`messageId` unique ＋ `(vehicle_id, boot_id, sequence)` unique** 讓我們可以放心補送
  離線期間緩衝的遙測，重複的會被資料庫吸收。這個設計很好用。
- **`vehicle_telemetry` 保留 7 天、使用者只看得到投影**的隱私切分是對的。

我們**不會**要求你們支援 rosbridge、WebSocket、或任何連進車裡的連線。

---

## 3. 你們必須做的十一件事

按「不做就完全不會動」→「不做就功能不完整」排序。
每一項都寫了**現況是什麼**（我讀你們的碼看到的）、**為什麼**、**怎麼改**。

### W1　`robot-api` 要關掉 JWT 驗證　🔴 不做就完全連不上

**現況**：`supabase/config.toml` 只有 `[functions.pickup] verify_jwt = false`，
沒有 `robot-api` 的區塊 → 它預設 `verify_jwt = true`。

**為什麼**：車子送的是 `Authorization: Bearer <ROBOT_GATEWAY_TOKEN>`，那不是 Supabase JWT。
在 `verify_jwt = true` 之下，Supabase 閘道會在**函式執行之前**就回 401 ——
你們寫在 `robot-api/index.ts` 裡那段 constant-time 比對根本不會被執行到。

**怎麼改**：
```toml
[functions.robot-api]
verify_jwt = false
```
部署時同樣要 `supabase functions deploy robot-api --no-verify-jwt`。

**驗收**：用**錯的** token 打 `/api/v1/robot/commands`，應該拿到函式自己回的
`{"error":{"code":"ROBOT_IDENTITY_INVALID"}}`，而不是閘道的 401。

---

### W2　DISPATCH 的 payload 要帶得出「從哪到哪」　🔴 不做車子不知道要去哪

**現況**（`202608220002_rls_and_functions.sql` 建立指令的那段）：
```sql
jsonb_build_object(
  'routeGraphVersionId', delivery_row.route_graph_version_id,
  'actor', ...
)
```
payload **只有這兩個欄位**。而 `robot-api` 沒有任何端點能讓車端查到這筆 delivery 的目的地
（設計上也不該有——那是使用者隱私）。

**為什麼**：車子收到 DISPATCH 卻不知道要去哪，這道指令沒有任何意義。
資料其實已經在手邊了：`deliveries` 有 `pickup_location_id` / `dropoff_location_id`，
`safe_delivery_projection()` 也已經在吐 `pickupCode` / `dropoffCode`。
**只是沒有放進 payload。**

**怎麼改**：在那段 `insert into public.vehicle_commands` 的 payload 裡加兩個欄位：
```sql
jsonb_build_object(
  'routeGraphVersionId', delivery_row.route_graph_version_id,
  'actor', ...,
  'pickupCode',  (select code from public.delivery_locations where id = delivery_row.pickup_location_id),
  'dropoffCode', (select code from public.delivery_locations where id = delivery_row.dropoff_location_id)
)
```
值域就是 `LIBRARY | HSS1 | HSS2 | ADMIN`。**不要送座標、不要送使用者資料**，站點代號就夠了。

（`delivery-command.schema.json` 的 `payload` 是 `additionalProperties: true, maxProperties: 12`，
所以加欄位不需要改 schema。）

---

### W3　佈建一台真的車輛身分　🔴 不做連指令都產不出來

**現況**：seed 的 `GBM-01` 是 `operational_status='disabled', active=false`，
你們自己的註解也寫了「Simulator vehicle only」。在這個狀態下
`REQUEST_DISPATCH` 會直接 raise `VEHICLE_UNAVAILABLE`。

**怎麼改**：建立（或更新）一列 `active = true, operational_status = 'available'` 的車輛，
並設好 Edge Function 的環境變數 `ROBOT_<CLIENTID>_VEHICLE_ID`
（注意你們的碼是 `clientId.toUpperCase().replaceAll('-','_')`，
所以 clientId `jetson-01` 對應的變數名是 `ROBOT_JETSON_01_VEHICLE_ID`）。

**請給我們這五個值**：

| 值 | 範例 | 用途 |
|---|---|---|
| `CONTROL_PLANE_URL` | `https://<ref>.supabase.co/functions/v1/robot-api` | 車端要打的 base URL |
| `ROBOT_GATEWAY_TOKEN` | 隨機長字串 | Bearer token |
| `clientId` | `jetson-01` | `x-robot-client-id` header |
| `vehicleId` | UUID | 每則遙測都要帶 |
| 確認 | — | `ROBOT_JETSON_01_VEHICLE_ID` 已設且等於上面的 UUID |

token 請走安全管道給（不要進 git、不要貼在 issue）。我們會放在 Jetson 的
`/etc/gbm-agent.env`（0600），不進 repo。

---

### W4　車輛狀態詞彙要統一　🔴 現在 CANCEL 一定會被拒絕

**現況**：資料庫塞進 `expected_vehicle_state` 的值是 ——

| 指令 | 期望狀態 | 來源 |
|---|---|---|
| DISPATCH | `idle` | `execute_delivery_intent` |
| OPEN_COMPARTMENT | `arrived` | 寄件端路徑 |
| OPEN_COMPARTMENT | `arrived_dropoff` | 收件端路徑（`202608220004`） |
| CANCEL | `assigned` | `execute_delivery_intent` |

而你們自己的 `SimulatorHardware` 的狀態集合是
`idle / moving_to_pickup / compartment_open / safe_stopped / returning_to_base`。

**推演一次**：`arrived`、`arrived_dropoff`、`assigned` **沒有任何一個**會等於 simulator 的
任何狀態 → 今天送出的**每一道 CANCEL 和每一道 OPEN_COMPARTMENT 都會被回
`VEHICLE_STATE_MISMATCH`**。同一個指令型別（OPEN_COMPARTMENT）在兩條路徑上還用了兩個不同的值。
這不是我們接上去才會壞，是現在就對不上了。

**為什麼一定要修**：CANCEL 是安全指令。安全指令被 100% 拒絕不能接受。

**建議的詞彙表**（歡迎你們改，但要有一份雙方都認的）：

| 狀態 | 意義 | 可接受的指令 |
|---|---|---|
| `idle` | 停在原地、沒有任務 | DISPATCH, RETURN_TO_BASE |
| `preparing` | 載入地圖中 | CANCEL |
| `localizing` | 重定位中 | CANCEL |
| `moving_to_pickup` | 前往取件站 | CANCEL |
| `at_pickup` | 已抵達取件站 | OPEN_COMPARTMENT, CANCEL |
| `moving_to_dropoff` | 前往送件站 | CANCEL |
| `at_dropoff` | 已抵達送件站 | OPEN_COMPARTMENT, CANCEL |
| `safe_stopped` | 已安全停止 | DISPATCH, RETURN_TO_BASE |
| `fault` | 故障，需人工介入 | （無） |

**另建議**：CANCEL 乾脆不要檢查 `expected_vehicle_state`（或用萬用值）。
安全指令不應該因為狀態競賽而被拒絕。

---

### W5　delivery 狀態要能往前推進　🟠 不做訂單會卡在 dispatching

**現況**：`process_robot_command_event()` 裡，推進 delivery 狀態的邏輯**只有一段**：
```sql
if p_event = 'completed' and command_row.type = 'OPEN_COMPARTMENT' then ...
```
DISPATCH 回報 `completed` 時，函式對 delivery 狀態**什麼都不做**。

**後果**：`dispatching → arrived_pickup → in_transit → arrived_dropoff → awaiting_recipient`
這一整串**沒有任何程式會寫**。使用者會看到車子在地圖上移動，但訂單進度永遠停在「派車中」。

**兩個做法，請你們選一個**：

- **(a) 用 DISPATCH 的 completed 推進**（改動小）：
  一趟投遞拆成兩道 DISPATCH —— 去取件站、去送件站。
  第一道 completed → `arrived_pickup`；第二道 completed → `arrived_dropoff`。
  payload 用 `'leg': 'to_pickup' | 'to_dropoff'` 區分。
- **(b) 加一個里程碑事件**（比較乾淨）：
  我們在抵達時 POST 一則 `completed` 事件，`evidence` 帶
  `{"milestone":"arrived_pickup"}`，由你們的函式據此推進。

**我們的建議是 (a)**，因為它不用動契約，而且「一道指令 = 一段行駛」正好對應
我們「一段路線 = 一張地圖」的物理限制。

---

### W6　telemetry 要能帶路線進度　🟠 不做地圖上畫不出車子

**現況**：`telemetry.schema.json` 是 `additionalProperties: false`，只能送
`pose.x / pose.y / pose.heading`。而你們的 `DESIGN.md` 和 `CLAUDE.md` 都寫死了
「車輛位置只能由 canonical `segmentId + progress` 計算，不能直接內插 x/y」。

**問題在於**：`delivery_progress_current` 這張表有 `segment_id` 和 `progress` 欄位，
但**整個 repo 沒有任何一行程式寫入它**。所以現在沒有任何路徑能讓地圖上出現一台車。

**為什麼由我們算而不是你們算**：把 x/y 換算成 `segmentId + progress` 需要那條路線的
實體折線（幾百個路點）和沿線里程。那份資料在車上，而且要跟路線一起版控。
在雲端重做一份等於維護兩套幾何、而且會漂移。

**怎麼改**：`telemetry.schema.json` 加一個**選填**物件（維持向下相容）：
```json
"route": {
  "type": "object",
  "additionalProperties": false,
  "properties": {
    "legId":     { "type": "string", "maxLength": 16 },
    "segmentId": { "type": "string", "maxLength": 64 },
    "progress":  { "type": "number", "minimum": 0, "maximum": 1 },
    "lateral":   { "type": "number", "minimum": 0 }
  }
}
```
然後在 `robot-api/index.ts` 的 telemetry 分支，收到 `route` 時對
`delivery_progress_current` 做 upsert（`segment_id`、`progress`、`position_quality`、
`connectivity`、`observed_at`、`version + 1`）並發 Realtime Broadcast。

`segmentId` 就是你們 `route-graph.js` 裡的 edge id（`edge-trunk-north` 這種），
`progress` 的方向語意跟你們 `positionAlongRoute()` 完全一致（反向邊會送 `1 - local`），
所以前端不用改。

**如果你們暫時不想動契約**：我們可以先只送 `pose`，網站先顯示「車輛在線／電量／
最後更新時間」，地圖上的車先不畫。這樣兩邊可以平行推進。

---

### W7　位置品質與連線狀態　🟠 不做車子會在錯的時候消失或假裝在線

**現況有兩個問題。**

**(a) 兩套詞彙對不起來。**
telemetry 契約的 `quality` 是 `valid | degraded | invalid`；
資料庫 `position_quality` 的 enum 是 `valid | pending | off_route`；
而 `safe_delivery_projection()` 只有在 `position_quality = 'valid'` 時才吐座標。
所以 `degraded` 沒有對應值 —— 對到 `pending` 的話車子會在重定位期間從地圖上消失，
對到 `valid` 的話會顯示一個可能不準的位置。**這是產品決定，請你們定。**

我們送出的三態是這樣判定的（門檻與車上安全機制同一組數字）：

| quality | 條件 | 實務上是什麼情況 |
|---|---|---|
| `valid` | SLAM 追蹤中、離路線 ≤ 1.5 m、位姿 age < 1 s | 正常行駛 |
| `degraded` | 重定位中、或離路線 1.5–3.0 m、或位姿 age 1–3 s | 剛載完圖在對位、或轉彎時暫時偏一點 |
| `invalid` | 追蹤丟失、位姿逾時 > 3 s、離路線 > 3 m | 定位不可信，**不要畫車** |

**我們的建議**：`degraded → valid` 但另外在 UI 標示「位置可能不準」，
因為 `degraded` 最常見的情況是重定位收斂中，車子其實就在該在的地方。
最差的做法是讓車子在地圖上忽隱忽現。

**(b) 沒有人會把 connectivity 寫成 `stale` / `offline`。**
只有遙測進來時寫 `online`。車子斷線後網站會**永遠顯示在線**，
而你們 `src/domain/presentation.js` 已經寫好了「車輛目前離線 / 位置暫停更新」的 UI，
只是永遠不會觸發。

**怎麼改**：加一個排程（pg_cron 或定時 Edge Function），
`observed_at` 超過 10 秒 → `stale`，超過 60 秒 → `offline`。
或在讀取時用 `observed_at` 現算，不落表。

---

### W8　車輛預約要能釋放　🟠 不做整個系統只能用一次

**現況**：`REQUEST_DISPATCH` 會 `insert into vehicle_reservations` 並把車設成 `reserved`，
但**全 repo 沒有任何一處釋放它或把車設回 `available`**。
而選車的條件是 `active and operational_status = 'available' and not exists(active reservation)`。

**後果**：第一趟投遞之後車子永遠是 `reserved`，第二筆訂單直接 `VEHICLE_UNAVAILABLE`。
只有一台車，所以**整個系統只能用一次**。

**怎麼改**：在 delivery 進入 `completed` / `cancelled` / `delivery_failed` 時，
把 reservation 設成 `released`/`completed` 並把車設回 `available`。

---

### W9　`route_graph_version` 對齊　🟡 不做兩邊會對到不同版本的地圖

**現況**：`src/map/route-graph.js` 匯出的是 `ndhu-four-stop-route-v4`，
但 `202608220003_seed_route.sql` 種進資料庫的是 `ndhu-supplied-schematic-v2`
（`graph` 欄位裡還寫著 `"physicalCalibration": "pending"`）。

**為什麼**：我們的校正檔 `site_edges.yaml` 會**綁定一個版本字串**。
edge id 或節點位置一改，校正就失效、車子會畫在錯的邊上。

**請你們告訴我們**：哪一個是權威版本？以及**未來要改 `ROUTE_EDGES` 時先通知我們**
（我們要重跑校正）。

---

### W10　解鎖實機 adapter（或同意我們直連）　🟡

**現況**：`gateway/src/config.js` 對 `hardwareAdapter !== 'simulator'` 直接 throw，
`deployEnvironment === 'production'` 也直接 throw。`gateway/README.md` 寫明
實機 adapter 要在 `ROBOT_QUESTIONNAIRE.md` 全部回答後才能加。

**我們的作法**：Jetson 上**沒有 Node.js**（實測），而且 ROS 綁定是 Python，
所以我們會用 **Python 重寫一份等價的 agent**，直接對 `robot-api` 的四個端點說話。
行為完全比照你們的 `worker.js`（schema/版本/過期/車輛比對、持久化 ledger、
重開機 fail-closed、accepted 與 completed 分離），差別只有非同步執行（限制②）。

**所以我們需要你們確認**：接受一個「不是你們那支 Node gateway、但遵守同一份契約」的
車端實作。你們的信任邊界在 **Edge Function 的 token 驗證與 RLS**，不在 gateway 程式本身，
所以我們認為這不影響安全模型 —— 但這是你們的決定。

**問卷我們已經先答完 24 題**，附在 `WEB_ROBOT_INTEGRATION_PLAN.md` 附錄 B，
可以直接貼進你們的 repo。剩下 6 題是營運決定（誰負責事故、車輛顯示名稱等），需要使用者指派。

---

### W11　指令過期之後沒有重試路徑　🟡

**現況**：DISPATCH 的 `expires_at` 是 `now() + 5 minutes`，而 `command_state` 雖然有
`'expired'` 這個值，**全 repo 沒有任何一處會設定它**。

**會發生什麼**：車子若在指令發出時剛好離線超過 5 分鐘（換網路、正在跑上一段路），
我們的 agent 上線後看到的是一道已過期的指令 → 依契約回 `rejected` + `COMMAND_EXPIRED`。
這一步是對的、也會自己收斂（`process_robot_command_event` 會把狀態設成 `rejected`）。

**問題在後面**：這時 delivery 卡在 `dispatching`、車輛還在 `reserved`（見 W8），
而**沒有任何路徑能重新派一次車** —— 使用者只能取消重來。

**建議**：`rejected` 且 `errorCode = 'COMMAND_EXPIRED'` 時，把 delivery 退回 `confirmed`
並釋放預約，讓使用者可以再按一次派車。或把 DISPATCH 的 `expires_at` 拉長到 30 分鐘
（它的意義是「這道指令多久之後不該再被執行」，對一趟要跑 3–8 分鐘的任務，5 分鐘偏緊）。

---

## 4. 地圖上那台車的位置是怎麼來的

這是整件事最需要雙方理解一致的地方。

```
① Aurora 單段地圖座標        ② 整合座標                ③ 你們的示意圖
   x, y, yaw（公尺）    ──▶   八段配準到同一框架   ──▶   segmentId + progress
   每張 .stcm 各自獨立         A(0,0) … D(329,113)        edge-trunk-north @ 0.42
   ↑ 車上即時產生              ↑ 已完成、殘差 0.34–1.20 m  ↑ 我們算好才送出去
```

**①→② 已經做完了**：八段各自獨立的座標系已經配準到同一個框架
（每段一組 rot/tx/ty，配準殘差中位 0.34–1.20 m），這份轉換已經在車上的即時儀表板上用了。

**②→③ 是我們要新做的**，也是唯一需要「校正」的一層。作法是：
對每一段實體路線，記下**你們示意圖的每個節點落在這段路線的第幾公尺**，例如

```yaml
A_B:
  from_node: LIBRARY
  to_node: HSS2
  node_marks:
    - {s: 0.0,   node: LIBRARY}
    - {s: 62.4,  node: TRUNK_NORTH}
    - {s: 118.9, node: TRUNK_HSS}
    - {s: 164.7, node: HSS2}
```

然後即時位姿 → 找到在折線上的里程 `s` → 落在哪兩個節點之間 → 查出 edge id →
`progress = (s − s_from) / (s_to − s_from)`（反向邊送 `1 − local`，跟你們
`positionAlongRoute()` 一致）。

**為什麼不能直接按比例攤**：你們示意圖的邊長是排版用的 SVG 像素，
跟實體公尺沒有比例關係（`edge-admin` 是 185 px，實體可能是 60 m 也可能是 200 m）。
所以一定要有人實地標記，這是**我們的工作**，跑一趟路線就能做完。

**對你們的意涵**：
- 你們**不需要**知道任何真實座標，也不需要在 DB 裡存路線幾何
- 你們**需要**保證 `ROUTE_EDGES` 的 edge id 穩定，改動前通知我們（W9）
- 你們的「不得重複標出座標、不得顯示內部節點代號」的設計規範我們完全遵守 ——
  我們送出去的就只有 `segmentId + progress`，真實 x/y 留在 `vehicle_telemetry` 給工程師除錯

---

## 5. 我們會送給你們什麼

**遙測**，1 Hz（移動中）／0.2 Hz（靜止），單則約 350 bytes：

```json
{
  "schemaVersion": 1,
  "vehicleId": "…uuid…",
  "bootId": "…uuid…",
  "sequence": 1284,
  "messageId": "…uuid…",
  "observedAt": "2026-09-03T07:21:44.120Z",
  "receivedAt": "2026-09-03T07:21:44.310Z",
  "pose": { "frameId": "site-v1", "x": 118.42, "y": 3.07, "heading": -114.8 },
  "speed": 0.58,
  "battery": 76.5,
  "quality": "valid",
  "route": { "legId": "A_B", "segmentId": "edge-trunk-north", "progress": 0.42, "lateral": 0.11 }
}
```

**指令事件**，例如一道 DISPATCH 的完整生命週期：

```json
{ "event": "accepted",  "sourceSequence": 41, "evidence": {} }
// …3–8 分鐘後…
{ "event": "completed", "sourceSequence": 42,
  "evidence": { "legId": "A_B", "arrivedAt": "…", "finalLateral": 0.18, "distanceM": 164.7 } }
```

失敗時會帶 `errorCode`：`MAP_NOT_FOUND` / `RELOC_TIMEOUT` / `PREFLIGHT_FAILED` /
`POSE_LOST` / `OFF_ROUTE` / `LINK_LOST` / `COMMAND_OUTCOME_UNKNOWN` / `COMPARTMENT_UNAVAILABLE`。

**注意**：你們的 `process_robot_command_event()` 會從 evidence 剔除
`rawPose / token / authorization / phone / email`，我們不會放這些東西進去。

---

## 6. 不需要車就能做的端到端測試

前三步完全不需要我們的車，你們自己就能驗完大半：

1. **W1 驗收**：用錯 token 打 `robot-api`，確認拿到函式的錯誤而不是閘道 401
2. **假車**：寫一支 30 行的腳本，用真 token 每秒 POST 一則上面那個 JSON，
   確認 `vehicle_telemetry` 有資料、`delivery_progress_current` 被更新、
   前端地圖上出現一台車在動
3. **假指令**：手動在 `vehicle_commands` 插一列 DISPATCH（payload 帶 `pickupCode`/
   `dropoffCode`），確認假車 GET 得到、POST accepted/completed 之後
   delivery 狀態有往前走（W5）、車輛預約有釋放（W8）
4. **接真車**：我們把 agent 接上，先在空地跑短程，人隨車、手放實體 e-stop

**第 2 步的假車腳本我們可以提供**，說一聲就好。

---

## 7. 名詞對照

| 你們的說法 | 我們的說法 | 說明 |
|---|---|---|
| `segmentId` | edge id | 你們示意圖上的一條邊 |
| `progress` | 邊內比例 0–1 | 不是整趟旅程的比例 |
| `legId`（新） | 一段實體路線 | `A_B`、`B_C`… 一段 = 一張地圖 = 一個座標系 |
| vehicle state | 車端狀態機 | 見 W4 |
| `quality` | 定位品質 | 由 SLAM 狀態 + 橫向誤差 + 位姿新鮮度算出 |
| `lateral` | 橫向誤差 | 車子離教過的路線多遠（公尺） |
| relocalization | 重定位 | 載入地圖後把當前畫面對到地圖裡，0–180 秒 |
| `.stcm` | Aurora 地圖檔 | 65–661 MB，不進 git |

---

## 8. 我們需要你們回覆的

1. **W1–W3 什麼時候能做好？**（這三項不做，我們連測都不能測）
2. **W5 選 (a) 兩道 DISPATCH 還是 (b) 里程碑事件？**
3. **W6 願不願意擴充 telemetry 契約？**（不願意的話我們先送純 pose，地圖上先不畫車）
4. **W7(a) `degraded` 要顯示還是隱藏？**
5. **W9 哪一個 `route_graph_version` 是權威的？**
6. **W10 接受 Python 版的 agent 嗎？**
7. **置物艙**：你們的第 7、8 步在沒有艙門硬體的前提下，打算怎麼收尾？

---

**完整的技術設計**（架構取捨、車端程式清單、分階段計畫、機器人問卷 30 題預先作答）
在 `WEB_ROBOT_INTEGRATION_PLAN.md`。這份文件只講你們需要知道和需要做的部分。
