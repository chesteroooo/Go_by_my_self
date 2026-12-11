# 整備清單 —— 一定要具備但我們還沒有的

**用途** 給我們自己。列出「沒有它，網站就無法連上車 / 車就不能安全被遠端操控」的項目。
**日期** 2026-08-27　**基準** 對 Jetson 實測 ＋ 逐行讀過網站端 repo（不是憑印象）
**配套文件** 設計細節看 `WEB_ROBOT_INTEGRATION_PLAN.md`；要交給網站端的看 `WEB_INTEGRATION_FOR_WEBSITE.md`

## 收錄標準

只收「**必要**」的：拿掉它，功能就是壞的或不安全的。做了會更好但不做也能動的（例如電池百分比
精準度、operator console 美化、A↔C 補示教）一律放到 §5「刻意不收」，避免範圍膨脹。

每一項都標了**證據等級**：
`實測` = 今天在機器上跑過指令；`讀碼` = 讀原始碼確認；`推論` = 由前兩者推得，尚未驗證。

---

## 1. 硬阻塞 —— 沒有它，整件事完全動不了

### B1　Jetson 的外網鏈路　`實測`

**現況**：完全不通。兩條 default route 都是死的 —— `usb0 → 10.0.11.254`（閘道不存在，
metric 20100 會搶贏）與 `wlan0 → 192.168.0.1`（AP 已不存在，連閘道都 ping 不到）。
DNS 解析失敗、`ping 8.8.8.8` 100% 掉包。

**為什麼一定要**：整個架構是車端主動外連。沒有出口，遙測送不出去、指令收不到，
Phase 1 之後每一項都停住。

**完成的判定**：在 Jetson 上 `curl -s -o /dev/null -w '%{http_code}' https://<專案>.supabase.co`
回 200/401（不是 000），且**連續 10 分鐘每秒一次不中斷**（漫遊／掉線頻率才是真正的風險，
單次成功不算）。

**負責**：鏈路由使用者決定（手機熱點／校園 Wi-Fi／獨立 SIM）；路由清理我們做。

---

### B2　A/B/C/D 到底是哪四個地點　`讀碼`

**現況**：repo 內完全沒有任何一處記載 A/B/C/D 的實體位置。網站端是
`LIBRARY 圖資中心` / `HSS2 人社二館` / `HSS1 人社一館` / `ADMIN 行政大樓`。

**為什麼一定要**：這是**路線與站點之間唯一的對照**。錯了不是顯示錯，是**車會開去別的地方**。
而且 `site_edges.yaml`（地圖投影校正檔）的第一個欄位就是它，沒有它連 Phase 0 都做不完整。

**完成的判定**：四個字母各對應一個 code，寫進 `route/site_edges.yaml` 的 `from_node`/`to_node`，
並由使用者當面確認過一次。

**負責**：使用者。**這是唯一一項我們無法自己查出來的**。

---

### B3　網站端的 `robot-api` 必須關掉 JWT 驗證　`讀碼`

**現況**：`supabase/config.toml` 只有 `[functions.pickup] verify_jwt = false`，
**沒有 `[functions.robot-api]` 區塊** → 預設 `verify_jwt = true`。

**為什麼一定要**：車端送的是 `Authorization: Bearer <ROBOT_GATEWAY_TOKEN>`，那不是 Supabase JWT。
在 `verify_jwt = true` 之下，Supabase 的閘道會在函式執行前就回 401 ——
**函式裡那段 constant-time token 比對根本不會被執行到**。車子永遠連不上。

**完成的判定**：從 Jetson 用**錯的** token 打 `/api/v1/robot/commands`，
拿到函式自己回的 `{"error":{"code":"ROBOT_IDENTITY_INVALID"}}`（證明請求有進到函式），
而不是 Supabase 閘道的 401。

**負責**：網站端（`W1`）。

---

### B4　DISPATCH 指令必須帶得出「從哪到哪」　`讀碼`

**現況**：`execute_delivery_intent()` 建立 DISPATCH 時的 payload 只有
`{"routeGraphVersionId": ..., "actor": "system"}`。**沒有 pickup / dropoff。**
而 robot-api 只有 commands / events / telemetry / faults 四個端點，
**沒有任何端點能讓車端查到這筆 delivery 要去哪裡**（設計上也不該有，那是使用者隱私）。

**為什麼一定要**：車子收到 DISPATCH 卻不知道目的地，這道指令沒有任何意義。
這是整條鏈路上**唯一一個「資料存在但沒被傳過來」的斷點**（`deliveries` 表有
`pickup_location_id`/`dropoff_location_id`，projection 也有 `pickupCode`/`dropoffCode`）。

**完成的判定**：收到的 DISPATCH payload 內含 `pickupCode` 與 `dropoffCode`
（值域 `LIBRARY|HSS1|HSS2|ADMIN`）。

**負責**：網站端（`W2`）。

---

### B5　車輛身分佈建　`讀碼`

**現況**：seed 建立的 `GBM-01` 是 `operational_status='disabled', active=false`，
且註解寫明「Simulator vehicle only，正式環境必須換掉」。在這個狀態下
`REQUEST_DISPATCH` 會直接 raise `VEHICLE_UNAVAILABLE`，連指令都產不出來。

**為什麼一定要**：沒有一個 `active=true, operational_status='available'` 的車輛列，
派車流程在資料庫那一層就結束了。

**我們需要拿到的五個值**：`CONTROL_PLANE_URL`、`ROBOT_GATEWAY_TOKEN`、`clientId`、
`vehicleId`(UUID)、以及網站端已設好 `ROBOT_<CLIENTID>_VEHICLE_ID` 的確認。

**負責**：網站端（`W3`）。

---

## 2. 安全必備 —— 沒有它，不能讓車在遠端指令下移動

> 這一節的每一項都是「車子會在沒有人手放在鍵盤上的情況下移動」才出現的新風險。
> 在它們全部完成之前，**遠端派車一律要求現場人員隨車**。

### S1　`ros_move_follow_route.py` 目前無法在沒有 TTY 的情況下啟動　`讀碼`

**現況**：`run_ros()` 裡的 `Keyboard.__enter__` 直接呼叫
`termios.tcgetattr(sys.stdin.fileno())` ＋ `tty.setcbreak()`，**沒有 try/except**。
在 systemd 或任何沒有終端機的環境下會丟 `termios.error` 然後整個節點死掉。

**為什麼一定要**：agent 是背景服務，它啟動的循跡節點不會有 TTY。
這不是「最好改一下」，是**現在這支程式在目標環境下跑不起來**。

**要改**：`Keyboard` 包 try/except，取不到 TTY 就退化成「不讀鍵盤」模式。

---

### S2　遠端／程式化的緊急停止　`讀碼`

**現況**：唯一的 e-stop 是 SPACE 鍵（見 S1 的同一段程式）。沒有任何 topic、service 或訊號
可以讓另一支程式叫停。

**為什麼一定要**：網站的 `CANCEL` 指令必須在 **2 秒內**讓車停住。
靠殺 process 可以停，但那是「拔插頭」不是「煞車」——
節點被 SIGKILL 後最後一筆 `/cmd_vel` 還留在底盤的指令佇列裡。

**要改**：循跡節點加一個 `/estop`（`std_msgs/Bool`）訂閱，收到 true 就持續發零速並保持存活；
agent 先發 `/estop`，確認速度歸零後才 SIGTERM。

---

### S3　失聯自停　`推論`

**現況**：不存在。車子現在只在「位姿逾時」或「橫向偏離」時停。
control plane 斷線時它會繼續開完整段。

**為什麼一定要**：遠端操控的車在失去監督時必須自己停下來 ——
這也是網站端問卷第 21 題直接問的東西，沒有答案他們不會解鎖實機 adapter。

**要改**：agent 連續 30 秒無法連上 control plane → 發 `/estop` → 進 `safe_stopped`。

**完成的判定**：車子行進中拔掉網路，30±5 秒內停住；網路恢復後回報一則
`failed` + `LINK_LOST` 的事件，且不會自己重新開走。

---

### S4　指令重放與重開機的行為　`讀碼`

**現況**：不存在（還沒有 agent）。

**為什麼一定要**：robot-api 的指令查詢是
`status in ('queued','accepted')` —— **已經 accept 過的指令會一直被回傳**，
直到 completed/failed 為止。沒有 ledger 就會**每輪重跑一次 DISPATCH**。
另外 agent 在 DISPATCH 執行到一半被重啟時，車子的實體狀態是未知的，
不能假設它還在原地。

**要改**：`command_ledger.py` 持久化 `commandId`；重開機後看到「已 accept 但沒有結局」的指令，
一律回報 `failed` + `COMMAND_OUTCOME_UNKNOWN`（fail-closed，比照網站端 gateway 的作法），
不要試圖續跑。

---

### S5　長時間指令不能塞住輪詢迴圈　`讀碼`

**現況**：不存在（還沒有 agent）。網站端的參考實作 `gateway/src/worker.js` 是
`await this.hardware.execute(command)` —— 同步等執行完才繼續輪詢。

**為什麼一定要**：我們的 DISPATCH 要 **3–8 分鐘**（載圖 60–80 s ＋重定位 0–180 s ＋
行駛 165 m @0.6 m/s ≈ 275 s）。照抄那個結構，車子在整段行駛期間**收不到 CANCEL**。
這是安全缺陷，不是效能問題。

**要改**：主執行緒只輪詢與送遙測；指令交給 worker thread；CANCEL 走獨立快速路徑，
不排隊、不等前一道指令結束。

---

## 3. 功能必備 —— 沒有它，功能是壞的（但不危險）

### F1　`site_edges.yaml` 校正檔　`讀碼`

**現況**：不存在。`transforms.yaml`（單段座標 → 整合座標）已經做完並驗證過，
但「整合座標 → 網站示意圖的哪一條邊、邊上哪個位置」沒有任何資料。

**為什麼一定要**：網站的設計規範寫死了「車輛位置只能由 `segmentId + progress` 計算」。
沒有這份校正檔，**地圖上就是畫不出車子**——這正是使用者最想要的那個功能。

**完成的判定**：八段都有 `node_marks`，且離線用歷史軌跡回放時，
車子從頭到尾落在正確的邊上、沒有跳邊。

**成本**：跑一趟路線人工標記，可以併進既有的路線測試，不用額外出隊。

---

### F2　delivery 狀態要能往前推進　`讀碼`

**現況**：`process_robot_command_event()` **只有在 `OPEN_COMPARTMENT` 完成時**才會推進
delivery 狀態。DISPATCH 回報 `completed` 時，函式對 delivery 狀態什麼都不做。

**後果**：訂單會永遠卡在 `dispatching`。
`arrived_pickup` → `in_transit` → `arrived_dropoff` → `awaiting_recipient`
這四個狀態**目前沒有任何程式會寫入**。使用者在網頁上會看到車子在動，但訂單進度不動。

**為什麼一定要**：投遞流程走不完，網站的八步流程有五步到不了。

**負責**：主要在網站端（`W5`），我們要配合定義「車端用什麼訊號表示抵達」。

---

### F3　`expectedVehicleState` 的詞彙要對得上　`讀碼`

**現況**：資料庫塞進指令的期望狀態是 ——
DISPATCH → `'idle'`、
OPEN_COMPARTMENT → `'arrived'`（寄件端路徑）或 `'arrived_dropoff'`（收件端路徑）、
CANCEL → `'assigned'`。
而網站端自己的 simulator 的狀態只有
`idle / moving_to_pickup / compartment_open / safe_stopped / returning_to_base`。

**後果（實際推演過）**：`'arrived'`、`'arrived_dropoff'`、`'assigned'` 這三個值
**沒有任何一個會等於 simulator 的任何狀態** →
今天送出的每一道 CANCEL 和每一道 OPEN_COMPARTMENT 都會被回 `VEHICLE_STATE_MISMATCH`。
這不是我們接上去才會壞，是**現在就已經對不上了**。

**為什麼一定要**：CANCEL 是安全指令。安全指令被 100% 拒絕是不能接受的。

**負責**：雙方共同定義一份車輛狀態詞彙表（`W4`）。

---

### F4　位置品質與連線狀態的對應　`讀碼`

**現況**：網站有**兩套**詞彙 ——
telemetry 契約的 `quality` 是 `valid | degraded | invalid`，
資料庫 `delivery_progress_current.position_quality` 的 enum 是 `valid | pending | off_route`。
而 `safe_delivery_projection()` **只有 `position_quality = 'valid'` 才會把座標吐給瀏覽器**。

**後果**：`degraded`（重定位中、位姿稍舊）沒有對應值。若對應到 `pending`，
車子在重定位期間會從地圖上消失；若對應到 `valid`，會顯示一個可能不準的位置。
**這是產品決定，不是技術決定**，必須談定。

另外：**沒有任何程式會把 connectivity 寫成 `stale` 或 `offline`** ——
只有 telemetry 進來時寫 `online`。車子斷線後，網站會永遠顯示「在線」。

**負責**：網站端（`W7`），我們提供判定門檻。

---

### F5　車輛預約要能釋放　`讀碼`

**現況**：`REQUEST_DISPATCH` 會建立 `vehicle_reservations` 一列並把車設成 `reserved`，
但**全 repo 沒有任何一處把它釋放或把車設回 `available`**。

**後果**：第一趟投遞之後，車子永遠是 `reserved`，第二筆訂單直接 `VEHICLE_UNAVAILABLE`。
只有一台車的情況下，**整個系統只能用一次**。

**負責**：網站端（`W8`）。

---

## 4. 我們自己要寫／要改的東西（彙總）

| 項目 | 類型 | 對應 |
|---|---|---|
| `ros_move_follow_route.py`：Keyboard 包 try/except | **改既有檔** | S1 |
| `ros_move_follow_route.py`：加 `/estop` 訂閱 | **改既有檔** | S2 |
| `web/gbm_agent.py`：輪詢＋遙測＋心跳＋失聯自停 | 新增 | S3 S5 |
| `web/command_ledger.py`：持久化、重開機 fail-closed | 新增 | S4 |
| `web/mission_runner.py`：DISPATCH 執行器，可被中斷 | 新增 | S5 |
| `web/site_projection.py`：里程 → segmentId + progress | 新增 | F1 |
| `web/site_edges_mark.py` ＋ `route/site_edges.yaml` | 新增 | F1 B2 |
| `web/leg_planner.py`：站點對 → leg 序列 | 新增 | B2 B4 |
| 路由清理（拿掉 usb0 的死 default route） | 環境 | B1 |
| Jetson 的 repo 改成 git（現在是複製的） | 環境 | — |

**只有兩支既有檔案要動**，其餘都是新檔案，對現有自駕流程零侵入。

---

## 5. 刻意不收（避免範圍膨脹）

| 項目 | 為什麼不是必備 |
|---|---|
| 補示教 A↔C、B↔D | 可以用 A→B→C 接力先跑通；營運前再補 |
| 電池百分比精準校正 | 先送保守線性值並標注未校正，不影響任何流程 |
| 置物艙硬體 | 「看位置＋派車」這兩個核心需求不需要它；但投遞閉環需要 |
| operator console | `route_monitor.py --web` 已經夠用 |
| rosbridge / 瀏覽器直連 | 架構上就不走這條 |
| 5G 專網、車上本地推論 | 與本案無關 |

---

## 6. 驗收矩陣

| 里程碑 | 通過條件（全部要成立） |
|---|---|
| **Phase 0 完成** | F1 校正檔八段齊全；離線回放車子不跳邊；B2 已確認 |
| **可以接上 staging** | B1 連續 10 分鐘不中斷；B3 回的是函式的錯誤不是閘道的；B5 五個值到手 |
| **可以送遙測** | 網站 DB 看得到連續資料；斷網 5 分鐘補送成功且無重複列；F4 對應已談定 |
| **可以遠端派車** | S1–S5 全部完成；B4 payload 帶得到目的地；F3 詞彙表雙方簽過 |
| **可以走完一筆投遞** | F2 狀態推進、F5 預約釋放 —— 兩項都在網站端 |

---

## 7. 這份清單的查證方式

- **實測**：SSH 進 `wheeltec@10.0.11.2` 實際執行（`ip route`、`getent hosts`、`ping -I wlan0`、
  `python3 -V`、`node -v`、`free -m`、`ls /opt/ros/noetic/share`、讀 `wheeltec_robot.cpp`）
- **讀碼**：`git clone` 網站 repo 後逐檔閱讀 —— 五份 migration、`robot-api/index.ts`、
  `gateway/src/*.js`、`contracts/*.json`、`src/map/route-graph.js`、`config.toml`、
  以及本 repo 的 `ros_move_follow_route.py`、`route_monitor.py`、`preflight.py`、
  `reloc_wait.py`、`aurora_map.sh`、`autopilot_test.sh`
- **沒有做的**：沒有真的連上 Supabase（沒有專案、Jetson 也沒有外網），
  所以 B3 的失敗模式是讀 `config.toml` 推得的，**要在真的部署上驗一次**。
