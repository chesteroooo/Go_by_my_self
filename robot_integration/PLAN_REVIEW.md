# 計畫審查：Engineering / Security / DX / Safety

- 日期：2026-08-29
- 受審對象：[`INTEGRATION_PLAN.md`](INTEGRATION_PLAN.md)（第一版）
- 審查方式：`careful` / `guard` / `plan-eng-review` / `cso` 這組 gstack skills **不在本環境的可用 skill 清單中**，
  因此執行等價的人工四輪審查。
- 規則：**所有 P0／P1 必須在進入實機控制前解決。**

| 嚴重度 | 數量 | 狀態 |
|---|---|---|
| P0 | 3 | 全部已修入計畫 v2 |
| P1 | 5 | 全部已修入計畫 v2 |
| P2 | 4 | 已記錄，Phase 對應處理 |

---

## 第一輪 — Engineering

### E-1 🔴 P0：`gbm-agent` 死亡時，`gbm-ros-bridge` 會繼續開車

第一版把 agent 與 bridge 切成兩個 process，卻**沒有定義 agent 消失時 bridge 的行為**。
若 agent 在 DISPATCH 執行中崩潰（OOM、例外、被 kill），bridge 仍持有 `/cmd_vel` 發佈權，
車子會**在無任何上層監督的狀態下把整段路開完**。

這同時違反安全規則 7（accepted ≠ 物理完成）與交接文件 §6.2 的 crash/restart 語意。

**修正**：bridge 必須實作 **deadman watchdog** ——
agent 需每 1 秒送一則 `keepalive`；bridge 連續 `WATCHDOG_TIMEOUT_S = 3` 秒未收到就
**自動執行 idempotent safe-stop 並拒絕新的 `start_leg`**，直到 agent 重新連上並明確重送指令。
socket 斷線本身（EOF）視為立即觸發。

### E-2 🔴 P1：`sequence` 持久化的時機會造成 replay

第一版只寫「持久化 sequence」，沒定義寫入時機。
若**送出後才寫檔**，在送出與寫檔之間崩潰會導致同一個 sequence 被重用 →
server 回 `TELEMETRY_OUT_OF_ORDER`，且該筆 current state 不更新。

**修正**：**先寫檔、再送出**（persist-before-send）。
崩潰只會產生**跳號**，而跳號是安全的 —— server 只要求同一 boot 內單調遞增，不要求連續。
restart 時從檔案讀回的值再 `+1` 起跳。

### E-3 🟠 P1：離線緩衝回補會撞 rate limit

`robot-api` 的 telemetry 上限是 **180/min**（`index.ts:46`）。
第一版說「網路中斷可緩衝，恢復後補送」，但沒限制回補速率。
斷線 10 分鐘 = 600 則緩衝，一次沖出必然 429。

**修正**：
1. 回補速率上限 **2 則/秒**，且優先送最新的一則以最快恢復 marker。
2. 緩衝**有上限**（建議 300 則≈5 分鐘），滿了丟最舊的，不是無限成長。
3. 收到 429 → exponential backoff，**不重試風暴**（交接文件 §9.4）。

### E-4 🟠 P1：`leg_progress → segmentId` 的切分點是**校正資料**，不能用示意圖邊長推導

第一版寫「依 allowedSegmentIds 有序邊列 + route-graph.v4 的邊長比例分配」。
這是錯的：`route-graph.v4.json` 的座標是 **viewBox 1000×650 的示意圖**，
邊長是畫面像素，與實體公尺**沒有任何換算關係**。
用像素比例分配，marker 的移動速度會與真實進度脫節（例如實體 164.7 m 的 A→B
若對應兩條示意邊，切分點該落在實體的哪一公尺，示意圖完全不知道）。

**修正**：每個 leg 的「**實體弧長 → schematic edge 邊界**」切分點是
交接文件 §7 明列的 **calibration 資料**，必須實地量測、記錄誤差、由 owner 簽核，
存進 manifest 而非在程式裡推導。在簽核前，`route` 一律送 `null`（不投影）。

### E-5 🟡 P2：resnap 造成 progress 倒退，公開 marker 會往回跳

`ros_move_follow_route.py` 的 `RESNAP` 機制（偏離 > 2.0 m 持續 1.0 s → 全域重新對線）
會讓 progress 不連續。server 對 `valid`/`degraded` 都會更新 `segment_id/progress`，
所以倒退會直接反映到公開 marker。

**修正**：resnap 觸發後的 `RESNAP_SETTLE_S`（建議 2 s）內，`quality` 降為 `degraded` 並
**不送 `route`**，等對線穩定再恢復。

### E-6 🟡 P2：bridge 重啟後的 leg 狀態

bridge 重啟時可能有一段 DISPATCH 正在執行。bridge 自己不持久化狀態。

**修正**：bridge 重啟後一律 **`idle` + 拒絕聲稱任何 leg 正在執行**；
agent 端該 command 走 E-1／§7 的 `COMMAND_OUTCOME_UNKNOWN` 路徑進 operator reconciliation。

---

## 第二輪 — Security

### S-1 🔴 P0：`start_leg(plan_path)` 是 path traversal／任意檔案載入

第一版的 bridge 介面收 **plan 路徑**。agent 一旦被攻破或有 bug，
就能讓 bridge 載入任意 `.csv`／`.stcm` —— 等同任意路線行駛。

**修正**：bridge **只接受 `legId`**（`^[A-Z]_[A-Z]$` 白名單，八段固定），
路徑由 bridge 自己從**固定的 allow-list 表**解析，並在載入前
**驗證 `.stcm` 與 plan CSV 的 SHA-256 與簽核值相符**，不符則拒絕。
agent 送來的任何路徑字串一律忽略。這是縱深防禦：bridge 不信任 agent。

### S-2 🟠 P1：Unix socket 只靠 file mode 不足，且未定義使用者

第一版寫 `0600`，但 agent（Python 3.12）與 bridge（ROS 環境）可能以不同使用者執行，
`0600` 會直接不通；放寬成 `0666` 則 Jetson 上任何 process 都能開車。

**修正**：建立專用 group `gbm`，agent 與 bridge 皆為其成員；
socket `0660 root:gbm`，目錄 `/run/gbm` 由 systemd `RuntimeDirectory=` 建立並設 `0750`。
bridge 另以 `SO_PEERCRED` 驗證對端 uid 屬於允許清單。

### S-3 🟠 P1：telemetry 含 raw pose，debug log 會外洩精準座標

telemetry envelope 的 `pose.x/y/heading` 是真實 SLAM 座標。
若 agent 以 DEBUG 等級記錄送出的 envelope，精準座標就落到 log 檔，
違反安全規則 9（精準 SLAM 座標不得出現在一般 log）。

**修正**：
1. 統一 log 出口強制過濾 `pose`、`token`、`authorization`、`x`、`y`、`heading`。
2. log 只記 `segmentId`、`progress`、`quality`、`sequence`。
3. Phase 1 的測試矩陣加入 **log/ledger secret+PII scan**（已列為案例 13），
   並擴充為同時掃精準座標。

### S-4 🟡 P2：`route-validation:{id}` Realtime topic 會送 raw pose 到 operator 瀏覽器

`safe_route_job_projection` 的 `diagnostics` 含 `frameId/x/y/heading/bootId/sequence`，
`route.lateralM` 也在內。訂閱受 `can_access_realtime_topic` 限制為
`is_active_operator('operator')`，**設計上正確**（規則 11 允許受保護 operator diagnostics）。

但這代表 **operator workspace 是受保護介面**：
- 不得與公開四站地圖共用同一頁面或同一 bundle 路徑；
- 不得截圖外流；
- operator 權限撤銷必須即時生效（Phase 4 需以 revoked operator 實測）。

**已確認公開 delivery projection 不含 raw pose**（只有 `segmentId/progress/connectivity/positionQuality`）。

### S-5 🟡 P2：systemd `EnvironmentFile` 的 token 可被 `systemctl show` 讀到

**修正**：改用 systemd `LoadCredential=`／`SetCredential=`，或由 process 自行讀取
`0640 root:gbm` 的 token 檔；避免 token 進入 unit 的 environment block。

---

## 第三輪 — DX

### D-1 🔴 P1：Mock ROS bridge 必須是 Phase 1 交付，不是 Phase 2

第一版把 mock 放在 Phase 2。但盤點已證實**這台開發機連不到車（U1）**，
若 mock 排在 Phase 2，Phase 1 完成後開發就會完全停擺，等 U1 解除。

**修正**：`ros_bridge/mock_bridge.py` 提前為 **Phase 1 交付**。
它實作與真 bridge 完全相同的 socket 協定（含 deadman watchdog），
但不 import `rospy`、不控制任何硬體。
如此 Phase 1／Phase 3 的整條資料鏈都能在無車環境開發與測試。

**命名紀律**：檔名、class 名、log 都必須明確寫 `mock`，
且 `GATEWAY_DEPLOY_ENV=production` 時**拒絕啟動**（比照 `agent.py:172`）。
絕不改名後當實機 adapter（安全規則 5）。

### D-2 🟡 P2：兩個 Python 版本的操作負擔

**修正**：提供 `robot_integration/Makefile`：
`make setup`（建立兩個 venv）、`make test`（跑 contract + bridge 測試）、
`make dev`（agent + mock bridge 一起起）、`make lint`。
並把 `PYTHON=` 的路徑寫進 `.envrc.example`。

### D-3 🟡 P2：contract.py 的同步機制要可驗證

`contract.py` 從網站 repo 複製過來，容易 drift。

**修正**：`make verify-contract` 比對本地副本與 pinned SHA 的檔案 hash，不符即失敗；
納入車端 CI。

---

## 第四輪 — Safety

### SA-1 🔴 P0：網站 CANCEL 的實際延遲必須量化並公告，不能只寫「不是 e-stop」

第一版正確寫了「CANCEL 不是 emergency stop」，但沒有給**數字**。
實際路徑是：operator 點擊 → RPC → outbox → **agent polling（預設 2 s 週期）** →
HTTP → bridge → safe-stop。保守估計 **3–6 秒**。
以 `MAX_SPEED_V = 0.6 m/s` 計，車在收到 CANCEL 前會再前進 **約 2–4 公尺**。

**修正**：
1. 這個數字必須寫進 Physical GO checklist 與現場簡報，讓 operator 知道 CANCEL 不能用來避碰。
2. Phase 5 必須**實測**這個延遲並記錄，不是估算。
3. 唯一的即時手段是**實體 e-stop**（U2 仍未確認 → Phase 6 硬阻塞）。

### SA-2 🟠 P1：Phase 6 的速度必須降下來，不能沿用 0.6 m/s

`ros_move_follow_route.py` 目前 `MAX_SPEED_V = 0.6`（註解寫明是「現場測試提速」，原值 0.2）。
交接文件 §8.2 要求第一次 supervised 測試「低速／robot owner 核准設定」。

**修正**：Phase 6 第一段以 **`MAX_SPEED_V` 明確調降（建議回到 0.2 m/s）並由 robot owner 書面核准**；
搭配 SA-1，0.2 m/s 下 CANCEL 延遲對應的滑行距離降到約 0.6–1.2 m，且步行人員跟得上。

### SA-3 🟠 P1：safe-stop 不得包含倒車

route README 明載「路線是方向性的，**逆向會失去視覺重定位**」。
若 safe-stop 或任何復原程序包含倒車，會同時失去定位與路線參考。

**修正**：safe-stop 的定義**只允許「原地煞停並保持位姿」**。
任何需要移動的復原一律由現場人員手動處理，不由 adapter 自動執行。
U3（safe-stop 實際語意）確認時必須明確排除倒車。

### SA-4 🟡 P2：換圖期間車輛靜止 60–80 秒

每段之間要載入 `.stcm` + 重定位，車會在戶外**靜止超過一分鐘**且位姿暫停。

**修正**：
1. 這段期間 `vehicleState=preparing/localizing`、`quality=invalid`、公開顯示「準備下一段路線」（計畫 §4.4 已定義）。
2. 現場 operator 必須知道這是正常行為，避免誤判為當機而去推車。
3. Phase 6 第一輪**只跑單段**，天然避開換圖；多段要等單段證據齊全（交接文件 §8.2 第 5 點）。

### SA-5 🔴 P0：修改 `ros_move_follow_route.py` 可能破壞既有的鍵盤 e-stop

Phase 2 要在這支現役控制程式加入 `start_leg`/`cancel`/`leg_status`。
這支程式目前是**唯一的停車手段**（空白鍵）。改壞它 = 失去最後一道人為保護。

**修正**：
1. 加入介面時，**鍵盤迴圈與所有既有安全保護（POSE_TIMEOUT、MAX_LATERAL、RESNAP、START_GRACE）一行都不動**，只做新增。
2. Phase 2 的 wheels-off 驗證必須**明確包含一項**：`start_leg` 執行中按空白鍵，
   `/cmd_vel` 立即歸零 —— 這一項不過就 NO-GO。
3. 該檔案的變更走**獨立 PR、獨立 review**，不與其他變更混在一起。

---

## 未解決 / 需人類決定

| # | 項目 | 需要誰 |
|---|---|---|
| 1 | U1 Jetson 連線路徑 —— **阻塞 Phase 2 之後全部** | robot owner |
| 2 | U2 實體 e-stop 是否存在 —— **阻塞 Phase 6** | safety owner |
| 3 | U3 safe-stop 語意（須排除倒車，見 SA-3） | robot owner |
| 4 | E-4 的實體→示意切分點 calibration | robot team + 網站 graph owner |
| 5 | SA-2 的核准速度值 | robot owner |
| 6 | U8 A–D 對四站 mapping | robot team + 校方 |

## 結論

**不得進入實機控制。** 3 個 P0（E-1 deadman、S-1 path traversal、SA-5 e-stop 迴歸）
與 5 個 P1 已全部修入計畫 v2，但**修正只存在於文件**，尚未實作與驗證。

Phase 1（車端 contract + dry-run + mock bridge）**GO**，因為它不連車、不控制硬體。
Phase 2 之後全部 **NO-GO**，首要阻塞是 U1。
