# 車端整合實作計畫（Phase 1–6）— v2

> v2 已套用 [`PLAN_REVIEW.md`](PLAN_REVIEW.md) 的 3 個 P0 與 5 個 P1 修正。

- 撰寫日期：2026-08-29
- Pin 的網站 contract SHA：**`acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d`**
- 前置盤點：[`ROBOT_INVENTORY.md`](ROBOT_INVENTORY.md)
- 現況：**Supervised route validation = NO-GO**（14 項 GO gate 中 12 項紅燈）

---

## 1. 已確認 facts（可據以設計）

1. 網站 contract v2 已凍結且可驗證：schemas、fixtures、checksum、fail-closed 全部在本機重現成功（39 Vitest / 5 Python / `npm run check` exit 0）。
2. `routeGraphVersion=ndhu-four-stop-route-v4`、checksum 已**獨立重算驗證**一致。
3. Server 端語意已由 migration 明確定義（見 §3），車端只需符合，不需自行決定。
4. Physical gate 目前在 **manifest、DB、Python agent、Node gateway 四處**都是關閉狀態，四道都要簽核才會開。
5. 車端 repo 有八段示教路線與 Aurora 工具鏈，**但沒有可程式化的控制介面**。
6. ROS Noetic 的 `rospy` 綁 Python 3.8；contract harness 要求 Python 3.10+。**兩者不可共處同一 interpreter。**

## 2. UNKNOWN（阻塞設計定案的項目）

> 已用 2026-08-27 的 Jetson 實測記錄消掉數項（詳見盤點 §2.0、§5）。以下是**仍然開放**的。

| # | UNKNOWN | 阻塞什麼 | 需要誰回答 |
|---|---|---|---|
| **U0** | 🔴 **車輛沒有外網**：兩條 default route 上游都死（5G dongle 閘道 `10.0.11.254` 回 ping 但不轉發；wlan0 的 AP 已消失） | **Phase 4 之後**（Phase 1–3 見 §2.2） | 網路 owner |
| ~~U1~~ | ✅ **已解除**（2026-08-29）。原因是 Windows RNDIS 的 ARP entry `Stale`，重新解析後 ssh 立即可用。Jetson uptime 8 天，一直是活的 | — | — |
| ~~U9~~ | ✅ **已解除**。八段 `.stcm` SHA-256 已在 Jetson 實算，見盤點 §0.5 | — | — |
| U2 | 🔴 **實體 e-stop 是否存在**、owner、觸發與復原 | Phase 5／6 全部 | safety owner |
| U3 | safe-stop 語意（提案「零速+殺循跡節點」是否安全？**須排除倒車**） | adapter `cancel()` | robot owner |
| U5 | heading 零點方向（單位公尺／yaw 逆時針為正已知） | route projection | 實機量測 |
| U6 | Pose 頻率：launch 設 20 Hz vs 實測 ~15 Hz | stale 門檻 | 實機量測 |
| U8 | A/B/C/D 對 `LIBRARY/ADMIN/HSS1/HSS2` | 整個 physical mapping | robot team + 校方 |
| U9 | 八段 `.stcm` 的 SHA-256（檔案在 Jetson，本機無法算） | manifest 簽核 | Jetson 上計算 |
| U10 | 障礙偵測接入自駕安全鏈（目前**未接**） | fault states | robot owner |
| U11 | 現場 operator／incident contact 具名 | Physical GO | 專題 owner |
| U12 | 最大可接受 command latency | 逾時參數 | robot owner |
| U13 | 低電量策略（`PowerVoltage` topic 已存在，策略未定義） | 安全行為 | robot owner |

**U1 與 U9 已解除，實機盤點已完成**（見盤點 §0.5）。
**U0 仍在，但它只擋 Phase 4 之後** —— 見下方 §2.2。

### 2.2 外網到底擋住哪些階段？

| Phase | 需要車輛外網？ | 理由 |
|---|---|---|
| 1 車端 contract + dry-run + mock bridge | **不需要** | 全部在 Jetson 本機跑，不連任何外部服務 |
| 2 Aurora/ROS adapter | **不需要** | 只跟本機 ROS／Aurora 對話。需要的是**車**（U1 已解除），不是網路 |
| 3 Telemetry / projection **邏輯** | **不需要** | map matching、bootId/sequence、quality 判定都是本機運算，可用固定 pose 樣本做單元測試 |
| 3 端到端 telemetry **鏈路測試** | **不需要外網，但需要一個車端搆得到的 control plane** | 見下方兩個選項 |
| 4 Production-shaped staging | 🔴 **需要** | 必須連 hosted Supabase（`*.supabase.co`） |
| 5／6 實機驗證 | 🔴 **需要** | 同上 |

**Phase 3 端到端測試的兩個選項**（都不需要車輛外網）：

- **選項 A（建議）：control plane 跑在這台 PC，Jetson 走 USB 網段連過來。**
  Jetson `10.0.11.2` 與 Windows `10.0.11.7` 同在 `10.0.11.0/24`，實測互 ping 通。
  ⚠ **但服務不能跑在 WSL 裡** —— CLAUDE.md 已記載 WSL NAT 下車端無法連入 WSL。
  需要跑在 Windows 上，或用 `netsh interface portproxy` 轉發（需系統管理員）。
- **選項 B：在 Jetson 上跑一個 localhost 的 stub control plane**（實作相同的 5 個 endpoint）。
  ⚠ 這**不是** production-shaped，**絕不可**當成 staging 證據；只用來開發與跑故障案例。

**結論：U0 不擋下一步。** 現在能做的是 Phase 1 →（U1 已解除）Phase 2 → Phase 3。
外網要在**進 Phase 4 之前**解決，可行途徑：恢復 5G dongle 的數據服務、
把 wlan0 接到手機熱點或校園 Wi-Fi、或由 PC 對 USB 網段做 NAT/ICS。

### 2.1 🔴 P0（新增）：Jetson 的部署形態本身要先修

前一輪實測顯示三件事會直接卡住 Phase 1：

| 發現 | 影響 | Phase 1 對策 |
|---|---|---|
| **Jetson 沒有 Node.js** | Node gateway simulator **不能**在車上跑 | 車端一律走 Python 路線（本計畫已如此設計） |
| **Jetson 只有 Python 3.8** | contract harness 需 3.10+，車上沒有 | 安裝 **ARM64 版 Python 3.12**（本 PC 已用 x86_64 版驗證此作法） |
| **`~/Go_by_my_self` 不是 git repo** | **無法 pin commit、無法追版本** | 先改成正規 checkout，否則「pin 網站 contract SHA」在車端無從落實 |

---

## 3. 系統資料流（依 server 端實際實作繪製）

```
[瀏覽器]
  只送 intent：{schemaVersion, intent, expectedVersion, idempotencyKey, deliveryId}
  ── 無任何 direct insert/update；不得直連 ROS/MQTT/Aurora
        │
        ▼
[Supabase trusted RPC]  execute_delivery_intent / create_route_validation_job
  單一 transaction 內重新確認 sender、version、precondition、reservation、
  physical gate（route_validation_enabled + mapping_approved）
  gate 未過 → PHYSICAL_CAPABILITY_DISABLED / PHYSICAL_MAPPING_UNAPPROVED
        │
        ▼
[command outbox]  public.vehicle_commands (status=queued)
        │  GET /api/v1/robot/commands?vehicleId=   （車端 outbound polling，僅此方向）
        ▼
[車端 gbm-agent]（Python 3.12）
  contract 驗證 → ledger → accepted event → 背景執行
        │  Unix socket (loopback only, newline-JSON)
        ▼
[車端 gbm-ros-bridge]（Python 3.8 + rospy）
  ├─ Aurora: sync_set_stcm / relocalization / robot_pose / relocalization_status
  └─ 循跡: start_leg / cancel / leg_status  （★Phase 2 新增介面）
        │
        ▼ 真正完成訊號
[gbm-agent]  completed / failed event  →  POST /commands/{id}/events
[gbm-agent]  telemetry v2 每秒          →  POST /api/v1/robot/telemetry
        │
        ▼
[Supabase]  process_robot_command_event / ingest_robot_telemetry_v2
  server 產生 receivedAt；boot/sequence ordering；allowed segment 檢查
  → 不合 → TELEMETRY_OUT_OF_ORDER / ROUTE_SEGMENT_NOT_ALLOWED（不覆寫 current state）
        │
        ▼
[safe projection]  delivery_progress_current / safe_route_job_projection
  公開只含 segmentId + progress + connectivity + quality
  raw x/y、bootId、sequence 只在 `diagnostics`（受保護 operator 視圖）
        │
        ▼
[private Realtime Broadcast]  delivery:{id} / route-validation:{id}
        │  reconnect 必須 snapshot-first → subscribe → 依 version 去重
        ▼
[網站四站 SVG]  marker 沿 canonical SVG path geometry 移動
```

### 3.1 車端必須遵守的 server 既有語意（不可自行發明）

| 來源 | 語意 |
|---|---|
| `ingest_robot_telemetry_v2` | `route.legId` 必須等於目前 leg 的 `leg_id`，否則 `ROUTE_SEGMENT_NOT_ALLOWED` |
| 同上 | `segmentId` 不在 `leg_row.allowed_segment_ids` 時，**server 會自動把 quality 改成 `off_route` 並開 fault**，不是拒收 |
| 同上 | 同 boot 且 `sequence <= current` → `TELEMETRY_OUT_OF_ORDER`，raw 仍記錄，current 不更新 |
| 同上 | 換 boot 但 `observed_at` 較舊、或該 bootId 曾出現過 → 同樣 `TELEMETRY_OUT_OF_ORDER`（退休 boot replay 防護） |
| 同上 | `quality in ('valid','degraded')` 才更新 `segment_id/progress`；`invalid`/`off_route` **保留舊值** |
| `process_robot_command_event` | `evidence` 會被剝除 `rawPose/token/authorization/phone/email/credential` |
| 同上 | `expires_at <= now()` 且 event=`accepted` → `COMMAND_EXPIRED` |
| 同上 | DISPATCH `completed` 且是最後一段 → route job `completed`；**validation job 不會產生 delivery completed** |
| `reconcile_robot_runtime` | pg_cron 每 10 秒跑；>10 s → `stale`，>60 s → `offline` |

---

## 4. Aurora／ROS adapter 設計

### 4.1 進程切分（解 Python 版本衝突）

```
systemd: gbm-agent.service          Python 3.12  (無 rospy)
   ├─ contract.py（沿用網站 repo，pin SHA）
   ├─ control-plane HTTP client
   ├─ durable ledger + persisted bootId/sequence
   ├─ telemetry sender
   └─ RosBridgeClient ──┐  每 1 s 送 keepalive
                        │  /run/gbm/ros-bridge.sock
                        │  SOCK_STREAM, 0660 root:gbm
                        │  目錄 /run/gbm 由 systemd RuntimeDirectory= 建立，0750
                        │  bridge 端以 SO_PEERCRED 驗證對端 uid 在允許清單內
                        │  不綁任何網路介面（無監聽埠）
systemd: gbm-ros-bridge.service     Python 3.8 + rospy
   ├─ DeadmanWatchdog   ★ 見下方 4.1.1
   ├─ AuroraFacade      (robot_pose / system_status / relocalization_status / stcm services)
   └─ RouteFollowerFacade (start_leg / cancel / leg_status)
```

### 4.1.1 🔴 Deadman watchdog（P0 / 審查 E-1）

**agent 死掉時，bridge 絕不能繼續開車。**

- agent 每 **1 s** 送一則 `keepalive`。
- bridge 連續 **3 s** 未收到 → 立即執行 idempotent safe-stop，並拒絕新的 `start_leg`，
  直到 agent 重新連上並明確重送指令。
- socket EOF（agent process 消失）→ **立即觸發**，不等逾時。
- bridge 自己重啟後一律回 `idle`，**不聲稱任何 leg 正在執行**（審查 E-6）；
  該 command 由 agent 走 §7 的 `COMMAND_OUTCOME_UNKNOWN` 進 operator reconciliation。

**為何不合併**：`rospy` 只在系統 Python 3.8 可用；contract harness 硬性要求 3.10+。
合併就得二選一放棄，兩個都不能放棄。切開的額外好處是 rospy 崩潰不會拖垮 command ledger。

**為何用 Unix socket 而非 TCP**：不開任何監聽埠，符合「瀏覽器禁止直連車輛控制器」的同一條邊界原則。

### 4.2 `HardwareAdapter` 介面（實作交接文件 §6.2）

```python
class AuroraRosAdapter:
    def execute(self, command: dict) -> dict:   # state=completed|failed|rejected + allow-listed evidence
    def telemetry(self) -> dict:                # 目前物理狀態，供組 telemetry v2
    def health(self) -> dict:                   # controller/localization readiness（無 secret、無精準位姿）
    def cancel(self) -> dict:                   # idempotent safe-stop，可與 execute 並行
```

必須 thread-safe：`execute()` 在 worker thread 跑 3–8 分鐘，`cancel()` 由 polling thread 呼叫。

### 4.3 各 command 的語意

| Command | 行為 |
|---|---|
| `DISPATCH` | ①驗證目前 leg 的 `.stcm` checksum 與 manifest 一致 ②若需換圖 → `sync_set_stcm` ③`reloc_wait` 模式重定位（**先訂閱、確認接上發佈者、再送請求**；並用位姿跳變 >1.0 m 作佐證） ④重定位成功才 `start_leg` ⑤等 controller 回報真正到達 → `completed` |
| `CANCEL` | **不檢查 vehicle state**（契約明文禁止 racing precondition）。直接呼叫 idempotent safe-stop；重複呼叫必須安全 |
| `RETURN_TO_BASE` | **`rejected` + `errorCode=COMMAND_TYPE_UNSUPPORTED`**，直到 robot team 證明並簽核 |
| `OPEN_COMPARTMENT` | **`rejected`**，無硬體能力。禁止回 synthetic completed |

⚠ **`completed` 的唯一合法來源**：`leg_status` 回報 `done=True`（PurePursuit 的到達判定）**且**車輛已停止。
process exit code 不算完成證據。

### 4.4 換圖／重定位期間的狀態

| 階段 | `vehicleState` | `quality` | 公開 marker |
|---|---|---|---|
| 載入 `.stcm`（60–80 s，位姿暫停） | `preparing` | `invalid` | 不更新，顯示「準備下一段路線」 |
| 重定位中 | `localizing` | `invalid` | 同上 |
| 重定位成功、尚未起步 | `localizing`→`idle` | `degraded`→`valid` | 恢復更新 |
| 行駛中 | `moving` | 依橫向誤差 | 更新 |
| safe-stop 後 | `safe_stopped` | 維持 | 凍結 |

### 4.5 🔴 Phase 2 必須新增的循跡控制器介面（P0）

現況只有 CLI + 鍵盤（見盤點 §4.3）。需在**不破壞既有鍵盤 e-stop 與安全保護**的前提下加入：

- `~/start_leg` (service)：**只收 `legId`**（白名單 `^[A-Z]_[A-Z]$`，八段固定）。
  🔴 **絕不接受路徑字串**（審查 S-1：否則 agent 被攻破即等同任意路線行駛）。
  plan 與 `.stcm` 路徑由 bridge 自己從固定 allow-list 解析，
  並在載入前**驗證 SHA-256 與簽核值相符**，不符則拒絕。bridge 不信任 agent。
- `~/cancel` (service)：idempotent safe-stop，任何時刻可呼叫
- `~/leg_status` (topic, 20 Hz)：`{state, done, lateral_m, remain_m, progress, pose_age_s, reason}`

既有的 `POSE_TIMEOUT=1.5s` 停車、橫向 `>3.0 m` 持續 `1.0 s` 停車、`RESNAP` 重新對線、
空白鍵 e-stop、`q` 結束**全部保留**，並在 `leg_status.reason` 中結構化回報。

🔴 **P0 迴歸紀律（審查 SA-5）**：這支程式目前是**唯一的人為停車手段**。
1. 只做**新增**，鍵盤迴圈與四項既有保護（`POSE_TIMEOUT` / `MAX_LATERAL` / `RESNAP` / `START_GRACE`）**一行都不動**。
2. Phase 2 wheels-off 驗證**必須包含**：`start_leg` 執行中按空白鍵 → `/cmd_vel` 立即歸零。**此項不過即 NO-GO。**
3. 此檔變更走**獨立 PR、獨立 review**，不與其他變更混在一起。

---

## 5. Telemetry sender 設計

每秒一則（`ROBOT_TELEMETRY_INTERVAL_MS=1000`），符合 `telemetry.schema.json`：

| 欄位 | 來源 |
|---|---|
| `schemaVersion` | 固定 `2` |
| `vehicleId` | env `ROBOT_VEHICLE_ID` |
| `bootId` | **每次 process boot 產生一個 UUID 並固定**；寫入 state 檔供稽核 |
| `sequence` | 同 boot 內嚴格單調遞增；**先寫檔、再送出**（persist-before-send，審查 E-2）。崩潰只產生**跳號**，跳號是安全的；send-then-persist 會 replay 同一號碼並被 server 拒 |
| `messageId` | 每則 UUID |
| `observedAt` | ROS 時間轉 UTC ISO-8601；**`receivedAt` 絕不由車端送** |
| `vehicleState` | 見 §4.4 對照表 |
| `pose` | `frameId` = 該段的 `aurora_map` 標識；x/y/heading 來自 `robot_pose`。**只進受信任 server，公開層永不出現** |
| `speedMps` | `/cmd_vel` 實際下發值或輪速回授 |
| `battery` | `voltageV`：訂閱 **`PowerVoltage` (`std_msgs/Float32`, 伏特)**（2026-08-27 實測存在）。**`percent` 在曲線校正前一律 `null`** |
| `quality` | `valid` / `degraded`（重定位剛收斂、位姿抖動）/ `invalid`（換圖、位姿逾時）/ `off_route`（橫向超限） |
| `route` | 由 §6 的 map matching 產生；換圖期間送 `null` |

**離線緩衝**（審查 E-3）：`robot-api` 的 telemetry 上限是 **180/min**，
斷線 10 分鐘會累積 600 則，一次沖出必然 429。因此：

1. 緩衝**有上限**（建議 300 則 ≈ 5 分鐘），滿了丟最舊的，不無限成長。
2. 回補速率上限 **2 則/秒**，且**優先送最新一則**以最快恢復 marker。
3. 收到 429 → exponential backoff，**不重試風暴**。

**退休 boot 或倒退 sequence 絕不倒寫 current state** —— server 回 `TELEMETRY_OUT_OF_ORDER` 時，
車端**只記錄、不重設、不重試**。

**Log 紀律（審查 S-3）**：telemetry 含真實 SLAM 座標。
統一 log 出口**強制過濾** `pose` / `x` / `y` / `heading` / `token` / `authorization`；
log 只留 `segmentId` / `progress` / `quality` / `sequence`。

---

## 6. Map matching / route projection 設計

**在車端完成，網站只收 `segmentId + progress`。**

```
robot_pose (aurora_map, 該段自己的座標系)
   │
   ├─ 1. 投影到 plan_X_Y.csv 折線：最近點 + 累積弧長
   │      → leg_progress ∈ [0,1]，lateralM = 到折線的垂距
   │      （README 已驗證：位姿與路線套用同一剛體變換，距離不變，誤差 < 0.5 mm）
   │
   ├─ 2. leg_progress → schematic segment
   │      ★ 依該 leg 已簽核的 allowedSegmentIds 有序邊列 + **已校正的實體弧長切分點**
   │      → segmentId + segment 內的 progress ∈ [0,1]
   │
   └─ 3. 送出前自我檢查（fail closed）
          segmentId ∈ allowedSegmentIds ?  否 → quality=off_route，不更新公開 marker
          legId == 目前 DISPATCH 的 legId ? 否 → 不送 route（送 null）
          checksum/version 與 pin 值相同 ?   否 → 停止送 telemetry 並開 fault
```

🔴 **P1（審查 E-4）：切分點是校正資料，不能用示意圖邊長推導。**
`route-graph.v4.json` 的座標是 **viewBox 1000×650 的示意圖**，邊長是畫面像素，
**與實體公尺沒有任何換算關係**。用像素比例分配，marker 速度會與真實進度脫節。
「實體弧長 → schematic edge 邊界」的切分點是交接文件 §7 明列的 **calibration 資料**：
必須實地量測、記錄誤差、由 owner 簽核並存入 manifest。
**簽核前 `route` 一律送 `null`（不投影）。**

⚠ **進度視窗只往前找**（沿用 `ros_move_follow_route.py` 的 `PurePursuit` 進度記憶），
避免重定位收斂時位姿一跳就把 progress 拉回上一段。
橫向偏離 > `RESNAP_M` 持續 `RESNAP_HOLD_S` 才重新全域對線。

⚠ **resnap 後的 marker 倒退（審查 E-5）**：resnap 會讓 progress 不連續，
而 server 對 `valid`/`degraded` 都會更新 `segment_id/progress`，倒退會直接反映到公開 marker。
→ resnap 觸發後 `RESNAP_SETTLE_S`（建議 2 s）內 `quality` 降為 `degraded` 且**不送 `route`**，穩定後恢復。

⚠ **A–D 與 raw x/y 只能出現在受保護 operator diagnostics**（server 的 `safe_route_job_projection.diagnostics`），
公開 SVG 只有四站與 `segmentId + progress`。

---

## 7. Command ACK 與 restart recovery

修正盤點 §6 的缺陷 1、2：

```python
# restart 後遇到 accepted 但無 finalEvent、且不在 active set
final = command_event(command, "failed", seq,
                      evidence={"recovery": "operator_reconciliation_required"},
                      error_code="COMMAND_OUTCOME_UNKNOWN")
```

與 `gateway/src/worker.js:51-64` 對齊。**不得猜 completed。**

`sequence` 與 `bootId` 一起持久化到 state 檔（原子寫入：tmp + rename，`0600`）：

```json
{"bootId": "<uuid>", "commandSequence": 41, "telemetrySequence": 1203}
```

ledger 與 state 檔**必須不含 token、PII、精準座標**（納入 Phase 1 的 log/secret scan）。

---

## 8. Credential / TLS 設計

**車端只持有**（交接文件 §5.2）：

```
CONTROL_PLANE_URL, ROBOT_VEHICLE_ID, ROBOT_CLIENT_ID=gbm-01,
ROBOT_CLIENT_TOKEN, SUPPORTED_CONTRACT_VERSION=2, GATEWAY_DEPLOY_ENV=staging,
PYTHON_AGENT_LEDGER=/var/lib/go-by-myself/python-agent-ledger.json
```

- **車端絕不持有 `SUPABASE_SECRET_KEY`**（只留在 Edge）。
- 存放（審查 S-5）：**改用 systemd `LoadCredential=`／`SetCredential=`**，
  或由 process 自行讀取 `0640 root:gbm` 的 token 檔。
  **避免 `EnvironmentFile=`** —— 其內容可被 `systemctl show` 讀出。
- 不進 git、不進 `.env.example`、不進 log、不進截圖。
- **mTLS 目前 NOT READY**：`ROBOT_CERT_PATH`／`ROBOT_PRIVATE_KEY_PATH` 欄位存在但 transport 未接（盤點缺陷 4）。
  在完成 client certificate transport + rotation/revoke 演練前，**明確標示為單向 TLS**，不得宣稱雙向。
- rotation／revoke runbook 需在 Phase 4 由 staging owner 具名並演練。

---

## 9. 測試矩陣

### Phase 1（純 contract，不連車）

| # | 案例 | 期望 |
|---|---|---|
| 1 | 正向 fixtures | accepted → completed 兩筆分離事件 |
| 2 | unknown schema major version | `COMMAND_VERSION_UNSUPPORTED` |
| 3 | wrong vehicleId | `COMMAND_VEHICLE_MISMATCH` |
| 4 | wrong routeGraphChecksum | `ROUTE_VERSION_MISMATCH` |
| 5 | leg 不在 manifest | `ROUTE_SEGMENT_NOT_ALLOWED` |
| 6 | manifest 未核准 | `PHYSICAL_CAPABILITY_DISABLED` |
| 7 | expired command | `COMMAND_EXPIRED` |
| 8 | duplicate commandId | 不重做，重送既有 final event |
| 9 | CANCEL 帶 preconditions | `COMMAND_SCHEMA_INVALID` |
| 10 | restart + accepted 無 final | **`COMMAND_OUTCOME_UNKNOWN`**（新增） |
| 11 | restart 後 sequence | 不歸零（新增） |
| 12 | 長時間 DISPATCH 中 CANCEL | CANCEL 被接收並執行 |
| 13 | ledger / log secret + PII + 精準座標掃描 | 無 token、PII、raw x/y |
| 13b | mock bridge deadman | 殺掉 agent → mock bridge 3 s 內 safe-stop（審查 E-1） |
| 13c | `start_leg` 收路徑字串 | 拒絕；只接受白名單 `legId`（審查 S-1） |
| 13d | `GATEWAY_DEPLOY_ENV=production` + mock bridge | 拒絕啟動（審查 D-1） |

> **Phase 1 已包含 `mock_bridge.py`**（審查 D-1）：實作與真 bridge 完全相同的 socket 協定
> （含 deadman watchdog），但不 import `rospy`、不控制硬體。
> 因為 U1 未解除、開發機連不到車，沒有 mock 則 Phase 1 之後開發完全停擺。
> **命名紀律**：檔名／class／log 一律明寫 `mock`，且 `production` 環境拒絕啟動 —— 絕不改名後當實機 adapter。

### Phase 2（真 ROS bridge / wheels-off，不移動）

| # | 案例 | 期望 |
|---|---|---|
| 14 | `RETURN_TO_BASE` | `rejected` |
| 15 | `OPEN_COMPARTMENT` | `rejected`（非 synthetic completed） |
| 16 | controller disconnect | `failed` + fault |
| 17 | localization timeout | `failed`，不猜 completed |
| 18 | safe-stop 失敗 | **`failed`/fault，不得回 cancelled success** |
| 19 | `cancel()` 重複呼叫 | idempotent |
| 20 | thread-safety（execute 與 cancel 並行） | 無 race |
| 20b | 🔴 `start_leg` 執行中按空白鍵 | `/cmd_vel` 立即歸零（審查 SA-5，**不過即 NO-GO**） |
| 20c | 殺掉 agent（真 bridge） | 3 s 內 safe-stop（審查 E-1） |
| 20d | `.stcm`/plan checksum 不符 | bridge 拒絕載入（審查 S-1） |

### Phase 3（telemetry 鏈）

| # | 案例 | 期望 |
|---|---|---|
| 21 | boot 更新 | 舊 boot 退休 |
| 22 | sequence 倒退 | `TELEMETRY_OUT_OF_ORDER`，current 不變 |
| 23 | 舊 boot replay | 同上 |
| 24 | segment 不在 allowed | server 轉 `off_route`，公開 marker 不更新 |
| 25 | quality=invalid | 保留 last-known-good |
| 26 | 10 s / 60 s | `stale` / `offline` |
| 27 | 換圖期間 | 顯示「準備下一段路線」 |
| 28 | reconnect | snapshot → subscribe → 依 version 去重 |
| 29 | 公開 payload 掃描 | **無 raw x/y、無 A–D、無 lateralM** |
| 30 | battery 未校正 | `percent === null` |
| 31 | RWD 檢查 | 320px / 390px / desktop / reduced-motion |
| 32 | 離線 10 分鐘後回補 | 不觸發 429；速率 ≤ 2/s；緩衝上限生效（審查 E-3） |
| 33 | resnap 期間 | `degraded` 且不送 route，marker 不倒退（審查 E-5） |
| 34 | calibration 未簽核 | `route` 送 `null`，不投影（審查 E-4） |

### Phase 5（靜態硬體，車不動或輪子架空）

錯 token / 錯 vehicle / 錯 checksum / expired、accepted-completed 分離、
telemetry 與網站地圖同步、長時間 command 中 CANCEL、disconnect 與 restart recovery。

🔴 **必測並記錄實測值（審查 SA-1）**：從 operator 點擊 CANCEL 到 `/cmd_vel` 歸零的**端到端延遲**。
這是估算 3–6 s，**必須以實測取代估算**，並寫進現場簡報。

---

## 10. Rollback / kill-switch（四道獨立）

| 層 | 機制 | 生效速度 |
|---|---|---|
| 1 | **實體 e-stop**（U2 未確認 → **Phase 6 硬阻塞**） | 立即 |
| 2 | `systemctl stop gbm-agent gbm-ros-bridge` | 秒級 |
| 3 | DB：`vehicles.route_validation_enabled=false` → RPC 拒發新 command | 下一次 intent |
| 4 | manifest：`capabilityEnabled=false` → agent 端 `PHYSICAL_CAPABILITY_DISABLED` | 下一次 DISPATCH |

### 10.1 🔴 網站 CANCEL 的實際延遲（審查 SA-1）

**網站 CANCEL 不是 emergency stop**，而且必須把數字講清楚，不能只寫一句警語。

實際路徑：operator 點擊 → RPC → outbox → **agent polling（預設 2 s 週期）** → HTTP → bridge → safe-stop。
保守估計 **3–6 秒**。以目前 `MAX_SPEED_V = 0.6 m/s` 計，車在收到 CANCEL 前**還會前進約 2–4 公尺**。

1. 這個數字必須寫進 Physical GO checklist 與現場簡報 —— **CANCEL 不能用來避碰**。
2. Phase 5 必須**實測**並以實測值取代估算。
3. 唯一即時手段是**實體 e-stop**（U2 未確認 → Phase 6 硬阻塞）。

### 10.2 🟠 Phase 6 速度必須降下來（審查 SA-2）

`ros_move_follow_route.py` 目前 `MAX_SPEED_V = 0.6`（註解寫明是「現場測試提速」，原值 0.2）。
交接文件 §8.2 要求第一次 supervised 測試用「低速／robot owner 核准設定」。

→ Phase 6 第一段**明確調降（建議回 0.2 m/s）並取得 robot owner 書面核准**。
0.2 m/s 下，SA-1 的滑行距離降到約 **0.6–1.2 m**，且步行隨車人員跟得上。

### 10.3 🟠 safe-stop 不得包含倒車（審查 SA-3）

route README 明載「路線是方向性的，**逆向會失去視覺重定位**」。
→ safe-stop 的定義**只允許「原地煞停並保持位姿」**。
任何需要移動的復原一律由現場人員手動處理，adapter 不自動執行。
U3 確認時必須明確排除倒車。

### 10.4 🟡 換圖期間車輛靜止 60–80 秒（審查 SA-4）

每段之間載入 `.stcm` + 重定位，車會在戶外靜止超過一分鐘且位姿暫停。
→ 公開顯示「準備下一段路線」（§4.4）；現場 operator 必須知道這是正常行為，**不要去推車**；
Phase 6 第一輪**只跑單段**，天然避開換圖。

---

## 11. 每階段 GO / NO-GO

| Phase | 進入條件 | 目前 |
|---|---|---|
| 1 車端 contract + mock bridge | 網站基線全綠 | ✅ **完成**（2026-08-29，見 §15） |
| 2 Aurora/ROS adapter | — | ✅ **程式完成**，已在車上以假 Aurora 驗證協定層（見 §11.2） |
| 3 Telemetry / 地圖同步 | — | 🟡 **程式完成、PC 測試通過**；車上驗證待 USB 鏈路恢復 |
| 4 Production-shaped staging | 🔴 **U0 車輛外網** + staging owner 交付 §12 | 🔴 NO-GO（U0） |
| 5 靜態硬體驗證 | **U0、U1、U2、U3 解除**、robot owner 在場、e-stop 在手 | 🔴 NO-GO |
| 6 Supervised single-leg no-cargo | **Physical GO checklist 全綠 + 使用者明確授權** | 🔴 NO-GO |

## 11.1 Phase 1 完成記錄（2026-08-29）

在**開發 PC（x86_64）與 Jetson（aarch64）兩邊**都通過：

| 項目 | 結果 |
|---|---|
| `make verify-contract` | 9 個 vendored 檔案雜湊相符 |
| `make verify-contract-remote` | 與 GitHub 上 pinned commit `acdbcb6` 逐位元組相同（**從車上經隧道驗證**） |
| `make test` | **41 tests OK**（連跑 3 次無 flake） |
| fail-closed（車上實測） | `aurora-ros` → 未實作；未知 adapter → 具名拒絕；無 identity → 拒絕；production + mock → 拒絕。全部 exit=1 |
| secret / PII / 硬編碼位址掃描 | clean |

**已交付的三個安全性質**（都有測試）：

1. **Deadman watchdog** —— agent 失聯 3 秒或 socket EOF → bridge 自動 safe-stop
   並拒絕新的 `start_leg`，直到 agent 明確 `cancel` 確認。
2. **legId 白名單** —— `start_leg` 只收八段之一；路徑字串（含 `../` 與絕對路徑）一律拒絕。
   實機設定下 `SIM_*` 也拒絕。
3. **Clock sanity gate** —— 時間早於 2025-01-01 拒絕啟動（本輪在車上發現時鐘停在 1970）。

**修掉的既有缺陷**：restart reconciliation（`COMMAND_OUTCOME_UNKNOWN`）、
`sourceSequence` 持久化（避免撞 `unique(command_id, source_sequence)`）。

**自我審查另外修掉三處**：`ok=False` 與連線失敗混為一談（改為 `BridgeRejected` /
`BridgeUnavailable` 分開）、啟動閘門順序（adapter 檢查被 identity 蓋掉，會誤導成
「補個 token 就能跑實機」）、ledger 損毀時靜默重啟（改為吵鬧失敗）。

**仍未做（Phase 2 起）**：真實 Aurora/ROS bridge、循跡控制器的
`start_leg`/`cancel`/`leg_status` 介面、telemetry sender、map matching。

### 遺留的部署問題

🔴 **Jetson 上的 `~/Go_by_my_self` 仍不是 git repo**（無 GitHub 憑證可 clone）。
目前是用 tar over ssh 部署，**無法追版本、無法確認車上跑的是哪個 commit**。
Phase 2 之前必須解決：在 Jetson 上放置可讀取 private repo 的 deploy key 或 token。

## 11.2 Phase 2／3 進度與車上整合測試（2026-08-29～30）

### 已完成

| 項目 | 狀態 |
|---|---|
| `route_follower.py`（循跡 + safe-stop，ROS 可注入） | ✅ 完成，含突變測試 |
| `aurora_facade.py`（換圖 + 重定位，edge-triggered 安全處理） | ✅ 完成 |
| `bridge.py`（實機 bridge，rospy） | ✅ 完成，車上跑過 |
| `legs.json`（八段 `.stcm` 路徑與 SHA-256） | ✅ 完成 |
| `telemetry.py` + `projection.py`（Phase 3） | ✅ 完成，PC 測試通過 |
| 單元測試 | **156 個** |
| 車上整合測試（假 Aurora，`/cmd_vel` 導向模擬 topic） | **27 項全過** |

### 🔴 車上整合測試抓到四個單元測試抓不到的 bug

全部都在「注入假物件測不到」的 rospy 黏合層。這正是為什麼要在真機上跑。

| # | 缺陷 | 後果 |
|---|---|---|
| 1 | ROS callback 只保存最新的 relocalization 狀態 | `RelocalizationSucceed` 只出現一則、數十毫秒後被 `None` 蓋掉，而輪詢間隔 200 ms → **永遠卡在 localizing**。facade 層小心處理了 edge-trigger，callback 層卻把它丟了 |
| 2 | `start_leg` 阻塞整個換圖期間 | 真機換圖 60–80 秒無 keepalive → **正常換圖就會誤觸發 deadman** |
| 3 | deadman 在正常 cancel 期間觸發 | safe-stop 要 2–5 秒，keepalive 排在後面。但處理中的請求本身就證明 agent 活著 |
| 4 | listening socket 繼承 rospy 的 default timeout | `accept()` 週期性逾時 → **bridge 在閒置一段時間後自己退出** |

另修：safe-stop 期間佔住連線槽，重啟的 agent 會被鎖在門外數秒。

修正 1 的做法值得記下來：把 latch 抽成 `RelocalizationLatch`，放進**無 rospy 的模組**，
就是為了讓那段安全關鍵邏輯能被單元測試涵蓋。**安全關鍵的東西不該住在測不到的層。**

### 設計改進：閘門改成可驗證的事實

原本 `start_leg` 在 mapping 未簽核時要靠 `GBM_UNAPPROVED_WHEELS_OFF` 這個**人的口頭保證**。
現在多一條：`cmd_vel` 若沒指向底盤訂閱的 topic，bridge **物理上就開不動車**，而這件事
它自己驗證得到，不需要保證。把安全旗標拿來當模擬開關用會讓那個旗標失去意義。

### Phase 3 的關鍵決定：投影目前一律關閉

`route` 送 `null`，直到 `calibration.json` 存在且 `status=approved`。
理由見 §6：示意圖座標是像素，實體切分點只能實地量測。
**投影一個沒人量過的數字，網站上的車就會停在錯的地方 —— 那比不顯示更糟。**

### 仍待車上驗證

USB 鏈路在 Phase 3 測試前中斷（Windows 端 `Remote NDIS` 介面消失，無 `10.0.11.x` 位址）。
以下尚未在車上跑過：

- telemetry 完整外送鏈（agent → bridge → control plane）
- 🔴 **U3：STM32 指令逾時實驗**（需輪子架空、人在場、e-stop 在手）
- Aurora 真硬體（`eth0` 仍 `NO-CARRIER`）—— 目前只驗證過協定層

## 12. 需要人類 / staging owner 提供

**網路 owner**：🔴 **U0 —— 讓車輛能對外發 HTTPS**（手機熱點或校園 Wi-Fi 憑證），
並實測 `curl https://<project>.supabase.co` 成功。**這是最高優先，沒有它整條鏈都不成立。**

**robot owner / safety owner**：U1 Jetson 電源／sshd／目前實際 IP、
🔴 U2 實體 e-stop 現況、U3 safe-stop 語意（須排除倒車）、U10 障礙偵測是否接入安全鏈、
U12 latency 上限、U13 低電量策略、車輛安全靜止時間窗、A–D mapping 簽核、
八段 `.stcm` SHA-256（需在 Jetson 上計算）、SA-2 的核准速度值。

**staging owner**：獨立 Supabase staging project、套用全部 migrations、部署 `robot-api`、
active staging vehicle、per-client scoped token（`ROBOT_GBM_01_TOKEN` / `ROBOT_GBM_01_VEHICLE_ID` / `SUPABASE_SECRET_KEY` 留在 Edge）、
staging `CONTROL_PLANE_URL`、TLS/rotation owner。

**專題 owner**：現場 operator、robot owner、incident contact 具名；測試場地與時段；校方路線核准。

## 13. 預計修改檔案

### 車端 private repo（`chesteroooo/Go_by_my_self`）—— 新增為主

```
robot_integration/
├── ROBOT_INVENTORY.md          （✅ 本輪已建立）
├── INTEGRATION_PLAN.md         （✅ 本輪已建立）
├── PINNED_CONTRACT.md          Phase 1：pin acdbcb6… 與同步規則
├── Makefile                    Phase 1：setup / test / dev / lint / verify-contract（審查 D-2、D-3）
├── agent/                      Phase 1（Python 3.12，無 rospy）
│   ├── contract.py             ← 由網站 repo 同步，pin SHA
│   ├── agent.py                含 COMMAND_OUTCOME_UNKNOWN 與持久化 sequence
│   ├── telemetry.py            Phase 3
│   ├── projection.py           Phase 3 map matching
│   └── tests/
├── ros_bridge/
│   ├── mock_bridge.py          ★ Phase 1（無 rospy、無硬體；production 拒絕啟動）
│   ├── protocol.py             Phase 1：socket 協定 + deadman watchdog（兩邊共用）
│   ├── bridge.py               Phase 2：真 Unix socket server（Python 3.8 + rospy）
│   ├── aurora_facade.py        Phase 2：沿用 reloc_wait.py 的 edge-triggered 模式
│   └── route_follower_facade.py
└── deploy/                     systemd unit + EnvironmentFile 範本（不含真值）
```

**Phase 2 才會動到的既有控制程式**（需獨立 review）：
`Detect/new_detect/route/ros_move_follow_route.py` —— 加 `start_leg`/`cancel`/`leg_status`，
**保留全部既有安全保護與鍵盤 e-stop**。

### 網站 public repo —— 只提一個 PR

修正盤點缺陷 1、2（Python agent 的 restart reconciliation 與 sequence 持久化），
使其與 `gateway/src/worker.js` 一致。走 protected main 的 PR 流程，四個 required checks 需全綠。
**不修改任何 schema、checksum 或 manifest。**

## 14. Git branch / PR 策略

- 車端 repo 開 `robot-integration/phase-1`，每個 Phase 一條 branch，**Phase 之間不合併未 review 的內容**。
- 車端 repo **必須 pin 網站 commit SHA `acdbcb6…`，不得只寫 `main`**（contract 可能悄悄變動）。
- 網站 repo 的修正走 fork/branch → PR → 四個 required checks 全綠 → review。
- **任何會讓 `capabilityEnabled` 或 `route_validation_enabled` 變 true 的變更，一律獨立 PR、獨立簽核**，
  絕不在 staging DB 手動翻 flag。
