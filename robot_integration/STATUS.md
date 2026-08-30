# 進度總覽

- 更新：2026-08-30
- 分支：`robot-integration/phase-1`（8 個 commit，未合入 main）
- Pin 的網站 contract：**`acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d`**

> **一句話：Phase 1–3 的車端程式完成，車還不會動。**
> 兩道獨立閘門都關著，實體移動所需的三項簽核（A–D mapping、實體→示意校正、
> 現場安全程序）一項都還沒有。

---

## 1. 各階段狀態

| Phase | 內容 | 程式 | 車上驗證 |
|---|---|---|---|
| 1 | contract agent + mock bridge | ✅ | ✅ |
| 2 | Aurora/ROS adapter + 循跡 safe-stop | ✅ | 🟡 僅協定層（假 Aurora） |
| 3 | telemetry + route projection | ✅ | 🟡 鏈路通，投影未啟用 |
| 4 | production-shaped staging | ❌ | ❌ 需 staging owner + 車輛外網 |
| 5 | 靜態硬體驗證（輪子架空） | ❌ | ❌ 需人員 + e-stop |
| 6 | supervised 單段空載 | ❌ | ❌ **NO-GO** |

**規模**：3640 行程式、**159 個測試**（PC 與 Jetson 皆通過）。

| 測試檔 | 數量 | 涵蓋 |
|---|---|---|
| `test_telemetry.py` | 35 | envelope 結構、電池、quality、遮蔽、緩衝、限速 |
| `test_agent.py` | 28 | contract 驗證、restart、sequence、clock gate、關機 |
| `test_aurora_facade.py` | 27 | edge-triggered 重定位、checksum、換圖 |
| `test_bridge.py` | 22 | deadman、白名單、CANCEL 並行、重連 |
| `test_bridge_backend.py` | 16 | wheels-off 閘門、非阻塞 start_leg |
| `test_projection.py` | 16 | 校正閘門、單調進度 |
| `test_route_follower.py` | 15 | safe-stop 失敗路徑、既有保護 |

---

## 2. 車上實際驗證了什麼

**驗證過**（真實 ROS，車輛未移動）：

| 項目 | 證據 |
|---|---|
| 底盤 topic 與頻率 | `/odom` 19.99 Hz、`linear.x` 0.0、`/PowerVoltage` 25.90 V |
| 完整 leg 流程 | checksum 驗 86 MB `.stcm` → 換圖 → 重定位（`evidence=topic`）→ progress 0.00→0.94 → `at_stop` → `completed` |
| CANCEL 中斷長 leg | 2.04 秒完成，`COMMAND_CANCELLED_SAFE` |
| deadman | agent 消失後 safe-stop + latch，`cancel` 可解除 |
| legId 白名單 | 路徑字串、`../`、未知 leg、`SIM_*` 全部拒絕 |
| manifest 閘門 | 真實 leg DISPATCH → `rejected / PHYSICAL_CAPABILITY_DISABLED` |
| telemetry 外送鏈 | 23 則、0 拒絕、sequence 單調、`receivedAt` 由 server 產生、log 無座標 |
| 關機 | SIGINT / SIGTERM 皆乾淨退出，無殘留 |

**沒有驗證過**：

- 🔴 **Aurora 真硬體** —— `eth0` 全程 `NO-CARRIER`。所有 Aurora 行為只驗證過**協定層**（假節點提供相同 topic/service）。真機的換圖耗時、重定位成功率、位姿品質**完全未知**。
- 🔴 **STM32 指令逾時（U3）** —— 需要輪子架空。
- **route projection** —— 校正不存在，`route` 一律 `null`。
- **hosted staging** —— 只對假 control plane 測過，那不是 staging 的證據。

---

## 3. 車上整合測試抓到的五個 bug

全部在「注入假物件測不到」的邊界。這是這輪最有價值的產出。

| # | 缺陷 | 為什麼單元測試抓不到 |
|---|---|---|
| 1 | ROS callback 只保存最新的 relocalization 狀態，`Succeed` 只出現一則就被 `None` 蓋掉 → 永遠卡在 localizing | 邏輯住在 rospy callback，測試全部繞過那層 |
| 2 | `start_leg` 阻塞整個換圖期間 → 真機 60–80 秒無 keepalive，正常換圖就誤觸發 deadman | 假物件的換圖是瞬間的 |
| 3 | deadman 在正常 cancel 期間觸發（safe-stop 要 2–5 秒） | 同上，時間尺度不真實 |
| 4 | listening socket 繼承 rospy 的 default timeout → bridge 閒置後自己退出 | rospy 不在單元測試裡 |
| 5 | agent 收到 SIGINT 不退出（executor worker 非 daemon 且未 shutdown） | 進程生命週期不在單元測試範圍 |

**#1 的修法值得記著**：把 latch 抽成 `RelocalizationLatch`，放進**沒有 rospy 的模組**，
就是為了讓那段安全關鍵邏輯能被測。**安全關鍵的東西不該住在測不到的層。**

**#5 的教訓**：它一開始表現為一串 `RETIRED_BOOT_REPLAY`，我先歸咎於測試腳本沒清乾淨。
那個判斷太快了 —— 實際是舊 agent 沒死、兩個同時在送、互相把對方的 boot 退休。
**症狀出現在別的地方，不代表原因在那裡。**

---

## 4. 兩道獨立閘門（都關著）

| 閘門 | 位置 | 擋住 | 現況 |
|---|---|---|---|
| `capabilityEnabled=false` | pinned manifest | agent 的 DISPATCH | 🔒 關閉 |
| `canDriveRealVehicle` / wheels-off 確認 | `bridge.py` | bridge 的 `start_leg` | 🔒 關閉 |

第二道原本只靠人的口頭保證（`GBM_UNAPPROVED_WHEELS_OFF`），現在多一條**可驗證的事實**：
`cmd_vel` 沒指向底盤訂閱的 topic 時，bridge 物理上就開不動車。
把安全旗標拿來當模擬開關用會讓那個旗標失去意義。

另有三條寫死的安全性質：**deadman watchdog**（agent 死掉車不會繼續開完整段）、
**legId 白名單**（只收八段之一，絕不收路徑）、
**clock sanity gate**（時鐘早於 2025-01-01 拒絕啟動）。

---

## 5. 阻塞清單

| # | 阻塞 | 擋住 | 誰能解 |
|---|---|---|---|
| U0 | 🔴 車輛沒有外網（5G dongle 無數據、wlan0 的 AP 消失） | Phase 4 | 網路 owner |
| — | 🔴 **Aurora 未接**（`eth0` NO-CARRIER） | Phase 2 真機驗證 | 現場：接線＋供電 |
| U2 | 🔴 **實體 e-stop 是否存在**、owner、復原程序 | Phase 5／6 | safety owner |
| U3 | 🔴 STM32 有無指令逾時 | Phase 5／6 風險評估 | 輪子架空實驗 |
| U8 | 🔴 A/B/C/D 對四站的 mapping | 整個 physical gate | robot team + 校方 |
| — | 🔴 **實體→示意校正**（`calibration.json`） | route projection | 實地量測 + 簽核 |
| U11 | 🔴 現場 operator／incident contact 具名 | Phase 6 | 專題 owner |
| — | staging Supabase + scoped identity | Phase 4 | staging owner |

**與技術無關但最硬的兩個是 U2 與 U11** —— 程式做得再完整，這兩項沒解決就不能讓車動。

---

## 6. 已知限制

- `BridgeClient` 遇到錯誤就永久丟棄連線、不重連。對 agent 是 fail-closed（安全），
  但 bridge 重啟後 agent 要跟著重啟。
- **NTP 未啟用**。時鐘是 2026-08-29 手動設的（2.5 小時漂 2 秒）。
  RTC 已寫入但**沒有重開機驗證過**，電池若沒電會退回 1970 —— clock gate 會擋住，但要人處理。
- Jetson 上的 `~/Go_by_my_self` **不是 git repo**（無 GitHub 憑證），
  目前用 tar over ssh 部署 + `VERSION` 戳記記錄 commit。
- mTLS 未接入 transport，目前只有單向 HTTPS。
- Python agent 沒有 health/readiness server（Node gateway 有）。

---

## 7. 下一步

詳見 [`NEXT_STEPS.md`](NEXT_STEPS.md)。

**不需要車就能做的**：部署 demo 網站（已驗證可行）、解 U0 外網、推進三項簽核、建 staging Supabase。

**接上 Aurora 之後可以做**（不需移動車輛）：
以真硬體重跑 bridge smoke，量測真實的換圖耗時與重定位成功率 —— 這會驗證目前只在協定層測過的部分。

**需要輪子架空 + 人在場 + e-stop**：
U3 實驗（發非零 `/cmd_vel` 後停止發布，看輪子是否自停）。
這一項的答案影響最大：若韌體沒有逾時，crash／OOM／斷線都會讓車以最後速度繼續前進。

**需要簽核**：A–D mapping、八段 `.stcm` checksum（已算好，見 `ROBOT_INVENTORY.md` §0.5）、
每段 allowed segments、實體→示意校正。

---

## 8. 文件索引

| 文件 | 內容 |
|---|---|
| [`README.md`](README.md) | 目錄結構、常用指令、紀律 |
| [`NEXT_STEPS.md`](NEXT_STEPS.md) | 車不在時可以做什麼、網站能不能部署 |
| [`WEBSITE_SUPABASE_HANDOFF.md`](WEBSITE_SUPABASE_HANDOFF.md) | **★ 給網站端工程師的 Supabase 建置手冊（獨立文件）** |
| [`SUPABASE_SETUP.md`](SUPABASE_SETUP.md) | 網站 ↔ Supabase 連接步驟（Phase 4 前半） |
| [`ROBOT_INVENTORY.md`](ROBOT_INVENTORY.md) | 環境盤點、30 題 questionnaire、八段 checksum、實測記錄 |
| [`INTEGRATION_PLAN.md`](INTEGRATION_PLAN.md) | Phase 1–6 計畫、資料流、測試矩陣、GO/NO-GO |
| [`PLAN_REVIEW.md`](PLAN_REVIEW.md) | Engineering / Security / DX / Safety 四輪審查 |
| [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md) | pinned commit 與 vendored 檔案雜湊 |
