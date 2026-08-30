# robot_integration — 車端 ↔ 網站整合

車端這一側的 contract agent 與 ROS bridge。網站 repo 是 contract 的
source of truth，本目錄 **pin** 它的完整 commit SHA（見 [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md)）。

| 文件 | 內容 |
|---|---|
| [`STATUS.md`](STATUS.md) | **★ 進度總覽 —— 先看這份** |
| [`NEXT_STEPS.md`](NEXT_STEPS.md) | 車不在時可以做什麼、網站能不能部署 |
| [`WEBSITE_SUPABASE_HANDOFF.md`](WEBSITE_SUPABASE_HANDOFF.md) | **★ 給網站端工程師的 Supabase 建置手冊（獨立文件）** |
| [`SUPABASE_SETUP.md`](SUPABASE_SETUP.md) | 網站 ↔ Supabase 連接步驟（Phase 4 前半） |
| [`ROBOT_INVENTORY.md`](ROBOT_INVENTORY.md) | 環境盤點、30 題 questionnaire、GO/NO-GO |
| [`INTEGRATION_PLAN.md`](INTEGRATION_PLAN.md) | Phase 1–6 計畫（v2，已套用審查修正） |
| [`PLAN_REVIEW.md`](PLAN_REVIEW.md) | Engineering / Security / DX / Safety 四輪審查 |
| [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md) | pinned commit 與 vendored 檔案雜湊 |

## 現況

**Phase 1–3 程式完成。車還不會動。**

- Phase 1：contract agent + mock bridge — 完成
- Phase 2：Aurora/ROS adapter — 完成，**已在車上以假 Aurora 驗證協定層（27 項全過）**
- Phase 3：telemetry + route projection — 完成，PC 測試通過，車上驗證待鏈路恢復

單元測試 **159 個**。車上整合測試抓到四個單元測試抓不到的 bug，都已修正
（詳見 `INTEGRATION_PLAN.md` §11.2）。

**兩道獨立閘門，都要處理才可能讓真車動**：

| 閘門 | 位置 | 擋住誰 |
|---|---|---|
| `capabilityEnabled=false` | pinned manifest | agent 的 DISPATCH → `PHYSICAL_CAPABILITY_DISABLED` |
| wheels-off 確認 | `bridge.py` | bridge 層的 `start_leg` → `PHYSICAL_MAPPING_UNAPPROVED` |

mapping 未簽核時要跑 wheels-off 測試，必須由**人**明確設定
`GBM_UNAPPROVED_WHEELS_OFF=i-confirm-wheels-are-off`。
這個值沒有預設、不從檔案讀、也不會被推斷。

其他 fail-closed：`PYTHON_AGENT_ADAPTER=aurora-ros` 拒絕啟動（agent 端尚未接上
實機 adapter）、`GATEWAY_DEPLOY_ENV=production` + mock 拒絕啟動。

## 為什麼是兩個 process

```
gbm-agent      Python 3.12   contract 驗證、ledger、control plane HTTP
    │                        （不能 import rospy）
    │  Unix socket，不開任何監聽埠
    ▼
gbm-ros-bridge Python 3.8    rospy、Aurora、循跡控制器
```

ROS Noetic 的 `rospy` 綁在系統 Python 3.8，而網站的 contract harness 要求
Python 3.10+。兩者不可能在同一個 interpreter 共存。切開之後，rospy 崩潰
也不會拖垮 command ledger。

## 目錄

```text
robot_integration/
├── vendor/                     ★ 從 pinned commit 逐位元組複製，不得手改
│   ├── contracts/*.json
│   ├── gateway/python_agent/contract.py
│   └── MANIFEST.sha256
├── agent/
│   ├── agent.py                outbound agent（clock gate / restart / sequence）
│   └── bridge_client.py        HardwareAdapter，對 mock 或實機 bridge 無知
├── legs.json                   八段的 .stcm / plan 路徑與 SHA-256
├── ros_bridge/
│   ├── protocol.py             socket 協定 + deadman watchdog + legId 白名單
│   ├── server.py               socket 外殼（mock 與實機共用）
│   ├── mock_bridge.py          ★ 無 rospy、無硬體；production 拒絕啟動
│   ├── route_follower.py       循跡 + safe-stop（ROS 可注入，故可離線測試）
│   ├── aurora_facade.py        換圖 + 重定位（edge-triggered 安全處理）
│   └── bridge.py               ★ 實機 bridge（需 rospy，只能在車上跑）
├── calibration.json            （尚不存在）實體弧長 → 示意 segment 的切分點
├── agent/
│   ├── telemetry.py            telemetry v2 組裝、緩衝、限速、遮蔽
│   └── projection.py           leg 進度 → segmentId（未簽核則不投影）
├── tools/
│   ├── fake_aurora_node.py     假 Aurora，用於無硬體時測 rospy 層
│   ├── fake_control_plane.py   假 robot-api，用於無 staging 時測外送鏈
│   └── bridge_smoke.py         對執行中的 bridge 跑情境測試
├── tests/                      159 個測試，全部不連車
├── verify_contract.py          vendored contract 漂移檢查
└── Makefile
```

## 常用指令

```bash
make doctor                  # 檢查兩個 Python
make verify-contract         # vendored contract 未漂移（本地雜湊）
make verify-contract-remote  # 另外比對 GitHub 上的 pinned commit（需網路）
make test                    # 159 個測試（含 contract 驗證）
```

`bridge.py` 需要 rospy，只能在車上跑，因此不在 `make test` 的範圍內；
它的可測邏輯（`RealBackend`）以注入假物件的方式涵蓋。

手動玩 mock bridge：

```bash
# 終端 1
MOCK_LEG_DURATION_S=60 make dev-bridge

# 終端 2 —— 沒有 identity 會 fail closed，這是正確行為
make dev-agent
```

## 三個寫死在程式裡的安全性質

1. **Deadman watchdog** —— agent 失聯超過 3 秒（或 socket EOF 立即），
   bridge 自動 safe-stop 並拒絕新的 `start_leg`，直到 agent 明確送 `cancel` 確認。
   *agent 死掉時，車不能繼續把整段路開完。*

2. **legId 白名單** —— `start_leg` 只收八段之一，**絕不接受路徑字串**。
   plan 與 `.stcm` 的路徑由 bridge 自己解析。bridge 不信任 agent。

3. **投影閘門** —— 校正未簽核就送 `route: null`。示意圖座標是像素，
   實體切分點只能實地量測；投影一個沒人量過的數字，網站上的車會停在錯的地方。

4. **Clock sanity gate** —— 系統時間早於 2025-01-01 就拒絕啟動。
   contract 的 expiry 檢查用的是車端本機時間；時鐘不對時
   `COMMAND_EXPIRED` 會**默默**失效，過期的 DISPATCH 會被照常執行。
   （2026-08-29 實測發現 Jetson 時鐘停在 1970。）

## 紀律

- `vendor/` 下的檔案**不得手改**。要更新就重新 vendor 並更新
  `MANIFEST.sha256` 與 `PINNED_CONTRACT.md`，然後重跑全部測試。
- mock 就是 mock。檔名、class、log、`health()`、`telemetry()` 都明寫 `mock`，
  `production` 環境拒絕啟動。**不得改名後當實機 adapter。**
- `accepted` 不等於物理完成。只有 controller 真正回報完成才可回 `completed`。
- 一般網站的 CANCEL **不是** emergency stop。真車移動時的唯一緊急手段是實體 e-stop。
