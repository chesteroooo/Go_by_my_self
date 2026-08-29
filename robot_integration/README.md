# robot_integration — 車端 ↔ 網站整合

車端這一側的 contract agent 與 ROS bridge。網站 repo 是 contract 的
source of truth，本目錄 **pin** 它的完整 commit SHA（見 [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md)）。

| 文件 | 內容 |
|---|---|
| [`ROBOT_INVENTORY.md`](ROBOT_INVENTORY.md) | 環境盤點、30 題 questionnaire、GO/NO-GO |
| [`INTEGRATION_PLAN.md`](INTEGRATION_PLAN.md) | Phase 1–6 計畫（v2，已套用審查修正） |
| [`PLAN_REVIEW.md`](PLAN_REVIEW.md) | Engineering / Security / DX / Safety 四輪審查 |
| [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md) | pinned commit 與 vendored 檔案雜湊 |

## 現況

**Phase 1 完成。車不會動 —— 目前唯一的 adapter 是 mock bridge。**

- `PYTHON_AGENT_ADAPTER=aurora-ros` → 拒絕啟動（尚未實作）
- `GATEWAY_DEPLOY_ENV=production` + mock → 拒絕啟動
- pinned manifest 的 `capabilityEnabled=false` → 真實 leg 的 DISPATCH 一律
  `PHYSICAL_CAPABILITY_DISABLED`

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
├── ros_bridge/
│   ├── protocol.py             socket 協定 + deadman watchdog + legId 白名單
│   ├── server.py               socket 外殼（mock 與實機共用）
│   └── mock_bridge.py          ★ 無 rospy、無硬體；production 拒絕啟動
├── tests/                      41 個測試，全部不連車
├── verify_contract.py          vendored contract 漂移檢查
└── Makefile
```

## 常用指令

```bash
make doctor                  # 檢查兩個 Python
make verify-contract         # vendored contract 未漂移（本地雜湊）
make verify-contract-remote  # 另外比對 GitHub 上的 pinned commit（需網路）
make test                    # 41 個測試（含 contract 驗證）
```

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

3. **Clock sanity gate** —— 系統時間早於 2025-01-01 就拒絕啟動。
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
