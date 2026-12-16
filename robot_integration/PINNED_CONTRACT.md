# Pinned website contract

車端整合所依賴的網站 repository commit，**必須是完整 SHA，不得只寫 `main`**。

| 項目 | 值 |
|---|---|
| Repository | <https://github.com/ericchen2023/go-by-myself-website> |
| Branch | `main`（protected） |
| **Pinned commit** | **`aebe7b39847ca9292d6191a0a3e6c381f20ee31f`** |
| Pin 日期 | 2026-12-16（第四次；沿革見文末）|
| Required checks 狀態 | `quality` / `browser` / `database` / `edge-contract` 全部 success |

## Contract 固定值

```text
schemaVersion       : 2
routeGraphVersion   : ndhu-four-stop-route-v5
routeGraphChecksum  : sha256:903ad46062842c61458665472452f6f56bdeddd32c1f8bc6948214a5081ffd9e
visible stops       : LIBRARY, ADMIN, HSS1, HSS2

# 第二場地（花創展場），與校園圖完全分離
routeGraphVersion   : huachuang-two-stop-route-v1
routeGraphChecksum  : sha256:213495fbc05faf8d4f2a799e99e644fcf08e67d597da3c03747aa4c5caabfb04
visible stops       : MAIN_GATE, SIDE_GATE
```

## Vendored 檔案

`vendor/` 下的檔案是從上述 commit **逐位元組複製**，佈局刻意與上游一致
（`vendor/gateway/python_agent/contract.py` 的 `parents[2]` 才能正確解析到 `vendor/contracts/`），
因此 `contract.py` **一個字都沒有改**。

雜湊記錄於 `vendor/MANIFEST.sha256`，以 `make verify-contract` 驗證。

## 更新規則

1. 網站 repo 有新 commit 時，**不自動跟進**。
2. 先確認新 commit 的四個 required checks 全綠。
3. 重新 vendor、更新 `MANIFEST.sha256` 與本文件的 SHA。
4. 重跑車端全部測試。
5. **schema、checksum 或 manifest 有變動時，必須重新走一次安全審查**——
   特別是 `physical-route-manifest.v1.json` 的 `capabilityEnabled` 與 `mappingStatus`。

## Pin 沿革

| 日期 | Pin | 理由與證據 |
|---|---|---|
| 2026-08-29 | `acdbcb6…` | Phase 1 建立初始 pin |
| 2026-08-31 | `dd37a51…` | 網站端完成 hosted staging 部署，車端改對 staging 連線。**升版前逐項查證**：<br>① `git diff --stat acdbcb6..dd37a51 -- contracts/` 為空；<br>② `gateway/python_agent/contract.py` 未變動；<br>③ `vendor/` 九個檔案與新 commit 逐位元組相同（`diff -q` 全數通過）；<br>④ 四個 required checks（`quality`/`browser`/`database`/`edge-contract`）在 `dd37a51` 全部 success。<br>因 schema、checksum 與 manifest 皆未變動，依本文件「更新規則」第 5 條**不需重走安全審查**。 |

> `dd37a51` 相對 `acdbcb6` 新增的是部署與 `connection_check.py`，不是契約。
> 車端 `agent/agent.py` 的 docstring 仍記載其實作基礎為 `acdbcb6`，那是正確的沿革記述，不應改寫。

| 2026-08-31 | `a59b892f8fbc775e62e5df4f20b456f8b71e9c9f`… | **route graph v4 → v5。schema、checksum 與 manifest 都變動，依更新規則第 5 條已重走安全審查。** |

### v5 的安全審查紀錄（2026-08-31）

網站端把示意圖換成實測道路中心線：四站沿單一走廊 LIBRARY–HSS2–HSS1–ADMIN，
三條帶折線幾何的邊。原本的主幹＋分支拓撲會讓 LIBRARY→ADMIN 略過兩個人社站，
真車跑 A_D 時會被畫在沒走過的路段上。

**審查的重點是：授權實車移動的三道閘門有沒有被動到。逐項比對舊 vendor 與新 vendor：**

| 閘門 | acdbcb6／dd37a51 | a59b892 |
|---|---|---|
| `capabilityEnabled` | `false` | `false` |
| `mappingStatus` | `unapproved` | `unapproved` |
| 八段的 `allowedSegmentIds` | 全為 `[]` | 全為 `[]` |
| legs 數量 | 8 | 8 |

**三道閘門一字未改。** 變動的是 `routeGraphVersion`、`routeGraphChecksum`、
edge id 與節點座標，以及 `contract.py` 改為從 JSON 讀取版本／checksum
（並在 manifest 指向不同 graph 時 fail closed，屬於新增的保護）。

車端的 `ALLOWED_LEG_IDS`、deadman watchdog、`allow_synthetic_legs=False`
（實機 bridge 拒收 `SIM_*`）與 wheels-off 確認機制皆未受此變更影響。

| 2026-12-16 | `aebe7b39847ca9292d6191a0a3e6c381f20ee31f` | **新增第二場地「花創展場」（網站 PR #75）。schema 與 `contract.py` 變動、新增一組 graph＋manifest，依更新規則第 5 條已重走安全審查。** |

### 花創展場的安全審查紀錄（2026-12-16）

網站端新增獨立的 `route-graph.huachuang-v1.json`（MAIN_GATE ↔ SIDE_GATE）與
`physical-route-manifest.huachuang.v1.json`（HC_MAIN_SIDE、HC_SIDE_MAIN）。
兩站與校園四站沒有共用的節點或邊，因此不存在跨場地的路徑。
`contract.py` 改成每個場地各有一組 graph＋manifest：指令依它宣告的 `routeGraphVersion`
驗證，leg 必須屬於同一個 graph 的 manifest，所以校園的 leg 不可能用花創的 graph 下發，反之亦然。

| 閘門 | a59b892（校園） | aebe7b3（校園） | aebe7b3（花創，新） |
|---|---|---|---|
| `capabilityEnabled` | `false` | `false` | `false` |
| `mappingStatus` | `unapproved` | `unapproved` | `unapproved` |
| `allowedSegmentIds` | 八段全為 `[]` | 八段全為 `[]` | 兩段全為 `[]` |

- 校園的 `physical-route-manifest.v1.json` 與 `route-graph.v5.json` 逐位元組未變。
- `delivery-command` / `telemetry` schema 的 `routeGraphVersion` 改成兩值 enum，`stopCode` 加入 `MAIN_GATE`、`SIDE_GATE`。
- 四個 required checks 在 `aebe7b3` 全部 success。
- 車端的 `ALLOWED_LEG_IDS` 另外加入 `HC_MAIN_SIDE`、`HC_SIDE_MAIN`（車端 commit `15c0df3`），deadman、`allow_synthetic_legs=False` 與 wheels-off 確認機制不變。
