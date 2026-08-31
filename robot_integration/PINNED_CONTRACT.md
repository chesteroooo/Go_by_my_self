# Pinned website contract

車端整合所依賴的網站 repository commit，**必須是完整 SHA，不得只寫 `main`**。

| 項目 | 值 |
|---|---|
| Repository | <https://github.com/ericchen2023/go-by-myself-website> |
| Branch | `main`（protected） |
| **Pinned commit** | **`dd37a51a6b54f68c7bc0c0433e87812bd5e17a81`** |
| Pin 日期 | 2026-08-31（原 pin `acdbcb6` 於 2026-08-29）|
| Required checks 狀態 | `quality` / `browser` / `database` / `edge-contract` 全部 success |

## Contract 固定值

```text
schemaVersion       : 2
routeGraphVersion   : ndhu-four-stop-route-v4
routeGraphChecksum  : sha256:712c4b12e3932647eb0856699fe4ace4bd9a2434c325b97451e07abbd7120ef9
visible stops       : LIBRARY, ADMIN, HSS1, HSS2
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
