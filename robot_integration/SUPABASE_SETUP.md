# 網站 ↔ Supabase 連接指南

- 更新：2026-08-31
- 現況：demo 站已部署（<https://go-by-myself-website.vercel.app/>），**其他都還沒做**
- 這份文件對應 Phase 4 的前半段

> ⚠ **做完這份文件，車還是不會動。** 三道閘門（A–D mapping、實體校正、
> 實體 e-stop）依然關著。這一步的價值是：**讓網站↔Supabase↔車這條從未被
> 真實流量碰過的邊界，第一次被測到。**

---

## 0. 已部署的 demo 站是乾淨的

實測確認（2026-08-31）：

| 檢查 | 結果 |
|---|---|
| `index` / `health.json` | HTTP 200 |
| 安全標頭 | ✅ CSP、HSTS、`X-Frame-Options: DENY`、`nosniff`、Referrer-Policy 全部生效 |
| 線上 bundle 內 `supabase` | **0 次** |
| 與本機 demo build 比對 | **位元組完全相同** |
| 「展示模式」標示 | 有 |

**這個站不要動它。** 下面所有東西都是另外開一套。

---

## 1. 🔴 最重要的一條規則

**不要把 Supabase 的環境變數加到現在這個 Vercel 專案。**

理由不是潔癖：

1. 加下去，這個公開的 demo 站就變成會連真實後端——它現在的「零風險」保證就沒了。
2. Vercel 的 **preview deployment 會繼承專案的環境變數**。任何一個公開 PR 的預覽站
   都會帶著你的 Supabase 憑證。

`docs/DEPLOYMENT.md` 明文禁止：「Preview deployments 不得收到 production Supabase URL、
secret、OAuth/provider 或 robot credentials。」

→ **production 要開第二個 Vercel 專案**，指向同一個 GitHub repo，但 build command
不同（`build:production`）、環境變數不同。

---

## 2. 需要準備的東西

| 項目 | 說明 |
|---|---|
| Supabase 帳號 | <https://supabase.com> |
| `SUPABASE_ACCESS_TOKEN` | Supabase 後台 → Account → Access Tokens。CLI 用 |
| 專案 ref | 建完專案後在 URL 裡，形如 `abcdefghijklmnop` |
| Node 22+ | 已有 |

**這台機器沒有 Docker/Podman**，所以無法用 `npm run local:up` 在本機先跑一次。
只能直接對 hosted 專案操作——所以**務必先建 staging，不要建 production**。

---

## 3. 步驟

### 3.1 建立 Supabase 專案

後台建一個新專案，**命名清楚寫 staging**（例如 `gbm-staging`）。
記下：專案 ref、資料庫密碼。

### 3.2 套用 migrations

11 個檔案，**必須照順序**（檔名前綴已排好）：

```
202608220001_initial_schema.sql
202608220002_rls_and_functions.sql
202608220003_seed_route.sql
202608220004_auth_and_pickup.sql
202608220005_robot_command_events.sql
202608280006_route_contract_v2.sql
202608280007_route_jobs_and_robot_ingest.sql
202608280008_trusted_route_transitions.sql
202608280009_robot_events_telemetry_realtime.sql
202608280010_idempotency_and_command_event_guards.sql
202608280011_robot_fault_scope.sql
```

```bash
cd go-by-myself-website
export SUPABASE_ACCESS_TOKEN=...        # 不要貼進聊天或 commit
npx supabase link --project-ref <你的-ref>
npx supabase db push
```

⚠ **兩個可能卡住的地方**：

- **`pg_cron`** —— migration 0009 會 `create extension if not exists pg_cron`
  並排一個每 10 秒的 job（`reconcile_robot_runtime`，負責 stale/offline 判定）。
  Supabase 後台 Database → Extensions 要先啟用 `pg_cron`。
- **`pgcrypto`** —— 0010 用到 `extensions.digest`。同樣在 Extensions 確認已啟用。

### 3.3 部署 Edge Functions

三個：

```bash
npx supabase functions deploy robot-api
npx supabase functions deploy delivery-intent
npx supabase functions deploy pickup
```

⚠ `supabase/config.toml` 裡 `[functions.robot-api] verify_jwt = false` **必須保持**。
那不是漏洞——函式自己會用每個 client 獨立的 token 做 constant-time 比對，
JWT 驗證反而會擋掉車端。

### 3.4 設定 Edge secrets

從程式碼確認出來實際會讀的：

| 變數 | 來源 | 備註 |
|---|---|---|
| `SUPABASE_URL` | Supabase 自動注入 | 通常不用手動設 |
| `SUPABASE_SECRET_KEY` | 專案 Settings → API 的 service_role key | 🔴 **只留在 Edge** |
| `SUPABASE_PUBLISHABLE_KEY` | 同頁的 anon/publishable key | `pickup` 用 |
| `CREDENTIAL_PEPPER_V1` | 自己產一組高熵值 | 取件碼雜湊用 |
| `ROBOT_GBM_01_TOKEN` | 自己產一組高熵值 | 車端 scoped token |
| `ROBOT_GBM_01_VEHICLE_ID` | 之後建 vehicle 時的 UUID | |

```bash
npx supabase secrets set CREDENTIAL_PEPPER_V1="$(openssl rand -hex 32)"
npx supabase secrets set ROBOT_GBM_01_TOKEN="$(openssl rand -hex 32)"
# SUPABASE_SECRET_KEY / SUPABASE_PUBLISHABLE_KEY 從後台複製
```

🔴 **`SUPABASE_SECRET_KEY` 絕對不能**進瀏覽器 bundle、不能給車端、不能 commit。
車端只拿 `ROBOT_GBM_01_TOKEN`。

### 3.5 建立一台 staging vehicle

需要一列 `vehicles`，拿到它的 UUID 填回 `ROBOT_GBM_01_VEHICLE_ID`。

⚠ 建的時候 `route_validation_enabled` **保持 false**（`supabase/seed.sql` 就是這樣）。
那是第三道閘門，簽核前不能開。

### 3.6 開第二個 Vercel 專案（production build）

同一個 GitHub repo，不同設定：

| 欄位 | demo 站（現有） | production 站（新開） |
|---|---|---|
| Build Command | `npm run build:demo` | `npm run build:production` |
| Output Directory | `dist-demo` | `dist-production` |
| `VITE_SUPABASE_URL` | 留空 | `https://<ref>.supabase.co` |
| `VITE_SUPABASE_PUBLISHABLE_KEY` | 留空 | anon/publishable key |
| `VITE_DEPLOY_ENV` | 留空 | `staging` |

程式碼裡有這段守門（`src/config/runtime.js`）：

```js
if (!runtimeConfig.supabaseUrl || !runtimeConfig.supabasePublishableKey) {
  throw new Error('ENV_CONFIG_INVALID: production Supabase URL/publishable key 尚未設定。');
}
```

→ 少設一個就會直接報錯，不會安靜地跑一個連不到後端的站。

### 3.7 驗證

```bash
# Edge function 活著嗎（沒有 token 應該回 401，不是 500）
curl -i https://<ref>.supabase.co/functions/v1/robot-api/api/v1/robot/commands \
  -H 'x-robot-client-id: gbm-01' -H 'authorization: Bearer wrong'
# 期望：401 ROBOT_IDENTITY_INVALID
```

回 401 而不是 500，表示 secrets 設對了、函式跑得起來。
若回 **503 `ENV_CONFIG_INVALID`**，代表 `SUPABASE_SECRET_KEY` 沒設好。

---

## 4. 做完之後才能做的事

這是整條鏈第一次被真實流量測到，`docs/ROBOT_INTEGRATION_V2.md` 的 staging 順序：

1. 兩個 synthetic sender + operator + revoked operator 驗 RLS / private Broadcast
2. 啟動 Node simulator（`npm run gateway`），驗每秒 telemetry、10 秒 stale、60 秒 offline、
   snapshot→subscribe 去重
3. 跑完整 sender/recipient flow；**arrival 不得顯示 completed**
4. expired、duplicate、late ACK、restart、disconnect、invalid segment、cancel race
5. 車端 Python agent 接上同一個 staging

**第 2 步特別重要**——那是目前唯一能驗證 Realtime WebSocket 的方式，
文件現在標的是 `DB AUTH VERIFIED / WIRE PENDING`（授權測過，線從沒連過）。

---

## 5. 我能幫什麼、不能幫什麼

| | |
|---|---|
| ✅ 能 | 確認 migration/函式/變數名稱與程式碼一致、寫指令、事後驗證回應碼、跑 simulator 測試 |
| ❌ 不能 | 建 Supabase 專案、部署（需要你的帳號） |
| ❌ 不做 | 接受你把 token 貼進對話——見安全規則第 9 條 |

如果要我代跑 CLI：把 `SUPABASE_ACCESS_TOKEN` 寫進一個檔案（`chmod 600`），
我用環境變數讀取、全程不印出來，**用完你立刻到後台撤銷**。

---

## 6. 提醒

- 這一步**不會**讓車動。三道閘門都還關著。
- 這一步**會**建立一個真實後端，開始有真實的 RLS 與憑證要管。
- 先建 **staging**。production 等 staging 全套跑過再說。
- 車端要接上還需要 **U0 車輛外網**——目前 5G dongle 沒數據、wlan0 的 AP 消失。
  Supabase 建好了車也還連不上，那是另一條要平行處理的線。
