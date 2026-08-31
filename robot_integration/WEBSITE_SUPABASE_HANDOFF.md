# 網站端交接：Supabase 建置操作手冊

- 撰寫日期：2026-08-31
- 對象：負責 `go-by-myself-website` 的工程師
- Repository：<https://github.com/ericchen2023/go-by-myself-website>
- 依據 commit：**`acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d`**（撰寫當時的 `main` HEAD）
- 現行 `main`：`dd37a51a6b54f68c7bc0c0433e87812bd5e17a81`（新增 hosted staging 部署、`connection_check.py` 與三個 migration；**`contracts/` 未變動**）

> 本文件所有數字、檔名、變數名稱都是**逐項從該 commit 的原始碼查證**得來，
> 不是憑印象。每一節都註明了查證來源。
>
> 本文件為獨立文件，照著做不需要參考其他檔案。

---

## 0. 先讀這一段

### 0.1 現在是什麼狀態

| 項目 | 狀態 |
|---|---|
| 展示站 <https://go-by-myself-website.vercel.app/> | ✅ 已部署，跑的是 **demo build** |
| Supabase | ❌ **完全不存在**，從未建立過任何專案 |
| 正式站 | ❌ 尚未部署 |
| 自走車 | ❌ 尚未接入（車端另有阻塞，見 §9） |

已實測確認展示站是乾淨的：安全標頭生效、bundle 內 `supabase` 字串出現 **0 次**、
與本機 `npm run build:demo` 的產出**位元組完全相同**。

### 0.2 這份手冊做完會得到什麼

一個 **staging** 環境：Supabase 後端 + 一個獨立的正式模式網站。

**不會得到**：
- 會動的自走車（三道閘門都關著，見 §9）
- 地圖上會移動的車輛圖示（校正未簽核，telemetry 的 `route` 恆為 `null`）
- 可上線的 production（這是 staging，production 要等 staging 全套跑過）

### 0.3 一條絕對不能違反的規則

🔴 **不要把 Supabase 的環境變數加到現有的展示站 Vercel 專案。**

兩個理由：

1. 加下去，那個公開的展示站就會連上真實後端，它現在的「零風險、可隨意分享」性質就沒了。
2. **Vercel 的 preview deployment 會繼承專案層級的環境變數。**
   往後任何一個公開 PR 的預覽站都會帶著你的 Supabase 憑證。

`docs/DEPLOYMENT.md` 明文規定：「Preview deployments 不得收到 production Supabase URL、
secret、OAuth/provider 或 robot credentials。」

→ **正式模式必須開第二個 Vercel 專案。**

---

## 1. 事前準備

| 項目 | 需求 | 查證來源 |
|---|---|---|
| Node.js | **24**（CI 固定用 24；`package.json` 的 `engines` 是 `>=22 <25`） | `.github/workflows/ci.yml`、`package.json` |
| npm | >= 10 | `package.json` `engines` |
| Supabase 帳號 | <https://supabase.com> | |
| Access Token | Supabase 後台 → Account → Access Tokens | CLI 需要 |

```bash
git clone --branch main --single-branch https://github.com/ericchen2023/go-by-myself-website.git
cd go-by-myself-website
git rev-parse HEAD          # 本文撰寫時為 acdbcb6…；現行 main 為 dd37a51…
npm ci
npm run doctor              # Node/npm/Python/git/lockfile 應全部 ✓
```

⚠ **`supabase` CLI 不在 `devDependencies` 裡**，指令都是用 `npx supabase`，
會抓當下最新版。`docs/IMPLEMENTATION_STATUS.md` 已列為待辦：
「GitHub Actions、Deno LTS 與 `npx supabase` 尚未全部鎖定 immutable 版本」。
若要可重現，請自行 pin 版本（例如 `npx supabase@2.x.y`）。

---

## 2. 建立 Supabase 專案

後台建立新專案。

- **名稱明確寫 staging**（例如 `gbm-staging`），避免日後與 production 混淆
- 記下 **專案 ref**（形如 `abcdefghijklmnop`，在專案 URL 裡）
- 記下資料庫密碼

### 2.1 先啟用兩個擴充套件

**這一步不做，migration 會失敗。**

後台 → Database → Extensions，啟用：

| 擴充 | 為什麼 | 查證來源 |
|---|---|---|
| `pg_cron` | migration 0009 會 `create extension if not exists pg_cron`，並排一個**每 10 秒**的 job `gbm-reconcile-robot-runtime`，負責把 telemetry 超過 10 秒判為 `stale`、超過 60 秒判為 `offline` | `202608280009_robot_events_telemetry_realtime.sql` 檔尾 |
| `pgcrypto` | migration 0010 用 `extensions.digest(...)` 產生 idempotency 的雜湊 | `202608280010_idempotency_and_command_event_guards.sql` |

---

## 3. 套用資料庫 migrations

### 3.1 指令

```bash
export SUPABASE_ACCESS_TOKEN=...        # 🔴 不要貼進聊天、不要 commit
npx supabase link --project-ref <你的-ref>
npx supabase db push
```

### 3.2 會套用哪些檔案

`supabase/migrations/` 下共 **11 個**，依檔名前綴順序執行：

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

### 3.3 ⚠ 這是沒有人走過的路

CI 的 `database` job 用的是**本機 Docker**（`npx supabase start` + `db reset` + `db test`），
**從來沒有對任何 hosted 專案跑過 `db push`**。

（查證：`.github/workflows/ci.yml` 的 `database` job 只有 `supabase start` / `db:reset` /
`db:test` / `supabase stop`，沒有 `db push`、沒有 `link`。）

所以請預期第一次可能會卡住。若某支 migration 失敗，**先看是不是 §2.1 的擴充沒開**。

### 3.4 套用後資料庫裡已經有什麼

這幾項是 **migration 自己建的**，不需要你手動加：

| 內容 | 來源 | 狀態 |
|---|---|---|
| 四個站點 `LIBRARY` / `ADMIN` / `HSS1` / `HSS2` 與路線圖 | migration 0003 | 已建立 |
| 車輛 `GBM-01` | migration 0003 | **`operational_status='disabled'`、`active=false`** |
| 八段 `physical_route_legs`（`A_B`…`D_A`） | migration 0006 | **`from_stop_code`/`to_stop_code` 為 `null`、`mapping_approved=false`** |
| 註冊時自動建立 profile 的 trigger | migration 0004（`after insert on auth.users`） | 已建立 |

八段那一列的狀態就是「A/B/C/D 對應哪四個站點**尚未有人簽核**」。
這是刻意的 fail-closed 狀態，**不要手動去改**。

### 3.5 ⚠ `seed.sql` 不會被 `db push` 套用

`supabase/seed.sql` 只在**本機** `supabase db reset` 時執行。
它的內容是把 `GBM-01` 啟用：

```sql
update public.vehicles
set operational_status = 'available', active = true,
    current_stop_code = 'HSS1', home_stop_code = 'HSS1',
    capabilities = '{"syntheticCompartment":true,"telemetryV2":true}'::jsonb,
    route_validation_enabled = false, updated_at = now()
where code = 'GBM-01';
```

檔案開頭自己就寫了：「Local and ephemeral-test seed only. Hosted staging provisions
its own scoped robot identity and operator accounts through audited environment setup.」

→ hosted 環境要用這台車的話，**自己在 SQL Editor 執行上面那段 UPDATE**。

🔴 **`route_validation_enabled` 必須保持 `false`**。那是三道閘門之一。

---

## 4. 部署 Edge Functions

### 4.1 指令

共三個（查證：`supabase/functions/` 下除 `_shared` 外的目錄）：

```bash
npx supabase functions deploy robot-api
npx supabase functions deploy delivery-intent
npx supabase functions deploy pickup
```

### 4.2 ⚠ `verify_jwt = false` 必須保持

`supabase/config.toml` 裡：

```toml
[functions.pickup]
verify_jwt = false

[functions.robot-api]
verify_jwt = false
```

**這不是設定錯誤，不要「修正」它。**

`robot-api` 是給自走車呼叫的，車沒有 Supabase 的使用者 JWT。函式自己會做認證——
它讀 `x-robot-client-id` 標頭，查對應的環境變數 token，用 **constant-time 比對**
（`index.ts` 裡的 `digest()` + `equal()`）。開啟 JWT 驗證反而會把車擋在門外。

未設定的 client、錯的 token、錯的 vehicle UUID 都會在碰到資料庫**之前**被擋下。

---

## 5. 設定 Edge secrets

### 5.1 實際會被讀取的變數

以下是從三個函式的原始碼 grep `Deno.env.get(...)` 得出的完整清單：

| 變數 | 哪個函式讀它 | 從哪來 | 備註 |
|---|---|---|---|
| `SUPABASE_URL` | `robot-api`、`delivery-intent`、`pickup` | Supabase **自動注入** | 通常不用手動設 |
| `SUPABASE_SECRET_KEY` | `robot-api`、`pickup` | 後台 Settings → API 的 `service_role` key | 🔴 見 §5.2 |
| `SUPABASE_PUBLISHABLE_KEY` | **`delivery-intent`** | 後台同頁的 `anon` / publishable key | 只有這一支用 |
| `CREDENTIAL_PEPPER_V1` | `pickup` | **自己產生**高熵值 | 取件碼雜湊用的 pepper |
| `ROBOT_GBM_01_TOKEN` | `robot-api` | **自己產生**高熵值 | 車端的 scoped token |
| `ROBOT_GBM_01_VEHICLE_ID` | `robot-api` | §6 建立車輛後的 UUID | |

（查證方式：對三個 `index.ts` 逐一 grep `Deno.env.get('...')`。
`delivery-intent` **不讀** secret key，它靠呼叫端的使用者 JWT 走 RLS。）

後兩個的命名規則來自 `robot-api/index.ts`：

```ts
function environmentKey(clientId: string, suffix: 'TOKEN' | 'VEHICLE_ID') {
  return `ROBOT_${clientId.toUpperCase().replaceAll('-', '_')}_${suffix}`;
}
```

→ `clientId = gbm-01` 就對應 `ROBOT_GBM_01_TOKEN` / `ROBOT_GBM_01_VEHICLE_ID`。

### 5.2 🔴 `SUPABASE_SECRET_KEY` 的邊界

那把 key 是 service_role，**會繞過所有 RLS**。

| 可以放 | 絕對不能放 |
|---|---|
| Edge Function 的 secrets | 瀏覽器 bundle |
| | Vercel 的 `VITE_*` 變數 |
| | 自走車 |
| | git commit |

車端只拿 `ROBOT_GBM_01_TOKEN`，那把 token 只能操作它自己那一台車。

### 5.3 設定指令

```bash
npx supabase secrets set CREDENTIAL_PEPPER_V1="$(openssl rand -hex 32)"
npx supabase secrets set ROBOT_GBM_01_TOKEN="$(openssl rand -hex 32)"
npx supabase secrets set SUPABASE_SECRET_KEY="<後台複製>"
npx supabase secrets set SUPABASE_PUBLISHABLE_KEY="<後台複製>"
# ROBOT_GBM_01_VEHICLE_ID 等 §6 拿到 UUID 再設
```

---

## 6. 車輛與 operator 帳號

### 6.1 取得車輛 UUID

`GBM-01` 已由 migration 0003 建立。在 SQL Editor：

```sql
select id, code, active, operational_status, route_validation_enabled
from public.vehicles where code = 'GBM-01';
```

把 `id` 填進 `ROBOT_GBM_01_VEHICLE_ID`：

```bash
npx supabase secrets set ROBOT_GBM_01_VEHICLE_ID="<剛查到的 uuid>"
```

要讓它可用，執行 §3.5 那段 UPDATE（`route_validation_enabled` 保持 `false`）。

### 6.2 開通 operator

Operator 才看得到營運畫面。判定邏輯（查證：`private.is_active_operator`）：

```sql
select exists (
  select 1 from public.user_roles role
  join public.profiles profile on profile.id = role.user_id
  where role.user_id = auth.uid()
    and role.role in (required_role, 'admin')
    and role.revoked_at is null
    and profile.account_status = 'active'
);
```

步驟：

1. 先用該 email 在網站上註冊登入一次（profile 會由 trigger 自動建立）
2. SQL Editor：

```sql
insert into public.user_roles(user_id, role)
select id, 'operator' from public.profiles
where normalized_email = 'someone@example.com';
```

`role` 只接受 `operator` / `support` / `admin`（table 的 check constraint）。
撤銷用 `update public.user_roles set revoked_at = now() where ...`。

---

## 7. 設定 Supabase Auth

**這一步漏掉的話，登入會失敗。**

正式模式的登入方式（查證：`src/production/adapter.js`）：

- `auth.signInWithOtp` —— Email magic link
- `auth.signInWithOAuth({ provider: 'google' })` —— Google 登入

兩者的轉址都用 `new URL('/', window.location.origin)`，也就是**網站自己的網域**。

後台 → Authentication → URL Configuration：

| 欄位 | 值 |
|---|---|
| Site URL | `https://<你的正式站網域>` |
| Redirect URLs | 同上，加上 `https://<你的正式站網域>/**` |

⚠ `supabase/config.toml` 裡寫的是 `site_url = "http://127.0.0.1:4173"`，
那是**本機開發用**的，hosted 專案要在後台另外設定。

Google 登入要另外在 Authentication → Providers 設定 OAuth client。
只想先跑起來的話，**先用 Email magic link 就好**，Google 可以之後再開。

---

## 8. 部署正式模式網站

### 8.1 開第二個 Vercel 專案

同一個 GitHub repo，但設定完全不同：

| 欄位 | 展示站（現有，不要動） | 正式站（新開） |
|---|---|---|
| Framework Preset | Vite | Vite |
| Install Command | `npm ci` | `npm ci` |
| Build Command | `npm run build:demo` | **`npm run build:production`** |
| Output Directory | `dist-demo` | **`dist-production`** |
| `VITE_SUPABASE_URL` | 留空 | `https://<ref>.supabase.co` |
| `VITE_SUPABASE_PUBLISHABLE_KEY` | 留空 | anon / publishable key |
| `VITE_DEPLOY_ENV` | 留空 | `staging` |

⚠ **Output Directory 一定要手動改。** `vercel.json` 裡沒有宣告 `outputDirectory`
（已查證，出現 0 次），Vercel 預設找 `dist`，但產出在 `dist-production`。

### 8.2 少設變數會直接報錯，不會安靜失敗

`src/config/runtime.js`：

```js
export function assertProductionBrowserConfig() {
  if (runtimeConfig.appMode !== 'production') return;
  if (!runtimeConfig.supabaseUrl || !runtimeConfig.supabasePublishableKey) {
    throw new Error('ENV_CONFIG_INVALID: production Supabase URL/publishable key 尚未設定。');
  }
}
```

### 8.3 CSP 已經允許 Supabase

`vercel.json` 的 CSP：

```
connect-src 'self' https://*.supabase.co wss://*.supabase.co
```

Supabase 的網域就是 `*.supabase.co`，所以 HTTP 與 Realtime WebSocket 都放行，
不需要改 CSP。**若使用自訂網域的 Supabase，才需要調整這一行。**

---

## 9. 🔴 做完之後車還是不會動

三道**各自獨立**的閘門，全部關著：

| 閘門 | 位置 | 現況 |
|---|---|---|
| `vehicles.route_validation_enabled` | 資料庫 | `false` |
| `physical_route_legs.mapping_approved` | 資料庫，八列全部 | `false`，且 `from_stop_code`/`to_stop_code` 為 `null` |
| 車端的實體→示意校正 | 自走車 | 不存在，telemetry 的 `route` 恆為 `null` |

任何一道沒開，`create_route_validation_job` 就會丟 `PHYSICAL_CAPABILITY_DISABLED`
或 `PHYSICAL_MAPPING_UNAPPROVED`。

**這些是安全設計，不是待修的 bug。不要為了「讓它動起來」而手動翻這些旗標。**
`docs/ROBOT_INTEGRATION_V2.md` 規定：翻旗標前必須先有書面簽核證據
（A–D 對四站的 mapping、`.stcm` checksum、實體 e-stop owner、現場人員）。

另外車端目前**沒有對外網路**（5G dongle 無數據方案、原 Wi-Fi AP 已不存在），
就算後端建好，車也還送不出 telemetry。那是另一條要平行處理的線。

---

## 10. 驗證

### 10.1 Edge function 活著嗎

```bash
curl -i https://<ref>.supabase.co/functions/v1/robot-api/api/v1/robot/commands \
  -H 'x-robot-client-id: gbm-01' \
  -H 'authorization: Bearer definitely-wrong'
```

| 回應 | 意義 |
|---|---|
| **401 `ROBOT_IDENTITY_INVALID`** | ✅ 正確——函式活著、secrets 設對了、認證有作用 |
| 503 `ENV_CONFIG_INVALID` | `SUPABASE_SECRET_KEY` 或 `SUPABASE_URL` 沒設好 |
| 404 | 函式沒部署成功 |

（查證：`robot-api/index.ts` 在 client id 或 token 不符時回 401 `ROBOT_IDENTITY_INVALID`；
缺 `SUPABASE_URL` / `SUPABASE_SECRET_KEY` 時回 503 `ENV_CONFIG_INVALID`。）

### 10.2 網站能登入、能建立投遞

1. 開正式站 → 用 Email magic link 登入（信會寄到 Supabase 內建 SMTP，有頻率限制）
2. 建立一筆投遞
3. 確認：**車輛抵達不得顯示「已完成投遞」**

第 3 點是刻意的。`docs/ARCHITECTURE.md` ADR-003：`arrived_dropoff`、command `accepted`
都不等於完成，只有 `CUSTODY_CONFIRMED` 才進入完成狀態。

### 10.3 用模擬器測完整鏈路

這是目前唯一能驗證 **Realtime WebSocket** 的方式——
`docs/IMPLEMENTATION_STATUS.md` 現在標的是 `DB AUTH VERIFIED / WIRE PENDING`
（授權邏輯測過，實際 WebSocket 從沒連過）。

```bash
export CONTROL_PLANE_URL=https://<ref>.supabase.co/functions/v1/robot-api
export ROBOT_VEHICLE_ID=<車輛 uuid>
export ROBOT_CLIENT_ID=gbm-01
export ROBOT_CLIENT_TOKEN=<ROBOT_GBM_01_TOKEN 的值>
export GATEWAY_DEPLOY_ENV=staging
npm run gateway
```

健康檢查：

```bash
curl http://127.0.0.1:8788/health/live      # 應 200
curl http://127.0.0.1:8788/health/ready     # 設定完整時 200，否則 503
```

依 `docs/ROBOT_INTEGRATION_V2.md` 的順序驗證：

1. 兩個 synthetic sender + operator + **已撤銷的 operator**，驗 RLS 與 private Broadcast
2. 每秒 telemetry、**10 秒 stale**、**60 秒 offline**、snapshot→subscribe 去重
3. 完整 sender/recipient 流程；arrival 不得顯示 completed
4. expired、duplicate、late ACK、restart、disconnect、invalid segment、cancel race

---

## 11. 檢查清單

```
□ Supabase 專案已建立，名稱含 staging
□ pg_cron 已啟用
□ pgcrypto 已啟用
□ npx supabase link 成功
□ npx supabase db push 成功（11 個 migration）
□ 三個 Edge Function 都已部署
□ config.toml 的 verify_jwt=false 未被改動
□ SUPABASE_SECRET_KEY 已設（且未外流到瀏覽器/車端/git）
□ SUPABASE_PUBLISHABLE_KEY 已設
□ CREDENTIAL_PEPPER_V1 已設（高熵）
□ ROBOT_GBM_01_TOKEN 已設（高熵）
□ ROBOT_GBM_01_VEHICLE_ID 已設（GBM-01 的 uuid）
□ GBM-01 已啟用，且 route_validation_enabled 仍為 false
□ operator 帳號已註冊並 insert 進 user_roles
□ Auth 的 Site URL / Redirect URLs 指向正式站網域
□ 第二個 Vercel 專案已建立（build:production / dist-production）
□ 展示站的 Vercel 專案「沒有」被加上任何 Supabase 變數
□ curl robot-api（錯 token）回 401 ROBOT_IDENTITY_INVALID
□ 網站能登入、能建立投遞
□ 抵達時「沒有」顯示投遞完成
```

---

## 12. 出問題時

| 症狀 | 可能原因 |
|---|---|
| `db push` 中途失敗 | pg_cron / pgcrypto 未啟用（§2.1） |
| robot-api 回 503 `ENV_CONFIG_INVALID` | `SUPABASE_SECRET_KEY` 未設 |
| robot-api 回 404 | 函式未部署，或路徑打錯（注意是 `/functions/v1/robot-api/api/v1/robot/...`） |
| 登入後被轉到 localhost | Auth 的 Site URL / Redirect URLs 沒改（§7） |
| 網站白畫面 + console `ENV_CONFIG_INVALID` | `VITE_SUPABASE_URL` 或 `VITE_SUPABASE_PUBLISHABLE_KEY` 沒設 |
| Vercel build 找不到產出 | Output Directory 沒改成 `dist-production`（§8.1） |
| 建立 route validation 被拒 | 正常——三道閘門仍關著（§9） |

---

## 13. 憑證處理

- `SUPABASE_ACCESS_TOKEN`、`SUPABASE_SECRET_KEY`、`ROBOT_GBM_01_TOKEN`、
  `CREDENTIAL_PEPPER_V1` **都不要**貼進聊天、issue、截圖或 commit
- `.env.example` 只放變數名稱，不放值（repo 現況就是如此）
- 若不慎外流：立刻在 Supabase 後台輪替，並檢查 git 歷史
- `SECURITY.md`：「Production secrets 不得進 browser、demo process、source control、
  logs 或 robot image。發現 secret 後應立即 revoke/rotate。」
