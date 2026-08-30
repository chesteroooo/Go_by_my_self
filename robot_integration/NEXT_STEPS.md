# 車不在身邊時可以做什麼

- 更新：2026-08-30
- 前提：**車輛不在現場、Aurora 無法接上、不做任何會讓車移動的事**
- 對應進度：[`STATUS.md`](STATUS.md)

---

## 1. 網站可以部署嗎？

**展示模式可以，而且現在就可以。正式模式不行。**

### 1.1 展示模式（demo）—— ✅ 可部署

已實際驗證（2026-08-30，網站 repo 仍在 pinned 基線 `acdbcb6`）：

| 檢查 | 結果 |
|---|---|
| `npm run build:demo` | ✅ 成功，產出純靜態檔 |
| 需要的環境變數 | **無** —— `src/config/runtime.js` 全部有安全預設值 |
| bundle 內 `supabase` 出現次數 | **0** |
| bundle 內外部 URL | 只有 `http://www.w3.org/2000/svg`（XML namespace，不是網路請求） |
| 安全標頭 | ✅ `dist-demo/_headers` 含 CSP、HSTS、`X-Frame-Options: DENY` 等 |
| 瀏覽器測試 | ✅ **25 passed, 1 skipped** —— 與交接文件記載的基線相符 |

**為什麼安全**：demo 是 build-time 隔離的獨立 artifact。它使用合成身份、假時鐘、
session storage，**不連 Supabase、不發真實通知、不控制真車**。

介面本身也標示清楚：

- 橫幅：`展示模式：合成身份、模擬車輛、非真實通知`
- 取件碼：`NDHU 4826` 明寫「僅供成果展示。正式版本會使用較長的一次性取件碼」
- 說明區：「展示不發送真實通知、不連 Supabase、不控制真車」

產出只有 4 個檔案 + assets，總計約 32 KB gzip：

```
dist-demo/index.html    _headers    health.json    assets/
```

### 1.2 先釐清：網站已經是獨立的 repo

不需要再拆分。

| | 路徑 | Repo | 可見性 |
|---|---|---|---|
| 自走車 | `my_bot/Go_by_my_self-main` | `chesteroooo/Go_by_my_self` | private |
| 網站 | `my_bot/go-by-myself-website` | `ericchen2023/go-by-myself-website` | public |

兩個是平行目錄，不是巢狀。自走車 repo **追蹤 0 個網站檔案**——
`robot_integration/` 只 pin 了網站的 commit SHA 並 vendor 了幾個 contract JSON
（見 [`PINNED_CONTRACT.md`](PINNED_CONTRACT.md)），沒有網站程式碼。

### 1.3 部署步驟（Vercel）

repo 已有 `vercel.json`（SPA rewrite + CSP/HSTS 標頭），但**尚未 link 專案**
（沒有 `.vercel/`），CI 也**沒有部署步驟**（四個 job 全是測試）。
所以部署需要你的 Vercel 帳號。

#### 方式 A：接 GitHub（建議）

在 <https://vercel.com/new> 匯入 `ericchen2023/go-by-myself-website`，設定：

| 欄位 | 值 | 為什麼 |
|---|---|---|
| Framework Preset | **Vite** | |
| Install Command | `npm ci` | 用 lockfile，與 CI 一致 |
| Build Command | `npm run build:demo` | 明寫，不要用預設的 `npm run build` |
| Output Directory | **`dist-demo`** | ⚠ 預設是 `dist`，**一定要改**，否則會找不到產出 |
| Environment Variables | **全部留空** | demo 不需要任何變數 |
| Node.js Version | 22 或以上 | `package.json` 的 `engines` 是 `>=22 <25`，`.nvmrc` 寫 24 |

`Build Command` 那格特別要注意：`package.json` 裡 `"build"` 其實就指向 `build:demo`，
但**明寫出來**比較保險——之後若有人改了 `build` 的定義，才不會默默部署到別的 artifact。

接好之後每次 push 到 `main` 會自動部署，PR 會有 preview。
`main` 有 branch protection 與四個 required checks，所以自動部署是安全的。

#### 方式 B：CLI 一次性

```bash
cd go-by-myself-website
npm ci
npm run build:demo
npx vercel deploy dist-demo --prod    # 需登入
```

適合只想先看到畫面、不想接 GitHub 的情況。

#### 🔴 一定要用「獨立的 Vercel 專案」，不是只換 hostname

`docs/DEPLOYMENT.md` 要求 demo 與 production 環境隔離。**用同一個 Vercel 專案很危險**：
之後若在該專案加上 production 的 Supabase 變數，**preview deployment 會繼承那些變數**，
等於把 production 憑證放進一個公開 PR 的預覽站。

該文件也明列：「Preview deployments 不得收到 production Supabase URL、secret、
OAuth/provider 或 robot credentials。」

→ demo 開一個專案（零變數），未來 production 另開一個。

### 1.4 其他託管選項

| 方式 | 安全標頭 | 備註 |
|---|---|---|
| **Vercel** | ✅ 走 `vercel.json` | 建議 |
| **Cloudflare Pages / Netlify** | ✅ 走 `dist-demo/_headers` | 也可以 |
| **GitHub Pages** | ❌ **兩種都不套用** | CSP、HSTS、`X-Frame-Options` 全部失效 |

repo 同時有 `vercel.json`（Vercel 用）與 `_headers`（Cloudflare/Netlify 用），
所以前兩種都能拿到標頭。GitHub Pages 最省事但拿不到任何標頭，
對一個公開的學生專題網站不理想。

### 1.5 正式模式（production）—— ❌ 還不行

`npm run build:production` 建得起來，但**跑不動**，因為它需要：

| 缺什麼 | 誰能給 |
|---|---|
| Supabase project（套 migrations、部署 `robot-api`） | staging owner |
| `VITE_SUPABASE_URL` / `VITE_SUPABASE_PUBLISHABLE_KEY` | 同上 |
| Edge secrets（`ROBOT_GBM_01_TOKEN` 等） | 同上 |

而且就算補齊，**公開站也不該顯示車輛位置**——`route` 目前一律 `null`（校正未簽核），
`capabilityEnabled=false`，所以不會有任何真實的車在動。

見 §1.3 的環境隔離警告——demo 與 production 必須是**不同的 Vercel 專案**。

---

## 2. 其他不需要車就能做的事

依「投入產出比」排序。

### 優先度高

**A. ~~部署 demo 網站~~ ✅ 已完成（2026-08-31）**
<https://go-by-myself-website.vercel.app/> —— 實測安全標頭生效、bundle 內 supabase 0 次、
與本機 demo build 位元組相同。

**B. 解 U0：車輛外網**
不需要車在現場也能推進——這是找電信/網路的事：
恢復 5G dongle 的數據方案，或確認校園 Wi-Fi 憑證。
這是 Phase 4 的硬需求，早點處理免得之後卡住。

**C. 推進三項簽核**
全部是人的決定，不需要車：

| 簽核項 | 內容 | 誰 |
|---|---|---|
| A–D mapping | A/B/C/D 分別對應 `LIBRARY`/`ADMIN`/`HSS1`/`HSS2` 哪一個 | robot team + 校方 |
| 八段 `.stcm` checksum | 值已算好，見 [`ROBOT_INVENTORY.md`](ROBOT_INVENTORY.md) §0.5 | robot owner |
| 現場安全程序 | **U2 實體 e-stop**、**U11 operator/incident contact 具名** | safety owner |

**U2 和 U11 是最硬的兩個。** 程式做得再完整，這兩項沒解決就不能讓車動。

**D. staging Supabase** ← 現在最有價值的一件事
步驟見 [`SUPABASE_SETUP.md`](SUPABASE_SETUP.md)。不需要車。
這是網站↔Supabase↔車這條**從未被真實流量碰過**的邊界第一次被測到。

### 優先度中

**E. 補 agent 的 health/readiness server**
Node gateway 有（`127.0.0.1:8788`），Python agent 沒有。交接文件 §5.3 列為缺口。
純軟體，不需要車。

**F. 修 `BridgeClient` 不重連的限制**
目前遇到錯誤就永久丟棄連線，bridge 重啟後 agent 要跟著重啟。
對 agent 是 fail-closed（安全），但運維上不方便。需要小心設計——
mid-DISPATCH 靜默重連是錯的（bridge 重啟後 leg 狀態和 deadman latch 都沒了）。

**G. Jetson 的 git checkout**
現在用 tar over ssh 部署，無法追版本。需要一把能讀 private repo 的 deploy key。
不需要車在現場，但需要車能連上。

### 優先度低（等硬體）

**H. 實體→示意校正**
需要實地走一次路線量測，車必須在。

---

## 3. 明確不做的事

- ❌ 任何會讓輪子轉的操作——包含 U3 的 STM32 逾時實驗
- ❌ 啟動底盤節點以外的任何控制節點
- ❌ 打開 `capabilityEnabled` 或 `route_validation_enabled`
- ❌ 設定 `GBM_UNAPPROVED_WHEELS_OFF`
- ❌ 把 demo 部署到未來正式站要用的 hostname

---

## 4. 建議的下一步

**現在就做**：部署 demo 網站（§1.3）。

**同時去談**：U0 車輛外網、U2 實體 e-stop、U8 A–D mapping。
這三項都不需要車在現場，而且都是後面所有階段的前置。

**車回來之後第一件事**：接上 Aurora，用真硬體重跑一次 `bridge_smoke`
（不移動車輛），量測真實的換圖耗時與重定位成功率——
那是目前唯一只在協定層驗證過、尚未有真機數據的部分。
