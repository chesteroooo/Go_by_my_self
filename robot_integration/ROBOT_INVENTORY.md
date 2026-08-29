# 車端環境盤點與 Robot Questionnaire（第一輪，唯讀）

- 撰寫日期：2026-08-29
- 盤點機器：開發 PC（WSL2），**不是** Jetson
- 網站 contract repo：<https://github.com/ericchen2023/go-by-myself-website>（public）
- **Pin 的 contract commit SHA：`acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d`**
- 本文件所在 repo：`chesteroooo/Go_by_my_self`（private，已確認 unauthenticated 404）

> 本輪只做 clone、讀文件、跑測試與唯讀盤點。**沒有連上車、沒有送任何 command、沒有啟用 physical capability。**

## 0. 證據等級定義

本文件嚴格區分三級，避免把「repo 裡寫著」誤當成「實機驗證過」：

| 標記 | 意義 |
|---|---|
| `CONFIRMED-PC` | 本輪在這台 PC 實際執行指令得到的結果 |
| `REPO-DOC` | 從車端 repo 原始碼／文件讀到，**未**對執行中的硬體驗證 |
| `MEASURED-0827` | **2026-08-27 由前一輪在 Jetson 上實測**（原始輸出見車端 repo 的 `WEB_ROBOT_INTEGRATION_PLAN.md` §12）。本輪未複驗，視為「當時為真」 |
| `UNKNOWN` | 需要連上車或需 robot owner 回答，本輪無法確認 |

---

## 0.5 ⚠ 第二輪更新（2026-08-29 稍晚）：U1 已解除，已完成實機盤點

本文件 §1 原本記載「無法連上 Jetson」。**該結論已被推翻。**

**根因**：Windows 端 RNDIS 介面對 `10.0.11.2` 的 **ARP entry 處於 `Stale`**。
從 Windows 執行一次 `Test-NetConnection 10.0.11.2 -Port 22` 迫使重新解析後，
**WSL 這條路立刻就通了**。並非車輛或 sshd 的問題。

**已實測確認（`CONFIRMED-LIVE` 2026-08-29）**：

| 項目 | 值 |
|---|---|
| ssh | ✅ 通。`hostname=wheeltec`，**uptime 8 天**，load 0.00 |
| 架構 | `aarch64`，Ubuntu 20.04.6 LTS，kernel `5.10.216-tegra` |
| Python | **3.8.10**；`python3.10/3.11/3.12` **全部不存在** |
| Node.js | **未安裝** |
| ROS | Noetic；`ROS_MASTER_URI=http://localhost:11311`；**roscore 未執行** |
| 記憶體／磁碟 | 3425 MB total / 1918 MB available；116 G 中剩 **25 G** |
| `~/aurora_ros` | ✅ 存在（Aurora SDK 已建置） |
| `~/Go_by_my_self` | 🔴 **不是 git repo** —— 無法 pin commit |
| `~/maps/` | 八段 `.stcm` 齊全 + `A_D-2` + `compus5.2`（共約 1.8 GB） |

**U9 已解除** —— 八段 taught-route map 的 SHA-256（2026-08-29 於 Jetson 實算）：

| 段 | 大小 | SHA-256 |
|---|---|---|
| A_B | 85,972,680 | `009bcedca29f1ca739cf1dca828c1dfea241403fb017d0eeb2d12c14531055ce` |
| B_C | 67,655,860 | `3eded9ec811866886ebbb51fd1e5b2723554cf1971fd8b6bb8a9044f558e16c9` |
| C_D | 83,586,387 | `3c422d739d29f56bd83ef406a66f6ad317e19c9dd78ff5008f18b74d5781256a` |
| D_A | 180,594,071 | `b68a175f6a559a55a47890e15739cc0501776176e8985033dedf59912449b9a4` |
| D_C | 80,165,177 | `6d386171bef1b48319a5d8d3a9bfd526d37b35ec0539117b4342fc1ed38af78b` |
| C_B | 68,011,780 | `dd46ba387aab1d759f7748fe66cadf1d2b900437e2eec86cad9a4c0e187006d1` |
| B_A | 82,602,206 | `d7329329f8421bffe96f191f10e0c30e2067b5b27b83433303680dc4891d40c2` |
| A_D | 278,043,944 | `378cdb36fbed06dc27cb5b79447c00f0e3b832039b2803c7ea192e4a3094eee8` |

> 這是 checksum，不是地圖內容，可安全記錄。**`.stcm` 檔案本身仍不得離開車端／private repo。**
> 簽核 manifest 時必須用這組值；日後任一段重新示教，checksum 必須跟著更新並重新簽核。

### 0.5.0 🔴 P0（新發現）：Jetson 的系統時鐘停在 1970-01-09

實測（2026-08-29）：

```
Jetson  date -u  →  1970-01-09 01:28:01 UTC
PC      date -u  →  2026-08-29 14:54:53 UTC
差距 ≈ 1,787,318,812 秒（約 20,686 天）

timedatectl → System clock synchronized: no / NTP service: inactive
hwclock -r  → 1970-01-09（/dev/rtc0、rtc1 存在，但 RTC 本身也是 1970
               → RTC 電池沒電或從未設定過）
```

**證據**：透過隧道連外時，`curl https://github.com` 失敗（HTTP 000，0.3 s），
但加 `-k` 跳過憑證驗證後**兩個網站都回 HTTP 200**。
失敗原因是所有憑證的 `notBefore` 相對於 1970 都在「未來」。

**這不只是連線問題，它會讓三件事默默壞掉：**

1. **TLS 永遠失敗** —— 就算外網修好了，車還是連不上 `*.supabase.co`。
2. **Telemetry 立刻被判 offline** —— `observedAt` 會送 1970，
   server 算 `receivedAt - observedAt` ≈ 56 年 → 遠超 60 秒的 offline 門檻。
   `bootId`/`sequence` 排序與 last-known-good 也全部失去意義。
3. 🔴 **Command expiry 檢查形同失效（安全問題）** ——
   `contract.py` 的 `validate_command()` 用**車端本機時間**比對：
   ```python
   if expires_at <= (now or datetime.now(timezone.utc)):
       raise ContractError("COMMAND_EXPIRED", ...)
   ```
   時鐘在 1970 時，任何 `expiresAt`（2026）都遠在「未來」，
   **`COMMAND_EXPIRED` 永遠不會觸發**。
   一個幾小時前就該作廢的 DISPATCH 仍會被接受並執行。
   這正好打穿交接文件要求的 fail-closed 保證。

**處理結果（2026-08-29，已執行）**：

```
sudo date -u -s "2026-08-29 14:59:20"   → 系統時間已設定
sudo hwclock -w                          → 已寫入 RTC
驗證：date -u → 2026-08-29 14:59:21 UTC / RTC → 2026-08-29 22:59:21 +08:00
```

設定後，透過隧道**在完整憑證驗證下**連外全部成功：

| 目標 | 結果 |
|---|---|
| `https://github.com` | HTTP 200（1.68 s） |
| `https://supabase.com` | HTTP 200（3.82 s） |
| `https://api.github.com` | HTTP 200（0.69 s） |

**仍未解決的三點**：

1. ⚠ **`NTP service: inactive`、`System clock synchronized: no`** ——
   目前的時間是手動設的，會隨石英誤差漂移。外網到位後必須啟用 NTP。
2. ⚠ **RTC 電池是否還有電，未驗證** —— 已 `hwclock -w` 寫入，但**沒有重開機測試**
   （不會為了測試而重啟車輛）。若電池已沒電，重開機仍會退回 1970。
   需要實際重啟一次確認，或直接裝 `fake-hwclock` / 換電池。
3. 🔴 **clock sanity gate 仍必須實作** —— 手動設時間不是解法。
   Phase 1 的 agent 啟動時必須檢查系統時間合理性，不合理就拒絕啟動。

> 附註：Jetson 時區設為 `Asia/Shanghai`，位置實際在花蓮，應為 `Asia/Taipei`。
> 兩者都是 UTC+8，功能上無差異，但建議一併修正以免誤導。

**Phase 1 必須新增的設計（clock sanity gate）**：
agent 啟動時檢查系統時間是否在合理範圍（例如 > 2025-01-01），
不合理就**拒絕啟動**並回報 fault，比照現有的
`Robot identity/control plane environment is incomplete.` fail-closed 模式。
**不能依賴「有人記得去設時間」。**

### 0.5.0b 桌邊外網通道（bench only，2026-08-29 已驗證可用）

在時鐘修好後，以下鏈路整條打通：

```
Jetson 127.0.0.1:8888  ──ssh -R──▶  WSL 127.0.0.1:8888 (CONNECT proxy)  ──▶  網際網路
```

- WSL 端跑一個只處理 `CONNECT` 的極簡 proxy（`scratchpad/connect_proxy.py`）。
- 車端只需 `export https_proxy=http://127.0.0.1:8888`；
  Python agent 用的 `urllib` **原生支援此環境變數**，不需改程式。

⚠ **這是桌邊測試通道，不是車輛的現場網路路徑。**

- 只在 `ssh -N -R` session 開著時有效。
- 車在校園移動時不可能拖 USB 線接 PC → **Phase 5/6 不適用**。
- 多一層 proxy 會改變延遲特性 → **`stale`/`offline` 門檻不得用這條通道測出的數字當正式證據**。
- U0（車輛自有外網）**仍然是 Phase 4 的必要條件**，未被此通道取代。

### 0.5.2 🔴 U3 調查結果（2026-08-29）：「殺循跡節點」不是 safe-stop

Phase 2 開工前對底盤驅動做的唯讀程式碼調查。

**已確認（讀 `~/wheeltec_robot/src/turn_on_wheeltec_robot/`）**：

| 事實 | 證據 |
|---|---|
| `/cmd_vel` 由底盤節點以 `queue_size=1` 訂閱 | `wheeltec_robot.cpp:488` |
| `Cmd_Vel_Callback` **直接**把 twist 打包成序列埠封包送 STM32 | `wheeltec_robot.cpp` Cmd_Vel_Callback |
| **ROS 這一層沒有任何 cmd_vel 逾時／看門狗** | 全套件 grep `timeout\|watchdog\|last_cmd\|failsafe\|deadman` 只命中序列埠讀取逾時（2000 ms），與速度指令無關 |
| 沒有 cmd_vel mux／smoother 套件 | `~/wheeltec_robot/src/` 無相符套件 → 多個發佈者會直接互搶 |
| **STM32 韌體原始碼不在車上** | 找不到 → 韌體層是否有指令逾時，**無法從程式碼確認** |

**因此**：前一輪提案的 safe-stop =「零速 ＋ 殺循跡節點」有危險的順序相依性。

`ros_move_follow_route.py` 離開前只 `cmd_pub.publish(Twist())` **一次**。
若那一則遺失，或若 STM32 沒有指令逾時，**最後一筆非零速度會一直留著，車會繼續開**。
「殺節點」本身完全不是停車機制 —— 節點死了就沒有人再發任何 `/cmd_vel`，
車只會保持最後收到的速度。

**Phase 2 的 safe-stop 因此定義為**：

1. 停止 pure-pursuit 產生運動指令；
2. **持續**以控制頻率重複發布零速（不是發一次）；
3. 以 `/odom` 回授**驗證車真的停了**；
4. 停不下來 → 回 `SAFE_STOP_FAILED`（failed/fault），**不得謊報 cancelled success**；
5. **絕不把「殺節點」當作停車手段**；
6. 依審查 SA-3，safe-stop **只允許原地煞停並保持位姿**，不得倒車。

**仍為 `UNKNOWN`，需要一個實驗回答**（低風險、但必須 robot owner 在場）：

> **輪子架空**，發布一個非零 `/cmd_vel`，然後**停止發布**，觀察輪子是否在數秒內自行停下。
> - 會停 → STM32 有指令逾時，是額外的一道保護（但仍不作為主要機制）
> - 不會停 → 韌體沒有逾時，**上述第 2、3 點就是唯一的保護**，且任何造成節點死亡的
>   狀況（crash、OOM、ssh 斷線）都會讓車以最後速度繼續前進 —— 這會直接影響
>   Phase 6 的 GO 判斷與實體 e-stop 的必要性。

### 0.5.3 底盤唯讀實測（2026-08-30，車輛未移動）

第一次啟動車上節點。**全程未發布任何 `/cmd_vel`，輪子沒有轉動。**

先讀原始碼確認節點本身不會主動送速度，才啟動：序列埠只有兩處寫入 ——
`Cmd_Vel_Callback` 內（要有人發 `/cmd_vel` 才觸發），以及**解構子**
（送全零後關閉埠）。以 SIGINT 關閉，讓解構子正常執行。

| 量測 | 結果 |
|---|---|
| `/odom` 頻率 | **19.99 Hz**（≈20 Hz） |
| `/odom` `twist.twist.linear.x` | **0.0**（車靜止，正確） |
| `/PowerVoltage` | **25.90 V**（實際電池電壓） |
| `/cmd_vel` 發佈者 | **None**（只有底盤節點在訂閱，證實無人發送） |
| `/imu` | 存在 |
| 序列埠 | `/dev/wheeltec_controller` → `ttyACM0`，STM32 通訊正常 |

**驗證了 `bridge.py` 的三個假設**：

1. topic 名稱 `/odom`、`/PowerVoltage`、`/cmd_vel` 全部正確；
2. odom **20 Hz** 與 `route_follower.py` 的 `RATE_HZ = 20` 相符 ——
   safe-stop 的速度驗證每個控制週期都有新的回授；
3. 電壓確實可讀 → **U4 完全解除**。依 contract，`voltageV` 可送，
   但 `percent` 在放電曲線校正前**必須** `null`。

**尚未進行**：STM32 指令逾時實驗（發非零 `/cmd_vel` 後停止發布，看輪子是否自停）。
那一步會讓輪子轉動，需要輪子架空、robot owner 在場、實體 e-stop 在手。
**U3 仍為 `UNKNOWN`。**

### 0.5.1 🔴 U0 仍然成立：車上確實沒有外網（已在實機複驗）

```
getent hosts supabase.com  → DNS FAIL
ping 8.8.8.8               → 100% packet loss
curl https://github.com    → HTTP 000（失敗）
```

**根因已查明（路由表）**：

```
default via 10.0.11.254 dev usb0   metric 20100   ← 優先
default via 192.168.0.1  dev wlan0 metric 20600   ← 備援
```

| 閘道 | 實測 | 判讀 |
|---|---|---|
| `10.0.11.254`（usb0，**優先**） | ✅ ping 通，17–19 ms | **5G/4G dongle 的閘道，裝置在、但沒有上行數據服務** |
| `192.168.0.1`（wlan0，備援） | ❌ 100% loss | wlan0 profile 顯示 activated，但**該 AP 已不存在** |
| DNS | `127.0.0.53`（systemd-resolved stub） | 上游死掉，因此解析全失敗 |

也就是說：**兩條 default route 都不通** —— 優先那條的閘道會回 ping 但不轉發到網際網路，
備援那條的 AP 已消失。這不是設定寫錯，是**兩條路的上游都沒有服務**。

**順帶發現的可用路徑**：Jetson 與這台 Windows PC **同在 `10.0.11.0/24`**
（Jetson `10.0.11.2`、Windows `10.0.11.7`，實測互 ping 通），而 **PC 有正常外網**。
因此 Phase 1–3 的開發與測試**不需要車輛外網**（詳見 `INTEGRATION_PLAN.md` §2.2）。

---

## 1. ~~最重要的一項結論：這台機器連不到車~~（已由 §0.5 推翻，保留為過程記錄）

| 探測 | 結果 |
|---|---|
| `ping 10.0.11.2` | 有回應，但 **ttl=60、RTT 62–532 ms、抖動極大** |
| `traceroute`／`ping -t 1` | `From 172.27.16.1 Time to live exceeded` → 封包**走預設閘道出去**，不是同網段 |
| TCP 22 (ssh) | closed/filtered（`ssh` 連線 timeout） |
| TCP 11311 (ROS master) | closed/filtered |
| 對照組：WSL 閘道 `172.27.16.1` | ttl=128、RTT 0.9 ms（真正的同網段長相） |
| 對照組：`8.8.8.8` | ttl=114、RTT 32 ms |
| `ping 192.168.11.1`（Aurora） | 100% packet loss |
| `rosnode list` | timeout（`ROS_MASTER_URI=http://10.0.11.2:11311` 無 master） |

補充量測（延長逾時後）：ICMP **20 封 0% 遺失**、RTT 38–206 ms、TTL 穩定 60；
ssh 即使把 `ConnectTimeout` 拉到 **60 秒**仍 `Connection timed out`。

**判讀（已對照 2026-08-27 的實測記錄修正）**：

- 高延遲**不是**異常。前一輪記錄 `ping 10.0.11.2 → rtt 90.6–643.9 ms (USB RNDIS)`，
  與今日 38–206 ms 同一數量級 —— **USB RNDIS 這條鏈路本來就是這個延遲**。
- ROS master 埠關閉**也不是**異常。前一輪記錄 `roscore → not running`。
- 因此**不能**斷言「回應的不是 Jetson」。誠實的結論是：
  **ICMP 可達且穩定，但 TCP 22 不接受連線，無法建立 session。**
  可能原因（本輪無法區分）：sshd 未執行／防火牆／**DHCP 把 `10.0.11.2` 換給了別的裝置**
  （CLAUDE.md 明確警告這條鏈路的位址會被 DHCP 搬動）。

**結論不變：本輪無法進行任何實機 ROS／Aurora 盤點。**
需要連車才能確認的題目仍標 `UNKNOWN`，不以推測填空（安全規則第 4 條）。

**要解除這個阻塞，需要 robot owner**：確認 Jetson 電源與 sshd 狀態、確認它目前實際的 IP
（DHCP 可能已搬動）、以及提供車輛處於安全靜止狀態的時間窗。

### 1.1 🔴 P0（新增）：車輛在 2026-08-27 完全沒有對外網路

前一輪在 Jetson 上的實測：

```
getent hosts supabase.com   → DNS FAIL
ping -c2 8.8.8.8            → 100% packet loss
ping -I wlan0 192.168.0.1   → 100% loss（該 AP 已不存在）
curl https://github.com     → Could not resolve host
nmcli con show --active     → wlan0 顯示 activated，但無法通訊
```

**整個架構的前提是車端能主動對 Supabase 發 outbound HTTPS。**
車上沒有外網 = command polling、telemetry、ACK **全都不可能運作**。

這是**與 U1 並列的最高優先阻塞**，且它不會因為 ssh 修好就自動解決。
需要：手機熱點或校園 Wi-Fi 憑證，並實測 `curl https://<project>.supabase.co` 成功。

## 2. 這台 PC 的環境（CONFIRMED-PC）

| 項目 | 值 |
|---|---|
| OS | Ubuntu 20.04.6 LTS (Focal) |
| Kernel | `6.18.33.2-microsoft-standard-WSL2` |
| CPU 架構 | `x86_64` |
| 網路 | WSL2 NAT，`eth0 172.27.31.39/20`，預設閘道 `172.27.16.1` |
| ROS | Noetic，安裝於 `/opt/ros/noetic`；`rospy` 可 import |
| 系統 Python | 3.8.10（另有 3.9） |
| ROS Python | **3.8.10** —— `rospy` 綁在系統 Python |
| Node.js | 本輪安裝 v24.20.0（nvm，user-local） |
| npm | 11.19.0 |
| Git | 2.25.1 |
| 額外安裝 | Python 3.12.11（user-local `~/.local/py312`，僅為跑 contract harness） |

### 2.0 Jetson 環境（`MEASURED-0827`，本輪未複驗）

| 項目 | 值 |
|---|---|
| 機型 | NVIDIA Jetson Orin Nano（wheeltec 底盤 + STM32 馬達控制板） |
| OS / 架構 | Ubuntu 20.04、**ARM64**、kernel `5.10.216-tegra`（L4T R35.6.0） |
| ROS | ROS 1 Noetic，`/opt/ros/noetic` |
| Python | **3.8.10**（numpy 1.17.4、requests 2.22.0、PyYAML） |
| Node.js / npm | **未安裝** |
| rosbridge | **無**（只有 `async_web_server_cpp`） |
| 記憶體 | 3425 MB total / 1923 MB available |
| 磁碟 | 116 G，剩 25 G |
| `~/maps/` | 八段 `.stcm` 齊全（65–266 MB）+ `compus5.2.stcm` 661 MB |
| `~/Go_by_my_self` | 存在，**但不是 git repo** |
| `~/.bashrc` | `ROS_MASTER_URI=http://10.0.11.2:11311`、`ROS_IP=10.0.11.2` |

三個直接影響設計的推論：

1. **Jetson 沒有 Node** → 網站的 Node gateway simulator **不能**在車上跑，車端只能是 Python 路線。
2. **Jetson 只有 Python 3.8** → contract harness 要求 3.10+，車上**沒有**符合的 interpreter；
   需另裝 ARM64 版 Python 3.12（本 PC 已用 x86_64 版驗證此作法可行）。
3. **`~/Go_by_my_self` 不是 git repo** → 無法 pin commit、無法追版本。
   Phase 1 必須先把車上部署改成正規 checkout，否則「pin 網站 contract SHA」在車端根本無從落實。

### 2.1 ⚠ Python 版本衝突（架構層級，必須在設計中處理）

- 網站 contract harness（`scripts/doctor.mjs`、`scripts/run-python-tests.mjs`）**硬性要求 Python 3.10+**。
- ROS Noetic 的 `rospy` 綁 **Python 3.8**（Ubuntu 20.04 的系統 Python）。Jetson 亦為 Noetic，預期相同。
- 兩者**無法在同一個 interpreter 內共存**。這是 adapter 設計的第一個約束，不是可以繞過的環境小問題。

## 3. 網站 repo 基線驗證（CONFIRMED-PC）

```
git rev-parse HEAD  → acdbcb67a80a7cb1fdf6ba9a0a8268abd60a0b5d
git status          → 乾淨，與 origin/main 同步
```

remote `main` 的 HEAD 就是交接基線 SHA，**不需處理 protected main 前進的情況**。

### 3.1 GitHub required checks（基線 SHA，全綠）

| Check | 結果 |
|---|---|
| `quality` | success |
| `browser` | success |
| `database` | success |
| `edge-contract` | success |

### 3.2 本機測試結果

| 指令 | 結果 |
|---|---|
| `npm ci` | 199 packages，0 vulnerabilities |
| `npm run doctor` | 全 `✓`（需 `PYTHON=~/.local/py312/bin/python3`） |
| `npm run check` | **exit 0（全過）** |
| `npm run lint` / `typecheck` | exit 0 |
| Vitest | 8 files / **39 tests passed** |
| Python agent unittest | **5 tests OK** |
| `contract:fixtures` | 2 commands / 1 telemetry / 1 fault；驗證 6 schemas + canonical route |
| `docs:check` | local links 解析成功，route pin 一致 |
| build demo / production | 成功；bundle 23.3 / 78.7 KiB gzip，皆在預算內 |
| boundary / bundle check | 通過 |

### 3.3 獨立驗證 route graph checksum

自行以 `sha256(JSON.stringify(graph without checksum))` 重算：

```
expected: sha256:712c4b12e3932647eb0856699fe4ace4bd9a2434c325b97451e07abbd7120ef9
actual  : sha256:712c4b12e3932647eb0856699fe4ace4bd9a2434c325b97451e07abbd7120ef9
MATCH   : true
```

### 3.4 Fail-closed 行為實測（三項皆正確）

| 情境 | 實際輸出 | exit |
|---|---|---|
| 未設 identity | `Robot identity/control plane environment is incomplete.` | 1 |
| `PYTHON_AGENT_ADAPTER=aurora-ros` | `Aurora/ROS adapter is not implemented; physical capability fails closed.` | 1 |
| `GATEWAY_DEPLOY_ENV=production` | `Dry-run adapter is forbidden in production.` | 1 |

### 3.5 Physical gate 現況（確認仍全部關閉）

`contracts/physical-route-manifest.v1.json`：`capabilityEnabled=false`、`mappingStatus=unapproved`、
`A/B/C/D` 全為 `null`、八段 `allowedSegmentIds` 全為 `[]`。
DB 端 `vehicles.route_validation_enabled=false`、`physical_route_legs.mapping_approved=false`。

---

## 4. 車端 repo 已文件化的控制介面（REPO-DOC，未實機驗證）

以下全部來自 `chesteroooo/Go_by_my_self` 原始碼。**這些是設計輸入，不是驗收證據**，
每一項都必須在能連上車之後重新以 `rostopic info`／`rosservice info` 驗證。

### 4.1 Aurora S 視覺 SLAM

| 項目 | REPO-DOC 值 | 來源 |
|---|---|---|
| 連線 | Ethernet `192.168.11.1`（USB-C 僅供電） | `aurora/aurora_slam.launch` |
| Pose topic | `/slamware_ros_sdk_server_node/robot_pose` | 同上 + `ros_move_follow_route.py` |
| Pose 型別 | `geometry_msgs/PoseStamped` | `ros_move_follow_route.py` |
| Pose 頻率 | `robot_pose_pub_period=0.05` → **設定值 20 Hz**（CLAUDE.md 記錄實測 ~15 Hz，**兩者不一致，待實機釐清**） | launch |
| Frames | `aurora_map` / `aurora_odom` / `aurora_base_link`（刻意與 wheeltec 的 `map/odom/base_link` **分離**） | launch |
| 狀態 topics | `/system_status`、`/relocalization_status`、`/state` | `aurora/aurora_status.py` |
| Map 服務 | `sync_get_stcm`（存）、`sync_set_stcm`（載）、`relocalization`、`relocalization/cancel` | `aurora/aurora_map.sh`、`aurora/reloc_wait.py` |
| 掛載 | 車前、橫向置中、高 0.45 m、前於 `base_link` 0.15 m | CLAUDE.md |
| 已知限制 | `no_preview_image` 必須為 `true`，否則 Jetson 上約 1 秒後 SIGSEGV（3/3 重現） | launch 註解 |
| 併發限制 | **同時只能有一個 client 持有 Aurora**（Remote app 與 ROS node 互斥） | CLAUDE.md |

⚠ **重定位狀態是 edge-triggered**：`reloc_wait.py` 的註解明確記載，裝置持續回報 SUCCEED 時 topic 上發的是
`RelocalizationNone`，`RelocalizationSucceed` **每次重定位只出現一則**。訂閱建立晚於該則訊息就永遠等不到。
`reloc_wait.py` 的做法是「先訂閱、確認訂閱接上發佈者、才送出請求」，並以「車靜止時位姿跳變 > 1.0 m」作獨立佐證。
**任何 adapter 都必須沿用這個模式，不能用 `rostopic echo | grep` 等待。**

### 4.2 路線（八段示教，A/B/C/D）

`Detect/new_detect/route/` 下有八段獨立路線，每段一張 `.stcm`：

| 段 | 長度 | waypoint | 離線模擬橫向誤差（中位／最大） |
|---|---|---|---|
| A→B | 164.7 m | 281 | 0.153 / 0.612 m |
| B→C | 129.2 m | 219 | 0.155 / 0.602 m |
| C→D | 151.8 m | 259 | 0.156 / 0.600 m |
| D→A | 432.7 m | 682 | 0.163 / 0.571 m |
| D→C | 152.5 m | 250 | 0.158 / 0.508 m |
| C→B | 131.5 m | 226 | 0.152 / 0.602 m |
| B→A | 167.4 m | 276 | 0.158 / 0.592 m |
| A→D | 432.7 m | 752 | 0.148 / 0.623 m |

- Plan 格式：`plan_X_Y.csv`，欄位 `x, y, yaw_rad`，座標系 `aurora_map`
- **單位：公尺；heading：弧度（yaw）**（REPO-DOC，實機需再確認正負號與零點方向）
- ⚠ **每段是各自獨立的座標系**，`.stcm` 原點即該段起站。`A_B.stcm` 裡的 B 與 `B_C.stcm` 裡的 B **不是同一組座標**。
- ⚠ **跑完一段必須換圖 + 重定位（約 60–80 秒，期間位姿暫停是正常的）才能跑下一段。不能把三段接起來連續開。**
- `routes_site/` 是把八段配準到同一座標系的**顯示用**整合地圖（殘差中位 0.34–1.20 m，整體 0.82 m），不改變行車時位姿仍在該段座標系的事實。
- `.stcm` 檔案本身在 Jetson 的 `~/maps/`（gitignored）。**本 PC 的 `~/maps/` 是空的，因此本輪無法計算任何 route file 的 SHA-256。**

### 4.3 循跡控制器 `ros_move_follow_route.py`

| 項目 | REPO-DOC 值 |
|---|---|
| 演算法 | pure pursuit |
| 訂閱 | pose topic（預設 `/slamware_ros_sdk_server_node/robot_pose`） |
| 發佈 | `/cmd_vel` (`geometry_msgs/Twist`)、`/route_plan` (`nav_msgs/Path`, latched) |
| 巡航速度 | `MAX_SPEED_V = 0.6` m/s |
| 角速度上限 | `MAX_TURN_W = 0.6` rad/s |
| 到達判定 | `GOAL_TOL = 0.3` m |
| 位姿逾時 | `POSE_TIMEOUT = 1.5` s → 停車 |
| 橫向保護 | `> 3.0 m` 連續 `1.0 s` → 停車；`> 2.0 m` 連續 `1.0 s` → 重新對線 |
| 啟動寬限 | 收到第一個位姿後 3.0 s 內不因橫向超限退出 |
| 控制頻率 | 20 Hz |
| 方向性 | **路線只能沿建圖方向走，逆向會失去視覺重定位** |

🔴 **P0 介面缺口**：這個控制器**沒有任何 ROS service / action / topic 介面**。
它是 `argparse` CLI + 鍵盤互動（**空白鍵 = 緊急停止／解除，q = 停車結束**），
完成與失敗只透過 **process 退出**表達。

因此目前**不存在**契約要求的：
- 可程式化的 route start
- 可在長時間 DISPATCH 執行中送達的 CANCEL
- 可信的 completed 訊號（`completed` 必須來自 controller 真正完成，不能用 process exit code 猜）
- 結構化的 failure reason

**這是 Phase 2 的主要工作，不能靠改名 dry-run adapter 迴避。**

### 4.4 電池

`diagnose_base.sh` 會逐一探測 `/PowerVoltage`、`/power_voltage`、`/voltage`、`/battery`、`/Power`，
並在都找不到時印出「(沒有電壓話題，改用萬用表量電池)」。

→ **車上是否有電壓 topic 目前在 repo 內就是未定的**，標 `UNKNOWN`。
依 contract，未校正前 `battery.percent` **必須** 送 `null`。

---

## 5. Robot integration questionnaire（30 題）

| # | 題目 | 狀態 | 答案／說明 |
|---|---|---|---|
| 1 | Controller platform 與 onboard compute | `MEASURED-0827` | NVIDIA **Jetson Orin Nano** + wheeltec 底盤 + STM32 馬達控制板 |
| 2 | OS 與 CPU architecture | `MEASURED-0827` | Ubuntu 20.04、**ARM64**、kernel `5.10.216-tegra`（L4T R35.6.0） |
| 3 | ROS / ROS2 / none；版本 | `MEASURED-0827` | **ROS 1 Noetic**，`/opt/ros/noetic`。無 rosbridge |
| 4 | Localization source | `MEASURED-0827` | **SLAMTEC Aurora S 視覺 SLAM**（Ethernet `192.168.11.1`），輔以輪速里程計 |
| 5 | 物理座標系、原點、單位、方向 | `MEASURED-0827` | **公尺、右手系、yaw 逆時針為正**。每張 `.stcm` 原點 = 該段起站；另有整合座標系供跨段顯示 |
| 6 | GPS 可用性 | `MEASURED-0827` | **無 GPS**，室外亦為純視覺 SLAM |
| 7 | ROS map/odom/base frames | `MEASURED-0827` | `aurora_map → aurora_odom → aurora_base_link`，刻意與 wheeltec 的 `map→odom→base_link` **分離** |
| 8 | Pose 頻率、精度、jitter | `MEASURED-0827` | Aurora pose **~15 Hz**（odom 另實測 19.99 Hz）（launch 設定 20 Hz，實測 15 Hz —— 差異待釐清）。離線模擬橫向誤差中位 0.15 m／最大 0.62 m。**重定位收斂瞬間位姿可跳 ~2 m** |
| 9 | 現有 route representation | `MEASURED-0827` | 八段 CSV 折線 `plan_X_Y.csv`(`x,y,yaw_rad`) + 每段一張 `.stcm`（`~/maps/` 齊全，65–266 MB） |
| 10 | Command transport / API | `CONFIRMED-PC` | **不存在**。循跡控制器只有 CLI + 鍵盤（見 §4.3）。本計畫採 HTTPS outbound polling |
| 11 | 網路條件 | 🔴 `MEASURED-0827` | **車上完全沒有外網**：DNS fail、`8.8.8.8` 100% loss、原 Wi-Fi AP 已不存在。見 §1.1 —— **P0 阻塞** |
| 12 | Vehicle identifier 與 credential provisioning owner | `UNKNOWN` | 待網站／staging owner 配發，尚無 vehicle UUID |
| 13 | Battery data 與低電量行為 | ✅ `CONFIRMED-LIVE` / 策略 `UNKNOWN` | **`/PowerVoltage` (`std_msgs/Float32`, 伏特)，2026-08-30 實測 25.90 V**。**百分比曲線未校正 → `percent` 必須送 `null`**。低電量策略仍 `UNKNOWN` |
| 14 | Emergency stop owner、trigger、復原 | 🔴 部分 `MEASURED-0827` / `UNKNOWN` | 現有**軟體**手段：SPACE 鍵、位姿逾時 1.5 s、橫向 >3.0 m 持續 1.0 s。**實體 e-stop 是否存在、由誰持有、如何復原 —— 仍 `UNKNOWN`，Phase 6 硬阻塞** |
| 15 | Compartment open/close API | `NOT AVAILABLE` | 無此硬體 → `OPEN_COMPARTMENT` 必須 `rejected` |
| 16 | Door / lock / item-present sensors | `NOT AVAILABLE` | 無 |
| 17 | Obstacle / fault states | `MEASURED-0827` | 現有 fault：`POSE_LOST`、`OFF_ROUTE`、`RELOC_FAIL`、`MAP_LOAD_FAIL`。**障礙物偵測（分割+深度）尚未接進自駕安全鏈** |
| 18 | Heartbeat 頻率 | `UNKNOWN`（提案） | 提案 1 Hz 遙測即心跳、逾時 30 s 車端自停。**尚未實作、未經 owner 核准** |
| 19 | accepted/completed ACK 語意 | `UNKNOWN`（提案） | 提案 completed = 位姿進入終點 0.3 m 內且速度歸零。**目前車端無法產生此訊號**（無介面，見 §4.3） |
| 20 | Authentication、TLS、rotation | `UNKNOWN` | HTTPS + Bearer token（Edge 既有機制）。**mTLS 未接入 transport**（缺陷 4）。rotation owner 未指定 |
| 21 | 斷線時車端行為 | `UNKNOWN`（提案） | 提案 30 s 無法連線 → 停車進 `safe_stopped` + 緩衝遙測。**未實作** |
| 22 | 最大 command latency | `UNKNOWN`（提案） | 提案派車 ≤5 s、停止 ≤2 s。**需 robot owner 核准**；另見審查 SA-1 的實測要求 |
| 23 | Telemetry buffer / replay | `NOT AVAILABLE`（提案） | 提案環形佇列。**Python agent 目前完全沒有 telemetry sender** |
| 24 | Reboot 後 bootId / sequence | `UNKNOWN` | 提案每次啟動新 `bootId`、`sequence` 歸零（**對 telemetry 是安全的**）。但 command event 的 `sourceSequence` 歸零會撞 unique 約束 —— 見缺陷 2 |
| 25 | Return-to-base 與 safe-stop | 🔴 `UNKNOWN` | 提案 safe-stop = 零速 + 殺循跡節點。**「殺節點」是否等於安全，需 robot owner 確認**；且依審查 SA-3 **必須排除倒車**。`RETURN_TO_BASE` 保持 unsupported |
| 26 | 取消運送的 safety decision owner | `UNKNOWN` | 建議現場隨車人員，**未具名** |
| 27 | 現有 API/topic/message 文件 | `REPO-DOC` | `CLAUDE.md`、`route/README.md`、各腳本 docstring、前一輪三份 `WEB_*.md`。**無正式介面規格** |
| 28 | QR scanner / display | `NOT AVAILABLE` | 無 |
| 29 | UI 可辨識的 vehicle name/顏色/標記 | `UNKNOWN` | 未決定 |
| 30 | Physical test 與 incident contact owner | 🔴 `UNKNOWN` | **未具名。Physical GO gate 硬阻塞** |

**統計：`MEASURED-0827` 11 題、`CONFIRMED-PC` 1 題、`REPO-DOC` 1 題、
`UNKNOWN`（含「有提案但未實作／未核准」）13 題、`NOT AVAILABLE` 4 題。**

⚠ **`MEASURED-0827` 不等於已簽核。** 這 11 題是前一輪在 Jetson 上的實測，本輪未複驗，
且**沒有任何一題經 robot/safety owner 正式簽核**。依 `docs/ROBOT_QUESTIONNAIRE.md` 的規則，
簽核前**只能使用 `SimulatorHardware`**。

🔴 三個最關鍵的缺口仍是 `UNKNOWN`：**#11 車輛外網（P0）、#14 實體 e-stop、#30 incident owner。**

> 依 `docs/ROBOT_QUESTIONNAIRE.md` 開頭的規則：**未完整回答、文件化並由 robot/safety owner 簽核前，只能使用 `SimulatorHardware`。**
> 目前狀態明確落在這一條之內。

---

## 6. 本輪在既有程式中發現的缺陷

這些是讀 code 得到的，需要在 Phase 1／Phase 2 修掉。

### 缺陷 1（P1）：Python agent 的 restart 語意與 Node worker 不一致

`gateway/src/worker.js:41-65` 在 restart 後遇到「有 `acceptedEvent` 但沒有 `finalEvent`、且不在 `activeExecutions`」的
command 時，會產生 `failed` + `errorCode=COMMAND_OUTCOME_UNKNOWN` + `evidence.recovery='operator_reconciliation_required'`。
這正是交接文件 §6.2 要求的行為。

`gateway/python_agent/agent.py:119-128` **沒有這段**。它只是把舊的 `acceptedEvent` 重送一次就 `return`：

```python
if prior or is_active:
    if prior and prior.get("acceptedEvent"):
        self.post_event_safely(prior["acceptedEvent"])
    return
```

→ 「曾 accepted、結果未知」的 command 會**永遠停在 accepted，不會進入 operator reconciliation**。
違反安全規則第 7 條與交接文件 §6.2 最後一項。

### 缺陷 2（P1）：restart 後 `sourceSequence` 歸零，會撞上 `unique(command_id, source_sequence)`

Python `Agent.sequence = 0`（`agent.py:103`）與 Node `this.sequence = 0`（`worker.js:10`）都是 in-memory。

DB 端的實際約束是 **`unique(command_id, source_sequence)`**
（`202608220001_initial_schema.sql:235`）—— 是**每個 command 內唯一**，不是全域單調。
（另一個 trigger `guard_vehicle_command_event_transition` 檢查的是 command **status**，與 sequence 無關。）

因此具體的失效路徑是：

1. command X 在崩潰前送出 `accepted`，`sourceSequence = 1`，DB 已存 `(X, 1)`。
2. process 重啟，`sequence` 歸零。
3. 缺陷 1 修好後，agent 為 X 產生 `COMMAND_OUTCOME_UNKNOWN` 的 reconciliation event，
   拿到 `sourceSequence = 1`。
4. insert `(X, 1)` → **unique violation** → **reconciliation event 寫不進去**。

也就是說缺陷 1 與缺陷 2 會疊加：修好缺陷 1 之後，reconciliation 仍會在 restart 情境下失敗。
**兩個必須一起修。**

**同樣的問題存在於已出貨的 Node gateway**（`worker.js:51-57` 的 `++this.sequence`）。

修法：把 counter 持久化（或 restart 時從 ledger 取 `max(seen)+1`）。

> 註：**telemetry 的 `sequence` 不受此影響** —— 每次 boot 產生新 `bootId`，
> server 會退休舊 boot，同一 boot 內單調即可，restart 歸零是安全的。

### 缺陷 3（P2）：Python agent 完全沒有 telemetry sender 與 health server

交接文件 §5.3 已載明。Phase 3 的整條資料鏈在車端目前是空的。

### 缺陷 4（P2）：mTLS 欄位存在但未接入

`gateway/src/config.js:25-26` 讀 `ROBOT_CERT_PATH`／`ROBOT_PRIVATE_KEY_PATH`，
但 `control-plane-client.js` 的 `fetch` 與 Python 的 `urllib` **都沒有使用**。
在完成 client certificate transport 與 rotation 測試前，**不得宣稱雙向 TLS 已就緒**。

---

## 7. 阻塞 supervised no-cargo route validation 的 GO/NO-GO 清單

| # | 項目 | 狀態 |
|---|---|---|
| 1 | 30 題 questionnaire 完整並由 robot owner 簽核 | 🔴 NO-GO（18 UNKNOWN） |
| 2 | 能從開發機連上 Jetson／ROS master | 🔴 NO-GO（ssh 與 11311 皆不通） |
| 3 | Aurora／ROS adapter 通過相同 v2 fixtures 與故障測試 | 🔴 NO-GO（未實作） |
| 4 | 循跡控制器具備可程式化 start/cancel/completion 介面 | 🔴 NO-GO（僅 CLI + 鍵盤） |
| 5 | A–D 對四站 mapping 已簽核 | 🔴 NO-GO（全為 `null`） |
| 6 | 八段 route file checksum 已簽核 | 🔴 NO-GO（`.stcm` 不在本機，無法計算） |
| 7 | 每段 allowed schematic edges 已簽核 | 🔴 NO-GO（全為 `[]`） |
| 8 | staging Supabase、scoped identity、TLS、rotation/revoke | 🔴 NO-GO（不存在） |
| 9 | 現場 operator、robot owner、incident contact 具名 | 🔴 NO-GO（未具名） |
| 10 | 實體 e-stop 已測試並在現場人員手上 | 🔴 NO-GO（**存在與否未確認**） |
| 11 | 測試區域受控、車輛空載、無一般路人 | 🔴 NO-GO（未安排） |
| 12 | safe-stop、disconnect、off-route procedure 可執行 | 🔴 NO-GO（語意未確認） |
| 13 | operator workspace 能看到即時狀態 | 🟡 網站端 UI 已實作，但無真實 telemetry |
| 14 | capability kill-switch 已驗證 | 🟡 fail-closed 已實測（§3.4），但未在 staging 端驗證 |

**整體結論：Supervised route validation = NO-GO。** 與 `docs/IMPLEMENTATION_STATUS.md` 的 Phase gate 一致。
