# 置物艙電鎖（ESP32 直連網站）

寄件人按「開艙」或收件人輸入取件碼後，**網站驗證**，通過就排一道 `OPEN_COMPARTMENT`
指令。ESP32 用自己的機器人身分 `gbm-01-lock` 從 robot-api 取指令、開鎖、回報：

```
收件人輸入取件碼 → 網站 pickup 驗證 → vehicle_commands: OPEN_COMPARTMENT
                                         │ GET /api/v1/robot/commands（每 2 秒）
                                         ▼
                                       ESP32 ── accepted → 電鎖脈衝 1 秒 → completed
                                         │
                                         ▼ POST …/commands/{id}/events
                     網站：投遞 → compartment_open_for_recipient（或 _for_sender）
```

取件碼從頭到尾只在網站驗證，ESP32 拿不到也不需要知道。車上 agent 不碰開鎖指令
（`COMPARTMENT_LOCK=esp32`），兩者用不同身分輪詢同一台車的指令佇列。

## 接線

```
12 V 電源 ──┬──────────────── 電鎖 (+)
            │                  電鎖 (−) ── 繼電器 NO
            │                  二極體 1N4007 並聯在電鎖兩端（陰極接 +12 V）
            │                  繼電器 COM ── 12 V GND
            └── 12→5 V 降壓 ── ESP32 5V（VIN）
                               ESP32 GND ── 12 V GND（共地）
                               ESP32 GPIO26 ── 繼電器 IN（繼電器模組 VCC 接 5 V）
                               ESP32 GPIO27 ── 門磁開關 ── GND（選用）
```

- 電鎖開鎖那一下電流較大（常見 0.5–1 A），12 V 電源要留餘裕；電壓瞬降若讓 ESP32 重開，
  在降壓模組輸出端並一顆 470–1000 µF 電容。

- 電鎖是電磁線圈，**一定要並聯反向二極體**（用 MOSFET 模組時更是如此），否則斷電瞬間的反電動勢會打壞 MOSFET 或干擾 ESP32。
- 目前用的是雙路繼電器模組（SRD-05VDC-SL-C，可選高／低觸發）：控制端 `DC+` 接 ESP32 5V、`DC-` 接 GND、
  `IN1` 接 GPIO26；**S1 跳線插 Com–High（高電位觸發）**，對應韌體預設 `LOCK_ACTIVE_HIGH 1`。
  電鎖接第 1 路的 `COM1`／`NO1`。換成低電位觸發的模組，請把 `LOCK_ACTIVE_HIGH` 改成 `0`。
- 電鎖只給 1 秒脈衝（`UNLOCK_PULSE_MS`），程式上限 3 秒。電磁鎖長時間通電會燒線圈。
- 開機時程式會先把輸出設成「不通電」再切成輸出腳，開機瞬間不會誤開。
- 門磁可不裝（`DOOR_PIN -1`）。有裝的話把 `DOOR_PIN` 改成 `27`，回報裡會多一筆「門有沒有真的被打開」。

## 燒錄

1. Arduino IDE → 開發板管理員安裝 **esp32 by Espressif**；程式庫管理員安裝 **ArduinoJson 7.x**。
2. 開發板選 **ESP32 Dev Module**。
3. `cp secrets.example.h secrets.h`，填 Wi-Fi、`ROBOT_TOKEN`、`VEHICLE_ID`（見下一節）。`secrets.h` 已被 git 忽略。
4. 打開 `compartment_lock.ino` 上傳，序列埠監看視窗開 115200，看到：
   ```
   [lock] Wi-Fi OK 10.x.x.x RSSI -55
   ```
   之後每 2 秒安靜地輪詢；有開鎖指令時會印 `[lock] unlocking for …`。

**Wi-Fi 只能用 2.4 GHz。** 小米手機熱點已改成 2.4 GHz（2026-12-17），ESP32 與車上 Jetson 共用同一個熱點。
之後若把熱點切回 5 GHz，ESP32 會連不上。

## 網站端要做的事

1. **產生 ESP32 的 token**（在你自己的終端機，不要貼到聊天裡）：
   ```bash
   openssl rand -hex 32
   ```
2. **設定 Edge Function secrets**（同樣在自己的終端機）：
   ```bash
   npx supabase secrets set --project-ref <staging ref> \
     ROBOT_GBM_01_LOCK_TOKEN=<上一步的值> \
     ROBOT_GBM_01_LOCK_VEHICLE_ID=<GBM-01 的車輛 UUID，與車上 agent 的 ROBOT_VEHICLE_ID 相同>
   ```
3. **套用 migration** `20261217000000_recipient_open_command_matches_the_contract.sql`（網站 repo 的
   `feature/compartment-lock-esp32` 分支）。沒有它，第一位輸入取件碼的收件人會讓指令佇列整批 500。
4. **電鎖裝好、測試通過後**才把車標成有置物艙（在 Supabase SQL editor）：
   ```sql
   update public.vehicles set has_compartment = true, updated_at = now() where code = 'GBM-01';
   ```
   `false` 時網站不發開鎖指令，由寄件人／收件人自行確認（現在的流程）；改成 `true` 之後才會走電鎖。

## 車上要做的事

在 `~/.config/gbm/vehicle.env` 加一行，然後 `sudo systemctl restart gbm-agent`：

```
COMPARTMENT_LOCK=esp32
```

agent 啟動時會印 `OPEN_COMPARTMENT is left to the ESP32 compartment lock`。
**ESP32 還沒上線前不要加**：加了之後 agent 不再回應開鎖指令，若 ESP32 不在，指令只會等到 5 分鐘後過期。

## 單機測試（不需要車子）

ESP32 自己用 Wi-Fi 直連網站，開鎖這段跟車子無關，用自己的電池和熱點就能測。
真正送件時網站要等車子「到站」才會排開鎖指令；單機測試就在 Supabase SQL editor
手動排一道給 ESP32：

```sql
-- 電鎖單機測試：排一道 OPEN_COMPARTMENT 給 GBM-01。
-- 借用一筆已結束（completed / cancelled）的投遞當 target；那種狀態下 completed
-- 事件不會改動任何投遞，只會在 vehicle_commands / 稽核紀錄留下這次測試。
insert into public.vehicle_commands (
  correlation_id, delivery_id, vehicle_id, type, idempotency_key,
  expected_delivery_version, schema_version, preconditions, expires_at, payload
)
select gen_random_uuid(), d.id, v.id, 'OPEN_COMPARTMENT', 'lock-bench-' || gen_random_uuid(),
       d.version, 2, '{}'::jsonb, now() + interval '2 minutes', jsonb_build_object('actor', 'sender')
from public.vehicles v
cross join lateral (
  select id, version from public.deliveries
  where status in ('completed', 'cancelled')
  order by updated_at desc limit 1
) d
where v.code = 'GBM-01'
returning command_id;
```

2 秒內電鎖應該「喀」一聲，序列埠印 `[lock] unlocking for …`。再查結果：

```sql
select event, error_code, evidence, created_at
from public.vehicle_command_events
where command_id = '<上面回傳的 command_id>'
order by created_at;
```

應該看到 `accepted` 和 `completed`（evidence 有 `unlockPulseMs`）。

- 測試時**車上 agent 不能在線**，或已設 `COMPARTMENT_LOCK=esp32`；否則 agent 會搶先把這道指令拒絕。
- 2 分鐘內沒被處理會過期；ESP32 晚看到會回 `rejected / COMMAND_EXPIRED` 而不開鎖，這也是預期行為。

## 例外情況

| 情況 | ESP32 的行為 |
|---|---|
| 指令已過期 | 回 `rejected / COMMAND_EXPIRED`，不開鎖 |
| payload 的 actor 不是 sender / recipient | 回 `rejected / PAYLOAD_INVALID`，不開鎖 |
| 同一道指令又出現（回報沒送到） | 不再開鎖，從 NVS 重送上次的結果 |
| 已 accepted、還沒 completed 就斷電 | 重開後回 `failed / COMMAND_OUTCOME_UNKNOWN`，交給管理員確認 |
| 回報時網路斷了 | 結果存在 NVS；網站下次還列著這道指令時補送 |
| 網站憑證不對 | TLS 失敗，不送 token、不開鎖 |
| Wi-Fi／NTP 還沒好 | 不輪詢（沒有正確時間就無法判斷過期） |

## 檔案

- `compartment_lock.ino` 主程式
- `root_ca.h` 網站 TLS 根憑證（`gen_root_ca.sh` 產生；網站換憑證商時重跑）
- `secrets.example.h` 設定範本
