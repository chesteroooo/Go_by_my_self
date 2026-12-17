// =============================================================================
// GBM-01 置物艙電鎖 —— ESP32 用 Wi-Fi 直連網站 robot-api
//
// 取件碼／開艙按鈕都在網站驗證；驗證通過後網站排一道 OPEN_COMPARTMENT 指令。
// 這片 ESP32 用自己的機器人身分（gbm-01-lock）輪詢指令，只處理 OPEN_COMPARTMENT：
//   accepted → 電鎖通電一下（脈衝）→ completed，網站就把投遞推進到「艙門已開」。
// 其他指令（DISPATCH / CANCEL …）一律不碰，留給車上 agent。車上 agent 要設
// COMPARTMENT_LOCK=esp32，才不會搶先把開鎖指令拒絕掉。
//
// 安全原則
//   * 開機先把電鎖輸出拉到「不通電」，再設成輸出 —— 開機瞬間不會誤開。
//   * 只給脈衝，不長時間通電（電磁鎖長時間通電會燒線圈）；上限 3 秒。
//   * 指令過期、payload 不對 → 回 rejected，不開鎖。
//   * 每道指令只開一次：處理紀錄存在 NVS，斷電重開也不會重開同一道。
//     若斷電發生在「已 accepted、還沒 completed」之間，重開後回報
//     failed / COMMAND_OUTCOME_UNKNOWN（與車上 agent 相同），不猜測結果。
//   * HTTPS 驗證網站憑證（root_ca.h），token 不會送給冒牌伺服器。
//
// 需要的函式庫：ArduinoJson 7.x（Library Manager 搜 ArduinoJson）
// 板子：ESP32 Dev Module（ESP32-WROOM-32D）
// =============================================================================
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <time.h>
#include <esp_system.h>

#include "secrets.h"
#include "root_ca.h"

// ---------------------------------------------------------------- 接線設定
// 電鎖：GPIO → 繼電器 / MOSFET 模組 → 12 V 電鎖（12 V 電源；ESP32 由 12→5 V 降壓供電）
#ifndef LOCK_PIN
#define LOCK_PIN 26
#endif
// 目前用的雙路繼電器模組（SRD-05VDC-SL-C，可選觸發）：S1 跳線插 Com–High = 高電位觸發 → 1。
// 高電位觸發對 ESP32 比較好：3.3 V 推得動光耦，開機／重開時 GPIO 是低電位，繼電器不會動。
// 換成低電位觸發的模組就改成 0。
#ifndef LOCK_ACTIVE_HIGH
#define LOCK_ACTIVE_HIGH 1
#endif
#ifndef UNLOCK_PULSE_MS
#define UNLOCK_PULSE_MS 1000
#endif
// 門磁（選用）：磁簧開關接 GPIO 與 GND，門關 = 閉合 = LOW。沒裝就保持 -1
#ifndef DOOR_PIN
#define DOOR_PIN -1
#endif
#ifndef LED_PIN
#define LED_PIN 2
#endif

static const uint32_t MAX_PULSE_MS = 3000;
static const uint32_t POLL_MS = 2000;          // robot-api 指令配額 60 次/分鐘，輪詢用一半
static const uint32_t REJECTED_POLL_MS = 30000; // 身分被拒（401/403）：secrets 還沒設好，別每 2 秒白打
static const uint32_t DOOR_WAIT_MS = 4000;
static const int LEDGER_SLOTS = 8;             // 記住最近 8 道開鎖指令

// ---------------------------------------------------------------- 狀態
Preferences prefs;
WiFiClientSecure tls;
uint32_t lastPoll = 0;
uint32_t pollEvery = POLL_MS;
uint32_t sourceSequence = 0;

static inline void lockOutput(bool energise) {
  digitalWrite(LOCK_PIN, (energise == (bool)LOCK_ACTIVE_HIGH) ? HIGH : LOW);
}

// ---------------------------------------------------------------- 時間
static bool timeValid() { return time(nullptr) > 1700000000; }  // 2023 之後

static String isoNow() {
  time_t now = time(nullptr);
  struct tm t;
  gmtime_r(&now, &t);
  char buf[32];
  strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &t);
  return String(buf);
}

// 1970-01-01 起的天數（Howard Hinnant days_from_civil），不依賴 TZ
static int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return (int64_t)era * 146097 + (int64_t)doe - 719468;
}

// "2026-12-17T08:12:34.123456+00:00" / "...Z" → epoch 秒；看不懂回 -1
static int64_t parseIso(const char* s) {
  if (!s) return -1;
  int Y, M, D, h, m, sec;
  if (sscanf(s, "%4d-%2d-%2dT%2d:%2d:%2d", &Y, &M, &D, &h, &m, &sec) != 6) return -1;
  int64_t epoch = daysFromCivil(Y, M, D) * 86400 + h * 3600 + m * 60 + sec;
  const char* p = s + 19;
  while (*p == '.' || (*p >= '0' && *p <= '9')) p++;
  if (*p == '+' || *p == '-') {
    int oh = 0, om = 0;
    if (sscanf(p + 1, "%2d:%2d", &oh, &om) < 1) return -1;
    int off = oh * 3600 + om * 60;
    epoch += (*p == '+') ? -off : off;
  } else if (*p != 'Z' && *p != '\0') {
    return -1;
  }
  return epoch;
}

// ---------------------------------------------------------------- UUID v4
static String uuid4() {
  uint8_t b[16];
  for (int i = 0; i < 16; i += 4) {
    uint32_t r = esp_random();
    memcpy(b + i, &r, 4);
  }
  b[6] = (b[6] & 0x0F) | 0x40;
  b[8] = (b[8] & 0x3F) | 0x80;
  char out[37];
  snprintf(out, sizeof(out),
           "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
           b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
           b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
  return String(out);
}

// ---------------------------------------------------------------- NVS 處理紀錄
// slot i：c<i> = commandId，s<i> = 1 已 accepted／2 已有最終事件，f<i> = 最終事件 JSON
static int ledgerFind(const String& commandId) {
  char key[4];
  for (int i = 0; i < LEDGER_SLOTS; i++) {
    snprintf(key, sizeof(key), "c%d", i);
    if (prefs.getString(key, "") == commandId) return i;
  }
  return -1;
}

static int ledgerState(int slot) {
  char key[4];
  snprintf(key, sizeof(key), "s%d", slot);
  return prefs.getUChar(key, 0);
}

static String ledgerFinal(int slot) {
  char key[4];
  snprintf(key, sizeof(key), "f%d", slot);
  return prefs.getString(key, "");
}

static int ledgerClaim(const String& commandId) {
  int slot = prefs.getUChar("next", 0) % LEDGER_SLOTS;
  prefs.putUChar("next", (slot + 1) % LEDGER_SLOTS);
  char key[4];
  snprintf(key, sizeof(key), "c%d", slot); prefs.putString(key, commandId);
  snprintf(key, sizeof(key), "s%d", slot); prefs.putUChar(key, 0);
  snprintf(key, sizeof(key), "f%d", slot); prefs.remove(key);
  return slot;
}

static void ledgerSet(int slot, int state, const String& finalEvent = "") {
  char key[4];
  if (finalEvent.length()) {                 // 先寫事件內容，再寫狀態：斷電也不會有「完成卻沒內容」
    snprintf(key, sizeof(key), "f%d", slot); prefs.putString(key, finalEvent);
  }
  snprintf(key, sizeof(key), "s%d", slot); prefs.putUChar(key, state);
}

// ---------------------------------------------------------------- HTTP
static int apiRequest(const char* method, const String& path, const String& body, String* response) {
  HTTPClient http;
  http.setReuse(true);
  http.setTimeout(10000);
  if (!http.begin(tls, String(API_BASE) + path)) return -1;
  http.addHeader("accept", "application/json");
  http.addHeader("content-type", "application/json");
  http.addHeader("x-robot-client-id", ROBOT_CLIENT_ID);
  http.addHeader("authorization", String("Bearer ") + ROBOT_TOKEN);
  int code = strcmp(method, "POST") == 0 ? http.POST(body) : http.GET();
  if (response) *response = code > 0 ? http.getString() : String();
  http.end();
  if (code <= 0) tls.stop();                 // 連線壞了，下次重新握手
  return code;
}

static String buildEvent(const String& commandId, const char* event, const char* errorCode,
                         JsonDocument& evidence) {
  JsonDocument doc;
  doc["schemaVersion"] = 2;
  doc["commandId"] = commandId;
  doc["eventId"] = uuid4();
  doc["event"] = event;
  doc["observedAt"] = isoNow();
  doc["sourceSequence"] = ++sourceSequence;
  prefs.putULong("seq", sourceSequence);
  if (errorCode) doc["errorCode"] = errorCode;
  if (evidence.isNull()) doc["evidence"].to<JsonObject>();   // 契約要求一定要有 evidence 物件
  else doc["evidence"] = evidence;
  String out;
  serializeJson(doc, out);
  return out;
}

// true = 網站收下了（或明確拒收、重送也沒用）；false = 網路／伺服器問題，之後再送
static bool postEvent(const String& commandId, const String& eventJson) {
  String response;
  int code = apiRequest("POST", "/api/v1/robot/commands/" + commandId + "/events", eventJson, &response);
  if (code >= 200 && code < 300) return true;
  Serial.printf("[lock] event POST %d %s\n", code, response.substring(0, 160).c_str());
  if (code == 429 || code >= 500 || code <= 0) return false;
  return true;                               // 4xx：內容問題，重送同一份也不會過
}

// ---------------------------------------------------------------- 門磁
static const char* doorState() {
  if (DOOR_PIN < 0) return "no_sensor";
  return digitalRead(DOOR_PIN) == HIGH ? "open" : "closed";
}

static const char* waitDoorOpen() {
  if (DOOR_PIN < 0) return "no_sensor";
  uint32_t start = millis();
  while (millis() - start < DOOR_WAIT_MS) {
    if (digitalRead(DOOR_PIN) == HIGH) return "opened";
    delay(20);
  }
  return "not_opened";
}

// ---------------------------------------------------------------- 開鎖
static uint32_t unlockPulse() {
  uint32_t ms = UNLOCK_PULSE_MS > MAX_PULSE_MS ? MAX_PULSE_MS : UNLOCK_PULSE_MS;
  digitalWrite(LED_PIN, HIGH);
  lockOutput(true);
  delay(ms);
  lockOutput(false);
  digitalWrite(LED_PIN, LOW);
  return ms;
}

static void handleOpenCompartment(JsonObjectConst cmd) {
  const String commandId = cmd["commandId"].as<String>();
  if (commandId.length() != 36) return;

  int slot = ledgerFind(commandId);
  if (slot >= 0) {
    int st = ledgerState(slot);
    if (st == 2) {                           // 已開過：網站還列著代表最終事件沒送到，補送
      postEvent(commandId, ledgerFinal(slot));
      return;
    }
    if (st == 1) {                           // accepted 之後斷電：不知道有沒有開成
      JsonDocument ev;
      ev["recovery"] = "operator_reconciliation_required";
      ev["component"] = "compartment_lock";
      String fin = buildEvent(commandId, "failed", "COMMAND_OUTCOME_UNKNOWN", ev);
      ledgerSet(slot, 2, fin);
      postEvent(commandId, fin);
      return;
    }
  } else {
    slot = ledgerClaim(commandId);
  }

  // 檢查：期限、vehicle、payload
  const char* reject = nullptr;
  int64_t expires = parseIso(cmd["expiresAt"] | (const char*)nullptr);
  if (expires < 0) reject = "COMMAND_SCHEMA_INVALID";
  else if ((int64_t)time(nullptr) >= expires) reject = "COMMAND_EXPIRED";
  else if (strcmp(cmd["vehicleId"] | "", VEHICLE_ID) != 0) reject = "VEHICLE_SCOPE_MISMATCH";
  else {
    const char* actor = cmd["payload"]["actor"] | "";
    if (strcmp(actor, "sender") != 0 && strcmp(actor, "recipient") != 0) reject = "PAYLOAD_INVALID";
  }
  if (reject) {
    JsonDocument ev;
    ev["component"] = "compartment_lock";
    String fin = buildEvent(commandId, "rejected", reject, ev);
    ledgerSet(slot, 2, fin);
    Serial.printf("[lock] %s rejected: %s\n", commandId.c_str(), reject);
    postEvent(commandId, fin);
    return;
  }

  // accepted → 開鎖 → completed
  {
    JsonDocument ev;
    ev["component"] = "compartment_lock";
    ev["doorBefore"] = doorState();
    String acc = buildEvent(commandId, "accepted", nullptr, ev);
    ledgerSet(slot, 1);
    postEvent(commandId, acc);               // 送不到也照樣開：人正站在車旁等
  }
  Serial.printf("[lock] unlocking for %s (%s)\n", commandId.c_str(), (const char*)(cmd["payload"]["actor"] | ""));
  uint32_t ms = unlockPulse();
  JsonDocument ev;
  ev["component"] = "compartment_lock";
  ev["actor"] = cmd["payload"]["actor"] | "";
  ev["unlockPulseMs"] = ms;
  ev["door"] = waitDoorOpen();
  String fin = buildEvent(commandId, "completed", nullptr, ev);
  ledgerSet(slot, 2, fin);
  postEvent(commandId, fin);                 // 失敗也沒關係：下一輪網站還列著，會從 NVS 補送
}

static void pollCommands() {
  String body;
  int code = apiRequest("GET", String("/api/v1/robot/commands?vehicleId=") + VEHICLE_ID, "", &body);
  pollEvery = (code == 401 || code == 403) ? REJECTED_POLL_MS : POLL_MS;
  if (code != 200) {
    Serial.printf("[lock] poll %d %s\n", code, body.substring(0, 160).c_str());
    if (code == 401) Serial.println("[lock]   → 網站不認得這個身分：檢查 ROBOT_GBM_01_LOCK_TOKEN／_VEHICLE_ID 與 secrets.h 是否一致");
    return;
  }
  // 只留需要的欄位，20 道指令也不會吃光記憶體
  JsonDocument filter;
  JsonObject f = filter["data"].add<JsonObject>();
  f["commandId"] = true; f["type"] = true; f["vehicleId"] = true;
  f["expiresAt"] = true; f["payload"]["actor"] = true;
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, body, DeserializationOption::Filter(filter));
  if (err) {
    Serial.printf("[lock] bad JSON: %s\n", err.c_str());
    return;
  }
  for (JsonObjectConst cmd : doc["data"].as<JsonArrayConst>()) {
    if (strcmp(cmd["type"] | "", "OPEN_COMPARTMENT") == 0) handleOpenCompartment(cmd);
  }
}

// ---------------------------------------------------------------- Wi-Fi
static void ensureWifi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.printf("[lock] Wi-Fi connecting to %s …\n", WIFI_SSID);
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));   // 連線中：快閃
    delay(150);
  }
  digitalWrite(LED_PIN, LOW);
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[lock] Wi-Fi OK %s RSSI %d\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("[lock] Wi-Fi failed (ESP32 只支援 2.4 GHz：熱點有開 2.4 GHz 嗎？)");
  }
}

void setup() {
  // 先決定電位再設輸出：開機那一瞬間電鎖不能被拉到通電
  lockOutput(false);
  pinMode(LOCK_PIN, OUTPUT);
  lockOutput(false);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  if (DOOR_PIN >= 0) pinMode(DOOR_PIN, INPUT_PULLUP);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n[lock] GBM compartment lock boot");

  prefs.begin("gbmlock", false);
  sourceSequence = prefs.getULong("seq", 0);

  tls.setCACert(ROOT_CA_PEM);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  ensureWifi();
  configTime(0, 0, "time.google.com", "pool.ntp.org");   // UTC
}

void loop() {
  ensureWifi();
  if (WiFi.status() != WL_CONNECTED) { delay(2000); return; }
  if (!timeValid()) {                        // 沒有正確時間就無法判斷指令是否過期、TLS 也會失敗
    Serial.println("[lock] waiting for NTP time …");
    delay(1000);
    return;
  }
  if (millis() - lastPoll >= pollEvery) {
    lastPoll = millis();
    pollCommands();
  }
  delay(20);
}
