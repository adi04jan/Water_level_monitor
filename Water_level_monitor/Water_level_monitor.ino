
#include <NewPing.h>
#include "WiFi.h"
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <Update.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "esp_wifi.h"
#include "credential.h"
#if __has_include("local.h")
#include "local.h"  // gitignored: MQTT_SERVER_LAN and MQTT_PORT_LAN
#endif
#include "logic.h"
#include <ArduinoJson.h>
#include "esp_task_wdt.h"
#include <time.h>
#include <esp_sntp.h>


const char *ntpServer = "pool.ntp.org";
const long gmtOffset_sec = 0;      // Change if needed
const int daylightOffset_sec = 0;  // Change if needed


#define TRIGGER_PIN 18    // Arduino pin tied to trigger pin on the ultrasonic sensor.
#define ECHO_PIN 21       // Arduino pin tied to echo pin on the ultrasonic sensor.
#define MAX_DISTANCE 400  // Maximum distance we want to ping for (in centimeters). Maximum sensor distance is rated at 400-500cm.
#define DUMMY_VOLTAGE 5096
#define LED_PIN 15
#define CURRENT_FIRMWARE_VERSION "0.2.0"  // Change this as needed
#define USER_BTN_0 0
#define USER_BTN_1 1
#define LED_PIN_0 5
#define LED_PIN_1 6
#define BATT_PIN A2
#define SOLAR_PIN A3
#define MIN_VOLTAGE 3.3
#define LOW_BATT_VOLTAGE 3.45
#define MAX_VOLTAGE 4.15
#define WAKEUP_THRESHOLD_VOLTAGE 3.5

// ---- link / timing knobs: tune them from the fw, rssi, rst, fails and up fields of the payload ----
// TX power is a remote setting (tx_dbm). Try less only if rst shows brownouts (9): TX current peaks sag the
// S2 Mini's small LDO on a low cell. After 3 failed reports it goes back to the maximum by itself.
#define WIFI_FAST_MS 4000          // direct connect to the cached AP (no scan)
#define WIFI_SCAN_CONNECT_MS 25000 // fallback: scan + connect to the strongest known APs
#define WIFI_JOIN_MS 12000         // per AP: at -72 dBm a join takes 5 s and more (bench), so do not cut it short
#define WIFI_SCAN_MS_PER_CHAN 120
#define WIFI_SCANS 3
#define MQTT_TRIES 3
#define ECHO_WAIT_MS 12000         // wait for the broker to send our own publish back; TCP resends a lost packet after 3 s and again after 9 s (seen at -76 dBm: 11 s)
#define NTP_WAIT_MS 8000           // lwIP delays the first SNTP request by a random 0-5 s
#define NTP_RESYNC_S (3 * 3600)    // the RTC's RC oscillator drifts in deep sleep
#define VALID_EPOCH 1700000000
#define OTA_RETRY_S 3600           // next check after a failed download or an unreachable server
#define FAIL_SLEEP_S 60            // retry after a failed publish: 60 s, 120 s ... 600 s
#define OTA_CHECK_S 86400
#define OTA_MIN_MV 3700            // no OTA on a low battery
#define PUMP_MIN_MV 3700           // below this: no pump checks between reports and no fast reports
#define PEEK_RETRY_S 600           // extra wait after a pump check without an answer
#define PUMP_POLL_MS 15000         // relay check while reporting fast; 3 x off ends it, so priming pulses do not
#define REPORT_NOW 1000000         // since_report value that forces a report
#define OTA_STALL_MS 8000
#define OTA_MAX_MS 180000
#define PENDING_TRIES 20           // a new OTA image gets this many publish attempts (20 s apart), then rolls back
#define CMD_TOPIC MQTT_TOPIC "/cmd"  // retained {"message":"OTA"} = check for an update at the next publish
#define LOG_TOPIC MQTT_TOPIC "/log"  // what happened during failed reports, sent after the next good one (see log_format)
#define CFG_TOPIC MQTT_TOPIC "/config/set"      // retained JSON with any of the Config fields; cleared once applied
#define CFG_STATE_TOPIC MQTT_TOPIC "/config/state"  // retained: the settings in use, never the password
// PUMP_URL (local.h): the relay's read-only status page, answers 1 or 0. Without it reporting never speeds up.
// MQTT_SERVER_LAN / MQTT_PORT_LAN (local.h) are tried first, so a public IP or port-forward problem cannot
// silence the sensor. Costs 3 s per publish if the LAN broker is not reachable from the joined SSID.
#define LEVEL_DIFF 5

#define uS_TO_S_FACTOR 1000000ULL /* Conversion factor for micro seconds to seconds */
#define TIME_TO_SLEEP 30          /* Time ESP32 will go to sleep (in seconds) */

NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE);  // NewPing setup of pins and maximum distance.
WiFiClient espClient;
PubSubClient client(espClient);

const uint8_t total_ssid_count = sizeof(ssids) / sizeof(ssids[0]);
RTC_DATA_ATTR int since_report = REPORT_NOW;  // seconds slept since the last good report
RTC_DATA_ATTR int since_peek = 0;             // ... since the last look at the pump relay
RTC_DATA_ATTR Mode mode = IDLE;
RTC_DATA_ATTR uint8_t pump_unknown = 0;
RTC_DATA_ATTR int last_level = 0;
RTC_DATA_ATTR int send_count = 0;
RTC_DATA_ATTR int8_t ap_idx = -1;  // last good AP: index into ssids[], BSSID and channel
RTC_DATA_ATTR uint8_t ap_bssid[6];
RTC_DATA_ATTR uint8_t ap_chan = 0;
RTC_DATA_ATTR uint8_t ap_skip[6];  // AP of the last failed report: the next scan tries the others first
RTC_DATA_ATTR uint8_t ssid_fails[total_ssid_count + 1];  // per network name (+1: the one from the settings), since it last worked
RTC_DATA_ATTR int fails = 0;     // publishes failed in a row
RTC_DATA_ATTR int last_rst = 0;  // esp_reset_reason() of the last real reset
RTC_DATA_ATTR time_t ntp_next = 0;
RTC_DATA_ATTR time_t ota_next = 0;
RTC_NOINIT_ATTR OfflineLog offline_log;

// The OTA downloader refuses any image that does not contain "TANKFW=<version in version.txt>".
// (Arduino builds all carry the same app descriptor, "arduino-lib-builder", so it cannot tell sketches apart.)
static const char FW_MARK[] = "TANKFW=" CURRENT_FIRMWARE_VERSION;
#define FW_MARK_PREFIX_LEN 7


bool STATUS_FLAG = true;
bool SLEEP_FLAG = false;
bool OTA_FLAG = false;
bool ECHO_FLAG = false;
uint32_t batt_mv = 0;
uint32_t solar_mv = 0;  // at the sense pin
static Config cfg;
static char cfg_msg[384];   // a settings message waiting to be applied
static bool cfg_tell = false;  // publish the settings in use
static char sent_buf[448];
static size_t sent_len = 0;
static LogEntry rec;                      // this wake's report attempt
static volatile uint8_t wifi_reason = 0;  // last disconnect reason, set from the Wi-Fi event task


// The core has already started the task watchdog (5 s, panic), so esp_task_wdt_init() fails and is ignored:
// setup() reconfigures it instead. 30 s because single library calls cannot be fed from inside: a DNS lookup
// retries about 7 s per DNS server and a TLS handshake may take 8 s. Every loop below feeds it and has its own limit.
esp_task_wdt_config_t wdt_cfg = {
  .timeout_ms = 30000,
  .idle_core_mask = 0,
  .trigger_panic = true  // reboot if watchdog triggers
};

// The core must not mark a fresh OTA image valid at boot: setup() does it after a confirmed publish.
// extern "C" is essential: without it this is a different (C++) symbol, the core's weak default wins, every image
// is marked valid at boot and nothing ever rolls back. tools/bench.py checks the ELF for it.
extern "C" bool verifyRollbackLater() {
  return true;
}

bool ota_pending() {
  esp_ota_img_states_t st;
  return esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) == ESP_OK
         && (st == ESP_OTA_IMG_PENDING_VERIFY || st == ESP_OTA_IMG_NEW);
}

uint32_t check_water_level() {
  static int level = 0;
  int count = 0;
  level = sonar.ping_cm();
  while (count < 10) {
    if (level > 0 && level < 400) {
      Serial.println("Water level : " + String(level) + " cm, last level " + String(last_level));
      if (abs(level - last_level) > LEVEL_DIFF) {
        since_report = REPORT_NOW;
      }
      last_level = level;
      return level;
    } else {
      count++;
      delay(100);
      level = sonar.ping_cm();
    }
  }
  last_level = 0;
  return 0;
}

bool sync_time_ntp() {
  Serial.println("Syncing time from NTP...");

  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);

  for (uint32_t t0 = millis(); millis() - t0 < NTP_WAIT_MS; delay(100)) {
    esp_task_wdt_reset();
    if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
      ntp_next = time(nullptr) + NTP_RESYNC_S;
      return true;
    }
  }

  Serial.println("NTP sync FAILED");
  ntp_next = time(nullptr) + 600;
  return false;
}

int report_every() {
  return report_every_s(cfg, batt_mv, solar_mv, time(nullptr), batt_mv < PUMP_MIN_MV);
}

int sleep_seconds() {
  return sleep_plan_s(cfg, mode, batt_mv, report_every(), batt_mv < PUMP_MIN_MV);
}

uint32_t check_batt_voltage() {
  digitalWrite(USER_BTN_1, LOW);
  uint32_t raw_voltage = 0;
  static uint32_t raw_voltage_arr[10] = { 0 };
  // If array was uninitialized (first run), fill all with first value
  static bool initialized = false;

  // Shift values right
  for (int j = 9; j > 0; j--) {
    raw_voltage_arr[j] = raw_voltage_arr[j - 1];
  }
  // Read new voltage
  delay(350);
  solar_mv = analogReadMilliVolts(SOLAR_PIN);
  raw_voltage_arr[0] = analogReadMilliVolts(BATT_PIN);
  digitalWrite(USER_BTN_1, HIGH);
  if (!initialized && raw_voltage_arr[0] != 0) {
    for (int j = 1; j < 10; j++) {
      raw_voltage_arr[j] = raw_voltage_arr[0];
    }
    initialized = true;
  }
  // Average the samples
  for (int j = 0; j < 10; j++) {
    raw_voltage += raw_voltage_arr[j];
  }
  raw_voltage /= 5;  // Average of 10 samples but as we have a resitor divider, we take 5 samples to get the average

  // Convert ADC value to millivolts (assuming 3.3V ref and 12-bit ADC)
#ifdef TEST_ADC
  raw_voltage = DUMMY_VOLTAGE;
#endif

  // raw_voltage = (3050 * raw_voltage) / 4095;
  Serial.print("Battery voltage is ");
  Serial.println(raw_voltage);
  return raw_voltage;
}

void Mqtt_callback(char *topic, byte *payload, unsigned int length) {
  if (sent_len && length == sent_len && memcmp(payload, sent_buf, length) == 0) {
    ECHO_FLAG = true;  // the broker sent our publish back: it has it
    return;
  }
  if (length && strcmp(topic, CFG_TOPIC) == 0) {  // applied after the reading is out
    size_t n = std::min<size_t>(length, sizeof(cfg_msg) - 1);  // a cut message is invalid JSON: rejected later
    memcpy(cfg_msg, payload, n);
    cfg_msg[n] = '\0';
    return;
  }
  if (!length && strcmp(topic, CFG_TOPIC) == 0) {
    ECHO_FLAG = true;  // our clearing of the settings message has arrived
  }
  if (!length || strcmp(topic, CMD_TOPIC) != 0) {
    return;
  }
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  char jsonBuffer[256];
  if (length >= sizeof(jsonBuffer))
    length = sizeof(jsonBuffer) - 1;  // prevent overflow
  memcpy(jsonBuffer, payload, length);
  jsonBuffer[length] = '\0';

  Serial.println(jsonBuffer);

  // Parse JSON
  StaticJsonDocument<256> doc;
  DeserializationError error = deserializeJson(doc, jsonBuffer);

  if (error) {
    Serial.print("deserializeJson() failed: ");
    Serial.println(error.c_str());
    return;
  }

  const char *msg = doc["message"];
  if (!msg) {
    Serial.println("No 'message' field found in JSON.");
    return;
  }

  Serial.print("Parsed message: ");
  Serial.println(msg);

  if (strcmp(msg, MQTT_MSG_STATUS) == 0) {
    STATUS_FLAG = true;
  } else if (strcmp(msg, MQTT_MSG_SLEEP) == 0) {
    SLEEP_FLAG = true;
  } else if (strcmp(msg, "OTA") == 0) {
    OTA_FLAG = true;
  } else {
    Serial.println("Unknown message received, no LED action.");
  }
  return;
}

void wait_echo() {
  for (uint32_t t0 = millis(); !ECHO_FLAG && millis() - t0 < ECHO_WAIT_MS; delay(10)) {
    esp_task_wdt_reset();
    client.loop();
  }
}

// Publishes sent_buf and waits until the broker echoes it back (we subscribe to our own topics),
// so "true" means it has really left the radio and reached the broker.
bool send_confirmed(const char *topic, bool retained) {
  sent_len = strlen(sent_buf);
  ECHO_FLAG = false;
  if (!client.publish(topic, sent_buf, retained)) {
    return false;
  }
  wait_echo();
  Serial.print(ECHO_FLAG ? "[MQTT] Sent: " : "[MQTT] No echo: ");
  Serial.println(sent_buf);
  return ECHO_FLAG;
}

bool publishMqttMessage(const char *topic, const char *message) {
  int next_s = mode == FAST ? cfg.fast_s : mode == RELAXED ? sleep_seconds() : report_every();
  StaticJsonDocument<768> doc;

  String chipmac = WiFi.macAddress();  // Get ESP MAC address
  doc["id"] = chipmac;
  doc["message"] = message;
  doc["volt"] = batt_mv / 1000.0f;

  time_t now = time(nullptr);
  uint64_t ts_now = (now > VALID_EPOCH) ? (uint64_t)now : 0;

  doc["ts"] = ts_now;

  // ---- ADD NEXT MESSAGE EXPECTED TIMESTAMP ----
  if (ts_now > 0) {
    doc["next_ts"] = ts_now + next_s;
  } else {
    doc["next_ts"] = 0;  // fallback
  }

  doc["cnt"] = send_count++;
  doc["fw"] = FW_MARK + FW_MARK_PREFIX_LEN;
  doc["rssi"] = WiFi.RSSI();
  doc["rst"] = last_rst;
  doc["fails"] = fails;
  doc["up"] = millis();  // ms awake before this publish
  doc["solar"] = solar_mv;
  doc["mode"] = mode == FAST ? "fast" : mode == RELAXED ? "relaxed" : "idle";

  serializeJson(doc, sent_buf);
  return send_confirmed(topic, true);  // retained: pumpwatch reads the last reading when it restarts
}

// Sends the offline log, oldest first. An entry is dropped only once the broker has it.
void send_log() {
  client.subscribe(LOG_TOPIC);
  while (offline_log.count) {
    uint16_t n = log_format(offline_log, sent_buf, sizeof(sent_buf));
    if (!n || !send_confirmed(LOG_TOPIC, false)) {
      break;
    }
    log_drop_oldest(offline_log, n);
  }
}

void load_config() {
  Preferences p;
  p.begin("cfg", true);
  Config c;
  if (p.getBytesLength("c") == sizeof(c) && p.getBytes("c", &c, sizeof(c)) == sizeof(c)) {
    c.ssid[sizeof(c.ssid) - 1] = c.pass[sizeof(c.pass) - 1] = '\0';
    cfg = c;
  }
}

// All or nothing: one unknown key, wrong type or value out of range rejects the whole message.
const char *apply_config() {
  StaticJsonDocument<768> doc;
  if (deserializeJson(doc, cfg_msg) || !doc.is<JsonObject>()) {
    return "not a JSON object";
  }
  Config c = cfg;
  for (JsonPair kv : doc.as<JsonObject>()) {
    const char *k = kv.key().c_str();
    if (!(kv.value().is<const char *>() ? config_set(c, k, kv.value().as<const char *>())
                                        : kv.value().is<long>() && config_set(c, k, kv.value().as<long>()))) {
      return "bad key or value, nothing changed";
    }
  }
  if (memcmp(&c, &cfg, sizeof(c)) != 0) {
    Preferences p;
    p.begin("cfg");
    if (p.putBytes("c", &c, sizeof(c)) != sizeof(c)) {
      return "could not save, nothing changed";
    }
    if (strcmp(c.ssid, cfg.ssid) || strcmp(c.pass, cfg.pass)) {
      ap_idx = -1;  // next connect: scan again
      memset(ssid_fails, 0, sizeof(ssid_fails));  // the new network starts clean
    }
    cfg = c;
  }
  return "";
}

// Applies a waiting settings message and reports the settings in use. The message is removed from the broker
// only after that, so a lost link repeats it instead of losing it.
void handle_config() {
  if (!cfg_msg[0] && !cfg_tell) {
    return;
  }
  bool got = cfg_msg[0];
  const char *err = got ? apply_config() : "";
  memset(cfg_msg, 0, sizeof(cfg_msg));
  StaticJsonDocument<768> doc;
  doc["day_s"] = cfg.day_s;
  doc["low_s"] = cfg.low_s;
  doc["night_s"] = cfg.night_s;
  doc["night_from"] = cfg.night_from;
  doc["night_to"] = cfg.night_to;
  doc["high_mv"] = cfg.high_mv;
  doc["solar_mv"] = cfg.solar_mv;
  doc["peek_s"] = cfg.peek_s;
  doc["fast_s"] = cfg.fast_s;
  doc["fast_max_s"] = cfg.fast_max_s;
  doc["relaxed_s"] = cfg.relaxed_s;
  doc["tx_dbm"] = cfg.tx_dbm;
  doc["ssid"] = (const char *)cfg.ssid;
  doc["fw"] = CURRENT_FIRMWARE_VERSION;
  doc["err"] = err;
  serializeJson(doc, sent_buf);
  client.subscribe(CFG_STATE_TOPIC);
  if (send_confirmed(CFG_STATE_TOPIC, true)) {
    cfg_tell = false;
    if (got) {
      ECHO_FLAG = false;
      client.publish(CFG_TOPIC, "", true);
      wait_echo();  // going to sleep at once could lose it (bench: 2 of 7), and a password must not stay on the broker
    }
  }
}

void log_stage(uint8_t stage) {
  rec.stage = stage;
  rec.reason = wifi_reason;
  rec.dur = min(millis() / 1000, 255UL);
  log_update_last(offline_log, rec);
}

bool wait_wifi(uint32_t ms) {
  for (uint32_t t0 = millis(); millis() - t0 < ms; delay(50)) {
    esp_task_wdt_reset();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("Connected, RSSI: ");
      Serial.println(WiFi.RSSI());
      return true;
    }
  }
  return false;
}

// The network from the settings comes after the built-in ones. It may share a name with one of them
// (a new router password): then both passwords are tried.
const char *ssid_at(int j) {
  return j < total_ssid_count ? ssids[j] : cfg.ssid;
}
const char *pass_at(int j) {
  return j < total_ssid_count ? passwords[j] : cfg.pass;
}

int known_ssid(const String &ssid, int from = 0) {
  for (int j = from; j < total_ssid_count + (cfg.ssid[0] ? 1 : 0); ++j) {
    if (ssid == ssid_at(j)) {
      return j;
    }
  }
  return -1;
}

// WiFi.disconnect() does nothing until we are connected, so it cannot end a join that is still running, and
// meanwhile the driver refuses every scan and every new network (tank: 41 of 42 first retries failed on this).
void stop_wifi() {
  esp_wifi_disconnect();
  delay(100);  // let the disconnect event through: the core may start one more join on an earlier one
  esp_wifi_disconnect();
  delay(50);
}

// cached_only: quick try of the last good AP, for the pump check between reports
uint8_t connect_wifi(bool cached_only = false) {
  if (WiFi.status() == WL_CONNECTED) {  // only between the attempts of a pending image
    if (ap_idx >= 0) {
      Serial.println("WiFi already connected");
      return 0;
    }
    stop_wifi();
  }
  WiFi.persistent(false);  // credentials come from credential.h: no flash write per wake
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_max_tx_power(fails >= 3 ? 78 : std::min(cfg.tx_dbm * 4, 78));  // WiFi.setTxPower() refuses until the STA_START event has been handled

  if (ap_idx >= 0) {  // fast path: the AP that worked last time, no scan
    WiFi.begin(ssid_at(ap_idx), pass_at(ap_idx), ap_chan, ap_bssid, true);
    if (wait_wifi(WIFI_FAST_MS)) {
      return 0;
    }
    stop_wifi();
    if (!cached_only) {
      ap_idx = -1;
    }
  }
  if (cached_only) {
    return 1;
  }

  Serial.println("Scanning for available WiFi networks...");
  uint32_t t0 = millis();
  int networks = 0;
  for (int n = 0; n < WIFI_SCANS && !rec.aps; n++) {  // a weak AP can be missed: 2 s more here beats a minute of sleep
    networks = WiFi.scanNetworks(false, false, false, WIFI_SCAN_MS_PER_CHAN);
    for (int i = 0; i < networks; i++) {
      if (known_ssid(WiFi.SSID(i)) >= 0) {
        rec.rssi = rec.aps++ ? rec.rssi : WiFi.RSSI(i);
      }
    }
    if (!rec.aps) {
      Serial.printf("Scan %d: %d networks, none known\n", n + 1, networks);
      stop_wifi();
    }
  }
  // Only about two joins fit in the time budget, so a failed one is followed by another network name (next_ap).
  ApCandidate aps[16];
  int found = 0;
  for (int i = 0; i < networks && found < 16; i++) {
    int j = known_ssid(WiFi.SSID(i));
    if (j >= 0) {
      aps[found++] = { (uint8_t)i, (uint8_t)j, memcmp(WiFi.BSSID(i), ap_skip, 6) == 0, false };
    }
  }
  while (found && millis() - t0 < WIFI_SCAN_CONNECT_MS) {
    ApCandidate &ap = aps[next_ap(aps, found, ssid_fails)];
    ap.tried = true;
    String name = WiFi.SSID(ap.scan);
    Serial.println("Known SSID matched: " + name);
    memcpy(ap_bssid, WiFi.BSSID(ap.scan), 6);
    ap_chan = WiFi.channel(ap.scan);
    for (int j = ap.ssid; j >= 0; j = known_ssid(name, j + 1)) {
      WiFi.begin(ssid_at(j), pass_at(j), ap_chan, ap_bssid, true);
      if (wait_wifi(WIFI_JOIN_MS)) {
        ap_idx = j;
        return 0;
      }
      stop_wifi();
    }
    count_fail(ssid_fails[ap.ssid]);
    memcpy(ap_skip, ap_bssid, 6);
  }
  Serial.println("No known SSIDs available.");
  return 1;
}

String get_connected_wifi_info() {
  if (WiFi.status() == WL_CONNECTED) {
    String ssid = WiFi.SSID();
    long rssi = WiFi.RSSI();
    String wifi_info = "SSID: " + ssid + " | RSSI: " + String(rssi) + " dBm";
    return wifi_info;
  } else {
    return "Not connected to any WiFi.";
  }
}

bool mqtt_connect() {
  client.setBufferSize(512);  // the default 256 is too small for topic + payload
  client.setSocketTimeout(4);
  client.setCallback(Mqtt_callback);
  String clientId = "tank-" + WiFi.macAddress();
  for (int i = 0; i < MQTT_TRIES; i++) {
    esp_task_wdt_reset();
    Serial.print("Attempting MQTT connection...");
#ifdef MQTT_SERVER_LAN
    if (i == 0) {
      client.setServer(MQTT_SERVER_LAN, MQTT_PORT_LAN);
    } else
#endif
      client.setServer(mqtt_server, mqtt_port);
    if (client.connect(clientId.c_str(), MQTT_USER, MQTT_PASS)) {
      Serial.println("connected");
      return true;
    }
    Serial.print("failed, rc=");
    Serial.println(client.state());
    delay(300);
  }
  return false;
}

bool publish_level(int level) {
  // a failed echo is "level:ERR", which pumpwatch skips; "level:0" would read as a full tank
  String s = String("{") + "level:" + (level > 0 ? String(level) : String("ERR")) + " ," + "Wifi:" + get_connected_wifi_info() + "}";
  return publishMqttMessage(MQTT_TOPIC, s.c_str());
}

// One bounded attempt: Wi-Fi -> MQTT -> publish. True only when the broker echoed the publish back.
bool report(int level) {
  bool ok = false;
  rec = {};
  rec.ts = time(nullptr);
  rec.mv = batt_mv;
  rec.solar = solar_mv;
  rec.rst = esp_reset_reason();
  rec.stage = LOG_WIFI;
  wifi_reason = 0;
  log_push(offline_log, rec);
  bool wifi = connect_wifi() == 0;
  if (wifi) {
    rec.rssi = WiFi.RSSI();
    rec.chan = ap_chan;
    log_stage(LOG_MQTT);
  }
  if (wifi && mqtt_connect()) {
    log_stage(LOG_PUBLISH);
    client.subscribe(MQTT_TOPIC);
    client.subscribe(CMD_TOPIC);
    client.subscribe(CFG_TOPIC);
    ok = publish_level(level);
    if (OTA_FLAG && batt_mv >= OTA_MIN_MV) {  // on a low battery the command waits
      client.publish(CMD_TOPIC, "", true);  // clear the retained command
    }
    if (ok) {
      log_drop_last(offline_log);  // this report worked: only the failures before it are news
      memset(ap_skip, 0, sizeof(ap_skip));
      ssid_fails[known_ssid(ssid_at(ap_idx))] = 0;  // only this one: a name that never works stays last
      send_log();
      handle_config();
    }
  }
  if (!ok) {
    rec.rc = client.state();
    log_stage(rec.stage);
    if (wifi) {  // joined, but no way to the broker: the next report scans and tries other APs first
      memcpy(ap_skip, ap_bssid, 6);
      if (ap_idx >= 0) {
        count_fail(ssid_fails[known_ssid(ssid_at(ap_idx))]);
      }
      ap_idx = -1;  // stay connected for now: the update check needs no broker
    }
  }
  client.disconnect();
  return ok;
}

extern const uint8_t ca_bundle_start[] asm("_binary_x509_crt_bundle_start");
extern const uint8_t ca_bundle_end[] asm("_binary_x509_crt_bundle_end");

// GET with short timeouts. https:// is verified against the IDF root CA bundle, http:// is plain.
int http_get(HTTPClient &http, const String &url) {
  static WiFiClient plain;
  static NetworkClientSecure tls;
  bool https = url.startsWith("https://");
  if (https) {
    tls.setCACertBundle(ca_bundle_start, ca_bundle_end - ca_bundle_start);
    tls.setHandshakeTimeout(8);
  }
  http.setConnectTimeout(4000);
  http.setTimeout(4000);
  esp_task_wdt_reset();
  if (!http.begin(https ? (NetworkClient &)tls : (NetworkClient &)plain, url)) {
    return -1;
  }
  int code = http.GET();
  esp_task_wdt_reset();
  return code;
}

// NTP over UDP often fails on the weak link; the update server's Date header is good enough for the night schedule.
void sync_time_http() {
  HTTPClient http;
  const char *want[] = { "Date" };
  http.collectHeaders(want, 1);
  int code = http_get(http, String(base_url) + "version.txt");
  uint32_t t = code > 0 ? http_date(http.header("Date").c_str()) : 0;
  http.end();
  if (t > VALID_EPOCH) {
    struct timeval tv = { (time_t)t, 0 };
    settimeofday(&tv, nullptr);
  }
  Serial.printf("Time from HTTP: %lu\n", (unsigned long)t);
}

void perform_ota() {
  Serial.println("Starting OTA...!!!!");
  // Step 1: Download version.txt
  HTTPClient http_data;
  String version_url = String(base_url) + "version.txt";
  int httpCode = http_get(http_data, version_url);

  if (httpCode != 200) {
    Serial.printf("Failed to fetch version.txt, HTTP code: %d\n", httpCode);
    http_data.end();
    if (httpCode < 0) {
      ota_next = time(nullptr) + OTA_RETRY_S;
    }
    return;
  }

  String new_version = http_data.getString();
  new_version.trim();  // Remove extra whitespace or newline
  http_data.end();

  Serial.printf("Current Version: %s | New Version: %s\n", CURRENT_FIRMWARE_VERSION, new_version.c_str());

  // Step 2: Compare with current version
  if (new_version.equals(CURRENT_FIRMWARE_VERSION)) {
    Serial.println("Already running the latest firmware.");
    return;
  }
  Preferences prefs;
  prefs.begin("ota");
  // a version that was installed and rolled back is not fetched again: publish a new version number to retry
  if (!version_ok(new_version.c_str()) || new_version.equals(prefs.getString("tried", ""))) {
    Serial.println("Version skipped.");
    return;
  }

  Serial.println("New firmware available. Starting OTA update...");

  // Step 3: Download into the spare slot; nothing changes until Update.end() has verified the whole image
  String firmware_url = String(base_url) + "firmware_" + new_version + ".bin";
  Serial.println("Firmware URL: " + firmware_url);
  String mark = String("TANKFW=") + new_version;  // must be in the image, NUL included
  int len = http_get(http_data, firmware_url) == 200 ? http_data.getSize() : 0;
  if (len <= 0 || !Update.begin(len)) {  // begin() also refuses an image larger than the slot
    Serial.println("Firmware not available or too large");
    http_data.end();
    return;
  }
  NetworkClient *stream = http_data.getStreamPtr();
  static uint8_t buf[2048 + 32];
  size_t keep = 0;  // tail of the previous chunk, so a marker split across chunks is still found
  int got = 0;
  bool marked = false;
  for (uint32_t t0 = millis(), last = t0; got < len && millis() - last < OTA_STALL_MS && millis() - t0 < OTA_MAX_MS;) {
    esp_task_wdt_reset();
    int n = stream->read(buf + keep, 2048);
    if (n <= 0) {
      delay(10);
      continue;
    }
    last = millis();
    if (Update.write(buf + keep, n) != (size_t)n) {
      break;
    }
    got += n;
    marked = mark_scan(buf, keep, n, mark.c_str()) || marked;
  }
  http_data.end();
  // Update.end() verifies chip type, checksum and SHA-256 of the image, then selects the slot
  if (got != len || !marked || !Update.end()) {
    Serial.printf("Firmware Upgrade Fail: %d/%d bytes, marker %d, error %d\n", got, len, marked, Update.getError());
    Update.abort();
    if (got != len) {  // the link, not the image
      ota_next = time(nullptr) + OTA_RETRY_S;
    }
    return;
  }
  prefs.putString("tried", new_version);
  Serial.println("Firmware written successfully, restarting");
  ESP.restart();
}

// Is the pump on? 1, 0, or -1 without a clear answer. Only ever reads the relay's status page.
int read_pump() {
#ifdef PUMP_URL
  HTTPClient http;
  String s = http_get(http, PUMP_URL) == 200 && http.getSize() == 1 ? http.getString() : String();
  http.end();
  return s == "1" ? 1 : s == "0" ? 0 : -1;
#else
  return 0;
#endif
}

// Pump on: stay awake and report every fast_s until the water rises, the pump stops or the time is up.
Mode report_fast(int level) {
  FlowTrack flow;
  flow.feed(level);
  int off = 0, bad = 0;
  if (!mqtt_connect()) {
    return RELAXED;
  }
  client.subscribe(MQTT_TOPIC);
  Mode next = RELAXED;
  uint32_t t0 = millis(), tick = t0, poll = t0;
  while (millis() - t0 < cfg.fast_max_s * 1000UL) {
    for (; millis() - tick < cfg.fast_s * 1000UL; delay(20)) {
      esp_task_wdt_reset();
      client.loop();
    }
    tick = millis();
    level = check_water_level();
    bool rising = flow.feed(level);
    if (rising) {
      mode = RELAXED;  // so that this reading already says so
    }
    bad = publish_level(level) ? 0 : bad + 1;
    if (rising || bad >= 3 || (bad && !client.connected())) {
      break;
    }
    if (millis() - poll >= PUMP_POLL_MS) {
      poll = millis();
      off = read_pump() == 0 ? off + 1 : 0;
      if (off >= 3) {
        next = IDLE;
        break;
      }
    }
  }
  client.disconnect();
  return next;
}

void go_to_sleep(int time_sleep) {
  since_report = std::min(since_report + time_sleep, REPORT_NOW);
  since_peek += time_sleep;
  WiFi.disconnect(true);
  esp_sleep_enable_timer_wakeup(time_sleep * uS_TO_S_FACTOR);
  // esp_deep_sleep_enable_gpio_wakeup(1 << USER_BTN_0, ESP_GPIO_WAKEUP_GPIO_LOW); // Wake on LOW (button press)
  // Go into deep sleep
  Serial.println("Going for deep sleep for " + String(time_sleep) + " Seconds");
  esp_deep_sleep_start();
}

void print_wakeup_reason() {
  esp_sleep_wakeup_cause_t wakeup_reason;

  wakeup_reason = esp_sleep_get_wakeup_cause();

  switch (wakeup_reason) {
    case ESP_SLEEP_WAKEUP_EXT0:
      Serial.println("Wakeup caused by external signal using RTC_IO");
      break;
    case ESP_SLEEP_WAKEUP_EXT1:
      Serial.println("Wakeup caused by external signal using RTC_CNTL");
      break;
    case ESP_SLEEP_WAKEUP_TIMER:
      Serial.println("Wakeup caused by timer");
      break;
    case ESP_SLEEP_WAKEUP_TOUCHPAD:
      Serial.println("Wakeup caused by touchpad");
      break;
    case ESP_SLEEP_WAKEUP_ULP:
      Serial.println("Wakeup caused by ULP program");
      break;
    default:
      Serial.printf("Wakeup was not caused by deep sleep: %d\n", wakeup_reason);
      break;
  }
}

void setup() {
  if (esp_task_wdt_reconfigure(&wdt_cfg) != ESP_OK) {
    esp_task_wdt_init(&wdt_cfg);
  }
  esp_task_wdt_add(NULL);
  pinMode(TRIGGER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  // pinMode(ECHO_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(USER_BTN_0, INPUT_PULLUP);
  pinMode(USER_BTN_1, OUTPUT);
  Serial.flush();
  print_wakeup_reason();
  esp_reset_reason_t rst = esp_reset_reason();
  if (rst != ESP_RST_DEEPSLEEP) {
    last_rst = rst;
    cfg_tell = true;
  }
  load_config();
  // A new OTA image is "pending" until we mark it valid. The bootloader rolls a pending image back on any
  // reset, but NOT on a deep-sleep wake (it fast-boots the same slot without reading otadata), so a pending
  // image never sleeps: it publishes or rolls back within this one wake.
  bool pending = ota_pending();
  log_check(offline_log);
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    if (info.wifi_sta_disconnected.reason != WIFI_REASON_ASSOC_LEAVE) {  // our own WiFi.disconnect()
      wifi_reason = info.wifi_sta_disconnected.reason;
    }
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  digitalWrite(LED_PIN, HIGH);
  int level = check_water_level();
  batt_mv = check_batt_voltage();
  bool low = batt_mv < PUMP_MIN_MV;
  bool crashed = !pending && (rst == ESP_RST_PANIC || rst == ESP_RST_INT_WDT || rst == ESP_RST_TASK_WDT || rst == ESP_RST_WDT || rst == ESP_RST_BROWNOUT);
  bool due = pending || mode != IDLE || since_report >= report_every();
  int relay = -2;  // not asked yet
  if (!crashed && !due && !low && cfg.peek_s && ap_idx >= 0 && since_peek >= cfg.peek_s) {
    since_peek = 0;
    if (connect_wifi(true) == 0 && (relay = read_pump()) == 1) {
      mode = pump_mode(mode, relay, pump_unknown);
      due = true;
    } else if (relay != 0) {
      since_peek = -PEEK_RETRY_S;  // no Wi-Fi or no relay: do not burn seconds of radio at every check
    }
  }
  int time_sleep = sleep_seconds();
  if (crashed) {
    // The last wake crashed (RTC memory is reset, so the next wake publishes). No radio now: sleep first,
    // so a crash or a brownout can never become a tight reset loop.
    time_sleep = (rst == ESP_RST_BROWNOUT) ? 300 : FAIL_SLEEP_S;
  } else if (due) {
    bool ok = false;
    for (int i = 0; i < (pending ? PENDING_TRIES : 1) && !ok; i++) {
      for (uint32_t t0 = millis(); i && millis() - t0 < 20000; delay(100)) {
        esp_task_wdt_reset();
      }
      ok = report(level);
    }
    if (pending && ok) {
      esp_ota_mark_app_valid_cancel_rollback();
    } else if (pending) {
      esp_ota_mark_app_invalid_rollback_and_reboot();  // returns only if it cannot roll back...
      ESP.restart();                                   // ...then the bootloader drops the pending image on this reset
    }
    if (ok) {
      fails = 0;
      mode = pump_mode(mode, relay == -2 ? read_pump() : relay, pump_unknown);
      if (mode == FAST && !pending) {
        mode = low ? RELAXED : report_fast(level);
      }
      since_report = since_peek = 0;
      time_sleep = sleep_seconds();
    } else {
      fails++;
      since_report = REPORT_NOW;  // the next wake retries
      time_sleep = std::max(time_sleep, fail_sleep_s(fails, FAIL_SLEEP_S, 600));
    }
    if (WiFi.status() == WL_CONNECTED) {
      if (time(nullptr) >= ntp_next) {
        if (!sync_time_ntp() && time(nullptr) < VALID_EPOCH) {
          sync_time_http();
        }
      }
      // The update check does not depend on MQTT, so a broker problem can still be fixed over the air
      // or on NTP: an unsynced clock still counts from power-on.
      time_t now = time(nullptr);
      if (batt_mv >= OTA_MIN_MV && (OTA_FLAG || now >= ota_next)) {
        ota_next = now + OTA_CHECK_S;
        perform_ota();
      }
    }
  }
  digitalWrite(LED_PIN, LOW);
  go_to_sleep(time_sleep);
}

void loop() {
  delay(500);
  ESP.restart();
}