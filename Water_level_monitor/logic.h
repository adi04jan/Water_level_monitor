// Hardware-free decisions, shared by the sketch and tests/test_logic.cpp (runs on the PC).
#pragma once
#include <algorithm>
#include <ctype.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// Deep sleep per wake: 20 s on a full cell (4.2 V) to 300 s at 3.1 V, clamped outside that range.
inline int sleep_seconds_for(uint32_t mv) {
  int32_t v = std::min<uint32_t>(std::max<uint32_t>(mv, 3100), 4200);
  return 20 + (4200 - v) * 280 / 1100;
}

// A known AP from the scan. `ssid` = index of its network name, `skip` = the AP of the last failure.
struct ApCandidate {
  uint8_t scan, ssid;
  bool skip, tried;
};

inline void count_fail(uint8_t &n) {
  n += n < 100;
}

// Next AP to join: the name with the fewest failures, then not the last failed AP, then the strongest
// (candidates come sorted by signal). Each is tried once before any is tried again. Needs n > 0.
inline int next_ap(ApCandidate *a, int n, const uint8_t *ssid_fails) {
  int best = -1, best_cost = 0;
  for (int i = 0; i < n; i++) {
    int cost = ssid_fails[a[i].ssid] * 2 + a[i].skip;
    if (!a[i].tried && (best < 0 || cost < best_cost)) {
      best = i;
      best_cost = cost;
    }
  }
  if (best < 0) {
    for (int i = 0; i < n; i++) {
      a[i].tried = false;
    }
    return next_ap(a, n, ssid_fails);
  }
  return best;
}

// Retry delay after `fails` failed publishes in a row.
inline int fail_sleep_s(int fails, int step_s, int max_s) {
  return std::min(step_s * std::max(fails, 1), max_s);
}

// version.txt content must look like a version, not like a captive portal page.
inline bool version_ok(const char *v) {
  size_t n = strlen(v);
  if (n == 0 || n >= 16) {
    return false;
  }
  for (; *v; v++) {
    if (!isalnum((unsigned char)*v) && !strchr("._-", *v)) {
      return false;
    }
  }
  return true;
}

// Looks for `mark` (its NUL included) in a stream read in chunks. The caller puts n new bytes at buf + keep;
// the tail stays at the start of buf, so a marker split across two chunks is still found.
inline bool mark_scan(uint8_t *buf, size_t &keep, size_t n, const char *mark) {
  size_t len = strlen(mark), have = keep + n;
  bool found = std::search(buf, buf + have, (const uint8_t *)mark, (const uint8_t *)mark + len + 1) != buf + have;
  keep = std::min(have, len);
  memmove(buf, buf + have - keep, keep);
  return found;
}

// ---- Remote settings (MQTT_TOPIC/config/set), kept in NVS ----
// Every limit is chosen so that no accepted value can take the tank out of reach for more than an hour.
struct Config {
  // Time between normal reports. Night wins, then battery or sun, then low_s; see report_every_s().
  uint16_t day_s = 120;       // battery at high_mv or more, or the panel has light
  uint16_t low_s = 300;       // neither
  uint16_t night_s = 600;     // from night_from to night_to (local time as HHMM; equal = no night)
  uint16_t night_from = 2330;
  uint16_t night_to = 600;
  uint16_t high_mv = 4000;
  uint16_t solar_mv = 500;    // at the sense pin
  uint16_t peek_s = 120;      // how often to ask the relay if the pump is on; 0 = only with a report
  uint16_t fast_s = 5;        // report interval from pump on until the water rises
  uint16_t fast_max_s = 600;  // ... at most this long
  uint16_t relaxed_s = 120;   // report interval for the rest of the run
  uint16_t tx_dbm = 20;       // the radio's maximum is 19.5
  char ssid[33] = "";         // extra network, tried after the built-in ones, which always stay
  char pass[65] = "";
};

inline bool config_set(Config &c, const char *key, long v) {
  struct { const char *key; uint16_t *p; long lo, hi; bool zero; } const f[] = {
    { "day_s", &c.day_s, 60, 3600, false },        { "low_s", &c.low_s, 60, 3600, false },
    { "night_s", &c.night_s, 60, 3600, false },    { "night_from", &c.night_from, 0, 2359, false },
    { "night_to", &c.night_to, 0, 2359, false },   { "high_mv", &c.high_mv, 3700, 4300, false },
    { "solar_mv", &c.solar_mv, 50, 3300, false },  { "peek_s", &c.peek_s, 20, 3600, true },
    { "fast_s", &c.fast_s, 5, 60, false },         { "fast_max_s", &c.fast_max_s, 60, 900, false },
    { "relaxed_s", &c.relaxed_s, 30, 600, false }, { "tx_dbm", &c.tx_dbm, 8, 20, false },
  };
  for (auto &e : f) {
    if (!strcmp(key, e.key)) {
      bool clock = !strncmp(key, "night_", 6) && key[6] != 's';
      if (((v < e.lo || v > e.hi) && !(e.zero && v == 0)) || (clock && v % 100 > 59)) {
        return false;
      }
      *e.p = v;
      return true;
    }
  }
  return false;
}

inline bool config_set(Config &c, const char *key, const char *v) {
  size_t n = strlen(v);
  if (!strcmp(key, "ssid") && n < sizeof(c.ssid)) {
    memset(c.ssid, 0, sizeof(c.ssid));
    memcpy(c.ssid, v, n);
    return true;
  }
  if (!strcmp(key, "pass") && (n == 0 || (n >= 8 && n < 64))) {  // WPA2: 8-63 characters; empty = open network
    memset(c.pass, 0, sizeof(c.pass));
    memcpy(c.pass, v, n);
    return true;
  }
  return false;
}

// ---- Pump-aware reporting ----
// IDLE: normal reports. FAST: pump on, the water is not rising yet; stay awake. RELAXED: the rest of the run.
enum Mode : uint8_t { IDLE, FAST, RELAXED };

// relay: 1 on, 0 off, -1 no answer. A few missed answers do not end a run.
inline Mode pump_mode(Mode m, int relay, uint8_t &unknown) {
  unknown = relay < 0 ? std::min(unknown + 1, 3) : 0;
  if (relay == 0 || unknown >= 3) {
    return IDLE;
  }
  return m == IDLE && relay == 1 ? FAST : m;
}

const int UTC_OFFSET_S = 19800;  // India

// now = epoch seconds; before the first time sync it is small and there is no night: the battery decides.
inline bool is_night(const Config &c, uint32_t now) {
  if (now < 1700000000) {
    return false;
  }
  int m = (now + UTC_OFFSET_S) / 60 % 1440, hhmm = m / 60 * 100 + m % 60;
  return c.night_from <= c.night_to ? hhmm >= c.night_from && hhmm < c.night_to
                                    : hhmm >= c.night_from || hhmm < c.night_to;
}

// low = nearly empty battery: the old, slow rule (10 battery-dependent sleeps, 25 min and more) at any time.
inline int report_every_s(const Config &c, uint32_t mv, uint32_t solar, uint32_t now, bool low) {
  if (low) {
    return 10 * sleep_seconds_for(mv);
  }
  return is_night(c, now) ? c.night_s : mv >= c.high_mv || solar >= c.solar_mv ? c.day_s : c.low_s;
}

// "Thu, 31 Dec 2026 12:05:08 GMT" (HTTP Date header) to epoch seconds, 0 if it is anything else.
inline uint32_t http_date(const char *s) {
  static const char mon[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char m[4] = "";
  int d, y, H, M, S;
  if (sscanf(s, "%*3s, %d %3s %d %d:%d:%d GMT", &d, m, &y, &H, &M, &S) != 6 || strlen(m) != 3) {
    return 0;
  }
  const char *p = strstr(mon, m);
  if (!p || (p - mon) % 3 || y < 2024 || y > 2099 || d < 1 || d > 31 || H < 0 || H > 23 || M < 0 || M > 59 || S < 0 || S > 60) {
    return 0;
  }
  int n = (p - mon) / 3 + 1, a = n <= 2;  // days since 1970: Gregorian calendar with the year starting in March
  int Y = y - a, doy = (153 * (n + (n > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  int64_t days = 365LL * Y + Y / 4 - Y / 100 + Y / 400 + doy - 719468;
  return days * 86400 + H * 3600 + M * 60 + S;
}

// Next deep sleep. On a low battery (low = true) nothing may wake the board more often than the battery rule.
// Otherwise the time between reports is split into equal sleeps of at most peek_s, so a report is never late.
inline int sleep_plan_s(const Config &c, Mode m, uint32_t mv, int every_s, bool low) {
  int s = sleep_seconds_for(mv);
  if (m != IDLE) {
    return std::max<int>(c.relaxed_s, s);
  }
  if (low || !c.peek_s) {
    return low ? s : every_s;
  }
  int parts = (every_s + c.peek_s - 1) / c.peek_s;
  return (every_s + parts - 1) / parts;
}

// True once the water has risen RISE_CM above the lowest level seen. Median of 5, so lone bad echoes do not count.
struct FlowTrack {
  static const int RISE_CM = 3;
  int h[5] = {}, n = 0, base = 0;
  bool feed(int cm) {  // distance to the water: it falls while the tank fills
    if (cm <= 0) {
      return false;
    }
    h[n++ % 5] = cm;
    if (n < 5) {
      return false;
    }
    int s[5];
    std::copy(h, h + 5, s);
    std::sort(s, s + 5);
    base = std::max(base, s[2]);
    return base - s[2] >= RISE_CM;
  }
};

// ---- Offline log: one entry per failed report, kept in RTC memory until the broker has confirmed it ----
// Survives deep sleep, crashes, watchdog resets and restarts. A full power loss clears it (then rst = 1).
// The entry is written before the radio starts and its stage moves on with the report, so a hang or crash
// leaves behind the stage it died in.
enum LogStage : uint8_t { LOG_WIFI = 1, LOG_MQTT, LOG_PUBLISH };

struct LogEntry {
  uint32_t ts;     // epoch seconds (seconds since power-on while the clock was never synced)
  uint16_t mv;     // battery
  uint8_t stage;   // LogStage reached
  int8_t rssi;     // strongest known AP in the scan, or the joined one; 0 = none
  uint8_t aps;     // known APs seen in the scan
  uint8_t reason;  // last Wi-Fi disconnect reason (wifi_err_reason_t), 0 = none
  int8_t rc;       // last MQTT state (PubSubClient)
  uint8_t rst;     // esp_reset_reason() of this wake (8 = deep sleep)
  uint8_t dur;     // seconds awake when the report ended
  uint8_t chan;    // channel of the joined AP
  uint16_t solar;  // mV at the panel sense pin
};

struct OfflineLog {
  static const uint16_t CAP = 96;  // 16 h of failures at the 10 min maximum backoff
  uint32_t magic;
  uint16_t head, count;  // head = oldest
  uint32_t lost;         // overwritten before they could be sent
  LogEntry e[CAP];
  uint32_t crc;
};

inline uint32_t log_crc(const OfflineLog &l) {
  uint32_t c = 0xFFFFFFFF;
  const uint8_t *p = (const uint8_t *)&l;
  for (size_t i = 0; i < offsetof(OfflineLog, crc); i++) {
    c ^= p[i];
    for (int b = 0; b < 8; b++) {
      c = (c >> 1) ^ (0xEDB88320 & (0 - (c & 1)));
    }
  }
  return ~c;
}

const uint32_t LOG_MAGIC = 0x544C4F32;  // change it when LogEntry changes

// Call once per boot: RTC memory is random after a power loss.
inline void log_check(OfflineLog &l) {
  if (l.magic != LOG_MAGIC || l.count > OfflineLog::CAP || l.head >= OfflineLog::CAP || l.crc != log_crc(l)) {
    memset(&l, 0, sizeof(l));
    l.magic = LOG_MAGIC;
    l.crc = log_crc(l);
  }
}

inline LogEntry &log_at(OfflineLog &l, uint16_t i) {
  return l.e[(l.head + i) % OfflineLog::CAP];
}

inline void log_push(OfflineLog &l, const LogEntry &e) {
  if (l.count == OfflineLog::CAP) {
    l.head = (l.head + 1) % OfflineLog::CAP;
    l.count--;
    l.lost++;
  }
  log_at(l, l.count++) = e;
  l.crc = log_crc(l);
}

inline void log_update_last(OfflineLog &l, const LogEntry &e) {
  if (l.count) {
    log_at(l, l.count - 1) = e;
    l.crc = log_crc(l);
  }
}

inline void log_drop_last(OfflineLog &l) {
  if (l.count) {
    l.count--;
    l.crc = log_crc(l);
  }
}

inline void log_drop_oldest(OfflineLog &l, uint16_t n) {
  n = std::min(n, l.count);
  l.head = (l.head + n) % OfflineLog::CAP;
  l.count -= n;
  if (!l.count) {
    l.lost = 0;
  }
  l.crc = log_crc(l);
}

// Oldest entries as JSON, as many as fit: {"left":N,"lost":N,"log":[[ts,"stage",rssi,aps,reason,rc,mv,rst,dur,chan,solar],...]}
// Returns the number of entries written.
inline uint16_t log_format(OfflineLog &l, char *buf, size_t cap) {
  static const char *const names[] = { "?", "wifi", "mqtt", "publish" };
  size_t len = snprintf(buf, cap, "{\"left\":%u,\"lost\":%lu,\"log\":[", l.count, (unsigned long)l.lost);
  uint16_t n = 0;
  for (; n < l.count; n++) {
    const LogEntry &e = log_at(l, n);
    char s[80];
    int k = snprintf(s, sizeof(s), "%s[%lu,\"%s\",%d,%u,%u,%d,%u,%u,%u,%u,%u]", n ? "," : "", (unsigned long)e.ts,
                     names[e.stage <= LOG_PUBLISH ? e.stage : 0], e.rssi, e.aps, e.reason, e.rc, e.mv, e.rst, e.dur, e.chan, e.solar);
    if (len + k + 3 > cap) {  // "]}" and the NUL
      break;
    }
    memcpy(buf + len, s, k + 1);
    len += k;
  }
  memcpy(buf + len, "]}", 3);
  return n;
}
