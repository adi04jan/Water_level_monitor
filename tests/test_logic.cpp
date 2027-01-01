// g++ -std=c++17 -Wall -Wextra -Werror tests/test_logic.cpp -o test_logic && ./test_logic
#include "../Water_level_monitor/logic.h"
#include <stdio.h>
#include <string>

static int bad = 0;
#define CHECK(x) ((x) ? (void)0 : (void)(bad++, printf("FAIL line %d: %s\n", __LINE__, #x)))

static bool scan(const std::string &img, const char *mark, size_t chunk) {
  uint8_t buf[2048 + 32];
  size_t keep = 0;
  bool found = false;
  for (size_t o = 0; o < img.size(); o += chunk) {
    size_t n = std::min(chunk, img.size() - o);
    memcpy(buf + keep, img.data() + o, n);
    found = mark_scan(buf, keep, n, mark) || found;
  }
  return found;
}

int main() {
  CHECK(sleep_seconds_for(4200) == 20);
  CHECK(sleep_seconds_for(5096) == 20);  // TEST_ADC / charger overshoot
  CHECK(sleep_seconds_for(3100) == 300);
  CHECK(sleep_seconds_for(2500) == 300);  // used to extrapolate past 300 s
  CHECK(sleep_seconds_for(0) == 300);
  CHECK(sleep_seconds_for(3650) == 160);

  CHECK(fail_sleep_s(1, 60, 600) == 60);
  CHECK(fail_sleep_s(0, 60, 600) == 60);
  CHECK(fail_sleep_s(10, 60, 600) == 600);
  CHECK(fail_sleep_s(1000, 60, 600) == 600);

  CHECK(version_ok("0.1.1"));
  CHECK(version_ok("0.1.1-rc_2"));
  CHECK(!version_ok(""));
  CHECK(!version_ok("<html>"));
  CHECK(!version_ok("0.1.1 "));
  CHECK(!version_ok("../0.1.1"));
  CHECK(!version_ok("1234567890123456"));

  const char *mark = "TANKFW=0.1.1";
  std::string m(mark, strlen(mark) + 1);
  for (size_t at : {0u, 1u, 2040u, 2047u, 2048u, 4000u}) {  // every split position of the marker
    std::string img = std::string(at, 'x') + m + std::string(3000, 'y');
    for (size_t chunk : {1u, 7u, 536u, 1436u, 2048u}) {
      CHECK(scan(img, mark, chunk));
    }
  }
  CHECK(scan(std::string(100, 'x') + m, mark, 64));                                     // at the very end
  CHECK(!scan(std::string(5000, 'x'), mark, 2048));
  CHECK(!scan("xx" + std::string("TANKFW=0.1.10", 14) + std::string(50, 'y'), mark, 16));  // longer version

  static OfflineLog l;
  memset(&l, 0xA5, sizeof(l));  // power-on garbage
  log_check(l);
  CHECK(l.count == 0 && l.lost == 0);
  char out[448];
  CHECK(log_format(l, out, sizeof(out)) == 0);
  CHECK(!strcmp(out, "{\"left\":0,\"lost\":0,\"log\":[]}"));
  LogEntry e = {};
  e.ts = 1798705428; e.stage = LOG_WIFI; e.rssi = -74; e.aps = 2; e.reason = 205; e.mv = 4046; e.rst = 8; e.dur = 9; e.solar = 2100;
  log_push(l, e);
  e.stage = LOG_MQTT; e.rc = -4; e.chan = 1;
  log_update_last(l, e);
  log_check(l);  // a deep-sleep wake or a crash keeps it
  CHECK(l.count == 1);
  CHECK(log_format(l, out, sizeof(out)) == 1);
  CHECK(!strcmp(out, "{\"left\":1,\"lost\":0,\"log\":[[1798705428,\"mqtt\",-74,2,205,-4,4046,8,9,1,2100]]}"));
  log_drop_last(l);  // the report worked: nothing to tell
  CHECK(l.count == 0);
  for (uint32_t i = 0; i < 100; i++) {  // overflow keeps the newest and counts the rest
    e.ts = i;
    log_push(l, e);
  }
  CHECK(l.count == 96 && l.lost == 4 && log_at(l, 0).ts == 4 && log_at(l, 95).ts == 99);
  uint32_t next = 4;
  for (int guard = 0; l.count && guard < 100; guard++) {  // drains in order, every message closed and in bounds
    memset(out, 'Z', sizeof(out));
    uint16_t n = log_format(l, out, 400);
    CHECK(n > 0 && strlen(out) < 400 && out[400] == 'Z' && !strcmp(out + strlen(out) - 3, "]]}"));
    CHECK(log_at(l, 0).ts == next);
    next += n;
    log_drop_oldest(l, n);
  }
  CHECK(next == 100 && l.count == 0 && l.lost == 0);
  memset(&e, 0xFF, sizeof(e));  // longest possible entry still fits one message
  log_push(l, e);
  CHECK(log_format(l, out, 400) == 1);
  l.e[0].mv ^= 1;  // corruption is detected
  log_check(l);
  CHECK(l.count == 0);

  Config c;
  CHECK(config_set(c, "day_s", 600L) && c.day_s == 600);
  CHECK(config_set(c, "peek_s", 0L) && c.peek_s == 0 && !config_set(c, "day_s", 0L));
  CHECK(config_set(c, "night_from", 0L) && config_set(c, "night_from", 2359L) && !config_set(c, "night_from", 2360L) && !config_set(c, "night_to", 175L));
  CHECK(config_set(c, "night_s", 180L));  // seconds, not a clock time
  CHECK(!config_set(c, "day_s", 3601L) && !config_set(c, "day_s", 5L) && !config_set(c, "day_s", -1L) && c.day_s == 600);
  CHECK(!config_set(c, "fast_s", 0L) && !config_set(c, "fast_s", 65541L) && c.fast_s == 5);  // no 16-bit wrap
  CHECK(!config_set(c, "nope", 60L) && !config_set(c, "ssid", 60L) && !config_set(c, "fast_s", "60"));
  CHECK(config_set(c, "ssid", std::string(32, 's').c_str()) && strlen(c.ssid) == 32);
  CHECK(!config_set(c, "ssid", std::string(33, 's').c_str()) && strlen(c.ssid) == 32);
  CHECK(config_set(c, "ssid", "ab") && !strcmp(c.ssid, "ab"));  // no tail of the longer name
  CHECK(config_set(c, "pass", std::string(63, 'p').c_str()) && !config_set(c, "pass", std::string(64, 'p').c_str()));
  CHECK(!config_set(c, "pass", "short") && config_set(c, "pass", "") && !c.pass[0]);

  uint8_t unk = 0;
  CHECK(pump_mode(IDLE, 0, unk) == IDLE && pump_mode(IDLE, 1, unk) == FAST && pump_mode(IDLE, -1, unk) == IDLE);
  CHECK(pump_mode(RELAXED, 1, unk) == RELAXED && unk == 0 && pump_mode(RELAXED, 0, unk) == IDLE);
  CHECK(pump_mode(RELAXED, -1, unk) == RELAXED && pump_mode(RELAXED, -1, unk) == RELAXED && pump_mode(RELAXED, -1, unk) == IDLE);
  CHECK(pump_mode(IDLE, 1, unk) == FAST && unk == 0);

  Config d;
  const uint32_t MIDNIGHT = 1798655400;  // 31 Dec 2026 00:00 IST
  auto at = [&](int h, int m) { return MIDNIGHT + h * 3600 + m * 60; };
  auto every = [&](uint32_t mv, uint32_t solar, uint32_t now) { return report_every_s(d, mv, solar, now, mv < 3700); };
  CHECK(every(4050, 0, at(12, 0)) == 120 && every(4000, 0, at(20, 0)) == 120);     // 4.0 V and more
  CHECK(every(3900, 2000, at(12, 0)) == 120);                                      // charging
  CHECK(every(3999, 40, at(20, 0)) == 300);                                        // neither
  CHECK(every(4100, 0, at(23, 29)) == 120 && every(4100, 0, at(23, 30)) == 600);   // night wins over the voltage
  CHECK(every(4100, 0, at(24, 0)) == 600 && every(3950, 0, at(5, 59)) == 600 && every(3950, 0, at(6, 0)) == 300);
  CHECK(every(3950, 0, 30) == 300 && every(4100, 0, 30) == 120);                   // clock not set yet
  CHECK(every(3600, 2000, at(12, 0)) == 10 * sleep_seconds_for(3600));             // nearly empty: slowest, always
  Config e2 = d;
  e2.night_from = 100; e2.night_to = 500;                                          // a night within one day
  CHECK(!is_night(e2, at(0, 59)) && is_night(e2, at(1, 0)) && !is_night(e2, at(5, 0)));
  e2.night_to = 100;
  CHECK(!is_night(e2, at(1, 0)) && !is_night(e2, at(0, 0)));                       // equal = never
  CHECK(http_date("Thu, 31 Dec 2026 12:05:08 GMT") == at(17, 35) + 8);
  CHECK(http_date("Thu, 29 Feb 2024 00:00:00 GMT") == 1709164800 && http_date("Fri, 01 Mar 2024 00:00:00 GMT") == 1709251200);
  CHECK(!http_date("") && !http_date("garbage") && !http_date("Thu, 31 Foo 2026 12:05:08 GMT") && !http_date("Thu, 31 Dec 1999 12:05:08 GMT") && !http_date("Thu, 31 anF 2026 12:05:08 GMT"));

  CHECK(sleep_plan_s(d, IDLE, 4100, 120, false) == 120 && sleep_plan_s(d, IDLE, 3950, 300, false) == 100 && sleep_plan_s(d, IDLE, 3950, 600, false) == 120);
  CHECK(sleep_plan_s(d, IDLE, 3600, 1720, true) == sleep_seconds_for(3600));
  CHECK(sleep_plan_s(d, RELAXED, 4100, 120, false) == 120 && sleep_plan_s(d, RELAXED, 3100, 600, true) == 300);
  e2.peek_s = 0;
  CHECK(sleep_plan_s(e2, IDLE, 3950, 600, false) == 600);
  e2.peek_s = 47;
  for (int n = 60; n <= 3600; n += 7) {  // whole sleeps add up to the interval, at most a few seconds over
    int s = sleep_plan_s(e2, IDLE, 3950, n, false), k = (n + s - 1) / s;
    CHECK(s <= 47 && k * s >= n && k * s < n + k);
  }

  {  // name 0 (two routers) and name 1 in view, strongest first: a failure moves on to the other name
    uint8_t nf[8] = {};
    ApCandidate a[] = { { 0, 0, false, false }, { 1, 0, false, false }, { 4, 1, false, false } };
    auto fail = [&](int i) { a[i].tried = true; count_fail(nf[a[i].ssid]); for (auto &c : a) c.skip = &c == &a[i]; };
    CHECK(next_ap(a, 3, nf) == 0); fail(0);
    CHECK(next_ap(a, 3, nf) == 2); fail(2);
    for (auto &c : a) c.tried = false;              // next wake
    CHECK(next_ap(a, 3, nf) == 0); fail(0);         // even again: strongest
    CHECK(next_ap(a, 3, nf) == 2); fail(2);
    CHECK(next_ap(a, 3, nf) == 1);                  // the rest before any repeat
    fail(1);
    CHECK(next_ap(a, 3, nf) == 2);                  // all tried: start over, fewest failures first
    ApCandidate one[] = { { 3, 1, true, true } };
    CHECK(next_ap(one, 1, nf) == 0);                // a single AP is retried
    ApCandidate two[] = { { 0, 0, true, false }, { 1, 0, false, false } };
    CHECK(next_ap(two, 2, nf) == 1);                // same name: the other router
    uint8_t c = 100; count_fail(c); CHECK(c == 100);
    uint8_t nf2[8] = { 0, 1 };                     // name 1 never works, its count is kept after a good report
    ApCandidate b[] = { { 0, 0, false, false }, { 1, 1, false, false }, { 2, 2, false, false } };
    b[0].tried = true; count_fail(nf2[0]);
    CHECK(next_ap(b, 3, nf2) == 2);                 // so the second try goes to the weaker name that may work
  }

  FlowTrack f;  // dry pump with ripple and bad echoes: never "rising"
  for (int i = 0; i < 120; i++) {
    CHECK(!f.feed(i % 9 == 0 ? 0 : i % 11 == 0 ? 30 : 80 + i % 2));
  }
  FlowTrack g;  // the pump's learned 0.45 cm/min, read every 5 s: seen within the 10 min limit
  int seen = 0;
  for (int s = 0; s <= 600 && !seen; s += 5) {
    seen = g.feed((int)(80.5 - 0.45 * s / 60)) ? s : 0;
  }
  printf("flow seen after %d s\n", seen);
  CHECK(seen > 180 && seen < 540);

  printf(bad ? "%d FAILED\n" : "all passed\n", bad);
  return bad != 0;
}
