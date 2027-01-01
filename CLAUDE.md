# Water_level_monitor

Solar Lolin ESP32-S2 Mini (external antenna; README's "C3" is wrong): ultrasonic level -> MQTT, deep sleep, HTTP OTA with A/B rollback. Live plan/state: HANDOFF.md (local only, gitignored).

## Build & flash
- `& "C:\Program Files\Arduino CLI\arduino-cli.exe" compile --fqbn esp32:esp32:lolin_s2_mini --build-path <scratch>\build_<ver> Water_level_monitor` - core 3.2.1 / IDF 5.4
- OTA image `Water_level_monitor.ino.bin` must be <= 1,310,720 B and contain `TANKFW=<ver>\0` (the device rejects it otherwise)
- Flash: hold BOOT, tap RST (ROM mode = USB VID_303A PID_0002), `arduino-cli upload -p COMxx --fqbn esp32:esp32:lolin_s2_mini --input-dir <build>`, then press RST (native USB, no auto-reset); or without buttons: `esptool --before no-reset --after watchdog-reset read-mac`
- `py -3 -I tools/bench.py <ver> [hang|nopub|rise|lowbatt|extra|nontp|lostap]` - bench OTA image from a patched copy (LAN base_url, /bench topic, TEST_ADC); output in %TEMP%\tank_bench
- Host tests (decisions live in `Water_level_monitor/logic.h`): `g++ -std=c++17 -Wall -Wextra -Werror tests/test_logic.cpp -o <scratch>/test_logic && <scratch>/test_logic`
- `py -3 -I tools/mqtt_watch.py <secs> <max> [topic]` - read-only MQTT watch; the retained message = last reading

## Rules
- `local.h` (gitignored) sets `PUMP_URL` (relay status page, read only: the firmware must never call a switching URL; `bench.py` checks) and `MQTT_SERVER_LAN` / `MQTT_PORT_LAN`, tried before the public broker; a build without it still works, public broker only
- `credential.h` holds every secret: never print, edit or commit it; patch a copy outside the repo for test builds
- The release topic feeds pumpwatch, which switches a real pump: test builds publish under `/bench/...` only
- Use a new version number for every OTA image: a rolled-back version is never retried (NVS `ota/tried`)
- OTA server: upload `firmware_<ver>.bin` first, then `version.txt`
- Keep `base_url` on http://: the https host fails cert verification
- The repo is public: no LAN IPs, topics or credentials in committed files

## Remote settings and pump mode (0.2.0)
- Publish retained JSON to `<MQTT_TOPIC>/config/set` with any of `day_s low_s night_s night_from night_to high_mv solar_mv peek_s fast_s fast_max_s relaxed_s tx_dbm ssid pass` (limits: `config_set` in `logic.h`). All or nothing. The tank clears it once applied and reports to `<MQTT_TOPIC>/config/state`
- Built-in networks always stay; `ssid`/`pass` is one extra. The broker's payload log and plain MQTT expose `pass`
- Changing `Config` changes its size: saved settings then fall back to defaults
- Normal reports: `night_s` (10 min) from 23:30 to 06:00 IST, else `day_s` (2 min) at 4.0 V or more or with light on the panel, else `low_s` (5 min); below 3.7 V every 25 min or slower. Without a synced clock there is no night
- Pump modes (any time of day): idle (peek at the relay every `peek_s`) -> fast (awake, every `fast_s`) until the water rises 3 cm or `fast_max_s` -> relaxed (`relaxed_s`) until the pump is off
- Bench: serve a file `pump` holding `0` or `1` (no newline) next to the images

## Offline log
- Every failed report leaves one entry in RTC memory (96 max, oldest dropped); the next good report sends them to `<MQTT_TOPIC>/log`, not retained. A full power loss clears it, a crash does not.
- Entry: `[ts, stage, rssi, known APs seen, Wi-Fi disconnect reason, MQTT rc, battery mV, reset reason, seconds awake, channel, solar pin mV]`. `stage` = where it stopped: `wifi`, `mqtt` or `publish`
- Changing `LogEntry` means changing `LOG_MAGIC`

## Gotchas
- `verifyRollbackLater()` must stay `extern "C"`: without it rollback is silently off (found on hardware 31 Dec). Check every release: `py -3 -I tools/bench.py check <build>/Water_level_monitor.ino.elf`
- 0.0.1 has no "tried" memory: if an update rolls back to it, it downloads again at every publish wake until `version.txt` is removed
- Never make the update check depend on MQTT or NTP: the tank board can only be updated over the air
- Any reset other than a deep-sleep wake clears RTC_DATA_ATTR, so the next boot publishes and checks OTA at once
- No battery on the bench gives batt_mv < 3700, so OTA is silently skipped: bench builds need `TEST_ADC`
- A fault-injection `while(1);` lets the compiler drop `FW_MARK` ("marker 0"): use `for (volatile bool h = true; h;) {}`
- Git Bash `date` ignores `TZ=Asia/Kolkata` and prints UTC: convert payload `ts` with Python
