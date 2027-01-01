# Bench image builder. Builds from a patched COPY of the sketch; the sketch and credential.h stay untouched.
#   py -3 -I tools/bench.py <ver> [hang|nopub|rise|lowbatt|extra|nontp|lostap]   (extra: env BENCH_SSID=<a known network>; env SKETCH=<folder> builds another copy, e.g. the previous release)
# Bench patches: base_url = http://<this PC's LAN IP>:8000/, MQTT_TOPIC = BENCH_TOPIC,
# TEST_ADC (no battery on the bench -> batt_mv < OTA_MIN_MV would silently skip OTA).
# Output (outside the repo: the patched copy contains credentials) in %TEMP%\tank_bench:
#   ota/firmware_<ver>.bin  (serve with: py -m http.server 8000 --directory %TEMP%\tank_bench\ota)
#   build/                  (last build; USB flash: arduino-cli upload -p COMxx --fqbn <FQBN> --input-dir build)
import os, re, shutil, socket, subprocess, sys, tempfile
from pathlib import Path

SKETCH = Path(os.environ.get("SKETCH") or Path(__file__).resolve().parent.parent / "Water_level_monitor")
OUT = Path(tempfile.gettempdir()) / "tank_bench"
CLI = r"C:\Program Files\Arduino CLI\arduino-cli.exe"
FQBN = "esp32:esp32:lolin_s2_mini"
SLOT = 1310720
BENCH_TOPIC = "/bench/level_sensor"  # separate prefix: Home Assistant may subscribe <real topic>/# (cmd topic follows)


def lan_ip():  # address of the interface holding the default route; UDP connect sends no packet
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]


def c_str(s):
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def sub1(pat, repl, text):
    out, n = re.subn(pat, lambda m: repl, text, count=1, flags=re.S | re.M)
    if n != 1:
        sys.exit(f"patch failed: {pat}")
    return out


def bench_credentials(text, fault):
    base_url = f"http://{lan_ip()}:8000/"
    text = sub1(r'static const char \*base_url = "[^"]*";', f"static const char *base_url = {c_str(base_url)};", text)
    text = sub1(r'^#define MQTT_TOPIC "[^"]*"', f"#define MQTT_TOPIC {c_str(BENCH_TOPIC)}", text)
    if fault == "nopub":  # broker unreachable -> pending image must roll itself back after PENDING_TRIES
        text = sub1(r'const int mqtt_port = \d+;', "const int mqtt_port = 1;", text)
    return text


def bench_sketch(text, ver, fault):
    text = sub1(r'#define CURRENT_FIRMWARE_VERSION "[^"]*"', f'#define CURRENT_FIRMWARE_VERSION "{ver}"', text)
    text = "#define TEST_ADC\n" + text
    if fault == "nopub":  # 3 tries instead of 20: same path, 7 minutes shorter
        text = sub1(r"#define PENDING_TRIES \d+", "#define PENDING_TRIES 3", text)
    if fault == "rise":  # water rising 1 cm every 10 s
        assert text.count("sonar.ping_cm()") == 2
        text = text.replace("sonar.ping_cm()", "(90 - (int)(millis() / 10000))")
    if fault == "extra":  # built-in passwords all wrong; only the settings' network works, under the same name
        text = sub1(re.escape("j < total_ssid_count ? passwords[j]"), 'j < total_ssid_count ? "wrongpass1"', text)
        text = sub1(r"^  load_config\(\);\n", "  load_config();\n  for (int i = 0; i < total_ssid_count; i++) if (!strcmp(ssids[i], " + c_str(os.environ["BENCH_SSID"]) + ")) {\n"
                    "    strcpy(cfg.ssid, ssids[i]);\n    strcpy(cfg.pass, passwords[i]);\n  }\n", text)
    if fault == "nontp":  # the clock must then come from the HTTP Date header
        text = sub1(r'^const char \*ntpServer = "[^"]*";', 'const char *ntpServer = "ntp.invalid";', text)
        text = sub1(r"#define DUMMY_VOLTAGE \d+", "#define DUMMY_VOLTAGE 3950", text)  # below high_mv: low_s applies
    if fault == "lostap":  # the cached AP does not answer: the scan must still work in the same wake
        line = "  if (ap_idx >= 0) {  // fast path: the AP that worked last time, no scan\n"
        text = sub1(re.escape(line), line + "    ap_bssid[5] ^= 0x55;\n", text)
        line = "      if (wait_wifi(WIFI_JOIN_MS)) {\n"
        text = sub1(re.escape(line), '      wifi_config_t wc;\n      esp_wifi_get_config(WIFI_IF_STA, &wc);\n      Serial.printf("%s %02x:%02x rssi %d ch %d\\n", memcmp(wc.sta.bssid, ap_bssid, 6) ? "JOIN REFUSED" : "JOIN STARTED", ap_bssid[0], ap_bssid[5], WiFi.RSSI(ap.scan), ap_chan);\n      wifi_reason = 0;\n' + line, text)
        line = "    count_fail(ssid_fails[ap.ssid]);\n"
        text = sub1(re.escape(line), '    Serial.printf("JOIN FAILED reason %d\\n", (int)wifi_reason);\n' + line, text)
    if fault == "lowbatt":
        text = sub1(r"#define DUMMY_VOLTAGE \d+", "#define DUMMY_VOLTAGE 3600", text)
    if fault == "hang":  # after the 30 s WDT is armed: must panic, then the bootloader rolls back
        line = "  bool pending = ota_pending();\n"
        # volatile: a plain while(1) lets the compiler drop the rest of setup(), FW_MARK with it -> "marker 0"
        text = sub1(re.escape(line), line + '  Serial.println("BENCH HANG"); for (volatile bool h = true; h;) {}\n', text)
    return text


def check_rollback(elf):
    """Our verifyRollbackLater() must override the core's weak one, or no image ever rolls back."""
    nm = next(Path.home().glob("AppData/Local/Arduino15/packages/esp32/tools/esp-x32/*/bin/xtensa-esp32s2-elf-nm.exe"))
    syms = subprocess.run([str(nm), str(elf)], capture_output=True, text=True, check=True).stdout
    assert re.search(r" T verifyRollbackLater$", syms, re.M), f"rollback is OFF in {elf}: verifyRollbackLater not overridden"
    assert b"setSwitch" not in Path(elf).read_bytes(), "this firmware must only ever read the pump relay"


def main():
    if sys.argv[1] == "check":  # py -3 -I tools/bench.py check <file.elf>: for release builds
        check_rollback(sys.argv[2])
        return print("OK rollback is on")
    ver, fault = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "")
    assert fault in ("", "hang", "nopub", "rise", "lowbatt", "extra", "nontp", "lostap"), fault
    src = OUT / "bench_src" / "Water_level_monitor"
    shutil.rmtree(src.parent, ignore_errors=True)
    shutil.copytree(SKETCH, src)
    for name, fn in (("credential.h", lambda t: bench_credentials(t, fault)),
                     ("Water_level_monitor.ino", lambda t: bench_sketch(t, ver, fault))):
        p = src / name
        p.write_text(fn(p.read_text(encoding="utf-8")), encoding="utf-8")

    local = src / "local.h"  # the bench never talks to the real pump relay: serve a file "pump" with 0 or 1 instead
    local.write_text(sub1(r'^#define PUMP_URL "[^"]*"', f'#define PUMP_URL "http://{lan_ip()}:8000/pump"', local.read_text(encoding="utf-8")), encoding="utf-8")
    if fault == "nopub":  # the LAN broker is tried first, so it must go too
        (src / "local.h").unlink(missing_ok=True)

    build = OUT / "build"  # shared: the core compiles once, the patched sketch every time
    subprocess.run([CLI, "compile", "--fqbn", FQBN, "--build-path", str(build), str(src)], check=True)
    check_rollback(build / "Water_level_monitor.ino.elf")
    img = (build / "Water_level_monitor.ino.bin").read_bytes()
    assert len(img) <= SLOT, f"image {len(img)} > slot {SLOT}"
    assert f"TANKFW={ver}\0".encode() in img, "TANKFW marker missing"
    ota = OUT / "ota"
    ota.mkdir(exist_ok=True)
    (ota / f"firmware_{ver}.bin").write_bytes(img)
    print(f"OK {ver} {fault or 'good'}: {len(img)} bytes, marker present -> {ota / f'firmware_{ver}.bin'}")


if __name__ == "__main__":
    main()
