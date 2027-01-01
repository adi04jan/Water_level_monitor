# Read-only MQTT 3.1.1 watcher (stdlib only). Subscribes to the topic in credential.h and prints what arrives.
#   py -3 -I tools/mqtt_watch.py <seconds> <max_msgs> [topic]
# Never publishes. Credentials are read from credential.h and never printed.
# The first line is usually the RETAINED message = the device's last reading (ts is epoch seconds, UTC).
import os, re, socket, struct, sys, time
from pathlib import Path

CRED = Path(__file__).resolve().parent.parent / "Water_level_monitor" / "credential.h"


def field(text, pat):
    return re.search(pat, text, re.M).group(1)


def s(b):  # MQTT UTF-8 string
    b = b.encode()
    return struct.pack("!H", len(b)) + b


def packet(kind, body):
    n, rl = len(body), b""
    while True:
        d, n = n % 128, n // 128
        rl += bytes([d | (0x80 if n else 0)])
        if not n:
            return bytes([kind]) + rl + body


def read_packet(sock):
    h = sock.recv(1)
    if not h:
        raise ConnectionError("broker closed the connection")
    n, mult = 0, 1
    while True:
        d = sock.recv(1)[0]
        n += (d & 0x7F) * mult
        mult *= 128
        if not d & 0x80:
            break
    body = b""
    while len(body) < n:
        body += sock.recv(n - len(body))
    return h[0], body


def main():
    secs, max_msgs = int(sys.argv[1]), int(sys.argv[2])
    c = CRED.read_text(encoding="utf-8")
    host, port = field(c, r'mqtt_server = "([^"]*)"'), int(field(c, r'mqtt_port = (\d+)'))
    user, pw = field(c, r'#define MQTT_USER "([^"]*)"'), field(c, r'#define MQTT_PASS "([^"]*)"')
    topic = sys.argv[3] if len(sys.argv) > 3 else field(c, r'#define MQTT_TOPIC "([^"]*)"')

    sock = socket.create_connection((host, port), timeout=10)
    cid = "watch-" + os.urandom(4).hex()  # unique: must never kick the device or the kiosk off
    sock.sendall(packet(0x10, s("MQTT") + bytes([4, 0xC2]) + struct.pack("!H", 60) + s(cid) + s(user) + s(pw)))
    kind, body = read_packet(sock)
    assert kind == 0x20 and body[1] == 0, f"CONNACK refused: rc={body[1] if len(body) > 1 else '?'}"
    sock.sendall(packet(0x82, struct.pack("!H", 1) + s(topic) + b"\x00"))
    print(f"{time.strftime('%H:%M:%S')} subscribed to {topic}, watching {secs}s", flush=True)

    end, got, ping = time.time() + secs, 0, time.time() + 30
    sock.settimeout(5)
    while time.time() < end and got < max_msgs:
        try:
            kind, body = read_packet(sock)
        except socket.timeout:
            if time.time() > ping:
                sock.sendall(b"\xc0\x00")  # PINGREQ keeps the 60 s keepalive happy
                ping = time.time() + 30
            continue
        if kind >> 4 == 3:  # PUBLISH
            tl = struct.unpack("!H", body[:2])[0]
            off = 2 + tl + (2 if (kind >> 1) & 3 else 0)
            got += 1
            print(f"{time.strftime('%H:%M:%S')} {'RETAINED ' if kind & 1 else 'LIVE     '}{body[off:].decode(errors='replace')}",
                  flush=True)
    sock.sendall(b"\xe0\x00")  # DISCONNECT
    print(f"{time.strftime('%H:%M:%S')} done, {got} message(s)")


if __name__ == "__main__":
    main()
