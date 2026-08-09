"""Exercise the FastAPI control surface against a pty standing in for the UNO."""

import json
import os
import pathlib
import pty
import re
import signal
import sys
import termios
import threading
import time
import tty

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

signal.signal(signal.SIGALRM, lambda *a: (print("\n!! HUNG", flush=True), os._exit(3)))
signal.alarm(60)

FAILURES = []


def check(name, cond, detail=""):
    print(f"  {'PASS' if cond else 'FAIL'}  {name}{'  -- ' + detail if detail else ''}", flush=True)
    if not cond:
        FAILURES.append(name)


master, slave = pty.openpty()
for fd in (master, slave):
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

os.environ["TANK_SERIAL_PORT"] = os.ttyname(slave)
os.environ["TANK_BOOT_DELAY"] = "0"

# Stand in for the Arduino: answer every N:21 with a distance and every N:23
# with false, so the telemetry poller has something to chew on.
stop_fake = threading.Event()


def fake_arduino():
    os.set_blocking(master, False)
    buf = ""
    while not stop_fake.is_set():
        try:
            buf += os.read(master, 4096).decode("ascii", "replace")
        except BlockingIOError:
            time.sleep(0.01)
            continue
        for frame in re.findall(r"\{[^}]*\}", buf):
            try:
                cmd = json.loads(frame)
            except json.JSONDecodeError:
                continue
            SENT.append(cmd)
            if cmd.get("N") == 21:
                os.write(master, b'{%s_ok}{37}' % cmd["H"].encode())
            elif cmd.get("N") == 23:
                os.write(master, b'{%s_ok}{false}' % cmd["H"].encode())
            else:
                os.write(master, b'{%s_ok}' % cmd["H"].encode())
        buf = ""


SENT = []
threading.Thread(target=fake_arduino, daemon=True).start()

from fastapi.testclient import TestClient  # noqa: E402

from tank import web  # noqa: E402

print("\n== endpoints ==")
with TestClient(web.app) as client:
    check("index serves", client.get("/").status_code == 200)

    SENT.clear()
    check("drive forward", client.post("/api/drive", json={"direction": "forward"}).status_code == 200)
    time.sleep(0.15)
    check("drive sent N:102 D1:1", any(c.get("N") == 102 and c.get("D1") == 1 for c in SENT), repr(SENT))

    SENT.clear()
    check("diagonal accepted", client.post("/api/drive", json={"direction": "left_forward"}).status_code == 200)
    time.sleep(0.15)
    check("diagonal sent D1:5", any(c.get("D1") == 5 for c in SENT), repr(SENT))

    check("bad direction rejected", client.post("/api/drive", json={"direction": "sideways"}).status_code == 400)

    SENT.clear()
    check("stop", client.post("/api/stop").status_code == 200)
    time.sleep(0.15)
    check("stop sent N:100", any(c.get("N") == 100 for c in SENT), repr(SENT))

    SENT.clear()
    check("turret centre", client.post("/api/turret", json={"jog": "center"}).status_code == 200)
    time.sleep(0.15)
    check("centre sent N:106 D1:5", any(c.get("N") == 106 and c.get("D1") == 5 for c in SENT), repr(SENT))

    SENT.clear()
    r = client.post("/api/servo", json={"axis": "tilt", "angle": 5})
    check("servo clamps out-of-range tilt", r.json().get("angle") == 30, r.text)
    time.sleep(0.15)
    check("servo sent clamped D2:30", any(c.get("N") == 5 and c.get("D2") == 30 for c in SENT), repr(SENT))

    check("bad axis rejected", client.post("/api/servo", json={"axis": "yaw", "angle": 90}).status_code == 400)
    check("led rejects out of range", client.post("/api/led", json={"r": 300, "g": 0, "b": 0}).status_code == 422)

    print("\n== telemetry ==")
    time.sleep(1.4)  # poller runs every 0.5s
    t = client.get("/api/telemetry").json()
    check("distance polled", t["distance_cm"] == 37.0, repr(t))
    check("off_ground polled", t["off_ground"] is False, repr(t))
    check("no telemetry error", t["error"] is None, repr(t))
    check("telemetry is fresh", t["age_s"] is not None and t["age_s"] < 2.0, repr(t))

    print("\n== deadman via web ==")
    SENT.clear()
    client.post("/api/drive", json={"direction": "forward"})
    time.sleep(0.9)
    check(
        "deadman stopped the tank",
        any(c.get("N") == 102 and c.get("D1") == 9 for c in SENT),
        repr([c for c in SENT if c.get("N") == 102]),
    )

stop_fake.set()
print()
if FAILURES:
    print(f"FAILED: {len(FAILURES)} -> {FAILURES}")
    sys.exit(1)
print("all checks passed")
