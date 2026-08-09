"""Exercise SerialLink against a pty standing in for the UNO."""

import json
import os
import pathlib
import pty
import re
import signal
import sys
import termios
import time
import tty

# Frames carry no newlines, so the pty must be raw -- in canonical mode the
# slave side would never see a read complete.
def make_pty():
    master, slave = pty.openpty()
    for fd in (master, slave):
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return master, slave


def bail(signum, frame):
    print("\n!! TIMED OUT -- test hung", flush=True)
    os._exit(3)


signal.signal(signal.SIGALRM, bail)
signal.alarm(60)

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from tank import protocol
from tank.serial_link import SerialLink

FAILURES = []


def check(name, cond, detail=""):
    print(
        f"  {'PASS' if cond else 'FAIL'}  {name}{'  -- ' + detail if detail else ''}",
        flush=True,
    )
    if not cond:
        FAILURES.append(name)


def read_frames(master_fd, timeout=0.5):
    """Drain whatever the link has written to the pty."""
    os.set_blocking(master_fd, False)
    deadline = time.time() + timeout
    buf = b""
    while time.time() < deadline:
        try:
            buf += os.read(master_fd, 4096)
        except BlockingIOError:
            time.sleep(0.01)
    return re.findall(r"\{[^}]*\}", buf.decode("ascii", "replace"))


print("\n== protocol builders ==")
check("N:102 stop", protocol.rocker(protocol.Rocker.STOP) == {"N": 102, "D1": 9})
check("N:100 panic", protocol.stop() == {"N": 100})
check(
    "N:3 forward is D1=3 (not 1)",
    protocol.drive(protocol.Drive.FORWARD, 150) == {"N": 3, "D1": 3, "D2": 150},
)
check(
    "N:102 forward is D1=1 (different encoding)",
    protocol.rocker(protocol.Rocker.FORWARD)["D1"] == 1,
)
check(
    "LED blue is D2=0 D3=0 D4=255",
    protocol.leds(0, 0, 255, 1000)
    == {"N": 7, "D1": 0, "D2": 0, "D3": 0, "D4": 255, "T": 1000},
)
check("tilt clamps low to 30", protocol.servo(protocol.Axis.TILT, 0)["D2"] == 30)
check("tilt clamps high to 110", protocol.servo(protocol.Axis.TILT, 179)["D2"] == 110)
check("pan allows 0..180", protocol.servo(protocol.Axis.PAN, 180)["D2"] == 180)
check("speed clamps to 255", protocol.drive(protocol.Drive.FORWARD, 999)["D2"] == 255)

print("\n== is_motion (deadman arming) ==")
check("N:102 forward is motion", protocol.is_motion(protocol.rocker(protocol.Rocker.FORWARD)))
check("N:102 stop is not motion", not protocol.is_motion(protocol.rocker(protocol.Rocker.STOP)))
check("N:3 speed 0 is not motion", not protocol.is_motion(protocol.drive(protocol.Drive.FORWARD, 0)))
check("N:5 servo is not motion", not protocol.is_motion(protocol.servo(protocol.Axis.PAN, 90)))
check("N:100 is not motion", not protocol.is_motion(protocol.stop()))

print("\n== serial link over pty ==")
master, slave = make_pty()
link = SerialLink(port=os.ttyname(slave), boot_delay_s=0, deadman_s=0.3).open()

link.send(protocol.leds(0, 0, 255, 1000))
frames = read_frames(master)
check("frame reaches the wire", len(frames) == 1, repr(frames))
sent = json.loads(frames[0]) if frames else {}
check("H is stamped as a string", isinstance(sent.get("H"), str), repr(sent.get("H")))
check("no whitespace in frame", " " not in frames[0], repr(frames[0]))
# sequence increments
link.send(protocol.stop())
f2 = read_frames(master)
check("sequence increments", json.loads(f2[0])["H"] == str(int(sent["H"]) + 1))

# The frame that repeats at 20Hz is the drive frame, and it has to fit the
# link: 9600 baud is 960 bytes/sec, and the rate limiter allows one frame per
# 50ms, so anything over ~48 bytes cannot physically keep up.
link.send(protocol.rocker(protocol.Rocker.FORWARD))
drive_frame = read_frames(master)[0]
budget = int(960 * link.min_interval)
check(
    "repeated drive frame fits the baud budget",
    len(drive_frame) <= budget,
    f"{len(drive_frame)} bytes vs {budget} byte budget",
)
link.send(protocol.rocker(protocol.Rocker.STOP))
read_frames(master, 0.1)

print("\n== reply parsing ==")
os.write(master, b"{12_ok}{34.5}")
time.sleep(0.3)
replies = link.drain()
check("both replies framed", replies == ["12_ok", "34.5"], repr(replies))

print("\n== query skips acks ==")
def responder():
    time.sleep(0.15)
    os.write(master, b"{99_ok}{42}")

import threading
threading.Thread(target=responder, daemon=True).start()
distance = link.distance_cm()
check("distance parsed past the ack", distance == 42.0, repr(distance))
read_frames(master, 0.1)

print("\n== deadman ==")
link.send(protocol.rocker(protocol.Rocker.FORWARD))
read_frames(master, 0.1)
time.sleep(0.6)
frames = read_frames(master, 0.2)
stops = [f for f in frames if json.loads(f).get("D1") == 9]
check("deadman fired a stop", len(stops) >= 1, repr(frames))
check("deadman does not spam", len(stops) == 1, f"{len(stops)} stops")

print("\n== keepalive defers the deadman ==")
link.send(protocol.rocker(protocol.Rocker.FORWARD))
read_frames(master, 0.05)
for _ in range(4):
    time.sleep(0.12)
    link.keepalive()
frames = read_frames(master, 0.05)
check("no stop while keepalive runs", frames == [], repr(frames))
time.sleep(0.5)
frames = read_frames(master, 0.2)
check("stop once keepalive ceases", any(json.loads(f).get("D1") == 9 for f in frames), repr(frames))

print("\n== rate limiting ==")
start = time.monotonic()
for _ in range(5):
    link.send(protocol.stop())
elapsed = time.monotonic() - start
check("5 sends take >= 4 intervals", elapsed >= 4 * link.min_interval * 0.9, f"{elapsed:.3f}s")
read_frames(master, 0.1)

link.close()
os.close(master)

print()
if FAILURES:
    print(f"FAILED: {len(FAILURES)} -> {FAILURES}")
    sys.exit(1)
print("all checks passed")
