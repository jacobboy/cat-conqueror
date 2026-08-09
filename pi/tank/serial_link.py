"""Owns the USB serial port to the Arduino UNO.

One instance per process, opened once at startup and held for the lifetime of
the program -- opening the port toggles DTR and reboots the UNO, so churning
connections means a ~2 second outage every time.

Responsibilities:
  * find and open the port, and wait out the bootloader
  * stamp the "H" sequence field and serialise compactly
  * rate-limit writes so the UNO's 64-byte serial buffer never overflows
  * run a deadman timer, so a crash or a dropped WiFi packet mid-throttle
    stops the tank instead of driving it into a wall
  * collect replies on a background thread
"""

from __future__ import annotations

import glob
import json
import logging
import threading
import time
from collections import deque
from typing import Iterable

import serial

from . import protocol

log = logging.getLogger(__name__)

BAUD = 9600

# Opening the port asserts DTR, which resets the UNO. It then runs the
# bootloader before the sketch starts. Anything sent during this window is
# silently dropped.
BOOT_DELAY_S = 2.0

# 9600 baud is 960 bytes/sec, and a stamped command runs ~25-30 bytes. 20 Hz
# is therefore about 60% link utilisation -- comfortable, but there is not
# much room above it. Do not raise this without shortening the frames.
DEFAULT_RATE_HZ = 20.0

# If a motion command isn't refreshed within this window, stop the tank. N:3
# and N:102 run *forever* until countermanded, so this is the only thing
# standing between a dropped packet and a wall.
DEFAULT_DEADMAN_S = 0.4

# Candidate ports, in preference order, if none is given explicitly. The
# by-id paths are stable across reboots and don't care whether the board
# enumerates as ttyUSB0 (CH340 clone) or ttyACM0 (genuine ATmega16U2).
PORT_GLOBS = (
    "/dev/serial/by-id/*Arduino*",
    "/dev/serial/by-id/*arduino*",
    "/dev/serial/by-id/*CH340*",
    "/dev/serial/by-id/*usb*",
    "/dev/ttyACM*",
    "/dev/ttyUSB*",
)


class PortNotFound(RuntimeError):
    pass


def find_port() -> str:
    """Return the most likely serial port for the UNO.

    Raises PortNotFound with the candidates it tried, which is usually enough
    to diagnose "did I actually plug it in".
    """
    for pattern in PORT_GLOBS:
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    raise PortNotFound(
        "No Arduino serial port found. Tried: "
        + ", ".join(PORT_GLOBS)
        + ". Check the USB cable and `ls -l /dev/serial/by-id/`."
    )


class SerialLink:
    """Thread-safe owner of the serial port to the UNO."""

    def __init__(
        self,
        port: str | None = None,
        baud: int = BAUD,
        rate_hz: float = DEFAULT_RATE_HZ,
        deadman_s: float | None = DEFAULT_DEADMAN_S,
        boot_delay_s: float = BOOT_DELAY_S,
    ) -> None:
        self.port = port
        self.baud = baud
        self.min_interval = 1.0 / rate_hz if rate_hz else 0.0
        self.deadman_s = deadman_s
        self.boot_delay_s = boot_delay_s

        self._serial: serial.Serial | None = None
        self._lock = threading.RLock()
        self._seq = 0
        self._last_write = 0.0

        # Deadman state. _motion_deadline is None whenever the tank is known
        # to be stopped, which keeps the watchdog from spamming stop frames.
        self._motion_deadline: float | None = None

        self._replies: deque[str] = deque(maxlen=200)
        self._reply_event = threading.Event()

        self._stop_event = threading.Event()
        self._reader: threading.Thread | None = None
        self._watchdog: threading.Thread | None = None

    # --- lifecycle ----------------------------------------------------------

    def open(self) -> "SerialLink":
        if self._serial is not None:
            return self

        port = self.port or find_port()
        log.info("opening %s at %d baud", port, self.baud)
        self._serial = serial.Serial(port, self.baud, timeout=0.1)
        self.port = port

        # Wait out the DTR-triggered reset before saying anything.
        time.sleep(self.boot_delay_s)
        self._serial.reset_input_buffer()

        self._stop_event.clear()
        self._reader = threading.Thread(
            target=self._read_loop, name="serial-reader", daemon=True
        )
        self._reader.start()

        if self.deadman_s:
            self._watchdog = threading.Thread(
                target=self._deadman_loop, name="serial-deadman", daemon=True
            )
            self._watchdog.start()

        return self

    def close(self) -> None:
        """Stop the tank, then release the port."""
        if self._serial is None:
            return
        try:
            self.send(protocol.stop())
            # Let the frame actually leave before we drop the port: ~10 bytes
            # at 9600 baud is ~10ms, so 100ms is comfortable margin.
            time.sleep(0.1)
        except Exception:  # noqa: BLE001 - closing must not raise
            log.exception("failed to send stop during close")

        self._stop_event.set()
        for thread in (self._reader, self._watchdog):
            if thread is not None:
                thread.join(timeout=1.0)

        with self._lock:
            self._serial.close()
            self._serial = None

    def __enter__(self) -> "SerialLink":
        return self.open()

    def __exit__(self, *exc: object) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    # --- sending ------------------------------------------------------------

    def send(self, cmd: protocol.Command) -> str:
        """Send a command dict. Returns the sequence number it was stamped with.

        Blocks briefly if called faster than the configured rate.
        """
        if self._serial is None:
            raise RuntimeError("SerialLink is not open")

        with self._lock:
            # Rate limit inside the lock so concurrent callers queue rather
            # than all firing at once.
            gap = time.monotonic() - self._last_write
            if gap < self.min_interval:
                time.sleep(self.min_interval - gap)

            self._seq += 1
            seq = str(self._seq)

            # "H" must be a string: the parser does `char *temp = doc["H"]`
            # and assigns it straight into an Arduino String
            # (ApplicationFunctionSet_xxx0.cpp:1752). A missing or non-string
            # H hands that assignment a null.
            frame = dict(cmd, H=seq)

            # No whitespace: every byte costs time on a 9600 baud link, and
            # the parser reads bytes until '}' regardless.
            payload = json.dumps(frame, separators=(",", ":")).encode("ascii")

            # Deliberately no flush(). pyserial's flush() is tcdrain(), which
            # blocks until the last bit is on the wire -- ~27ms for a frame
            # this size at 9600 baud. web.py calls send() from the event loop,
            # so that would stall every other request. The kernel buffer will
            # get it out; close() waits before dropping the port.
            self._serial.write(payload)
            self._last_write = time.monotonic()

            self._update_deadman(cmd)

            log.debug("-> %s", payload.decode())
            return seq

    def _update_deadman(self, cmd: protocol.Command) -> None:
        """Arm or disarm the watchdog based on what we just sent."""
        if self.deadman_s is None:
            return
        if protocol.is_motion(cmd):
            self._motion_deadline = time.monotonic() + self.deadman_s
        elif cmd.get("N") in (100, 102, 2, 3, 4):
            # An explicit stop, or a motion command with zero speed.
            self._motion_deadline = None

    def _deadman_loop(self) -> None:
        tick = min(self.deadman_s or 0.1, 0.1)
        while not self._stop_event.wait(tick):
            deadline = self._motion_deadline
            if deadline is not None and time.monotonic() >= deadline:
                log.warning("deadman expired -- stopping tank")
                self._motion_deadline = None
                try:
                    self.send(protocol.rocker(protocol.Rocker.STOP))
                except Exception:  # noqa: BLE001
                    log.exception("deadman stop failed")

    def keepalive(self) -> None:
        """Push the deadman deadline out without re-sending the command.

        Use this when a control input is being held down: the tank is already
        moving and re-sending the same frame 20 times a second is wasted
        bandwidth on a 9600 baud link.
        """
        if self.deadman_s is not None and self._motion_deadline is not None:
            self._motion_deadline = time.monotonic() + self.deadman_s

    # --- receiving ----------------------------------------------------------

    def _read_loop(self) -> None:
        buf = ""
        while not self._stop_event.is_set():
            try:
                chunk = self._serial.read(64).decode("ascii", errors="replace")
            except Exception:  # noqa: BLE001 - port may close under us
                if not self._stop_event.is_set():
                    log.exception("serial read failed")
                return
            if not chunk:
                continue
            buf += chunk
            # Replies are '{...}' with no delimiter between them.
            while "}" in buf:
                frame, _, buf = buf.partition("}")
                _, _, frame = frame.rpartition("{")
                text = frame.strip()
                if text:
                    log.debug("<- {%s}", text)
                    self._replies.append(text)
                    self._reply_event.set()

    def drain(self) -> list[str]:
        """Return and clear everything received so far."""
        items = list(self._replies)
        self._replies.clear()
        self._reply_event.clear()
        return items

    def query(self, cmd: protocol.Command, timeout: float = 1.5) -> str | None:
        """Send a command and wait for its first non-acknowledgement reply.

        Acks (`{<seq>_ok}`) are skipped -- for N:21 and N:23 the interesting
        reply is the bare value that follows.

        Not usable for pacing: N:5 acks at parse time, before the servo has
        moved, and N:106 does not ack at all.
        """
        with self._lock:
            self.drain()
            self.send(cmd)

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for reply in self.drain():
                if not reply.endswith("_ok"):
                    return reply
            self._reply_event.wait(0.05)
            self._reply_event.clear()
        return None

    # --- convenience --------------------------------------------------------

    def stop(self) -> None:
        self.send(protocol.stop())

    def distance_cm(self) -> float | None:
        reply = self.query(protocol.ultrasonic())
        try:
            return float(reply) if reply is not None else None
        except ValueError:
            log.warning("unparseable ultrasonic reply: %r", reply)
            return None

    def is_off_ground(self) -> bool | None:
        reply = self.query(protocol.off_ground())
        if reply is None:
            return None
        return reply.strip().lower() == "true"

    def send_all(self, cmds: Iterable[protocol.Command]) -> None:
        for cmd in cmds:
            self.send(cmd)
