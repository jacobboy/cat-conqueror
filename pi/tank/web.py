"""FastAPI control surface for the tank.

    uvicorn tank.web:app --host 0.0.0.0 --port 8080

Controls only -- video stays where it already works, in VLC against the
rpicam-vid TCP stream. See PLAN.md for why the two can't trivially merge yet.

All sensor polling happens on one background thread. Control endpoints only
ever write to the serial port, never read from it: replies are undelimited and
uncorrelated, so a second reader would race the poller for the value it's
waiting on.
"""

from __future__ import annotations

import contextlib
import logging
import os
import threading
import time
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import protocol
from .serial_link import BOOT_DELAY_S, SerialLink

log = logging.getLogger(__name__)

STATIC_DIR = Path(__file__).resolve().parent.parent / "static"
TELEMETRY_INTERVAL_S = 0.5

DRIVE_KEYS = {
    "forward": protocol.Rocker.FORWARD,
    "backward": protocol.Rocker.BACKWARD,
    "left": protocol.Rocker.LEFT,
    "right": protocol.Rocker.RIGHT,
    "left_forward": protocol.Rocker.LEFT_FORWARD,
    "right_forward": protocol.Rocker.RIGHT_FORWARD,
    "left_backward": protocol.Rocker.LEFT_BACKWARD,
    "right_backward": protocol.Rocker.RIGHT_BACKWARD,
    "stop": protocol.Rocker.STOP,
}

JOG_KEYS = {
    "up": protocol.Jog.TILT_UP,
    "down": protocol.Jog.TILT_DOWN,
    "inc": protocol.Jog.PAN_INC,
    "dec": protocol.Jog.PAN_DEC,
    "center": protocol.Jog.CENTER,
}

AXIS_KEYS = {"pan": protocol.Axis.PAN, "tilt": protocol.Axis.TILT}


class Telemetry:
    """Latest sensor readings, refreshed by a background thread."""

    def __init__(self) -> None:
        self.distance_cm: float | None = None
        self.off_ground: bool | None = None
        self.updated_at: float = 0.0
        self.error: str | None = None

    def as_dict(self) -> dict:
        return {
            "distance_cm": self.distance_cm,
            "off_ground": self.off_ground,
            "age_s": round(time.monotonic() - self.updated_at, 2)
            if self.updated_at
            else None,
            "error": self.error,
        }


telemetry = Telemetry()
link: SerialLink | None = None
_poller_stop = threading.Event()


def _poll_telemetry(active_link: SerialLink) -> None:
    while not _poller_stop.wait(TELEMETRY_INTERVAL_S):
        try:
            telemetry.distance_cm = active_link.distance_cm()
            telemetry.off_ground = active_link.is_off_ground()
            telemetry.updated_at = time.monotonic()
            telemetry.error = None
        except Exception as exc:  # noqa: BLE001 - poller must not die
            telemetry.error = str(exc)
            log.exception("telemetry poll failed")


@contextlib.asynccontextmanager
async def lifespan(app: FastAPI):
    global link
    # TANK_SERIAL_PORT pins the device explicitly; unset means autodetect,
    # which is what you want on the Pi. TANK_BOOT_DELAY exists so tests can
    # skip the 2s wait for a bootloader that isn't there.
    link = SerialLink(
        port=os.environ.get("TANK_SERIAL_PORT") or None,
        boot_delay_s=float(os.environ.get("TANK_BOOT_DELAY", BOOT_DELAY_S)),
    ).open()
    log.info("serial link up on %s", link.port)

    poller = threading.Thread(
        target=_poll_telemetry, args=(link,), name="telemetry", daemon=True
    )
    poller.start()
    try:
        yield
    finally:
        _poller_stop.set()
        poller.join(timeout=2.0)
        link.close()
        link = None


app = FastAPI(title="Cat Conqueror", lifespan=lifespan)


def require_link() -> SerialLink:
    if link is None or not link.is_open:
        raise HTTPException(status_code=503, detail="serial link is not open")
    return link


class DriveRequest(BaseModel):
    direction: str


class JogRequest(BaseModel):
    jog: str


class ServoRequest(BaseModel):
    axis: str
    angle: int


class LedRequest(BaseModel):
    r: int = Field(ge=0, le=255)
    g: int = Field(ge=0, le=255)
    b: int = Field(ge=0, le=255)
    ms: int = Field(default=1000, ge=0, le=60000)


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


@app.post("/api/stop")
async def api_stop() -> dict:
    require_link().stop()
    return {"ok": True}


@app.post("/api/drive")
async def api_drive(req: DriveRequest) -> dict:
    direction = DRIVE_KEYS.get(req.direction)
    if direction is None:
        raise HTTPException(400, f"unknown direction {req.direction!r}")
    require_link().send(protocol.rocker(direction))
    return {"ok": True}


@app.post("/api/keepalive")
async def api_keepalive() -> dict:
    """Push the deadman out while a control is held down.

    Cheaper than re-sending the drive frame at 20Hz -- at 9600 baud the
    bandwidth actually matters.
    """
    require_link().keepalive()
    return {"ok": True}


@app.post("/api/turret")
async def api_turret(req: JogRequest) -> dict:
    jog = JOG_KEYS.get(req.jog)
    if jog is None:
        raise HTTPException(400, f"unknown jog {req.jog!r}")
    require_link().send(protocol.turret_jog(jog))
    return {"ok": True}


@app.post("/api/servo")
async def api_servo(req: ServoRequest) -> dict:
    axis = AXIS_KEYS.get(req.axis)
    if axis is None:
        raise HTTPException(400, f"unknown axis {req.axis!r}")
    angle = protocol.clamp_angle(axis, req.angle)
    require_link().send(protocol.servo(axis, angle))
    return {"ok": True, "angle": angle}


@app.post("/api/led")
async def api_led(req: LedRequest) -> dict:
    require_link().send(protocol.leds(req.r, req.g, req.b, req.ms))
    return {"ok": True}


@app.get("/api/telemetry")
async def api_telemetry() -> dict:
    return telemetry.as_dict()


if STATIC_DIR.is_dir():
    app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")
