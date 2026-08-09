"""Interactive shell for poking the tank over serial.

    python -m tank.cli                     # REPL
    python -m tank.cli --bringup           # run the safe bring-up sequence
    python -m tank.cli --once '{"N":100}'  # send one raw frame and exit

The bring-up sequence is ordered least-dangerous first: lights, then read-only
sensors, then the turret. Nothing in it moves the tracks.
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
import time

from . import protocol
from .serial_link import PortNotFound, SerialLink

HELP = """\
commands:
  stop                     N:100, clear all modes (panic button)
  center                   centre the turret (both axes to 90)
  pan <0-180>              absolute pan angle
  tilt <30-110>            absolute tilt angle
  jog up|down|inc|dec      nudge the turret 10 degrees
  led <r> <g> <b> [ms]     flash the shield LED, default 1000ms
  dist                     ultrasonic distance in cm
  ground                   off-ground check
  drive f|b|l|r <speed> [ms]
                           N:2 if ms given (self-stopping), else N:3
  rocker <1-9>             raw N:102 direction
  raw <json>               send a literal frame
  bringup                  run the bring-up sequence
  help / quit
"""

JOGS = {
    "up": protocol.Jog.TILT_UP,
    "down": protocol.Jog.TILT_DOWN,
    "inc": protocol.Jog.PAN_INC,
    "dec": protocol.Jog.PAN_DEC,
}

DRIVE_DIRS = {
    "f": protocol.Drive.FORWARD,
    "b": protocol.Drive.BACKWARD,
    "l": protocol.Drive.LEFT,
    "r": protocol.Drive.RIGHT,
}


def bringup(link: SerialLink) -> bool:
    """Run the bring-up sequence from the plan. Returns True if all stages passed.

    Stages are ordered so that each one only runs after the cheaper, safer
    thing before it has already worked. Nothing here moves the tracks.
    """
    ok = True

    print("1. standby (N:100) ... ", end="", flush=True)
    link.stop()
    print("sent")

    print("2. blue LED for 1s ... ", end="", flush=True)
    link.send(protocol.leds(0, 0, 255, 1000))
    time.sleep(1.2)
    print("sent -- did the LED flash blue?")

    print("3. ultrasonic ... ", end="", flush=True)
    distance = link.distance_cm()
    if distance is None:
        print("NO REPLY")
        ok = False
    else:
        print(f"{distance:.0f} cm")

    print("4. off-ground ... ", end="", flush=True)
    grounded = link.is_off_ground()
    if grounded is None:
        print("NO REPLY")
        ok = False
    else:
        print("off ground" if grounded else "on ground")

    print("5. centre turret ... ", end="", flush=True)
    link.send(protocol.turret_jog(protocol.Jog.CENTER))
    time.sleep(1.2)  # two blocking 500ms moves on stock firmware
    print("sent")

    print("6. pan sweep 60 -> 120 ... ", end="", flush=True)
    for angle in (60, 120, 90):
        link.send(protocol.servo(protocol.Axis.PAN, angle))
        time.sleep(0.6)  # stock firmware blocks 500ms per move
    print("done")

    print()
    print("PASS -- link is good" if ok else "PARTIAL -- some replies missing")
    if ok:
        print("Expect the turret to be slow and to sag. That is the stock")
        print("firmware, not your wiring. PLAN.md Patch A fixes it.")
    return ok


def handle(link: SerialLink, line: str) -> bool:
    """Execute one REPL line. Returns False to quit."""
    parts = line.split()
    if not parts:
        return True
    cmd, args = parts[0].lower(), parts[1:]

    try:
        if cmd in ("quit", "exit", "q"):
            return False
        elif cmd in ("help", "?"):
            print(HELP, end="")
        elif cmd in ("stop", "s"):
            link.stop()
        elif cmd in ("center", "centre", "c"):
            link.send(protocol.turret_jog(protocol.Jog.CENTER))
        elif cmd == "pan":
            link.send(protocol.servo(protocol.Axis.PAN, int(args[0])))
        elif cmd == "tilt":
            link.send(protocol.servo(protocol.Axis.TILT, int(args[0])))
        elif cmd == "jog":
            link.send(protocol.turret_jog(JOGS[args[0].lower()]))
        elif cmd == "led":
            r, g, b = (int(a) for a in args[:3])
            ms = int(args[3]) if len(args) > 3 else 1000
            link.send(protocol.leds(r, g, b, ms))
        elif cmd == "dist":
            print(link.distance_cm())
        elif cmd == "ground":
            print(link.is_off_ground())
        elif cmd == "drive":
            direction = DRIVE_DIRS[args[0].lower()]
            speed = int(args[1])
            if len(args) > 2:
                link.send(protocol.drive_timed(direction, speed, int(args[2])))
            else:
                link.send(protocol.drive(direction, speed))
        elif cmd == "rocker":
            link.send(protocol.rocker(protocol.Rocker(int(args[0]))))
        elif cmd == "raw":
            link.send(json.loads(line.split(maxsplit=1)[1]))
        elif cmd == "bringup":
            bringup(link)
        else:
            print(f"unknown command: {cmd!r} (try 'help')")
            return True
    except (IndexError, KeyError, ValueError) as exc:
        print(f"bad arguments: {exc}")
        return True

    for reply in link.drain():
        print(f"  <- {{{reply}}}")
    return True


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial device (default: autodetect)")
    parser.add_argument("--once", metavar="JSON", help="send one frame and exit")
    parser.add_argument("--bringup", action="store_true", help="run bring-up sequence")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s %(name)s: %(message)s",
    )

    try:
        link = SerialLink(port=args.port).open()
    except PortNotFound as exc:
        print(exc, file=sys.stderr)
        return 1

    print(f"connected to {link.port}")

    try:
        if args.once:
            link.send(json.loads(args.once))
            time.sleep(0.3)
            for reply in link.drain():
                print(f"  <- {{{reply}}}")
            return 0

        if args.bringup:
            return 0 if bringup(link) else 2

        print("type 'help' for commands, 'quit' to exit")
        while True:
            try:
                line = input("tank> ")
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not handle(link, line):
                break
        return 0
    finally:
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
