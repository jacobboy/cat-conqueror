"""Command builders for the stock ELEGOO Conqueror firmware.

Every command is a JSON object sent to the UNO's hardware UART at 9600 8N1.
Builders here return the command *body* only -- SerialLink stamps the "H"
sequence field at send time.

Line references are into the vendor firmware at:
    ELEGOO Conqueror Robot Tank Kit 2022.03.23/02 Manual & Main Code & APP/
    02 Main Program/TB6612/ConquerorCar_TB6612_20220323/
"""

from enum import IntEnum

Command = dict


class Rocker(IntEnum):
    """Directions for N:102 (ApplicationFunctionSet_xxx0.cpp:1926).

    Full throttle only -- the handler ignores any speed field and runs the
    motors at 255 (ApplicationFunctionSet_xxx0.cpp:537).
    """

    FORWARD = 1
    BACKWARD = 2
    LEFT = 3
    RIGHT = 4
    LEFT_FORWARD = 5
    LEFT_BACKWARD = 6
    RIGHT_FORWARD = 7
    RIGHT_BACKWARD = 8
    STOP = 9


class Drive(IntEnum):
    """Directions for N:2 and N:3 (CMD_CarControl, ApplicationFunctionSet_xxx0.cpp:1077).

    NOTE: this is a *different* encoding from Rocker. Here 3 means forward;
    under N:102, 3 means left. Mixing them up drives the tank sideways into
    something. Keep the two enums separate and never pass one where the other
    is expected.
    """

    LEFT = 1
    RIGHT = 2
    FORWARD = 3
    BACKWARD = 4


class Axis(IntEnum):
    """Servo selector for N:5. Pins from DeviceDriverSet_xxx0.h:154-155."""

    PAN = 1  # servo_z, D10
    TILT = 2  # servo_y, D11


class Jog(IntEnum):
    """Turret nudges for N:106 (ApplicationFunctionSet_Servo, :771).

    Each nudge is +/-10 degrees. TILT_UP/TILT_DOWN follow the vendor protocol
    doc; the underlying arithmetic is y_angle -= 10 for 1 and += 10 for 2, so
    if the axis moves the wrong way on the bench, the labels are what's wrong,
    not the firmware.

    PAN_INC/PAN_DEC are named after the angle rather than a physical direction
    because which way the turret actually swings depends on how the servo horn
    was installed. Confirm on the bench before wiring these to arrow keys.
    """

    TILT_UP = 1
    TILT_DOWN = 2
    PAN_INC = 3  # z_angle += 10
    PAN_DEC = 4  # z_angle -= 10
    CENTER = 5  # both axes to 90; costs 2x500ms on stock firmware


# Mechanical limits. The firmware only applies these on the N:106 path
# (ApplicationFunctionSet_xxx0.cpp:789-817). DeviceDriverSet_Servo_controls,
# which is what N:5 reaches, clamps to 0-180 only -- so N:5 will happily drive
# the tilt servo into its mechanical stop. We clamp on this side instead.
PAN_MIN, PAN_MAX = 0, 180
TILT_MIN, TILT_MAX = 30, 110

SPEED_MIN, SPEED_MAX = 0, 255

# Command numbers that put the tracks in motion. SerialLink uses this to decide
# when to arm the deadman timer.
MOTION_COMMANDS = frozenset({2, 3, 4, 102})


def _clamp(value: int, low: int, high: int) -> int:
    return max(low, min(high, int(value)))


def clamp_angle(axis: Axis, angle: int) -> int:
    """Clamp an angle to the mechanical range of the given axis."""
    if axis == Axis.PAN:
        return _clamp(angle, PAN_MIN, PAN_MAX)
    return _clamp(angle, TILT_MIN, TILT_MAX)


# --- motion -----------------------------------------------------------------


def stop() -> Command:
    """N:100 -- clear all modes, return to standby. The panic button.

    Prefer this over rocker(STOP): it also cancels any active follow /
    obstacle / tracking mode, not just the current motion.
    """
    return {"N": 100}


def rocker(direction: Rocker) -> Command:
    """N:102 -- eight directions at full throttle, or stop. Runs until changed."""
    return {"N": 102, "D1": int(direction)}


def drive(direction: Drive, speed: int) -> Command:
    """N:3 -- direction plus speed. Runs forever until countermanded.

    Forward and backward route through the MPU6050 heading-hold loop, so this
    is not a pure open-loop motor command.
    """
    return {"N": 3, "D1": int(direction), "D2": _clamp(speed, SPEED_MIN, SPEED_MAX)}


def drive_timed(direction: Drive, speed: int, ms: int) -> Command:
    """N:2 -- same as drive() but the firmware stops itself after `ms`.

    Safer than drive() for anything scripted: a crash on this side cannot
    leave the tank running.
    """
    return {
        "N": 2,
        "D1": int(direction),
        "D2": _clamp(speed, SPEED_MIN, SPEED_MAX),
        "T": int(ms),
    }


def motor_speeds(left: int, right: int) -> Command:
    """N:4 -- independent left/right speeds.

    FORWARD ONLY. The handler hardcodes direction_just for both motors
    (ApplicationFunctionSet_xxx0.cpp:1275), so this cannot reverse a track or
    spin the tank in place. Included for completeness; Patch B in PLAN.md adds
    a real differential-drive command to replace it.
    """
    return {
        "N": 4,
        "D1": _clamp(left, SPEED_MIN, SPEED_MAX),
        "D2": _clamp(right, SPEED_MIN, SPEED_MAX),
    }


# --- turret -----------------------------------------------------------------


def servo(axis: Axis, angle: int) -> Command:
    """N:5 -- absolute servo angle, clamped to the axis's mechanical range.

    On stock firmware this blocks the UNO for 500ms and then detaches the
    servo (DeviceDriverSet_xxx0.cpp:390-420). During that half second the
    Arduino is not reading serial, so drive commands sent in the window are
    lost. ~2 updates/sec is the ceiling until Patch A.
    """
    return {"N": 5, "D1": int(axis), "D2": clamp_angle(axis, angle)}


def turret_jog(jog: Jog) -> Command:
    """N:106 -- nudge the turret 10 degrees, or centre it with Jog.CENTER.

    Note this command sends no acknowledgement at all -- the reply is
    commented out at ApplicationFunctionSet_xxx0.cpp:1920-1922.
    """
    return {"N": 106, "D1": int(jog)}


# --- lights -----------------------------------------------------------------

# The shield has a single WS2812 (NUM_LEDS = 1, DeviceDriverSet_xxx0.h:29) and
# DeviceDriverSet_RBGLED_Color early-returns when the index exceeds it. Of the
# six selectors CMD_Lighting accepts (:365), only 0, 3 and 4 reach the LED at
# all. 0 is the "all" path and the one to use.
LED_ALL = 0


def leds(r: int, g: int, b: int, ms: int = 1000) -> Command:
    """N:7 -- set the LED for `ms` milliseconds, then release it.

    D2/D3/D4 are R/G/B respectively (ApplicationFunctionSet_xxx0.cpp:1811-1813).
    """
    return {
        "N": 7,
        "D1": LED_ALL,
        "D2": _clamp(r, 0, 255),
        "D3": _clamp(g, 0, 255),
        "D4": _clamp(b, 0, 255),
        "T": int(ms),
    }


def leds_hold(r: int, g: int, b: int) -> Command:
    """N:8 -- set the LED until something else changes it."""
    return {
        "N": 8,
        "D1": LED_ALL,
        "D2": _clamp(r, 0, 255),
        "D3": _clamp(g, 0, 255),
        "D4": _clamp(b, 0, 255),
    }


# --- sensors ----------------------------------------------------------------


def ultrasonic() -> Command:
    """N:21 D1:2 -- distance in cm. Replies with a bare {value}."""
    return {"N": 21, "D1": 2}


def off_ground() -> Command:
    """N:23 -- off-ground check. Replies {true} or {false}.

    Worth polling: off-ground detection can kill the motors on its own, and
    without this visible a phantom stop looks like a broken link.
    """
    return {"N": 23}


def is_motion(cmd: Command) -> bool:
    """True if `cmd` can start the tracks moving (used to arm the deadman)."""
    n = cmd.get("N")
    if n not in MOTION_COMMANDS:
        return False
    if n == 102:
        return cmd.get("D1") != int(Rocker.STOP)
    if n in (2, 3):
        return cmd.get("D2", 0) > 0
    if n == 4:
        return cmd.get("D1", 0) > 0 or cmd.get("D2", 0) > 0
    return True
