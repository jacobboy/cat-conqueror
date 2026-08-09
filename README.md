# Cat Conqueror

An ELEGOO Conqueror Robot Tank converted into a Raspberry-Pi-driven,
cat-detecting, teleoperated tank with a pan/tilt camera turret.

`PLAN.md` is the design document — architecture, phases, and the reasoning
behind the decisions. This file is how you actually set it up and run it.

---

## Status

| Part | State |
|---|---|
| Raspberry Pi OS Trixie 64-bit on the Pi | working |
| Camera Module 3 Wide over CSI | working |
| Object detection + h264 stream to VLC | working, via source-built `rpicam-apps` |
| Pi → Arduino serial control stack | **written and tested offline; not yet run against the tank** |
| Web control UI (drive + turret) | written, same caveat |
| Arduino firmware patch (usable turret) | not started |
| Auto-track | not started |

Next up: plug the Pi into the UNO and run the bring-up sequence.

---

## Hardware

```
Browser ──WiFi──► Raspberry Pi 4B ──USB-A→USB-B──► Arduino UNO + Conqueror shield V1.1
                       │                                 ├─ TB6612FNG → track motors
                       └─ CM3 Wide on CSI                ├─ D10 pan servo / D11 tilt servo
                          (mounted on the turret)        └─ ultrasonic, IR line sensors,
                                                            MPU6050, WS2812, IR remote
```

Power: USB power bank for the Pi, 2×18650 7.4 V pack for the tank. Keep them
separate — the track motors' transient draw is the classic cause of Pi
undervoltage throttling and SD-card corruption.

### Which shield do I have?

> **Answered: V1.1, so the driver is the TB6612FNG.** The firmware fork to work
> from is `…/02 Main Program/TB6612/ConquerorCar_TB6612_20220323/`. Motor PWM is
> on D5/D6, direction on D7/D8, standby on D3.

This decides which firmware fork to patch, because the two use different pin
assignments (`DeviceDriverSet_xxx0.h:99-111`). Three ways to tell, easiest first:

1. **Board silkscreen.** The shield is printed `ELEGOO Conqueror Car V1.0` or
   `V1.1`:
   - **V1.0 → DRV8835**
   - **V1.1 → TB6612FNG**
   Confirmed against the kit schematics in
   `ELEGOO Conqueror Robot Tank Kit 2022.03.23/04 Related chip information/`
   (`ConquerorCar-Shield-V1.0.pdf` shows `DRV8835` at U1;
   `ConquerorCar-Shield-V1.1(TB6612).pdf` shows `TB6612FNG`).
2. **Chip marking on U1**, the largest chip near the motor screw terminals —
   reads `TB6612FNG` or `DRV8835` directly.
3. **Chip count.** The V1.1/TB6612 board has an extra small 6-pin logic chip
   (`SN74LVC2G14` Schmitt inverter, U3) next to U1 that the V1.0 board does not.

A 2022-dated kit is most likely V1.1/TB6612, but check rather than assume —
flashing the wrong fork drives the wrong pins.

### Pinout

Full pin map, headers, timer allocation and battery-divider maths:
**[`hardware/wiring.md`](hardware/wiring.md)**.

There is no pinout diagram in the kit documentation — that file reconstructs it
from the V1.1 schematic and the firmware header. The pins that matter here:

| Pin | Function |
|---|---|
| D0 / D1 | Hardware serial — **shared with USB** |
| D3 | Motor standby (LOW disables both motors) |
| D5 / D6 | Motor A / B speed (PWM) |
| D7 / D8 | Motor A / B direction |
| D10 / D11 | Pan / tilt servo |
| D12 / D13 | Ultrasonic echo / trigger |
| A3 | Battery voltage divider |
| A4 / A5 | I²C → MPU6050 |

### The UART is shared

The UNO's `Serial` is pins D0/D1, which is the *same* hardware UART as its USB
port. The ESP32 camera module and the Pi cannot both own it. **Unplug the 4-pin
cable between the ESP32 module and the shield** before connecting the Pi.

There is also a slide switch (`S1`, `MSK-12D19`) on the shield sitting in the
D0/RX line between the 4-pin UART header and the Arduino — visible in both
schematics. Flipping it should isolate the header without unplugging anything,
but which physical position is which isn't marked in the schematic, so unplug
the cable if you want certainty.

---

## The Raspberry Pi

Hostname `sandpi.local`, user `paild`.

```bash
ping sandpi.local              # find it
ssh paild@sandpi.local         # log in
sudo poweroff                  # shut down cleanly before pulling power
```

OS is Raspberry Pi OS **Trixie, 64-bit, full desktop image**. Desktop rather
than Lite because Picamera2 is preinstalled on the standard image and
explicitly not on Lite.

---

## Camera

Docs: <https://www.raspberrypi.com/documentation/computers/camera_software.html>

```bash
rpicam-hello                                    # confirm the camera
rpicam-still -o ~/Desktop/image.jpg --width 640 --height 480
rpicam-vid -t 10000 --codec libav --libav-format mp4 -o ~/Desktop/video.mp4
```

### Streaming to a laptop

TCP (VLC: `tcp/h264://192.168.86.94:8000`):

```bash
rpicam-vid -t 0 --inline --listen -o tcp://0.0.0.0:8000
```

UDP (VLC: open network, `udp://@:8000`) — often smoother:

```bash
rpicam-vid -t 0 --inline -o udp://<LAPTOP_IP>:8000
```

### Detection

Built from source to get the TFLite post-processing stage
([build docs](https://www.raspberrypi.com/documentation/computers/camera_software.html#building-rpicam-apps)):

```bash
sudo apt install libtensorflow-lite-dev
sudo apt remove --purge rpicam-apps
sudo apt install -y libcamera-dev libepoxy-dev libjpeg-dev libtiff5-dev libpng-dev libopencv-dev
sudo apt install -y libavcodec-dev libavdevice-dev libavformat-dev libswresample-dev
sudo apt install -y cmake libboost-program-options-dev libdrm-dev libexif-dev
sudo apt install -y meson ninja-build
git clone https://github.com/raspberrypi/rpicam-apps.git
cd ~/rpicam-apps
meson setup build -Denable_libav=enabled -Denable_drm=enabled -Denable_egl=enabled \
  -Denable_qt=enabled -Denable_opencv=disabled -Denable_tflite=enabled -Denable_hailo=disabled \
  && meson compile -C build && sudo meson install -C build
rpicam-still --version
```

> **Only one process can own the camera.** libcamera enforces exclusive access,
> so `rpicam-vid` and any Picamera2 script cannot run at the same time. This
> matters at the auto-track phase — see `PLAN.md` §4 Phase 2.

---

## The control stack

Python code under `pi/` that drives the Arduino over USB serial. Controls only;
video stays in the `rpicam-vid` pipeline above for now.

### Install

On the Pi, in a venv with system site packages so an apt-installed Picamera2
stays visible later:

```bash
python3 -m venv --system-site-packages ~/cc-venv
source ~/cc-venv/bin/activate
cd ~/cat-conqueror/pi
pip install -r requirements.txt
```

Add yourself to `dialout` once, then log out and back in:

```bash
sudo usermod -aG dialout $USER
```

### Wiring

1. Unplug the ESP32 camera module's 4-pin cable from the shield (see above).
2. USB-A → USB-B from the Pi to the UNO.
3. Confirm the Pi sees it:

```bash
ls -l /dev/serial/by-id/
```

### Bring-up

```bash
cd pi
python -m tank.cli --bringup
```

Runs standby → blue LED → ultrasonic → off-ground → centre turret → pan sweep,
least dangerous first. **Nothing in it moves the tracks.**

Expect the turret to be slow and to sag between moves. That's the stock
firmware blocking 500 ms per servo move and then detaching the servo — not a
wiring fault. `PLAN.md` Phase 3 fixes it.

### REPL

```bash
python -m tank.cli
tank> led 0 0 255      # flash blue
tank> center           # turret to 90/90
tank> pan 120
tank> tilt 60
tank> dist             # ultrasonic, cm
tank> ground           # off-ground check
tank> stop             # panic button
tank> help
```

One-shot raw frame:

```bash
python -m tank.cli --once '{"N":100}'
```

### Web UI

```bash
cd pi
uvicorn tank.web:app --host 0.0.0.0 --port 8080
```

Browse to `http://sandpi.local:8080`.

| Key | Action |
|---|---|
| `W` `A` `S` `D` / arrows | drive (diagonals work) |
| `I` `,` | tilt up / down |
| `J` `L` | pan |
| `K` | centre turret |
| `space` | STOP |

**Put the tank on a box so the tracks are off the ground for the first run.**
Forward and backward route through the MPU6050 heading-hold loop, so a
wheels-up test will behave oddly — that's the gyro correcting against a heading
it can't reach, not a fault.

| Env var | Default | Purpose |
|---|---|---|
| `TANK_SERIAL_PORT` | autodetect | pin the serial device explicitly |
| `TANK_BOOT_DELAY` | `2.0` | seconds to wait for the UNO bootloader after opening the port |

### Tests

No hardware needed — both harnesses drive a pseudo-terminal standing in for the
UNO:

```bash
cd pi
python tests/test_serial_link.py
python tests/test_web.py
```

They cover frame encoding, the two incompatible direction encodings, angle
clamping, reply framing, the deadman timer and the rate limiter.

---

## Protocol reference

Every command is a JSON frame on the UNO's UART at 9600 8N1. Builders live in
`pi/tank/protocol.py`.

| Frame | Effect |
|---|---|
| `{"N":100}` | Clear all modes → standby. Panic button. |
| `{"N":102,"D1":1..9}` | Rocker drive: 1=fwd 2=back 3=left 4=right 5=L-fwd 6=L-back 7=R-fwd 8=R-back 9=stop. Full throttle only. |
| `{"N":3,"D1":1..4,"D2":0..255}` | Direction + speed, runs until changed. 1=left 2=right 3=fwd 4=back. |
| `{"N":2,…,"T":ms}` | Same, but self-stops after `T` ms. |
| `{"N":5,"D1":1\|2,"D2":angle}` | Absolute servo angle. 1=pan (D10), 2=tilt (D11). |
| `{"N":106,"D1":1..5}` | Jog turret ±10°: 1=up 2=down 3=pan+ 4=pan−. **5 centres both axes.** |
| `{"N":7,"D1":0,"D2":r,"D3":g,"D4":b,"T":ms}` | LED for `ms`. |
| `{"N":21,"D1":2}` | Ultrasonic distance → `{value}` |
| `{"N":23}` | Off-ground check → `{true}`/`{false}` |

### Things that will bite you

- **`N:102` and `N:3` encode directions differently.** Under `N:102`, 3 means
  left; under `N:3`, 3 means forward. `protocol.py` keeps them as two separate
  enums for exactly this reason.
- **`N:5` does not apply the 30–110° tilt clamp** that `N:106` does, so it will
  happily drive the tilt servo into its mechanical stop. Clamped Pi-side.
- **Acks don't mean "ready".** `N:5` acks at parse time, *before* the servo
  moves; `N:106` doesn't ack at all. Pace on a timer, never on replies.
- **`"H"` must be a string** — the parser assigns it straight into an Arduino
  `String`.
- **Opening the serial port resets the UNO** (~2 s). Open once at start, hold it.
- **Neither low-voltage nor off-ground detection stops the motors in teleop.**
  `VoltageDetectionStatus` drives the LED and nothing else — it has seven
  references in the whole firmware, five of them cosmetic. Off-ground gating
  exists only in the autonomous modes (`_Tracking:549`, `_Obstacle:635`,
  `_Follow:719`, `_Standby:845`); `Rocker_mode` and `CMD_CarControl` never
  check it. Both are still polled and shown in the UI as useful state, but
  neither will cause a phantom stop.
- **A flashing red LED means low battery**, not a fault: pack voltage below
  7.00 V (`ApplicationFunctionSet_xxx0.h:76`) for ~2.5 s. Expect it whenever
  the UNO is USB-powered with the battery pack off — A3 measures `Vin`, and USB
  doesn't feed `Vin`. The motors also can't turn in that state, since the
  TB6612's `VM` supply comes from `Vin`. Handy for bench testing.
- **`N:3`/`N:102` run forever** until countermanded. The deadman timer in
  `serial_link.py` stops the tank after 400 ms of silence.
- **Only three of the six `N:7` `D1` selectors do anything.** The shield has a
  single WS2812 and the driver early-returns above that index. Use `D1:0`.

---

## Repo layout

```
cat-conqueror/
├── README.md                     ← this file
├── PLAN.md                       ← design doc, phases, rationale
├── ELEGOO Conqueror Robot Tank Kit 2022.03.23/   ← vendor docs, schematics, stock firmware
├── hardware/
│   └── wiring.md                 ← full shield pinout, timers, power
└── pi/
    ├── requirements.txt
    ├── tank/
    │   ├── protocol.py           ← typed command builders
    │   ├── serial_link.py        ← port owner, deadman timer, framing
    │   ├── cli.py                ← REPL + --bringup
    │   └── web.py                ← FastAPI control endpoints + telemetry
    ├── static/index.html         ← control UI
    └── tests/                    ← pty-based, no hardware needed
```

---

## Useful references

- [Communication protocol for Conqueror](ELEGOO%20Conqueror%20Robot%20Tank%20Kit%202022.03.23/04%20Related%20chip%20information/Communication%20protocol%20for%20Conqueror.pdf) — vendor protocol doc
- Shield schematics — same folder, `ConquerorCar-Shield-V1.0.pdf` / `V1.1(TB6612).pdf`
- Stock firmware — `…/02 Main Program/{TB6612,DRV8835}/`
- [Raspberry Pi camera software docs](https://www.raspberrypi.com/documentation/computers/camera_software.html)
