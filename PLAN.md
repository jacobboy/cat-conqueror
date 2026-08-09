# Cat Conqueror — Build Plan

Convert an ELEGOO Conqueror Robot Tank into a Raspberry-Pi-driven, cat-detecting,
teleoperated tank with a pan/tilt camera turret.

---

## 1. What the stock tank actually is

Read from the kit sources in `ELEGOO Conqueror Robot Tank Kit 2022.03.23/`.

```
Phone (EleRobot app)
   │  WiFi (ESP32 is a soft-AP, 192.168.4.1)
   │    :80  → MJPEG camera web server (OV2640)
   │    :100 → raw TCP socket for control commands
   ▼
ESP32-WROVER camera module          ← plugs into the shield via a 4-pin cable
   │  UART 9600 8N1  (ESP32 Serial2: RXD2=GPIO33, TXD2=GPIO4)
   ▼
Arduino UNO + Conqueror shield (TB6612 or DRV8835)
   └─ motors, 2× servo turret, ultrasonic, IR line sensors, MPU6050, WS2812 LEDs, IR remote
```

The ESP32 is a **dumb bridge**: it strips whitespace, waits for `{`…`}`, and forwards the
frame verbatim to the UNO on `Serial2`. Everything the app can do is expressible as a JSON
frame on the UNO's hardware UART at 9600 baud.

Key source refs:
- `…/02 Main Program/TB6612/ConquerorCar_TB6612_20220323/ApplicationFunctionSet_xxx0.cpp:1710` — the whole serial protocol parser
- `…/04 Code of Carmer (ESP32)/…/ESP32_CameraServer_AP_20220120.ino:20` — the WiFi↔UART bridge
- `…/04 Related chip information/Communication protocol for Conqueror.pdf` — protocol reference

### The command set we care about

| Frame | Effect | Notes |
|---|---|---|
| `{"N":102,"D1":1..9}` | Rocker drive: 1=fwd 2=back 3=left 4=right 5=L-fwd 6=L-back 7=R-fwd 8=R-back 9=stop | **Ignores `D2` speed** — hardcoded to 255 (`ApplicationFunctionSet_xxx0.cpp:537`) |
| `{"N":3,"D1":1..4,"D2":0..255}` | Direction + speed, runs until changed | 1=left 2=right 3=fwd 4=back |
| `{"N":2,…,"T":ms}` | Same, but auto-stops after `T` ms | Good deadman primitive |
| `{"N":4,"D1":L,"D2":R}` | Left/right speeds | **Forward only** — direction is hardcoded `direction_just` (line 1275). Cannot reverse or spin. |
| `{"N":5,"D1":1\|2,"D2":angle}` | Absolute servo angle. 1 = pan (D10), 2 = tilt (D11) | **Blocks 500 ms then detaches the servo** |
| `{"N":106,"D1":1..4}` | Jog turret: 1=up 2=down 3=left 4=right, ±10° | Tilt clamped 30–110°, pan 0–180°. Same 500 ms block. |
| `{"N":100}` | Clear all modes → standby (all-stop) | Our panic button |
| `{"N":21,"D1":2}` | Ultrasonic distance | Returns `{value}` |
| `{"N":23}` | Off-ground check | Returns `{true}`/`{false}` |
| `{"N":7\|8,…}` | RGB LED control | Cosmetic / status indicator |

Replies come back on the same UART as `{…_ok}` / `{ok}` / `{value}`.

### Stock-firmware gotchas that shape the design

1. **`delay_xxx(500)` + `detach()` on every servo move** (`DeviceDriverSet_xxx0.cpp:390`).
   Each turret command stalls the whole Arduino loop for half a second and then lets the
   servo go limp. Max ~2 turret updates/sec, and the turret sags under gravity between
   commands. This is the single biggest blocker to smooth camera tracking.
2. **No true differential drive.** `N:4` can't reverse a wheel; `N:102` can't set speed.
   You get either "8 directions at full throttle" or "4 directions with speed."
3. **2-second watchdog** (`wdt_enable(WDTO_2S)` in the `.ino`). Any blocking code >2 s reboots
   the UNO.
4. **Forward/backward run through an MPU6050 heading-hold loop**
   (`ApplicationFunctionSet_ConquerorCarLinearMotionControl`). Straight-line driving is
   gyro-corrected — nice, but it means "forward" isn't a pure open-loop motor command.
5. **Neither off-ground nor low-voltage detection stops the motors in teleop.** Checked
   directly: `VoltageDetectionStatus` has seven references firmware-wide — two to set it,
   five to drive the LED — so low voltage is a warning light and nothing more. Off-ground
   gating is real but lives only in the autonomous modes
   (`ApplicationFunctionSet_Tracking:549`, `_Obstacle:635`, `_Follow:719`, `_Standby:845`);
   `Rocker_mode` and `CMD_CarControl` contain zero references to it. Still worth surfacing
   both in the UI as state, but they will not cause phantom stops on our paths.
6. **Only one master can own the UNO's UART.** The USB port and pins D0/D1 are the *same*
   hardware serial. The ESP32 must come off the bus.

---

## 2. Camera decision: use the Pi Camera Module 3 Wide. Retire the ESP32 camera.

**Use the CM3 Wide.** Reasons, in order of weight:

1. **The ESP32 camera can't feed the Pi cheaply.** It's a self-contained WiFi soft-AP that
   serves MJPEG at `192.168.4.1`. To consume it the Pi would have to *join the ESP32's AP* —
   and the Pi 4 has one WiFi radio, so it would drop off your home network (you'd need
   Ethernet or a second USB WiFi dongle just to stay reachable). Then every frame costs a
   WiFi hop + JPEG decode on the CPU before inference. That's latency and CPU you need for
   the detector.
2. **CSI gives zero-copy dual streams.** Picamera2 can hand you a 320×320 `lores` stream for
   the detector *and* a 1280×720 `main` stream for the operator video simultaneously, both
   straight out of the ISP with no decode cost. That's exactly the shape of this workload.
3. **Sensor quality.** IMX708 (4608×2592, autofocus, real HDR/AGC) vs. the OV2640, which is a
   2 MP fixed-focus sensor that struggles indoors — which is where cats are.
4. **102° horizontal FoV** on the Wide is a genuine advantage for a camera 10 cm off the
   floor trying to keep a moving cat in frame.
5. **We have to unplug the ESP32 anyway** — it owns the UART we need (gotcha #6). Keeping it
   for video while the Pi drives the tank isn't possible without adding a second serial port.

The ESP32 module isn't wasted: keep it as a spare, or reflash it later as a standalone
second-angle camera / a wireless UART bridge if you ever want the Pi off-board.

**Mechanical consequence:** the OV2640 is physically part of the ESP32 module, which is what
currently bolts to the pan/tilt bracket. Removing it leaves the turret bare, so you need a
printed CM3 mount that matches the bracket's hole pattern. You have a Bambu printer; the kit
ships reference STLs in `…/02 Manual & Main Code & APP/05 3D Model/` to measure against.

---

## 3. Target architecture

```
                    ┌─────────────────────── Tank chassis ───────────────────────┐
                    │                                                             │
 Browser ──WiFi──►  │  Raspberry Pi 4B (Trixie 64-bit)                            │
 (phone/laptop)     │   ├─ Picamera2 ──┬─ main  1280×720 → JPEG → MJPEG/WebRTC    │
   video +          │   │              └─ lores  320×320 → LiteRT SSD-MobileNet   │
   controls         │   ├─ FastAPI web UI (WASD + turret + auto-track toggle)     │
                    │   ├─ tracker: bbox error → P-controller → servo angles      │
                    │   └─ serial driver ──USB-A→USB-B──┐                          │
                    │                                    ▼                          │
                    │        Arduino UNO + shield (patched firmware, 9600 8N1)     │
                    │            ├─ TB6612 → track motors                          │
                    │            ├─ D10 pan servo / D11 tilt servo                 │
                    │            └─ (later) D-pin → MOSFET → water pump + gearbox  │
                    │                                                              │
                    │  Power: USB power bank (Pi)  ‖  2×18650 7.4V (tank)          │
                    └──────────────────────────────────────────────────────────────┘
                                        CM3 Wide on CSI ribbon, mounted on turret
```

### Why USB for the Pi↔UNO link

Plain USB-A→USB-B cable into the UNO's own USB port. The CH340 appears as `/dev/ttyUSB0`
(or `/dev/ttyACM0`), 9600 8N1 — byte-identical to what the ESP32 was doing.

The alternative — Pi GPIO UART into the shield's 4-pin camera header — needs a level shifter,
because the UNO's TX is 5 V and the Pi's RX is *not* 5 V tolerant. (Pi TX→UNO RX happens to
work unshifted; the other direction will damage the Pi.) Not worth it. Use USB.

One quirk: opening the serial port toggles DTR and **resets the UNO** (~2 s boot). Open the
port once at service start and hold it. If that becomes annoying, cut the `RESET-EN` trace or
put a 10 µF cap between RESET and GND.

### Why a separate battery for the Pi

Do **not** run the Pi off the tank's 7.4 V pack in phase 1. The track motors draw hard,
transient current; the resulting sag on a shared rail is the classic cause of Pi undervoltage
throttling and SD-card corruption. A cheap 10000 mAh USB power bank that can hold 5 V @ 3 A,
velcroed to the top plate, isolates the two domains completely and gets you running today.

If you later want a single battery: a 5 V/5 A buck converter (something in the class of a
Pololu D24V50F5 — not an MP1584 breakout, those brown out) off the pack, with a big bulk
capacitor on the input. Treat that as an optimization, not a starting point.

---

## 4. Phases

### Phase 0 — Bench bring-up (no tank movement)

- [ ] Reflash the SD card with **Raspberry Pi OS Trixie, 64-bit, full desktop image**. The
      PiShop kit ships a 32-bit image; 64-bit is meaningfully faster for inference and is what
      current wheels target. Trixie (Debian 13, kernel 6.12 LTS) has been the stable release
      since 2025-10-01 and supports the Pi 4
      ([announcement](https://www.raspberrypi.com/news/trixie-the-new-version-of-raspberry-pi-os/)).
      **Desktop, not Lite** — Picamera2 is preinstalled on the standard image and explicitly
      *not* on Lite ([Picamera2 README](https://github.com/raspberrypi/picamera2)); the desktop
      also gives `rpicam-hello` a real preview window during bring-up.
      Set hostname / user / WiFi and **enable SSH** in Imager's customisation pane at flash
      time, so the Pi is reachable on first boot without a monitor.
- [ ] Attach heatsinks. Sustained inference will pin a core — plan on adding a small 5 V fan;
      the HighPi case in the kit has no active cooling.
- [ ] `rpicam-hello --list-cameras`, then `rpicam-hello -t 5000` to confirm the CM3 Wide.
      The included Standard–Standard 15-pin ribbon plugs straight into the Pi 4, no adapter.
- [ ] Picamera2 comes from `apt` (`python3-picamera2`), already present on the desktop image —
      do **not** pip-install it, the apt build is version-matched to `libcamera`. Everything
      else goes in a venv created with `--system-site-packages` so Picamera2 resolves:
      `pip install ai-edge-litert fastapi uvicorn pyserial numpy`.
      Trixie enforces PEP 668, so the venv is mandatory, not optional.
- [ ] Unplug the ESP32 camera module from the shield. Cable up USB Pi→UNO.
- [ ] Verify the link: `cd pi && python -m tank.cli --bringup`. Runs lights → sensors → turret,
      least dangerous first, without moving a track.
      The LED frame is `{"N":7,"D1":0,"D2":0,"D3":0,"D4":255,"T":1000}` for blue —
      **D2/D3/D4 are R/G/B** (`ApplicationFunctionSet_xxx0.cpp:1811-1813`), and `D1` must be `0`:
      the shield has a single WS2812 (`NUM_LEDS 1`) and `DeviceDriverSet_RBGLED_Color`
      early-returns for selectors above it, so of the six `D1` values `CMD_Lighting` accepts,
      only 0, 3 and 4 reach the LED at all.

**Exit criterion:** Pi sees the camera; Pi can make the tank's LEDs blink over USB serial.

**Status:** Trixie 64-bit installed, CM3 Wide confirmed, detection running (see Phase 2 note).
Serial link code is written and tested offline; hardware verification pending.

### Phase 1 — Teleop with stock firmware

Deliberately done on **unmodified firmware**, before the Phase 3 patch. Proving the link on
stock means that when we do flash, any new breakage is unambiguously the flash rather than
the wiring, the port, or the protocol.

- [x] `pi/tank/protocol.py`: typed command builders. Encodes two firmware traps —
      **`N:102` and `N:3` use different direction encodings** (under `N:102`, 3 is left;
      under `N:3`, 3 is forward — `ApplicationFunctionSet_xxx0.cpp:1077`), and **`N:5`
      does not apply the 30–110° tilt clamp** that `N:106` does, so it will drive the tilt
      servo into its stop unless clamped on this side.
- [x] `pi/tank/serial_link.py`: owns the port, reader thread, ~20 Hz rate limit, and a
      **deadman timer** — if no command in 400 ms, emit `{"N":102,"D1":9}`. `N:3`/`N:102` run
      *forever* until told otherwise, so a dropped WiFi packet mid-throttle means a tank into
      a wall. Notes: `"H"` must be sent as a **string** (`:1752` assigns it into an Arduino
      `String`); no `flush()` on write, because pyserial's `flush()` is `tcdrain()` and blocks
      ~27 ms per frame at 9600 baud.
- [x] `pi/tank/cli.py`: REPL plus `--bringup`, the ordered hardware bring-up sequence.
- [x] `pi/tank/web.py` + `pi/static/index.html`: FastAPI single-page UI. WASD → `N:102`,
      IJKL → `N:106`, STOP → `N:100`. Holding a key sends one frame then pings a keepalive
      endpoint rather than re-sending at 20 Hz — at 9600 baud the bandwidth matters.
- [x] Poll `N:21 D1:2` (ultrasonic) and `N:23` (off-ground) at ~2 Hz on a single background
      thread, shown in the UI so phantom-stop cases are visible. All sensor reads happen on
      that one thread: replies are undelimited and uncorrelated, so a second reader would race
      it for the value it's waiting on.
- [x] `pi/tests/`: pty-based harnesses covering encoding, clamping, reply framing, deadman
      and rate limiting. No hardware required.
- [ ] **Verify against the real tank.** Everything above is tested only against a simulated
      UNO.

**Exit criterion:** drive the tank around the house from a browser. Turret works but is slow
and floppy — that's expected, and Phase 3 fixes it.

### Phase 2 — Video + cat detection

> **Status: done differently.** Video and detection are working via a source-built
> `rpicam-apps` (`meson setup build -Denable_tflite=enabled`), streaming h264 over TCP to VLC,
> with the `object_detect_tf` post-processing stage drawing boxes in C++. That gets a human a
> picture with boxes on it, which is what Phase 2's exit criterion asked for.
>
> **It does not satisfy Phase 4.** The bounding boxes live inside the `rpicam-vid` process and
> are never exported — the Raspberry Pi docs describe no JSON/stdout/socket output for
> detection results. Auto-track needs those boxes as numbers, in the same process as the
> serial link.
>
> And the obvious workaround is unavailable: **libcamera permits exactly one process per
> camera** ([picamera2#587](https://github.com/raspberrypi/picamera2/issues/587)), so
> `rpicam-vid` and a Picamera2 tracker cannot both hold the CM3. Whichever process owns the
> camera must do everything needed from it.
>
> Decision, to be executed at the start of Phase 4: **move the vision path to Picamera2 +
> `ai-edge-litert`** as originally specced below. The alternative — keeping `rpicam-apps` and
> writing a custom C++ post-processing stage to publish detections over a socket — means
> maintaining a fork of an upstream Raspberry Pi project to move four numbers between two
> processes, *and* still leaves video un-embeddable in the browser. Inference speed is a wash;
> both call the same TFLite kernels.
>
> The `rpicam-apps` build isn't wasted: it proved sensor, model and thermals, and it stays
> usable standalone — just not concurrently with a Python camera process.

- [ ] Picamera2 configured with two streams: `main` 1280×720 (RGB888) and `lores` 320×320.
      **On a Pi 4 the `lores` stream must be YUV420** — RGB `lores` is Pi 5 and later only
      ([Picamera2 manual](https://datasheets.raspberrypi.com/camera/picamera2-manual.pdf)).
      So either convert YUV420→RGB before the model, or feed the Y plane as grayscale, or
      request a second small RGB size on `main`. Decide this before writing `detector.py`.
- [ ] Detector: **SSD-MobileNet-V2 COCO, 320×320, INT8 quantized**, via **`ai-edge-litert`**
      with `num_threads=4`. **Not `tflite-runtime`** — that package's last release is 2.14.0
      (Oct 2023) and its wheels stop at cp311, so it cannot install on Trixie's Python 3.13.
      LiteRT is the renamed successor ([repo](https://github.com/google-ai-edge/litert)) and
      does ship `cp313 manylinux_2_27_aarch64`. Same interpreter API, same `.tflite` file —
      the only change is the import:
      `from ai_edge_litert.interpreter import Interpreter`.
      COCO includes `cat` (id 17 in the 90-class label map / index 16 in the 80-class list).
      Expect roughly **8–15 FPS** on a Pi 4 at 320×320 — measure it rather than trusting any
      published figure, since it swings with thermals and thread count.
- [ ] Run inference in its own thread against `lores`; the video path never blocks on it.
      Draw the most recent boxes onto `main` frames as they stream (detection at 10 FPS over
      video at 25 FPS looks fine).
- [ ] Serve MJPEG at `/stream.mjpg` (multipart) and overlay class + confidence.
- [ ] Add a confidence floor (~0.5) and a small temporal filter — require a cat in N of the
      last M frames before declaring "CAT" — so a shoe doesn't trigger the turret.

**Exit criterion:** live video in the browser with a box around the cat and a visible FPS
counter.

### Phase 3 — Firmware patch for a usable turret

This is where the build stops feeling like a toy. Two small edits to the Elegoo sketch,
reflashed over the same USB cable (Arduino IDE, boards: `Arduino Uno`).

Fork **`…/02 Main Program/TB6612/ConquerorCar_TB6612_20220323/`** — the shield is V1.1, so
TB6612FNG. Libraries: the sketch folder has its own `addLibrary/`, and a fuller set lives in
`…/03 Tutoial & Code/01 ConquerorCar_Preparation/addLibrary/` (FastLED, IRremote, NewPing,
pitches, I2Cdev). Install those as zips before compiling.

**Patch A — non-blocking servos.** In `DeviceDriverSet_Servo_controls`, delete the
`delay_xxx(500)` calls and the trailing `myservo.detach()`, and keep both servos attached from
`Init`. Note the stock code reuses a *single* `Servo` object for both pins via
attach/write/detach; you want two persistent `Servo` objects instead (`myservo_z`, `myservo_y`).
This turns turret updates from 2 Hz into 50 Hz and stops the tilt axis sagging.

**Patch B — real differential drive.** Add a case to the parser (`ApplicationFunctionSet_xxx0.cpp:1756`)
for a new command, e.g. `{"N":50,"D1":<-255..255>,"D2":<-255..255>}`, that maps sign→direction
and magnitude→PWM straight into `DeviceDriverSet_Motor_control`. Sidesteps both the
"forward-only `N:4`" and "full-throttle-only `N:102`" limitations, and gives the auto-track
mode proportional turning.

Keep the existing command numbers untouched so the Elegoo app still works as a fallback.

**Exit criterion:** turret pans smoothly under continuous commands; tank can pivot slowly.

### Phase 4 — Auto-track

- [ ] Pick the highest-confidence `cat` box; compute normalized error from frame center.
- [ ] P (or PI) controller: `pan += Kp_x * err_x`, `tilt -= Kp_y * err_y`, clamped to the
      mechanical limits the firmware already enforces (tilt 30–110°, pan 0–180°). Add a
      deadband of ~5% so the turret doesn't hunt.
- [ ] Search behavior on loss-of-target: hold last position for ~2 s, then slow pan sweep.
- [ ] Optional "pursue" mode: when pan is off-center beyond a threshold, rotate the *chassis*
      to re-center and let the turret return toward neutral. Gate it behind an explicit UI
      toggle and the ultrasonic reading (stop under ~30 cm).

**Exit criterion:** turret keeps a walking cat in frame hands-free.

### Phase 5 — Water spray kit (out of the original ask; sketching it because you own the parts)

Kit contents ([spec](https://eshop.microware.cz/en/p/bambu-lab-electric-water-spray-kit-01)):
Water Sprayer Gearbox Module S06, 18650 7.4 V 2200 mAh pack, USB charger board (PH2.0),
water pump, 150 mm Y-type PH2.0 adapter. **No tubing** — buy 3×5 mm silicone, 2 m. No nozzle
(3D printed). Draws 7.4 V @ ~1 A (gearbox) + ~0.5 A (pump).

- [ ] Run the spray kit on its **own** included 7.4 V pack — do not tap the tank's pack.
- [ ] Switch the gearbox from a Pi GPIO through a **logic-level N-channel MOSFET** (low-side)
      rated well above 1.5 A, with a **flyback diode across the motor** — it's an inductive
      load and will otherwise put spikes onto your ground. A prebuilt "MOSFET trigger switch
      module" is the low-effort option. Common ground between Pi and the spray pack.
- [ ] Alternatively drive it from a spare UNO digital pin and add an `{"N":51,"D1":0|1}`
      command — keeps all actuator timing on the microcontroller, which is the safer place
      for "fire" logic.
- [ ] Hard limits in software: max 300 ms burst, minimum 3 s between bursts, absolute
      disable switch in the UI, and no firing at all unless a cat is detected *and* the
      operator has armed it.
- [ ] **Mount the reservoir and nozzle low and forward, downstream of all electronics.** The
      Pi, the UNO, and both battery packs must be above and behind any wet path. Add a splash
      shield. This is the highest-risk part of the build for hardware damage.
- [ ] Worth knowing: spraying is a fairly blunt aversive and often just teaches a cat to avoid
      *you* rather than the couch. A loud-ish sound cue or the LEDs may do the same job with
      less collateral. Your call — the mechanism is the same either way.

### Phase 6 — Make it live

- [ ] `systemd` unit, `Restart=always`, starts on boot.
- [ ] Battery telemetry: the shield already measures pack voltage on A3 — expose it as a
      command and show it in the UI before you flatten a pack mid-run.
- [ ] Optional: swap MJPEG for WebRTC. The **Pi 4 has a hardware H.264 encoder** (the Pi 5
      does not), so `libcamera` → H.264 → MediaMTX/go2rtc gets you sub-200 ms glass-to-glass
      at a fraction of the bandwidth.
- [ ] Optional: log detections + snapshots to disk for a "cat activity" timeline.

---

## 5. Repo layout

`✓` exists, everything else is still proposed.

```
cat-conqueror/
├── PLAN.md                       ← this file                              ✓
├── ELEGOO Conqueror Robot Tank Kit 2022.03.23/   ← vendor docs (unchanged) ✓
├── firmware/
│   └── ConquerorCar_CatConqueror/                ← forked sketch + Phase 3 patches
├── pi/                                                                     ✓
│   ├── README.md                 ← install, bring-up, gotchas             ✓
│   ├── requirements.txt                                                    ✓
│   ├── tank/
│   │   ├── protocol.py           ← typed command builders                 ✓
│   │   ├── serial_link.py        ← port owner, deadman timer, framing     ✓
│   │   ├── cli.py                ← REPL + --bringup sequence              ✓
│   │   ├── web.py                ← FastAPI control endpoints + telemetry  ✓
│   │   ├── camera.py             ← Picamera2 dual-stream setup
│   │   ├── detector.py           ← LiteRT SSD-MobileNet, cat filter, smoothing
│   │   └── tracker.py            ← bbox error → servo/chassis control
│   ├── tests/                    ← pty-based, no hardware needed          ✓
│   ├── static/index.html         ← control UI                             ✓
│   ├── models/                   ← .tflite + labelmap
│   └── catconqueror.service
└── hardware/                                                               ✓
    ├── wiring.md                 ← pinout, headers, timers, power budget  ✓
    └── mounts/                   ← CM3 turret mount, Pi tray, battery tray (STEP/3MF)
```

---

## 6. Shopping list

**Needed for phases 0–4:**
- USB power bank, 10000 mAh, sustained 5 V/3 A output + short USB-C cable
- USB-A → USB-B cable, ~30 cm (Pi → UNO)
- Small 5 V fan for the Pi (or an actively-cooled case)
- Velcro / M2.5 standoffs / zip ties

**Likely needed:**
- Longer 15-pin CSI ribbon (300–500 mm) — the included 200 mm cable may not survive the
  pan/tilt flex cycle; leave a generous service loop either way
- Filament for the CM3 turret mount + Pi tray

**Phase 5:**
- 3×5 mm silicone tubing, 2 m
- Logic-level MOSFET module (≥3 A) + flyback diode

**Deliberately not recommended:** a Coral USB Accelerator. It would give you 30+ FPS, but
`pycoral` support on current 64-bit Trixie/Python 3.13 is unmaintained and painful. The Pi 4
CPU at ~10 FPS is plenty for tracking an animal that moves at cat speed. (The Hailo-8L route
is Pi 5 + M.2 HAT only.)

---

## 7. Open questions

1. ~~**Which motor driver is on your shield — TB6612 or DRV8835?**~~ **Resolved: TB6612FNG.**
   The shield silkscreen reads `ELEGOO Conqueror Car V1.1`, and the kit schematics map
   V1.0 → DRV8835, V1.1 → TB6612FNG
   (`04 Related chip information/ConquerorCar-Shield-V1.1(TB6612).pdf`, U1). Phase 3 forks
   `…/02 Main Program/TB6612/ConquerorCar_TB6612_20220323/` — which is also the tree every
   line reference in this document was taken from, so they all apply as written.
2. **Where does the Pi physically sit?** Pi 4 + case + power bank is a real load on the top
   plate. May want a printed two-level tray.
3. **Auto-pursuit or turret-only tracking?** Turret-only is much safer indoors and is the
   right default; chassis pursuit is a nice Phase 4 stretch goal.
