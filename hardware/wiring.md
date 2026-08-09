# Shield pinout — Conqueror Car V1.1 (TB6612FNG)

There is **no pinout diagram in the kit documentation.** "Implementation
principle of Conqueror Car.pdf" is a software block diagram, and the user
manual is assembly photos plus a printable line-following track. This table is
reconstructed from the two authoritative sources:

- `…/04 Related chip information/ConquerorCar-Shield-V1.1(TB6612).pdf` — schematic
- `…/02 Main Program/TB6612/ConquerorCar_TB6612_20220323/DeviceDriverSet_xxx0.h` — firmware pin defines

**This is the V1.1/TB6612 board.** The V1.0/DRV8835 board differs: motor STBY on
D8, `AIN_1` on D9 (which collides with the IR receiver — one reason Elegoo
revised it).

---

## Arduino pins

| Pin | Firmware name | Function | Header |
|---|---|---|---|
| D0 | — | Hardware serial **RX** | P8 (UART), via switch `S1` |
| D1 | — | Hardware serial **TX** | P8 (UART) |
| D2 | `PIN_Key` | On-board pushbutton `S2`, 10 kΩ pull-up | — |
| D3 | `PIN_Motor_STBY` | TB6612 standby — **LOW disables both motors** | — |
| D4 | `PIN_RBGLED` | WS2812 data (`D3` on schematic) | — |
| D5 | `PIN_Motor_PWMA` | Motor A speed (PWM) | — |
| D6 | `PIN_Motor_PWMB` | Motor B speed (PWM) | — |
| D7 | `PIN_Motor_AIN_1` | Motor A direction | — |
| D8 | `PIN_Motor_BIN_1` | Motor B direction | — |
| D9 | `RECV_PIN` | IR receiver | P2 |
| D10 | `PIN_Servo_z` | **Pan servo** | P10 |
| D11 | `PIN_Servo_y` | **Tilt servo** | P1 |
| D12 | `ECHO_PIN` | Ultrasonic echo | P9 |
| D13 | `TRIG_PIN` | Ultrasonic trigger | P9 |
| A0 | `PIN_ITR20001xxxR` | Line sensor — right | P7 |
| A1 | `PIN_ITR20001xxxM` | Line sensor — middle | P7 |
| A2 | `PIN_ITR20001xxxL` | Line sensor — left | P7 |
| A3 | `PIN_Voltage` | Battery voltage divider | — |
| A4 | — | I²C SDA → MPU6050 | — |
| A5 | — | I²C SCL → MPU6050 | — |

> The header has a commented-out block assigning A0→left and A2→right, directly
> above the live block that assigns them the other way round
> (`DeviceDriverSet_xxx0.h:65-71`). If line-following ever steers backwards,
> that's why. Doesn't affect this project.

## Headers

| Header | Pins | Carries |
|---|---|---|
| `P10` | 3 | GND, +5 V, D10 — pan servo |
| `P1` | 3 | GND, +5 V, D11 — tilt servo |
| `P9` | 4 | D13, D12, +5 V, GND — ultrasonic |
| `P7` | 5 | GND, +5 V, A2, A1, A0 — line tracking |
| `P8` | 4 | GND, D1/TX, D0/RX, +5 V — **UART / ESP32 camera** |
| `P2` | 3 | D9, +5 V, GND — IR receiver |
| `POWER_IN` | 2 | Vin, GND — via `D1` SS534 Schottky |
| `P3`–`P6` | — | Arduino UNO passthrough |

## Two different things are called "PWM" here

Worth separating, because the difference is the root of the turret sag.

**Motor speed (D5, D6) is true PWM.** The pin switches between 0 V and 5 V at
~980 Hz (D5/D6 sit on Timer0, which runs a faster prescaler than the ~490 Hz of
the other PWM pins). The *duty cycle* — fraction of time high — sets average
power; the motor's inductance and the tank's inertia do the averaging.
`analogWrite(PIN_Motor_PWMA, 0..255)` is the throttle. Efficient because the
TB6612's transistors are always fully on or fully off, never dissipating heat
in between.

**Servo control (D10, D11) is not power modulation at all.** The servo expects
a pulse every ~20 ms, and the *width* of that pulse is a position command.
Duty cycle is always ~3–12% and means nothing. From
`DeviceDriverSet_xxx0.cpp:332`:

```c
myservo.attach(PIN_Servo_z, 500, 2400); //500: 0 degree  2400: 180 degree
```

So 500 µs → 0°, 1500 µs → 90°, 2400 µs → 180°.

Two consequences:

1. **The servo is re-reading its command 50×/second, not remembering it.** Stop
   the pulse train and it stops holding position — which is exactly why the
   stock firmware's `detach()` lets the tilt axis sag under gravity.
2. **Hardware PWM is the wrong tool for this**, which is why the Servo library
   bit-bangs edges from a timer ISR instead. See below.

## Timer allocation

The ATmega328P has three hardware timer/counters. Each has two output-compare
units wired in silicon to fixed pins — that's why an Uno has exactly six PWM
pins, and why only one library can own a given timer's configuration:

| Timer | Width | Pins (`OCnA`/`OCnB`) | Owner here |
|---|---|---|---|
| Timer0 | 8-bit | D6 / D5 | Arduino core (`millis`/`delay`) + motor PWM |
| Timer1 | 16-bit | D9 / D10 | Servo library |
| Timer2 | 8-bit | D11 / D3 | IRremote |

**Nothing collides**, which is what makes Patch A (both servos permanently
attached) safe:

- Timer1 disables `analogWrite` on D9/D10 — but D9 is the IR receiver *input*
  and D10 is a servo anyway.
- Timer2 disables `analogWrite` on D3/D11 — but D3 is `digitalWrite`-only
  (motor standby) and D11 is servo-driven.
- The **Servo library doesn't use a pin's native PWM at all**. It bit-bangs
  pulses from Timer1's compare ISR onto arbitrary pins, which is how it drives
  12 servos from one timer — and why D11 can be a servo despite D11's hardware
  PWM belonging to Timer2. Timer1 is the one it wants because a 1000–2000 µs
  pulse needs ~1 µs resolution, which 8 bits can't express.

So the `detach()` in the stock servo driver is **not** there to free a timer.
It's there because the code reuses a single `Servo` object across both pins,
plus holding current and WS2812 interrupt jitter. See `PLAN.md` Phase 3.

Caveat, not a conflict: IRremote's Timer2 ISR fires every ~50 µs to sample the
IR pin and can slightly delay Servo's ISR — minor jitter. FastLED is worse, as
it disables interrupts outright while writing the WS2812.

### Sources

- [ATmega328P datasheet](https://www.microchip.com/en-us/product/atmega328p),
  Microchip **DS40002061** — chapters *8-bit Timer/Counter0 with PWM*,
  *16-bit Timer/Counter1*, *8-bit Timer/Counter2 with PWM and Asynchronous
  Operation*. ([PDF mirror](https://cdn.sparkfun.com/assets/a/0/2/f/8/ATmega328_Datasheet_opt.pdf))
- Pin→timer map: [`variants/standard/pins_arduino.h`](https://github.com/arduino/ArduinoCore-avr/blob/master/variants/standard/pins_arduino.h),
  `digital_pin_to_timer_PGM`.
- Servo on Timer1: [`Servo/src/avr/ServoTimers.h`](https://github.com/arduino-libraries/Servo/blob/master/src/avr/ServoTimers.h)
  — ATmega328 hits the `#else // everything else` branch, `#define _useTimer1`.
- IRremote on Timer2: **the bundled copy**, `addLibrary/IRremote.zip` →
  `IRremote/boarddefs.h:195`, under the `// ATmega48, ATmega88, ATmega168,
  ATmega328` branch. Verified by unzipping rather than assumed — IRremote v3+
  changed this.

## Battery telemetry

A3 reads a divider off `Vin`: `R1` 10 kΩ top, `R4` 1.5 kΩ bottom, so
`A3 = Vin × 1.5/11.5 ≈ Vin × 0.130`.

The firmware's conversion (`DeviceDriverSet_xxx0.cpp`,
`DeviceDriverSet_Voltage_getAnalogue`):

```c
float Voltage = (analogRead(PIN_Voltage) * 0.0375);
Voltage = Voltage + (Voltage * 0.08);   // 8% compensation
```

The commented-out exact form is `(analogRead * 5.00 / 1024) * 7.67`, where
`7.667 = (10 + 1.5) / 1.5`. The live version scales by 0.0375 and then adds 8%,
presumably to compensate the SS534 forward drop.

Expect roughly: 8.4 V (2S full) → ADC ≈ 224; 7.4 V nominal → ≈ 198; 6.0 V
(cutoff) → ≈ 160.

This is what Phase 6 battery telemetry reads.

**Below 7.00 V the shield's WS2812 blinks red.** The threshold is
`ApplicationFunctionSet_xxx0.h:76`; the firmware requires 250 consecutive
sub-threshold samples at 10 ms intervals (~2.5 s) before latching
(`ApplicationFunctionSet_xxx0.cpp:318-329`).

Expect the red blink whenever the UNO is USB-powered with the battery pack off
— **A3 measures `Vin`, and USB does not feed `Vin`**, so it reads ~0 V. In that
state the motors also cannot turn, because the TB6612's `VM1`/`VM2` supply
comes from `Vin` too. Useful for bench testing: the full drive path can be
exercised with no possibility of movement.

The flag is cosmetic — `VoltageDetectionStatus` is referenced seven times in
the firmware, five of them to drive the LED. It gates no motion.

## The shared UART

D0/D1 are the *same* hardware serial as the UNO's USB port. The ESP32 camera
module and the Pi cannot both own it — unplug the 4-pin cable from `P8` before
connecting the Pi.

There is a slide switch `S1` (`MSK-12D19`) in the D0/RX line between `P8` and
the Arduino, present on both board revisions. It should isolate the header
without unplugging anything, but the schematic doesn't mark which physical
position is which — unplug the cable if you want certainty.

## Power

| Rail | Source | Feeds |
|---|---|---|
| Vin | 2×18650 7.4 V pack via SS534 | TB6612 motor supply (`VM1`/`VM2`), UNO barrel |
| +5 V | UNO regulator | servos, WS2812, MPU6050, ultrasonic, line sensors, TB6612 logic |

The Pi runs from its **own USB power bank** — do not share the tank pack. Track
motors draw hard transient current, and the resulting rail sag is the classic
cause of Pi undervoltage throttling and SD-card corruption.

Keeping both servos energised (Patch A) adds a continuous load to that +5 V
rail that the stock firmware avoided. If resets appear when driving and panning
at once, this is the first thing to suspect.
