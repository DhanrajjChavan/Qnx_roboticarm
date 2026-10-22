# 01 — Hardware

Values come from `#define`s at the top of `src/servotest.c`. If they differ, the code is right.

## Computer
- Raspberry Pi 4 Model B running QNX 8.0 (hostname `qnxpi`). Connected to the Windows PC by a direct
  Ethernet cable (link-local address `169.254.251.3`).

## Servo driver — PCA9685
- I2C bus `/dev/i2c1`, address `0x40`, 50 Hz, pulse 500–2500 µs maps to 0–180°.
- Channels:

| Channel | Joint | Notes |
|---|---|---|
| 0 | Shoulder left | main shoulder angle (the shoulder has TWO servos) |
| 1 | Shoulder right | mirrored: `SHOULDER_SUM - angle` where `SHOULDER_SUM = 2 × SHOULDER_HOME = 120` |
| 2 | Elbow | one servo |
| 3 | Wrist 1 | |
| 4 | Wrist 2 | |
| 5 | Gripper | |

## Joint limits (DO NOT CHANGE without the owner's explicit OK)
| Joint | Min | Max | Home / start |
|---|---|---|---|
| Shoulder (left servo of the pair, ch 0) | max(120−180, 10) = **10** | min(120−10, 180) = **110** | 60 |
| Elbow (ch 2) | 10 | 180 | 90 |
| Wrist 1 | 10 | 180 | 80 |
| Wrist 2 | 10 | 180 | 60 |
| Gripper | 10 | 120 | 63 |

The shoulder range is derived so that the mirrored right servo (`120 − angle`) also stays within 10–180.

**Naming fixed on 2026-10-23:** until then the code called the 2-servo joint "elbow" and the 1-servo joint "shoulder". The owner confirmed the real arm is the other way round, so the names were swapped. Every limit, home and speed stayed with its physical motor; saved files are converted on load (ARMSTATE1 -> ARMSTATE2, ARM1 -> ARM2: columns 0 and 1 swapped).

## Speeds (full speed at speed level 10; level N scales by N/10; default level 5)
Shoulder 90°/s, Elbow 90°/s (both unchanged by the rename), Wrist 1 150°/s, Wrist 2 180°/s, Gripper 150°/s, Base 400 steps/s
(start 70 steps/s, accel 800 steps/s²). Servo accel 0.25 s, decel 0.15 s.

## Base stepper (driver: **A4988**, no feedback)
- Driver pins (BCM numbering): **DIR = GPIO17** (header pin 11), **STEP = GPIO27** (header pin 13).
- Driven by memory-mapped GPIO (`0xFE200000`), 10 us step pulses (A4988 needs >= 1 us), timed by a SCHED_FIFO 50 thread.
- DIR low = left. **There is no limit switch, encoder or pot feedback:** the base is controlled by the program only and
  its position is a step count (kept in `arm_state.txt`). The ADS1115 pot feedback was removed from the code (2026-10-15).

### A4988 wiring
| A4988 pin | Connect to |
|---|---|
| VMOT, GND (power side) | motor supply 8-35 V (12 V typical); put a >= 47-100 uF capacitor across VMOT-GND, close to the board |
| 2B, 2A, 1A, 1B | the two motor coils (one coil on 1A/1B, the other on 2A/2B; swap one coil's wires to reverse direction) |
| VDD, GND (logic side) | Pi 3.3 V (header pin 1) and a Pi GND pin (e.g. pin 9). The two GNDs must be common (Pi GND + supply GND) |
| STEP | Pi GPIO27, header pin 13 |
| DIR | Pi GPIO17, header pin 11 |
| RESET and SLEEP | **tie together** (a jumper between them) or the driver stays off |
| ENABLE (EN) | leave unconnected (enabled) or tie to GND; the program does not drive it |
| MS1, MS2, MS3 | set microstepping with jumpers/wires; value is NOT detected by the program (see below) |

- Set the current limit with the trimmer: `Imax = Vref / (8 x Rsense)` (Rsense 0.068 ohm on most newer boards,
  0.05 ohm on older ones -> Vref = Imax x 0.544 or x 0.4). Set Imax to the motor's rated current or less.
- Never connect or disconnect the motor while the supply is on.
- The step rate is 70-400 steps/s (`BASE_*` constants). How far the base turns per step depends on the microstep setting
  (MS1-MS3) and the motor (usually 200 steps/rev x microsteps); recordings store raw step counts, so do not change the
  microstep setting between recording and playback.
- Without feedback the base position can drift if the motor skips steps (current too low, speed too high, obstruction).
  After manually turning the base, the saved step count is wrong; consider a homing procedure (not implemented).

## Emergency-stop button (software e-stop, code added 2026-10-23, button not wired yet)
- One **normally-open** push button between **GPIO22 (header pin 15)** and **3.3 V (header pin 17)** — never 5 V.
  Put a 330 ohm - 1 kohm resistor in series. servotest sets GPIO22 as input with the internal **pull-down** at start,
  so pressed = HIGH.
- The e-stop task (SCHED_FIFO 60, the highest) reads the pin every 1 ms, 20 ms debounce, then latches the stop
  (details in 11-priority-roadmap.md item 2), then moves the arm slowly to the home pose (second press = freeze).
  It does NOT cut motor power.
- A normally-open button cannot detect a broken wire: press it after wiring and check that the screen shows E-STOP.

## TFT display (optional, currently NOT working — stays white)
- Board: red "2.8 TFT SPI 240x320 V1.2" module, ILI9341, driven in landscape 320×240, RGB565.
- SPI: `/dev/io-spi/spi0/dev0` at 10 MHz. MOSI = GPIO10, SCLK = GPIO11, CS = GPIO8 (SPI0 CE0, ALT0).
- Control lines: **DC = GPIO25** (header pin 22), **RESET = GPIO24** (header pin 18).
- Reading the controller ID returned nothing, so the Pi-to-display wiring is the main suspect. See
  [07-status-and-todo.md](07-status-and-todo.md).

## USB gamepads (two, used one at a time)
| Pad | USB ID | Notes |
|---|---|---|
| Cosmic Byte Ares Wired Controller (ShanWan) | `2563:057a` | generic HID gamepad |
| HORI Gamepad | `0d22:0c31` | same 27-byte report layout |
Both hang off the Pi's internal USB 2.0 hub. Details in [04-gamepad-input.md](04-gamepad-input.md).
A Nintendo Pro Controller (`057e:2009`) was tried earlier and never sent data on QNX; not supported.
