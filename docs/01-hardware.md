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
| 0 | Elbow left | main elbow angle |
| 1 | Elbow right | mirrored: `ELBOW_SUM - angle` where `ELBOW_SUM = 2 × ELBOW_HOME = 120` |
| 2 | Shoulder | |
| 3 | Wrist 1 | |
| 4 | Wrist 2 | |
| 5 | Gripper | |

## Joint limits (DO NOT CHANGE without the owner's explicit OK)
| Joint | Min | Max | Home / start |
|---|---|---|---|
| Shoulder | 10 | 180 | 90 |
| Elbow (left servo) | max(120−180, 10) = **10** | min(120−10, 180) = **110** | 60 |
| Wrist 1 | 10 | 180 | 80 |
| Wrist 2 | 10 | 180 | 60 |
| Gripper | 10 | 120 | 63 |

The elbow range is derived so that the mirrored right servo (`120 − angle`) also stays within 10–180.

## Speeds (full speed at speed level 10; level N scales by N/10; default level 5)
Shoulder 90°/s, Elbow 90°/s, Wrist 1 150°/s, Wrist 2 180°/s, Gripper 150°/s, Base 400 steps/s
(start 70 steps/s, accel 800 steps/s²). Servo accel 0.25 s, decel 0.15 s.

## Base stepper
- Driver pins (BCM numbering): **DIR = GPIO17** (header pin 11), **STEP = GPIO27** (header pin 13).
- Driven by memory-mapped GPIO (`0xFE200000`), 10 µs step pulses, timed by a SCHED_FIFO 50 thread.
- DIR low = left. There is **no limit switch / encoder**: the base position is only a step count.

## Feedback pot — ADS1115
- I2C `/dev/i2c1`, address `0x48`, channel AIN0, ±4.096 V, single shot. Mapped 0–26400 raw → 0–180°.
- Only shown in the console position report. Reports "ADS1115 not responding" if absent. Not used for control.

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
