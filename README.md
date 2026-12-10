# servotest — QNX Robotic Arm Controller

A real-time controller for a 6-servo + stepper robotic arm, written in C for **QNX Neutrino 8.0** on a
**Raspberry Pi 4**. Drive the arm with a USB gamepad, keyboard, serial link or UDP. Teach it a path by
hand and it will replay that path in a loop.

![Platform](https://img.shields.io/badge/platform-QNX%208.0-blue)
![Board](https://img.shields.io/badge/board-Raspberry%20Pi%204-c51a4a)
![Language](https://img.shields.io/badge/language-C99%20%2F%20GNU%20C-555)

---

## Contents
- [Features](#features)
- [System overview](#system-overview)
- [Hardware](#hardware)
- [Getting started](#getting-started)
- [Usage](#usage)
- [Controls](#controls)
- [Command protocol](#command-protocol)
- [Data files](#data-files)
- [Project structure](#project-structure)
- [Documentation](#documentation)
- [Project status](#project-status)
- [Safety](#safety)
- [Contributing](#contributing)

---

## Features
- **Three modes**: **Manual** (drive by hand), **Learn** (record every move at 50 Hz) and **Auto**
  (replay the recording in a loop and move smoothly to the start pose each time).
- **Smooth motion**: per-joint acceleration and deceleration ramps. Each joint brakes in time to stop at
  its limits.
- **Proportional gamepad control**: stick and trigger deflection sets the speed of each joint.
- **Several input sources**: USB HID gamepad (`io-hid`), interactive terminal menu, serial port (115200)
  or UDP. All of them use the same one-byte command protocol.
- **Real-time threads**: 100 Hz `SCHED_FIFO` control loop and a dedicated stepper pulse thread.
- **Link watchdog**: motion stops if the command link goes quiet for 500 ms.
- **Persistent state**: speed level, joint angles and base position survive restarts. Saves are atomic.
- **Optional status display**: driver for a 2.8″ ILI9341 SPI TFT (text UI).

## System overview

```mermaid
flowchart LR
    subgraph Inputs
        GP[USB gamepad<br/>io-hid]
        KB[Terminal]
        SER[Serial]
        UDP[UDP]
    end
    GP -- command bytes<br/>via pipe --> MAIN
    KB --> MAIN
    SER --> MAIN
    UDP --> MAIN
    MAIN[main loop<br/>handleByte] --> STATE[(shared state<br/>g_lock)]
    STATE --> CTRL[control_thread<br/>100 Hz, FIFO 40]
    STATE --> STEP[stepper_thread<br/>FIFO 50]
    STATE --> PERSIST[persist_thread]
    STATE --> DISP[display_thread]
    CTRL -- I2C --> PCA[PCA9685<br/>servo driver]
    STEP -- GPIO --> DRV[Stepper driver<br/>base]
    PERSIST --> FILES[(arm_state.txt<br/>arm_record.bin)]
    DISP -- SPI --> TFT[ILI9341 TFT]
```

| Thread | Priority | Responsibility |
|---|---|---|
| `main` | normal | Reads input (stdin / serial / UDP / gamepad pipe) and dispatches commands |
| `control_thread` | `SCHED_FIFO` 40 | 100 Hz motion update, watchdog, recording and playback, servo I2C writes |
| `stepper_thread` | `SCHED_FIFO` 50 | Generates base STEP pulses and counts steps |
| `persist_thread` | normal | Saves settings once the arm has been still for 0.5 s |
| `display_thread` | normal | Redraws changed TFT rows every 120 ms |

Full details: [docs/02-software-architecture.md](docs/02-software-architecture.md).

## Hardware

| Component | Interface | Details |
|---|---|---|
| Raspberry Pi 4 Model B | — | QNX 8.0 (aarch64le) |
| PCA9685 16-ch PWM driver | I2C `/dev/i2c1` @ `0x40` | 50 Hz, 500–2500 µs → 0–180° |
| 6 hobby servos | PCA9685 ch 0–5 | Elbow L, Elbow R (mirrored), Shoulder, Wrist 1, Wrist 2, Gripper |
| Stepper + driver (base) | GPIO17 = DIR, GPIO27 = STEP | 10 µs pulses, no encoder |
| ADS1115 ADC *(optional)* | I2C @ `0x48`, AIN0 | Pot feedback, display only |
| 2.8″ ILI9341 TFT *(optional)* | SPI0 CE0, DC = GPIO25, RST = GPIO24 | 320×240 text status |
| USB gamepad | USB HID | Cosmic Byte Ares `2563:057a` or HORI `0d22:0c31` |

Pin-level wiring, joint limits and speeds are in [docs/01-hardware.md](docs/01-hardware.md).

## Getting started

### Prerequisites
- QNX Software Development Platform **8.0** on the build host (provides `qcc`).
- A Raspberry Pi 4 running a QNX 8.0 image with `io-hid`, I2C and SPI drivers.
- SSH access to the Pi.

### Build
```sh
# Load the QNX environment first:
#   Windows: call <QNX_SDP>\qnxsdp-env.bat
#   Linux:   source <QNX_SDP>/qnxsdp-env.sh
make                          # -> build/aarch64le-debug/servotest
make BUILD_PROFILE=release    # optimised build
make clean
```
VS Code users can run the ready-made tasks in [.vscode/tasks.json](.vscode/tasks.json):
*QNX: build*, *deploy to Pi*, *deploy and run on Pi*.

### Deploy
```sh
scp build/aarch64le-debug/servotest <user>@<pi-address>:servotest
ssh -t <user>@<pi-address> "chmod +x servotest && sudo ./servotest -g"
```
On Windows OpenSSH you may need `-o MACs=hmac-sha2-256`. See
[docs/03-build-and-deploy.md](docs/03-build-and-deploy.md) for this and other notes.

> **One-time Pi setup for gamepads:** QNX's touchscreen service `mtouch` claims every HID device.
> Disable it, or pads will not deliver data. See [docs/04-gamepad-input.md](docs/04-gamepad-input.md).

## Usage
```
servotest [-d serial_dev | -u udp_port] [-g] [-f record_file] [-h]

  -d dev   read commands from a serial port (115200 baud)
  -u port  read commands from a UDP port (gamepad bridge)
  -g       enable USB gamepads (io-hid)
  -f file  recording file (default arm_record.bin)
  -h       show help
```
Run as **root** (`sudo`). It needs memory-mapped GPIO, real-time priorities and `/dev/io-hid`.

Typical session:
```sh
sudo ./servotest -g
```
In a terminal you get a menu: **1 Manual** or **2 Auto** → **1 Learn** or **2 Execute**.

## Controls

### Gamepad
| Control | Action |
|---|---|
| Left stick X / Y | Base / Shoulder (proportional) |
| Right stick Y / X | Elbow / Wrist 2 (proportional) |
| D-pad up / down | Wrist 1 |
| RT / LT | Gripper open / close (proportional) |
| LB / RB | Speed level − / + |
| Top button | Straight (home) pose |
| Bottom / Right button | Menu choice 1 / 2 |
| Back | Menu / back |
| Start | Stop everything |

### Keyboard
| Keys | Action | Keys | Action |
|---|---|---|---|
| `O` / `P` | Base left / right | `W` / `S` | Shoulder up / down |
| `E` / `Q` | Elbow up / down | `Z` / `C` | Wrist 1 up / down |
| `A` / `D` | Wrist 2 cw / ccw | `X` / `V` | Gripper open / close |
| `1`–`9`, `0` | Speed level 1–10 | `+` / `-` | Speed up / down |
| `H` | Straight pose | `Space` | Stop |
| `B` | Back (menu) | `?` | Help + positions |

## Command protocol
Serial, UDP and the gamepad all send **one byte per event**. Uppercase means *key pressed* and lowercase
means *key released*. Mode commands `M` (Manual), `L` (Learn) and `R` (Run) are accepted in uppercase only.
A `.` heartbeat keeps the 500 ms watchdog fed while a key is held. The full table is in
[docs/02-software-architecture.md](docs/02-software-architecture.md#command-protocol-one-byte-per-event).

## Data files
Both are written to the working directory on the Pi.

| File | Contents |
|---|---|
| `arm_state.txt` | `ARMSTATE1 <speed> <shoulder> <elbow> <wrist1> <wrist2> <gripper> <baseSteps>`. Restored at start-up and clamped to the joint limits |
| `arm_record.bin` | `"ARM1"` header + up to 30 000 samples (10 min at 50 Hz) of joint angles and base steps |

Joint limits are compiled in and **never** read from a file. File formats are in
[docs/05-persistence-and-recording.md](docs/05-persistence-and-recording.md).

## Project structure
```
servotest/
├── src/
│   ├── servotest.c        # controller: motion, modes, input, gamepad, persistence, threads
│   ├── tft.c              # ILI9341 / ST7789 / ILI9325 SPI text driver
│   └── tft.h
├── docs/                  # detailed project documentation (start at docs/README.md)
├── Makefile               # QNX qcc build (PLATFORM, BUILD_PROFILE)
├── .vscode/tasks.json     # build / deploy / run tasks
├── .project, .cproject    # QNX Momentics IDE project files
├── AGENTS.md, CLAUDE.md   # entry points for AI coding assistants
└── build/                 # generated, not tracked
```
`servotest.c` is split into banner-delimited sections, in this order: Hardware → Limits → Speed tuning →
Types/state → GPIO → I2C → PCA9685 → ADS1115 → Recording file → Saved settings → Motion → Commands →
Status output → Threads → TFT display → Input → USB gamepad → Start-up/shutdown.

## Documentation
| Doc | Topic |
|---|---|
| [docs/README.md](docs/README.md) | Documentation index, start here |
| [01-hardware.md](docs/01-hardware.md) | Pins, I2C addresses, channels, limits, speeds |
| [02-software-architecture.md](docs/02-software-architecture.md) | Threads, locking, modes, protocol |
| [03-build-and-deploy.md](docs/03-build-and-deploy.md) | Toolchain, deploy, gotchas |
| [04-gamepad-input.md](docs/04-gamepad-input.md) | Supported pads, report layout, mapping |
| [05-persistence-and-recording.md](docs/05-persistence-and-recording.md) | State and recording file formats |
| [06-pi-system-notes.md](docs/06-pi-system-notes.md) | QNX image, filesystems, diagnostics |
| [07-status-and-todo.md](docs/07-status-and-todo.md) | What works, known issues, roadmap |
| [08-llm-working-rules.md](docs/08-llm-working-rules.md) | Rules for AI agents editing this project |

## Project status
| Area | Status |
|---|---|
| Build, deploy, run on the Pi | ✅ Working |
| USB gamepads (both models) detected | ✅ Working |
| Settings persistence | ✅ Working |
| PCA9685 servo driver | ✅ Working |
| Analog stick control, Learn/Auto via gamepad | 🧪 Implemented, not yet tested on the arm |
| TFT display | ⚠️ Stays white (suspected wiring) |
| ADS1115 feedback | ⚠️ Not responding (optional) |

See [docs/07-status-and-todo.md](docs/07-status-and-todo.md) for the roadmap.

## Safety
This software moves a physical arm.
- Keep the work area clear before starting `servotest`. Servos jump to the restored pose at power-up.
- `Space` (keyboard) or **Start** (gamepad) stops all motion. Closing the link also stops it within 500 ms.
- The base has **no limit switch or encoder**. Do not turn it by hand while the program is off, or
  recordings will be offset.
- Joint limits are set in `src/servotest.c` (`*_MIN` / `*_MAX`). Change them only after checking the
  mechanics.

## Contributing
1. Read [docs/README.md](docs/README.md) and [docs/08-llm-working-rules.md](docs/08-llm-working-rules.md).
2. Follow the existing style: C99/GNU C, 4-space indent, `/* */` comments, `static` functions,
   no new dependencies.
3. Keep the build warning-free with `-Wall`, and keep the command protocol backward compatible.
4. Update the matching file in `docs/` in the same change.
