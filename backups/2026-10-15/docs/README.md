# Robotic Arm (QNX + Raspberry Pi 4) — Project Docs

**Start here.** This folder is the single source of truth about the project, written so a human or any LLM
can pick the work up cold. Read this file first, then only the files you need.

## One-paragraph summary
A 6-servo + 1-stepper robotic arm controlled by one C program (`servotest`) running on **QNX 8.0** on a
**Raspberry Pi 4**. Input comes from a USB gamepad (or keyboard / serial / UDP). It has Manual, Learn
(record) and Auto (loop playback) modes, a small TFT status display (not yet working), and it remembers
its settings across restarts. Code is edited and cross-compiled on Windows and copied to the Pi over SSH.

## File map
| File | Read it when you need... |
|---|---|
| [01-hardware.md](01-hardware.md) | pins, I2C addresses, servo channels, limits, what is wired to what |
| [02-software-architecture.md](02-software-architecture.md) | how `servotest.c` is structured: threads, locking, modes, command protocol |
| [03-build-and-deploy.md](03-build-and-deploy.md) | build on Windows, copy to the Pi, run, SSH/plink quirks |
| [04-gamepad-input.md](04-gamepad-input.md) | supported pads, button/stick mapping, HID setup, the `mtouch` fix |
| [05-persistence-and-recording.md](05-persistence-and-recording.md) | `arm_state.txt`, `arm_record.bin`, file formats |
| [06-pi-system-notes.md](06-pi-system-notes.md) | the Pi's QNX image, accounts, filesystem layout, diagnostics commands |
| [07-status-and-todo.md](07-status-and-todo.md) | what works, what is untested/broken, next steps |
| [08-llm-working-rules.md](08-llm-working-rules.md) | **rules for any AI agent editing this project** (read before changing code) |
| [09-checklist.md](09-checklist.md) | **what is done and what is pending** (start here for status) |
| [10-display-ui-plan.md](10-display-ui-plan.md) | plan for the 7" HDMI display, on-screen UI, mode/limits menus by gamepad |
| [11-priority-roadmap.md](11-priority-roadmap.md) | **owner's priorities and next steps (RTOS, e-stop, limits, display, gripper, calibration)** — shown at every session start |

## Repository layout
```
servotest/
  src/servotest.c   main program (~1500 lines): motion, modes, gamepad, persistence, display thread
  src/tft.c, tft.h  ILI9341 SPI display driver (text only)
  Makefile          QNX build (qcc), default PLATFORM=aarch64le
  .vscode/tasks.json  build / deploy / run tasks
  docs/             this documentation
  tools/            throwaway Pi diagnostics (hapticprobe, usbrumble, nsrumble); build: qcc -Vgcc_ntoaarch64le -o X X.c -lhiddi (usbrumble: -lusbdi)
  backups/          dated copies of the project (+ Pi data when reachable)
  build/            compiler output (generated)
```
(The Windows folder is `D:\CodeLekho\projects\robotic arm\c\servotest`. It is not a git repository.)

## Tech stack at a glance
- Language: C (GNU C, QNX `qcc`), no external libraries beyond QNX: `-lm -lsocket -lhiddi`
- OS: QNX Neutrino / SDP 8.0 on Raspberry Pi 4B (aarch64le), host: Windows 11
- Buses: I2C1 (PCA9685 servo driver), SPI0 (TFT), memory-mapped GPIO (stepper, TFT control)
- Input: USB HID gamepads via `io-hid` / `libhiddi`; also keyboard, serial, UDP
- Real-time: SCHED_FIFO threads (stepper 50, control 40), 100 Hz control loop

## Keep the docs true
If you change code, pins, limits, build steps or Pi configuration, update the matching file here in the
same piece of work. If a doc and the code disagree, the code wins — then fix the doc.
