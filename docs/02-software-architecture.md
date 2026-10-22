# 02 — Software architecture (`src/servotest.c`)

One C file plus a display driver (`tft.c`). Sections in the file are separated by
`/* ---------------- Name ---------------- */` banners; search for those.

## Threads
| Thread | Priority | Job |
|---|---|---|
| `main` | normal | reads input bytes (stdin / serial / UDP / gamepad pipe) via `poll`, calls `handleByte()` |
| `estop_thread` | SCHED_FIFO 60 | polls GPIO22 every 1 ms (20 ms debounce); latches the e-stop (`estop_trigger`) |
| `control_thread` | SCHED_FIFO 40 | 100 Hz loop: watchdog, e-stop hold, ramp base speed (+ base soft limits), `updateAxis()`, gripper protection (`gripper_protect`), recording, I2C, shared-memory publish, timing stats |
| `ctl_thread` | SCHED_FIFO 25 | receives commands from the screen program (`arm_ctl`, MsgReceive/MsgReply): mode, settings (`cfg_set`), save, reset, base zero, e-stop test |
| `stepper_thread` | SCHED_FIFO 50 | generates STEP pulses at the current `baseSpeed`, counts `baseSteps` |
| `display_thread` | normal | redraws changed TFT rows every 120 ms (only if the display initialised) |
| `persist_thread` | normal | saves `arm_state.txt` when values were still for 0.5 s |
| HID callback | io-hid thread | `pad_report()` turns gamepad reports into command bytes + analog gains |

Running as root is required (GPIO mmap, realtime priority, `/dev/io-hid`).

## Locking
`g_lock` protects almost all shared state (speed, axes, mode, menu, recording, `baseSteps`, gains).
Rule: **take `g_lock` briefly, copy what you need, release, then do slow work** (I2C, printf, file I/O).
I2C writes happen outside `g_lock` so the stepper thread is never blocked. `i2c_lock` serialises the bus.

## Command protocol (one byte per event)
Uppercase = key pressed, lowercase = key released. Used by serial, UDP, gamepad and (case-folded) keyboard.

| Byte | Meaning |
|---|---|
| `O` / `P` | base left / right |
| `W` / `S` | shoulder up / down |
| `E` / `Q` | elbow up / down |
| `Z` / `C` | wrist 1 up / down |
| `A` / `D` | wrist 2 cw / ccw |
| `X` / `V` | gripper open / close |
| `1`..`9`, `0` | speed level 1..10; `+` / `-` step it |
| `H` | go to straight (home) pose, gripper untouched |
| `M` / `L` / `R` | mode: Manual / Learn / Auto-run (uppercase only) |
| space | stop everything, leave Auto |
| `?` | help + positions |
| `.` | heartbeat (feeds the 500 ms watchdog) |

Watchdog: if a movement key is held and no byte arrives for 500 ms (600 ms with a plain terminal), all
motion stops.

## Modes
- **MANUAL** — drive by hand.
- **LEARN** — like manual, but every 20 ms a `Sample` (5 joint angles + base step count) is recorded.
  Leaving Learn (M/R/Back) trims idle tail samples and saves `arm_record.bin`.
- **AUTO** — loops the recording: seek smoothly to the start pose, play (servos interpolated, base
  tracked with feed-forward + P correction), 0.5 s pause, repeat. Manual keys are ignored.

Terminal menu (only when stdin is a tty, i.e. `ttyKeys`): MAIN (1 Manual / 2 Auto) → AUTO (1 Learn /
2 Execute / B back) → RUN. Serial/UDP/gamepad-without-tty keeps the plain M/L/R commands (`MENU_NONE`).

## Motion model (`updateAxis`)
Each joint has `pos`, `vel`, `dir` (−1/0/+1), `gain` (0..1), `maxSpeed`. Velocity is ramped with accel/decel,
and the target speed is capped so the joint can always brake before its min/max limit. `seeking` mode
(used by `H` and Auto) moves to a `target` angle and stops there. `gain` multiplies the speed and is how the
gamepad's analog sticks give proportional control.

## Files the program reads/writes (in its working directory)
- `arm_record.bin` — recording (`-f` to change). `arm_state.txt` — settings. See
  [05-persistence-and-recording.md](05-persistence-and-recording.md).

## Command line
```
servotest [-d serial_dev | -u udp_port] [-g] [-b] [-f record_file]
  -g   enable USB gamepad(s)      -d  serial port, 115200      -u  UDP port (gamepad bridge)
  -b   boot mode: never read stdin (stdin is /dev/null at boot); gamepad/serial/UDP only
```
