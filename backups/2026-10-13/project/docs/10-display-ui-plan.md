# 10 — 7" HDMI display and on-screen UI: plan

_Status: PLAN ONLY, nothing implemented yet. Requested by the owner 2026-10-15._

## Goal
Replace the small SPI TFT with the Waveshare 7" HDMI display. Show all arm details, and let the owner
select modes, change motor limits and settings **entirely with the gamepad**.

## What was found on the Pi
- `drm-detect-displays`: HDMI-A-1 connected, native **1024×600 @ 60 Hz** (also lists 1280×720, 1920×1080, ...).
- Waveshare touch controller seen by QNX Screen: USB `0eef:0005 "WS170120"` (touch is optional for us).
- The QNX `screen` service starts at boot (`screen -c graphics-rpi5-hdmi1.conf`), followed by
  `fullscreen-winmgr` and `demolauncher` (desktop). `libscreen`, `libEGL`, `libGLESv2` are in the SDK; headers
  `screen/screen.h`.
- Because `/dev/screen` was not visible to `qnxuser` in one check, run the UI program as root (as `servotest` is).

## Approach
- Keep **one process**. Add a UI module to `servotest.c` (or `ui.c`/`ui.h`, following the `tft.c` split) that creates
  a fullscreen **QNX Screen window** (`screen_create_window`, `SCREEN_USAGE_WRITE`, 1024×600 RGBA/BGRA buffer),
  draws with the CPU into the window buffer and posts it (`screen_post_window`). No GUI toolkit needed.
- Reuse the 5×7 bitmap font from `tft.c` scaled 2–4× (later: a bigger font if wanted). Primitives: fill rect,
  text, progress bar, rounded boxes, simple icons. Redraw at ~20–30 Hz, only the dirty parts when possible.
- Replace `display_thread` with a `ui_thread`; keep the state-copy-under-`g_lock` pattern (copy, unlock, then draw).
- Gamepad input for the UI uses the existing `pad_report()` path. In UI/menu screens the pad events are routed to
  the UI instead of moving the arm (arm movement is only allowed on the dashboard in Manual/Learn).
- The old SPI TFT code is compiled out (`#ifdef USE_SPI_TFT`) or removed — owner to decide.

## Screens
1. **Dashboard** (home): mode + run state; each joint with angle bar and its current min/max; base steps; speed level
   bar; recording info (samples, seconds, loop count); pad connected (name/VID:PID); PCA9685/ADS1115 status; Wi-Fi/cable
   IP; uptime; error/warning line (watchdog stop, limit hit, recording full).
2. **Main menu** (Back/Select button opens it): Mode, Limits, Speed & controls, System, Back.
3. **Mode**: Manual / Learn (new recording) / Auto (play saved path) / Stop; shows the saved recording summary.
4. **Limits editor**: pick a joint (shoulder, elbow, wrist 1, wrist 2, gripper); edit Min and Max with D-pad
   left/right (±1°, hold for ±5°); live test position optional; Save / Cancel / Reset to factory.
5. **Speed & controls**: default speed level, stick dead zone, minimum analog speed, invert axes (if wanted).
6. **System**: IP addresses, Wi-Fi state, pad list, software version/build date, "Save settings".

## Gamepad navigation (proposed)
| Control | In menus | On dashboard |
|---|---|---|
| D-pad up/down | move selection | wrist 1 (as today) |
| D-pad left/right | change value | — |
| Bottom button (A) | select / confirm | — |
| Right button (B) | back / cancel | — |
| Back | open/close menu | open menu |
| Start | — | stop everything |
| LB / RB | page / speed -/+ | speed -/+ |
Sticks do nothing in menus (so the arm cannot move while editing).

## Limits: rules (owner asked for a limits UI — the code defaults stay as factory values)
- Factory limits remain the `#define`s in `servotest.c` and are never overwritten. User limits live in a separate
  file `arm_limits.txt` and are loaded after the factory values; **Reset to factory** deletes/ignores the file.
- Validation: min < max with a gap of at least 5°; always inside 0–180° (servo range); the elbow pair must keep both
  servos in range (`right = 120 − left`); changing a limit never moves the arm — if the current angle is outside the
  new range the arm is first driven (slowly) inside it, and only after an on-screen confirmation.
- Default policy (pending the owner's answer): **narrow-only**; widening past factory needs an "advanced" unlock
  (hold two buttons for 3 s) and shows a warning.
- Home pose is clamped into the new range. Recordings made with other limits are clamped on playback and flagged.
- Limit changes apply live (control thread reads them under `g_lock`) and are written atomically (temp + rename).

## Phases and what is safe to test
| Phase | Work | Moves the arm? |
|---|---|---|
| 0 | Standalone test: create a Screen window, draw pattern and text on the HDMI display | no |
| 1 | UI module + dashboard, replaces TFT thread | no (display only) |
| 2 | Menu and mode selection by pad | only when a mode is started |
| 3 | Limits editor + persistence | only for the "bring inside new range" move |
| 4 | Settings and system pages | no |
| 5 | Boot into the UI (kiosk), stop the desktop launcher | no |

## Risks and open points
- QNX Screen window z-order: `fullscreen-winmgr` / `demolauncher` may sit above our window; fix by stopping them in
  `post_startup.sh` (backup first) or by setting our window z-order / using a dedicated display layer.
- CPU drawing of 1024×600 each frame is fine at 20–30 Hz on a Pi 4 if only changed regions are redrawn.
- Running the UI from the SSH session vs at boot: both need root; start order after `screen` is up.
- If `/dev/screen` access needs a group/permission, run via `sudo` (as now).
- Touch: `mtouch` is disabled (it steals the gamepads). If touch is wanted later, restrict `mtouch` to the
  Waveshare device (`0eef:0005`) in `mtouch.conf` instead of enabling it for all HID devices.
