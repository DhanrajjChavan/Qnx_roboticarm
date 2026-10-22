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
   bar; recording info (samples, seconds, loop count); pad connected (name/VID:PID); PCA9685 status; Wi-Fi/cable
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

## Phase 0 results (2026-10-23)
- Test program: tools/uitest/uitest.c (fullscreen QNX Screen window, draws with src/gfx.c, posts once). Build:
  qcc -Vgcc_ntoaarch64le -Wall -I../../src -o uitest uitest.c ../../src/gfx.c -lscreen ; run as **qnxuser** (group screen), not via sudo.
- Screen reports display 0 = **1024x600** (the panel's native size), so the UI draws 1:1 without scaling.
- src/gfx.c: fill, frame, line (square brush), disc, ring, 5x7 font text at integer scale; backquote draws a degree sign.
- **Problem found:** the screen service died by itself about a minute after boot (no log entry), so fullscreen-winmgr/demolauncher
  were not running and /dev/screen was gone. Restarting it by hand worked:
  sudo on -d sh -c "screen -u 36:36 -c /usr/share/screen/graphics-rpi5-hdmi1.conf" ; waitfor /dev/screen/ ; echo drop_privileges > /dev/screen/command
  The UI start-up must check /dev/screen and restart the service if needed. Root cause still unknown.
- No full web browser on the image (only WebKitWebDriver / gtk icon browser), so the UI is native.

## Display blanking fix (2026-10-23)
- Symptom: the panel showed the boot picture for ~1 s, then went dark.
- Causes found: (1) the panel is on the Pi's **second** micro-HDMI port (HDMI-A-2); the boot script correctly picks
  /usr/share/screen/graphics-rpi5-hdmi2.conf, but my earlier manual restart used the hdmi1 config, so the phase 0 pattern went to
  the empty port. (2) Both configs forced `video-mode = 1920 x 1080 @ 60`; the Waveshare panel is 1024x600.
- Fix: video-mode set to `1024 x 600 @ 60` in graphics-rpi5-hdmi1.conf and graphics-rpi5-hdmi2.conf (originals kept as `*.orig`,
  persistent on /usr). Restart by hand with the hdmi2 config:
  sudo slay screen; sudo on -d sh -c "screen -u 36:36 -c /usr/share/screen/graphics-rpi5-hdmi2.conf"; waitfor /dev/screen/; echo drop_privileges > /dev/screen/command
- Always pick the config that matches the connected port (drm-detect-displays shows which one is connected).

## Phase 1 started (2026-10-23): real Dashboard drawn natively
- Fonts: the preview's typefaces (Oxanium, IBM Plex Mono SemiBold, IBM Plex Sans Condensed Medium, all SIL OFL) are in
  `third_party/fonts/` and on the Pi in `/data/home/qnxuser/fonts/`. Licence texts are next to them.
- Text is rendered anti-aliased by **FreeType** at run time. The Pi has `libfreetype.so.6` (FreeType 2.13.2); the SDK has no
  copy, so `third_party/freetype/include` holds the matching 2.13.2 headers and `third_party/lib-aarch64le/libfreetype.so.6`
  (copied from the Pi) is used only for linking (`-l:libfreetype.so.6 -Wl,--allow-shlib-undefined`, see the Makefile).
- Code: `src/gfx.c` (pixels, shapes, 5x7 fallback font), `src/gfx_font.c` (FreeType text, glyph cache, UTF-8, letter spacing),
  `src/ui.c` (`ui_draw_dashboard()` from a `ui_state_t`). Minimum text size on the panel is about 12 px; the photo of phase 0 showed
  the 8 px bitmap text is unreadable.
- Test: `tools/uitest/uidash.c` shows the Dashboard filled from `arm_state.txt` (re-read every second). Run as qnxuser:
  `./uidash 120`. The screen goes dark whenever no program has a window (the desktop is not running), which is expected.
- Next: owner feedback on the look, then the `armui` process with live data from `servotest` (QNX message passing), the other pages,
  gamepad navigation, and start at boot.

## Always-on screen (added 2026-10-23)
- Owner wants the 7" display never to sleep. The panel only goes dark when no program has a window on it, so a dashboard
  window is kept on screen permanently.
- `/data/home/qnxuser/armui.sh` (source: `tools/uitest/armui.sh`) loops forever: if `/dev/screen` is missing it starts the display
  service with the config for the connected port (hdmi2 when `drm-detect-displays` shows display 2 connected) and drops its
  privileges, then runs `./uidash 0` (runs until stopped) and restarts it 2 s after it exits. Log: `/data/home/qnxuser/armui.log`.
- Boot: block `post_start.~99.ui` at the end of `/usr/etc/startup/post_startup.sh` runs `on -d sh /data/home/qnxuser/armui.sh`
  (backup of the script before this change: `post_startup.sh.bak7`).
- Disable: `touch /data/home/qnxuser/.no_ui` (armui.sh exits). Stop now: `sudo slay -f armui.sh; sudo slay -f uidash`.
- On its first run the watchdog found the display service dead again and restarted it, which confirms the service dies on its
  own after a while (cause unknown). The watchdog covers it; finding the cause is still open.

## Display going dark when a controller is used (2026-10-23)
- The screen service has its own built-in HID handling (it attaches to keyboards, mice AND gamepads; no option to turn that off).
  Its last log line before dying was "HID device removed: 057e:2009" (the Nintendo Pro Controller), so a controller being
  unplugged or dropping off USB crashes the service. The Pro Controller drops off USB by itself about every minute when nothing
  does its handshake, which matches "dark within a minute". Keep the Pro Controller unplugged.
- Recovery: uidash now exits when /dev/screen disappears or a post fails, and armui.sh then restarts the display service and the
  dashboard (tested: back on screen about 5 s after a forced stop).
- Still open: confirm whether the Blitz pad alone can crash the service (count "display service not running" lines in armui.log).

## The display service stole the gamepad (fixed 2026-10-23)
- Symptom: with the display service finally staying up, the arm no longer responded to the pad. The service's built-in HID
  handling attached to the gamepad report ("hid_insertion: attaching to report usage_page=0x1 usage=0x5"), and from then on
  servotest received nothing (only one client gets the pad reports).
- Fix: tools/nohid/nohid.c builds a dummy libhiddi.so where every call fails with ENODEV. It is installed as
  /data/home/qnxuser/nohid/libhiddi.so and libhiddi.so.1, and the display service is started with
  LD_LIBRARY_PATH=/data/home/qnxuser/nohid (in armui.sh and in the boot script line that starts screen; backup post_startup.sh.bak8).
  The service then logs "Unable to connect to hidd service [19]" and never touches a controller, which also removes the crash
  when a pad disconnects. servotest still uses the real /usr/lib/libhiddi.so.
- Side effect: the display service no longer sees keyboards, mice or the touch panel (none of them are used by the arm UI).
- Stopping armui.sh: its process name is "sh", so slay by name does not work; kill the pid from
  `pidin arg | grep "sh /data/home/qnxuser/armui.sh"`.

## Live data link (2026-10-23) - RTOS concept: shared memory between two processes
- src/arm_shared.h defines arm_shared_t (mode, speed, 5 joint angles, limits, home, base steps, recording count, play index,
  pads connected, PCA9685 ready, heartbeat). servotest creates the QNX shared-memory object /arm_state (/dev/shmem/arm_state)
  and its control task publishes into it every 10 ms AFTER releasing g_lock, using a seqlock (seq odd while writing), so the
  screen can never block or slow the control task.
- uidash maps it read-only and redraws at 20 frames/s with two window buffers (no tearing). A heartbeat that stops for 1 s
  shows "NO LIVE DATA - arm program not running - last saved values" and falls back to arm_state.txt.
- armui.sh now ignores SIGHUP (`trap '' HUP`): when started by hand from SSH it used to die when the session closed.
- Next: navigation and the other pages. The gamepad can only be read by servotest, so servotest will forward menu buttons to
  the screen program (QNX pulses) and the screen sends commands back (QNX message passing, MsgSend/MsgReceive).

## Menu, pages and commands (2026-10-23) - RTOS concepts: pulses + message passing
- src/arm_ipc.h: names `arm_ctl` (servotest) and `arm_ui` (screen) registered with name_attach (/dev/name/local/...).
- BACK on the pad: servotest sends a BTN_BACK pulse to the screen. If the screen answers, servotest enters **menu mode**
  (shm `ui_mode` = 1): sticks/triggers no longer move the arm, keys are released, and every button press (D-pad with auto-repeat
  400/150 ms, A, B, X, Y, LB, RB, BACK, START) is forwarded as a pulse (code ARM_PULSE_BUTTON). START still stops the arm.
  If the screen program is not running, BACK falls back to its old meaning (Manual). If a pulse fails, servotest leaves menu mode.
- The screen keeps the menu state and sends commands with MsgSend: CTL_UI_EXIT (back to driving), CTL_SET_MODE (0 manual,
  1 learn, 2 auto), CTL_STOP, CTL_SET_SPEED, CTL_HOME. servotest's **command task** (SCHED_FIFO 25) receives them and feeds the
  normal command bytes into the existing pad pipe, so mode logic is unchanged.
- Pages: Dashboard (live), Mode (cards, Learn asks to confirm, choosing a mode returns to the Dashboard), Settings (per-motor tabs
  with LB/RB, read-only: min, max, home, max speed, motors, now; base: steps, soft limits, speed, accel, driver, feedback),
  Controller (button map, pad status), Safety (e-stop plan, not installed), System (task list with priorities, measured
  control-loop Hz from the heartbeat, frame time, link status). Menu overlay lists the pages.
- shm version 2 adds maxdps[5], base_max_sps, base_accel, ui_mode.
- The old Back + left/bottom/right mode shortcuts were removed (modes are chosen on the Mode page).
- Next: editing in Settings (limits, speeds, gripper grip stop) with Save / Reset to factory, then the e-stop.

## Menu froze after BACK (fixed 2026-10-23)
- Cause: the menu overlay darkens the page with gfx_dim(), which READS every pixel. Reading the QNX Screen window buffer
  (allocated for writing) is extremely slow, so each menu frame took many seconds and the screen program sat at 100% CPU
  (found by sampling its program counter with `pidin -p <pid> regs` and mapping it with the SDK's nm: gfx_dim in overlay_menu).
- Fix: uidash draws every frame into a normal RAM buffer and copies it row by row into the window buffer (write-only).
  Rule: never read from a Screen window buffer.
- Also removed a menu "auto-close" check that raced with servotest's ui_mode flag (the BACK pulse arrives a few ms before
  ui_mode is published).
- Test tools: tools/uitest/pulse.c sends button pulses to the screen like servotest does (e.g. `sudo ./pulse 11 2 2 5 10 6`);
  tools/uitest/drawtest.c times every drawing step in RAM. servotest.log shows "menu: button N sent" lines and armui.log
  shows "pulse: button N -> page P, menu M".

## Side-view drawing matches the real arm (2026-10-23)
- From the owner's photo (arm straight up at shoulder 64, elbow 90.6, wrist 1 87.2): ui.c arm_view() uses
  S_UP = 64 (shoulder vertical), E_STRAIGHT = 90 (elbow straight), W_STRAIGHT = 87 (wrist 1 straight). Each joint has a
  DIR_* sign (+1 = a larger angle leans the link to the right of the drawing); the signs are a guess until the owner checks.
- Joint angles on screen are shown in whole degrees.
- 2026-10-23 owner check: wrist 1 moved opposite to the drawing and the D-pad. A larger wrist 1 angle moves the real
  wrist DOWN, so `DIR_W` is now -1 and servotest's key table swaps Z/C (D-pad up = Z = angle down = wrist up).
  Limits and speeds unchanged; recordings store angles, so old recordings still replay the same.

## All UI pages finished (2026-10-23)
Files: src/ui.c (drawing), src/ui.h (state + Settings row model), tools/uitest/uidash.c (screen program),
src/arm_shared.h (shared memory **v3**), src/arm_ipc.h (commands, settings ids, events).
- **Settings** (LB/RB = motor, up/down = row, left/right = change, A = action): per joint Minimum, Maximum, Home,
  Max speed; Gripper adds Grip stop, Close speed, Back-off, Max closing time and presets (30 / 50 / 75 deg); Base has
  Soft limits on/off, Min/Max steps, Set zero here, Max speed, Steps per degree. Every motor has Save all settings and
  Reset to factory. Values that differ from factory are yellow; "UNSAVED" in the top bar until Save.
  Rules (enforced in servotest `cfg_set`, the screen only asks): limits only narrower than factory, speeds only lower,
  min/max at least 5 deg apart, a limit can not be moved past the joint's current position (reply EBUSY -> toast
  "Move the joint inside the new range first"); outside the allowed range -> EINVAL toast. Changes apply at once;
  Save writes `arm_config.txt` (see 05). Reset is live only (Save to keep it).
- **Gripper protection** shows on the Dashboard (dotted mark on the gripper bar, "stop 40 deg") and toasts
  "Grip stop reached" / "Gripper closed too long".
- **E-stop:** red overlay with the pose at the moment of the stop and the reset hint; buttons are ignored by the screen
  while latched. Safety page: A = "Test the e-stop" (`CTL_ESTOP_TEST`, same as the button).
- **Help card:** X while the menu is open or on any page except the Dashboard (on the Dashboard the pad drives the arm).
- **Dashboard:** Learn draws the tip path being recorded, Auto draws the saved path (read from arm_record.bin,
  max 400 points) and a progress bar; base dial (shaded = soft limits) and degrees from zero once steps/degree is set.
- **System:** task table with real priorities, live control-task numbers (rate, run time, worst, late, misses,
  commands), frame time, cable / Wi-Fi addresses (getifaddrs, every 5 s).
- **Controller:** live LB/LT/RT/RB, trigger pressure, both sticks, D-pad, face buttons, BACK/START, raw bytes, and the
  pad's name from its USB id (0d22:0c31 = Blitz, 2563:057a = Ares).
- Per-button debug printing removed from uidash.
- Screenshots without a display: `tools/uitest/drawtest` writes `shots/*.ppm` of every page and overlay on the Pi.
- Tested 2026-10-23 with pulses from `tools/uitest/pulse`: e-stop test latched the stop; Settings change + Save wrote
  arm_config.txt (then put back to factory). Not yet tried with the real controller by the owner.

## E-stop goes to the home pose (2026-10-23)
- Owner asked: on an e-stop the arm goes to the home pose (X button pose). servotest: stage 1 stops at once, stage 2 moves
  slowly (speed level 2, `ESTOP_MOVE_SCALE`) to the home pose, gripper untouched; a second press freezes the arm.
  Shared memory v4 adds `estop_stage` (0 stopped, 1 moving, 2 home pose reached, 3 cancelled); event `EV_ESTOP_SAFE`.
- Screen: the red panel says which stage it is in; toast "E-stop: arm is in the home pose"; Safety page text updated.
- Tested from the screen while the arm already sat in the home pose (nothing moved), then cleared by restarting servotest.
  **Not yet tested from another pose or with the real button.**
