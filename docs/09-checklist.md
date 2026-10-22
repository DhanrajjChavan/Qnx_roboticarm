# 09 — Checklist: done and pending

_Last updated: 2026-10-23. Legend: [x] done and verified, [~] done but not fully verified, [ ] pending._

## Done
### Build and deploy
- [x] QNX 8.0 cross-build on Windows (`make PLATFORM=aarch64le`), warning-free
- [x] VS Code tasks: build, deploy, deploy-and-run (Ctrl+Shift+P → Tasks: Run Task)
- [x] SSH/SCP access (cable `169.254.251.3`), non-interactive `plink`/`pscp` recipe documented

### Arm control (`src/servotest.c`)
- [x] PCA9685 servo driver: shoulder, elbow (mirrored pair), wrist 1, wrist 2, gripper
- [x] Stepper base (STEP GPIO27, DIR GPIO17), ramped speed
- [x] Joint limits, home pose, speed levels 1–10 (limits untouched)
- [x] Manual / Learn (record) / Auto (loop playback) modes
- [x] Recording saved to `arm_record.bin`
- [x] Settings persistence `arm_state.txt` (speed, joint angles, base steps) — save/restore tested without moving the arm
- [~] Proportional (analog) stick and trigger speed — implemented, not yet felt on the real arm

### Gamepad
- [x] USB pads detected (Cosmic Byte Blitz Tri-Mode = `0d22:0c31` on the Pi; Cosmic Byte Ares `2563:057a`)
- [x] `mtouch` conflict fixed (permanent), pad input reaches the program
- [x] Button/stick mapping, speed +/-, menu navigation by pad
- [x] Haptics investigated → decision: skip (see 04)

### Project hygiene
- [x] `docs/` folder, `AGENTS.md`, `CLAUDE.md`, working rules for LLMs
- [x] Dated backup `backups/2026-10-13/project/`; diagnostic tool sources in `tools/`
- [x] Wi-Fi network (LARAA) configured and boot block added

- [x] Mode switching from the pad when auto-started: Back+left Manual, Back+bottom Learn, Back+right Auto (2026-10-15; no on-screen confirmation until the HDMI UI exists; watch `servotest.log`)

- [~] Guided pad mapping test built (`tools/padmap`, VS Code task *QNX: pad mapping test (guided)*): records the exact report bytes for every control incl. 4 extra buttons -> `padmap.txt`; waiting for the owner to run it, then calibrate the mapping

- [x] Fallback: known-good controller setup saved (`backups/known-good-controller-2026-10-15/`: source, binary, mapping, restore steps)

## Pending — existing items
- [~] **Emergency stop** (2026-10-23): GPIO22 input with pull-down, e-stop task FIFO 60 polls at 1 kHz (20 ms debounce), latches, stops all motion, ignores pad/Auto/Learn/menu; reset = START+BACK held 2 s with the button released; red overlay on the screen; "Test the e-stop" on the Safety page (tested OK from the screen). **Button not wired/tested yet; safe-pose move waits for the owner's pose.** Details: 11 item 2
- [~] **URGENT gripper protection** (2026-10-23): grip stop (default 40°, presets 30/50/75°), close speed cap 30°/s, back-off 2° after reaching the stop, 3 s closing time limit, playback clamped; all editable on Settings > Gripper. **Not yet tried on the real gripper (no object!)**; current sensing still to do. Details: 11 item 0
- [ ] Test analog sticks on the real arm (low speed first); tune `PAD_DEAD` / minimum 15 %
- [ ] Test Learn → Auto end to end with the gamepad; test restored pose at start-up on the arm
- [x] Pi data backed up on 2026-10-15 (`backups/2026-10-13/pi/`); repeat after the next learned path
- [ ] Wi-Fi unreliable after reboots (set router 2.4 GHz channel to 1 or 6; or use the cable)
- [x] Auto-start `servotest -g -b` at boot — seen working after the Pi was restarted on 2026-10-23 (servotest, screen and dashboard all came up)
- [x] ADS1115 feedback removed from the code (no feedback for the stepper; open loop)
- [x] Stepper driver confirmed: A4988 (wiring + current-limit notes in 01-hardware.md)
- [ ] Verify A4988 microstep setting (MS1-MS3) and Vref/current for the motor; no homing/limit switch for the base
- [ ] No VPN on QNX (subnet router on another device if remote access is wanted)
- [ ] Optional: Blitz X-Input mode for rumble (needs manual's mode-switch steps)

## Pending — NEW: 7" HDMI display + on-screen UI (see [10-display-ui-plan.md](10-display-ui-plan.md))
- [x] Display detected by QNX: HDMI-A connected, **1024×600 @ 60 Hz**; Waveshare USB touch `0eef:0005` also seen
- [ ] Retire the SPI TFT (ILI9341): remove or compile out `tft.c` / display thread
- [x] Phase 0: HDMI test pattern confirmed by the owner (photo 2026-10-23): fits the panel, colours right, bitmap text too small. Fixed display blanking (wrong port in my restart + 1920x1080 forced; now 1024x600). See 10.
- [x] Phase 1 (2026-10-23): Dashboard drawn natively, live data from shared memory: joints, limits, grip stop, base steps + dial, speed, mode, Learn trail, Auto progress bar, pad, PCA9685, e-stop, unsaved flag
- [x] Phase 2 (2026-10-23): BACK opens the on-screen menu; Mode page switches Manual / Learn / Auto (QNX pulses + messages)
- [x] Phase 3 (2026-10-23): Settings page edits limits / home / max speed per joint, gripper protection and base soft limits; narrow-only and slower-only; refuses a limit past the joint's current position; Save writes `arm_config.txt`; Reset to factory per motor (tested Save from the screen)
- [~] Phase 4 (2026-10-23): System page (tasks + priorities, live control-task timing, IPs), Controller page (live buttons/sticks/triggers, pad name), help card (X). Still to do: stick dead zone / sensitivity settings (with controller calibration)
- [x] Phase 5: dashboard starts at boot and is kept on screen by armui.sh (post_start.~99.ui); display never sleeps; restarts the display service if it dies. Seen working after a restart on 2026-10-23.

## Decisions pending from the owner
1. Limits policy: may the UI **widen** limits beyond the factory values? (built narrow-only for now)
2. Touch: use the display's touchscreen too, or gamepad only? (touch currently disabled because `mtouch` is off)
3. Keep the SPI TFT code as an option, or delete it?
