# 09 — Checklist: done and pending

_Last updated: 2026-10-15. Legend: [x] done and verified, [~] done but not fully verified, [ ] pending._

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

## Pending — existing items
- [ ] Test analog sticks on the real arm (low speed first); tune `PAD_DEAD` / minimum 15 %
- [ ] Test Learn → Auto end to end with the gamepad; test restored pose at start-up on the arm
- [ ] **Back up Pi data** (`arm_record.bin`, `arm_state.txt`, `post_startup.sh`) — Pi was unreachable at last backup
- [ ] Wi-Fi unreliable after reboots (set router 2.4 GHz channel to 1 or 6; or use the cable)
- [ ] Auto-start `servotest -g` at boot
- [ ] ADS1115 pot feedback reports "not responding" (not wired/powered or wrong address)
- [ ] Stepper driver model/wiring not confirmed (needed for exact connection guidance)
- [ ] No VPN on QNX (subnet router on another device if remote access is wanted)
- [ ] Optional: Blitz X-Input mode for rumble (needs manual's mode-switch steps)

## Pending — NEW: 7" HDMI display + on-screen UI (see [10-display-ui-plan.md](10-display-ui-plan.md))
- [x] Display detected by QNX: HDMI-A connected, **1024×600 @ 60 Hz**; Waveshare USB touch `0eef:0005` also seen
- [ ] Retire the SPI TFT (ILI9341): remove or compile out `tft.c` / display thread
- [ ] Phase 0: HDMI "hello" test — a window drawn through QNX Screen (no arm movement)
- [ ] Phase 1: dashboard showing every detail (mode, joint angles, limits, base steps, speed, recording, pad, drivers, IP/Wi-Fi, errors)
- [ ] Phase 2: gamepad-driven menu to select mode (Manual / Learn / Auto) and run/stop
- [ ] Phase 3: limits editor per motor with safe bounds, persistence (`arm_limits.txt`), reset to factory
- [ ] Phase 4: settings page (default speed, stick dead zone/sensitivity, key help) and system page (IP, Wi-Fi, uptime)
- [ ] Phase 5: boot straight into the UI (kiosk), no desktop launcher on top

## Decisions pending from the owner
1. Limits policy: may the UI **widen** limits beyond the factory values, or only narrow them? (plan assumes narrow-only by default, with an "advanced" unlock to widen up to the servo's 0–180° range)
2. Touch: use the display's touchscreen too, or gamepad only? (touch currently disabled because `mtouch` is off)
3. Keep the SPI TFT code as an option, or delete it?
