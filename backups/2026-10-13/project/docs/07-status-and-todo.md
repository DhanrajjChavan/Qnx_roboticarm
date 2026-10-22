# 07 — Status and to-do

_Last updated: 2026-10-12._

## Works (verified)
- Cross-build on Windows, deploy and run on the Pi.
- Both USB gamepads detected and delivering reports; program prints "Gamepad connected" for each.
- Settings persistence (`arm_state.txt`): save, restore, clamp — tested without moving the arm.
- PCA9685 servo driver initialises ("PCA9685 ready").

## Implemented but NOT yet tested on the real arm
- Proportional (analog) stick/trigger speed control and its feel (dead zone, minimum 15 %).
- Mapping of the HORI pad specifically (same layout as the Cosmic Byte, only report capture verified).
- Gamepad-driven Learn / Auto flow end to end.
- Restoring the saved pose at start-up without a visible jump.

## Wi-Fi status
- Worked live once; unreliable after reboots (WPA auth failures). Cable SSH is the dependable path. Details and ideas:
  06-pi-system-notes.md. Boot-time auto-connect is configured but NOT confirmed working.

## Known problems
- **TFT display stays white.** The ILI9341 ID register read returns nothing → Pi-to-display wiring is the
  suspect. Needs a clear photo or pin list of the Pi-end wiring (physical pins 17–24 block) before more
  software work. The display is optional; the main program runs without it.
- ADS1115 is reported "not responding" (not wired/powered, or address differs). Not used for control.
- No limit switch/encoder on the base: position is a step count only.
- Program is not started automatically at boot.
- No VPN client for QNX (see 06-pi-system-notes.md).

## Ideas / next steps (not started; ask the owner first)
0. Haptics: owner decided to skip for now (see 04-gamepad-input.md). Revisit only with the Blitz X-Input mode-switch steps.
1. Auto-start `servotest -g` at boot (add to `post_startup.sh`, after `mtouch` removal), with a safe delay.
2. Fix the TFT wiring, then verify with `tfttest`.
3. Optional: LED/line on the display showing which pad is connected.
4. Optional: soft "home the base" procedure or a limit switch for absolute base position.

## Decisions already made by the owner
- Joint limits must not be changed.
- Settings must survive restarts/boots.
- One gamepad is used at a time, but both must work.
