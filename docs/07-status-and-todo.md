# 07 — Status and to-do

_Last updated: 2026-12-10._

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

## Code clean-up of 2026-12-10 (needs a build + run check on the Pi)
Readability refactor with no intended behaviour change: named constants for GPIO registers and gamepad
report fields, designated initialisers for the axis table, `main()` split into helpers, `-h` option and UDP
port validation, gamepad callback now reads `menu` under `g_lock`, `+`/`-` added to the help text, root
`README.md`, `.gitignore`, build output removed from git. Only checked with a host syntax check against stub
QNX headers, because `qcc` was not available. **Rebuild with `make` and do a non-moving start/stop test.**

## Known problems
- **TFT display stays white.** The ILI9341 ID register read returns nothing → Pi-to-display wiring is the
  suspect. Needs a clear photo or pin list of the Pi-end wiring (physical pins 17–24 block) before more
  software work. The display is optional; the main program runs without it.
- ADS1115 is reported "not responding" (not wired/powered, or address differs). Not used for control.
- No limit switch/encoder on the base: position is a step count only.
- Program is not started automatically at boot.

## Ideas / next steps (not started; ask the owner first)
1. Auto-start `servotest -g` at boot (add to `post_startup.sh`, after `mtouch` removal), with a safe delay.
2. Fix the TFT wiring, then verify with `tfttest`.
3. Optional: LED/line on the display showing which pad is connected.
4. Optional: soft "home the base" procedure or a limit switch for absolute base position.

## Decisions already made by the owner
- Joint limits must not be changed.
- Settings must survive restarts/boots.
- One gamepad is used at a time, but both must work.
