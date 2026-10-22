# Known-good controller setup (saved 2026-10-15)

This is the version the owner confirmed was **working fine** with the gamepad before the mode-button shortcuts
(Back + left/bottom/right) were added and before the guided pad calibration. Keep it as a fallback.

Contents
- `project/` — complete source of that version (`src/servotest.c`, `tft.c`, `tft.h`, `Makefile`). It differs from the
  working copy only by the four "Back + button picks the mode" lines in `pad_report()`.
- `servotest-aarch64le` — compiled binary of exactly this source (built 2026-10-15, warning-free).

## What this version does with the pad (from `pad_report()` in servotest.c)
Supported pads: Cosmic Byte Ares `2563:057a` and Cosmic Byte Blitz Tri-Mode (shows as `0d22:0c31`), 27-byte report.

| Control | Report bytes | Action |
|---|---|---|
| Left stick X (b3) | left/right | base left (`O`) / right (`P`) |
| Left stick Y (b4) | up/down | shoulder up (`W`) / down (`S`) |
| Right stick Y (b6) | up/down | elbow `E` / `Q` |
| Right stick X (b5) | right/left | wrist 2 `A` / `D` |
| D-pad (b2 hat 0..7, 8 = none) | up / down | wrist 1 `Z` (up) / `C` (down) |
| RT (b18) / LT (b17) | analog | gripper open `X` / close `V` (on above 110, off below 60) |
| b0 bit 0x08 (top button) | | straight pose `H` |
| b0 bit 0x10 / 0x20 (LB / RB) | | speed - / + |
| b0 bit 0x02 / 0x04 (bottom / right) | | menu items 1 / 2 (only in terminal menus) |
| b1 bit 0x01 ("Back") | | `M` (Manual) |
| b1 bit 0x02 ("Start") | | space = stop (also leaves Auto) |

Tuning constants in this version: stick on above 55 / off below 35 (of 128); analog dead zone `PAD_DEAD` = 40; analog
speed 15 %–100 % of the speed level; keyboard/UDP/serial moves always full speed.

Which physical button is "Back"/"Start" on the Blitz was never confirmed — that is what the guided test
(`tools/padmap`) is for.

## How to go back to this version
Option A — use the prebuilt binary (fastest):
```
plink -batch -pw qnxuser -hostkey <host key> qnxuser@169.254.251.3 "sudo slay servotest"
pscp  -batch -pw qnxuser -hostkey <host key> servotest-aarch64le qnxuser@169.254.251.3:/data/home/qnxuser/servotest
plink ... "chmod +x /data/home/qnxuser/servotest; sudo on -d sh -c 'cd /data/home/qnxuser; exec ./servotest -g -b > servotest.log 2>&1 < /dev/null'"
```
(the host key and full commands are in docs/03-build-and-deploy.md). It will also be used by the boot auto-start.

Option B — rebuild from source: copy `project/src/servotest.c` over `src/servotest.c` in the main project, then run the
VS Code task *QNX: deploy and run on Pi* (or build + deploy by hand).

Settings (`arm_state.txt`), the recorded path (`arm_record.bin`) and the limits are NOT part of the controller code and
stay as they are on the Pi when you switch versions.
