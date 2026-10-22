# 04 — Gamepad input

Start with `sudo ./servotest -g`. Either supported pad (or both) can be plugged in; they are used one at a
time in practice. The program connects to `io-hid` through `libhiddi` and attaches to each supported pad's
27-byte input report (~125 Hz).

## Supported pads
`pad_supported()` in `servotest.c` lists them (constants `PAD_*`, `PAD2_*`):
- ShanWan / Cosmic Byte Ares `2563:057a`
- HORI Gamepad `0d22:0c31`
Unknown HID devices are logged as ignored. To add a pad, verify with `hidprobe` that it uses the same layout.

## Report layout (27 bytes)
```
b0  buttons: 01 left, 02 bottom, 04 right, 08 top, 10 LB, 20 RB, 40 LT, 80 RT
b1  buttons: 01 Back, 02 Start
b2  D-pad hat (0 up, 2 right, 4 down, 6 left, 8 none; 15 on the HORI pad = none)
b3 b4  left stick X, Y      b5 b6  right stick X, Y     (0x80 = centre, 0 = left/up)
b17 b18  LT / RT analog
```

## Mapping
| Control | Action |
|---|---|
| Left stick X / Y | base / shoulder |
| Right stick Y / X | elbow / wrist 2 |
| D-pad up/down | wrist 1 |
| LT / RT | gripper close / open (analog) |
| LB / RB | speed − / + |
| Top button (Y) | straight pose (uses each joint's `home`; gripper unchanged) |
| Left button (X) | **home pose** (added 2026-10-23): shoulder 110, elbow 10, wrist 1 180, wrist 2 95, base step 0; gripper unchanged. Stored as `homepose` in `arm_config.txt`, clamped to the live limits. In menu mode X = help instead |
| Bottom / right button | menu choices 1 / 2 |
| Back | menu / back (or `M` without a menu) |
| Start | stop (also leaves Auto) |
| (removed 2026-10-23) Back + left / bottom / right | **mode, when started at boot (no terminal menu):** Back + left = Manual, Back + bottom = Learn (records a NEW path, erases the old one), Back + right = Auto (runs the saved path in a loop). Back alone = Manual. Start or Back leaves Auto. |
Stick clicks and Home do not register on these pads.

> **Fallback copy:** the controller setup that was confirmed working (before the Back+button mode shortcuts) is saved
> in `backups/known-good-controller-2026-10-15/` (source + prebuilt binary + mapping table + how to restore).

> **Shoulder/elbow rename (2026-10-23):** left stick Y (W/S) now moves the real shoulder = the 2-servo joint (ch 0/1); right stick Y (E/Q) moves the real elbow = ch 2. Before, these two were the other way round.

> **BACK opens the on-screen menu (2026-10-23):** while it is open the sticks do not move the arm; D-pad moves, A selects, B goes back, LB/RB switch motors on Settings, START always stops. Modes are chosen on the Mode page. Without the screen program BACK still means Manual.

## Analog (proportional) control
Stick/trigger deflection sets a per-axis `gain` (15 %–100 % of the current speed level). Dead zone ±40 of
128 (`PAD_DEAD`); direction on/off uses hysteresis (on > 55, off < 35). D-pad, `H`, keyboard, serial/UDP and
Auto playback always run at full speed (gain 1). Gains are set in `pad_report()` under `g_lock`; the on/off
key events still travel through a pipe to the main loop as command bytes.

## Required Pi setup (already done, persistent)
- `io-hid` must run (it does, started by the system) and the program must run as **root**
  (`/dev/io-hid` is not accessible to `qnxuser`).
- **`mtouch` must NOT run.** QNX's touchscreen driver (`mtouch`, started from `post_startup.sh`) claims every
  HID device; symptom is `hidd_report_attach` returning `16` (EBUSY) and no data. It is disabled by commenting
  out the `mtouch -c ... -r` line in `/system/etc/startup/post_startup.sh` (= `/usr/etc/startup/post_startup.sh`,
  persistent). Backup: `post_startup.sh.bak` in the same folder. If pads stop working, check
  `pidin ar | grep mtouch` first; `sudo slay mtouch` is the immediate fix.

## Diagnostics
```
usb -v                 # lists USB devices (look for 2563:057a, 0d22:0c31)
sudo hidview           # lists HID devices known to io-hid
sudo ./hidprobe        # prints raw reports for ~12 s (attach rc must be 0)
sudo slog2info | grep -i hid
```

## Haptic feedback / rumble (investigated 2026-10-12)
Test tools live on the Pi in `/home/qnxuser` (sources are in `tools/` in this repo): `hapticprobe`
(lists output/feature reports, sends patterns), `usbrumble` (direct USB interrupt-OUT writes; needs `io-hid`
stopped and restarted with `io-hid -dusb; chown 36 /dev/io-hid/io-hid`), `nsrumble` (Switch Pro Controller).

| Pad | Result |
|---|---|
| HORI `0d22:0c31` | Only an 8-byte vendor output report (page 0xFF00, usage 0x2621). Single-byte sweep, 8 common rumble formats (Xbox/PS3-style) through the HID layer AND directly to the interrupt OUT endpoint: **no vibration felt**. Probably no motor control in this HID mode. |
| Cosmic Byte `2563:057a` | Not tested for rumble yet. |
| Nintendo Pro Controller `057e:2009` | **Rumble works** (felt by the owner) via `libhiddi`: attach OUTPUT reports with id 0x80 / 0x01 / 0x10; send handshake `0x80: 02`, `0x80: 04`, then rumble through report 0x10 with a payload **without** the report-id byte: `[counter&0x0f][4 bytes left][4 bytes right]`. Tested bursts `28 88 60 61`, `c2 c8 03 72`, `74 be bd 6f` (which of these buzzed is not recorded; neutral = `00 01 40 40`). Sub-command 0x30 (player LEDs) and 0x48 (enable vibration) go through report 0x01. **But the Pro Controller still delivers no input reports** on QNX (no events after handshake; `hidd_get_report` polling returns a constant `00 88 80 80 80 80 ...`). |

Consequence: haptics are possible only on the Pro Controller, which cannot yet be used as the input device.
Not yet added to `servotest.c`.

### Decision (2026-10-12): no haptics for now
Owner chose to keep the Cosmic Byte **Blitz Tri-Mode** (shows up on the Pi as HORI `0d22:0c31`) as the main
controller **without vibration**. In its default plain-HID mode it ignores output writes (every send blocks ~2 s
and nothing vibrates). Rumble probably needs its X-Input mode, which would need a direct-USB (libusbdi) gamepad path
in `servotest.c`; the mode-switch steps for the Blitz are unknown.
**Warning:** one button combination tried on the pad put it into its Jieli bootloader (`4c4a:2342 "BR23UBOOT1.00"`,
USB mass storage). Unplug and replug WITHOUT holding buttons to recover; never write files to it. Do not try random
button combinations; get the steps from the Blitz manual first.
