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
| Top button | straight (home) pose |
| Bottom / right button | menu choices 1 / 2 |
| Back | menu / back (or `M` without a menu) |
| Start | stop |
Stick clicks and Home do not register on these pads.

## Analog (proportional) control
Stick/trigger deflection sets a per-axis `gain` (15 %–100 % of the current speed level, `PAD_MIN_GAIN`).
Dead zone ±40 of 128 (`PAD_DEAD`); direction on/off uses hysteresis (on > 55 `PAD_STICK_ON`, off < 35
`PAD_STICK_OFF`); triggers press above 110 and release below 60 (`PAD_TRIG_ON` / `PAD_TRIG_OFF`). Report
offsets and button masks are named `PAD_B_*` / `PAD_BTN_*` in `servotest.c`. D-pad, `H`, keyboard, serial/UDP and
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
