# 06 — Raspberry Pi / QNX system notes

## Access
- Host `169.254.251.3` (hostname `qnxpi`), user `qnxuser`, password `qnxuser` (default development
  image credentials, set up and confirmed by the owner). `qnxuser` is in groups sudo, screen, gpio, spi, i2c;
  **`sudo` is passwordless**. Do not reuse this on a network-exposed device.
- OS: `QNX qnxpi 8.0.0 ... RaspberryPi4B aarch64le`. Shell tools are BusyBox (`ps` has few options; use
  `pidin`).

## Filesystems
| Mount | Type | Notes |
|---|---|---|
| `/` | `ifs` | boot image, read-only/RAM; edits here do NOT persist |
| `/usr` | qnx6 (`/dev/hd0t178`) | persistent; **`/system/etc` is the same content as `/usr/etc`** |
| `/data` | qnx6 (`/dev/hd0t179`) | persistent, mostly empty |
| `/boot` | FAT16 | `config.txt`, device tree, `qnx_sdp.ifs`, wpa config |
To change startup behaviour persistently, edit `/usr/etc/startup/post_startup.sh` (backup first).

## Startup
`/system/etc/startup/post_startup.sh` starts hardware services in order (screen, io-hid, sensors, network,
VNC...). Modifications so far: **`mtouch` start line commented out** (see
[04-gamepad-input.md](04-gamepad-input.md)). The arm program is **not** auto-started at boot; it is started
by hand.

## Handy commands
```
pidin ar | grep -E "usb|hid|servotest"     # what is running
sudo slay -f servotest                      # stop the program
usb -v                                      # USB tree
sudo hidview                                # HID devices
sudo slog2info | tail -40                   # system log
i2cdetect isn't present; the program reports "PCA9685 ready." / "ADS1115 not responding" on start
```
Clock: the Pi has no RTC, so file timestamps show 1970 after boot unless network time is set. Harmless.

## Screen / display stack
QNX `screen` and `fullscreen-winmgr` run for the HDMI output; the SPI TFT is unrelated to them and is driven
directly by the arm program through `io-spi`.
