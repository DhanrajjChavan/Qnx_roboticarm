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
[04-gamepad-input.md](04-gamepad-input.md)). The arm program **is auto-started at boot** (see below).

## Handy commands
```
pidin ar | grep -E "usb|hid|servotest"     # what is running
sudo slay -f servotest                      # stop the program
usb -v                                      # USB tree
sudo hidview                                # HID devices
sudo slog2info | tail -40                   # system log
i2cdetect isn't present; the program reports "PCA9685 ready." 
```
Clock: the Pi has no RTC, so file timestamps show 1970 after boot unless network time is set. Harmless.

## Screen / display stack
QNX `screen` and `fullscreen-winmgr` run for the HDMI output; the SPI TFT is unrelated to them and is driven
directly by the arm program through `io-spi`.

## Wi-Fi (added 2026-10-12) — PARTIALLY WORKING, see status
- Radio: Broadcom (`bcm0`, driver `qwdi`). Home network **LARAA** (WPA2, 2.4 GHz). Router: 192.168.1.1.
- **The system overwrites `/data/var/etc/settings/wpa_supplicant.conf` from `/boot/wpa_supplicant.conf` at every boot.**
  Our network is therefore kept in a private root-only file: `/data/var/etc/settings/arm_wifi.conf`
  (backup `.bak`). Do not put the password in `/boot` (FAT, world-readable).
- Boot: block `post_start.~98.wifi` at the end of `/usr/etc/startup/post_startup.sh` (backups `.bak` .. `.bak5`):
  stop old wpa_supplicant, `ifconfig bcm0 down/up`, start `wpa_supplicant-2.11 -B -D qwdi -i bcm0 -c arm_wifi.conf`,
  then plain `dhcpcd` (ALL interfaces). Never run `dhcpcd bcm0` alone at boot: that daemon only serves bcm0 and
  the cable then gets no IPv4 address. **`-D qwdi` is mandatory.**
- Observed behaviour: association and DHCP worked live once (IP 192.168.1.41, SSH from the laptop OK). After
  later reboots the radio scans but fails WPA authentication repeatedly (`CONN_FAILED`, `reason=3`, router AP
  on channel 9 / 2452 MHz) or associates without passing traffic. Trying explicit `proto=RSN/CCMP/ieee80211w=0`
  did not help. Unresolved: suspects are weak signal at the Pi's location, channel/regulatory-domain handling in
  the Broadcom firmware, or router-side limits. Ideas: set the router's 2.4 GHz channel fixed to 1 or 6, move
  the Pi closer, try a USB Wi-Fi/Ethernet adapter, or use the cable.
- **Reliable access: Ethernet cable**, `169.254.251.3` (needs `dhcpcd` running on genet0). If the cable has no
  IPv4, SSH via IPv6 link-local: `fe80::e65f:1ff:fed5:eacd%<laptop-interface-index>` (Pi cable MAC E4:5F:01:D5:EA:CD).
- Router admin (192.168.1.1, Boa-based "HGU") lists only Wi-Fi clients at `/admin/wlstatbl.asp`; credentials are
  held by the owner, not stored here.
- **VPN/Tailscale:** no QNX build exists and the image has no VPN client. Use a Tailscale *subnet router* on
  another always-on device on the same LAN to reach the Pi remotely.
- **Never use `sudo shutdown -b`**: it halted the Pi (needed a power cycle). Never `slay dhcpcd` over SSH.

## Auto-start of the arm controller (added 2026-10-15)
- Block `post_start.~99.arm` at the end of `/usr/etc/startup/post_startup.sh` (backup of the file before: `.bak6`).
  It waits for `/dev/io-hid/io-hid` and `/dev/i2c1`, then runs `servotest -g -b` from `/data/home/qnxuser`
  (so `arm_record.bin` / `arm_state.txt` are found), logging to `servotest.log` (previous run: `servotest.log.old`).
- `-b` = boot mode: does not read stdin (which is `/dev/null` at boot; without it the program would exit at once).
- **On every power-up the servos are driven to the pose saved in `arm_state.txt`** (that is the "settings stay the same"
  behaviour). Keep the arm area clear when powering on.
- Disable: `touch /data/home/qnxuser/.no_autostart` (delete the file to enable again). Stop the running copy:
  `sudo slay -f servotest`. Not restarted automatically if it crashes (a crash loop would move the arm unexpectedly).
- Readings (positions, mode messages) go to `servotest.log`; follow it with the VS Code task *QNX: watch controller log (Pi)* or `tail -f /data/home/qnxuser/servotest.log`. There is no on-screen display until the HDMI UI is built.
- Restarting by hand over SSH: a plain `... &` is killed when the SSH session ends. Use
  `sudo on -d sh -c "cd /data/home/qnxuser; exec ./servotest -g -b > servotest.log 2>&1 < /dev/null"`.
  `pidin | grep servotest` is unreliable here; check that `servotest.log` keeps changing (or use the log task).
- When developing: the VS Code deploy tasks stop the auto-started copy first; do not run a second copy by hand.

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

- Starting armui.sh by hand over SSH: use `sudo nohup on -d sh /data/home/qnxuser/armui.sh > /dev/null 2>&1 < /dev/null`. Plain `on -d` (even with `trap '' HUP` in the script) was killed after the SSH session ended. At boot this does not apply.
