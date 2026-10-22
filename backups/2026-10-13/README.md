# Backup 2026-10-13

- `project/` — copy of src/, docs/, tools/, Makefile, .vscode/, AGENTS.md, CLAUDE.md, Eclipse project files.
- `pi/` — pulled from the Pi on 2026-10-15 (cable): `arm_record.bin`, `arm_state.txt`, `post_startup.sh` (+ `.original`).

## Still to pull from the Pi (when it is reachable)
```
pscp -batch -pw qnxuser -hostkey SHA256:10wdWpEoxTSTYaMK/sxETrJHxoFuGiAXfaJjYtEfp1E ^
  qnxuser@169.254.251.3:/home/qnxuser/arm_record.bin  pi/
  ... arm_state.txt
```
`arm_record.bin` (the learned path, ~1249 samples at last check) exists ONLY on the Pi. Also worth copying:
`/usr/etc/startup/post_startup.sh` (+ `.bak` = original). NOT copied on purpose: `/data/var/etc/settings/arm_wifi.conf` (contains the Wi-Fi password).
