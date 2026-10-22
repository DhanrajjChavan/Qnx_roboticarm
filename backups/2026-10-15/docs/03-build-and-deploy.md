# 03 — Build and deploy

## Build (Windows host)
The QNX SDP is installed at `C:\Users\Dhanr\qnx800`. (`C:\QNX\QNX Software Center` is only the license manager.)

```bat
call C:\Users\Dhanr\qnx800\qnxsdp-env.bat
cd "D:\CodeLekho\projects\robotic arm\c\servotest"
make PLATFORM=aarch64le
```
Output: `build\aarch64le-debug\servotest`. Libraries: `-lm -lsocket -lhiddi`. Flags: `-Wall -g -O0 -fno-builtin`.
Keep the build warning-free.

From VS Code (`.vscode/tasks.json`): *QNX: build (aarch64le)*, *QNX: deploy to Pi*,
*QNX: stop controller on Pi*, *QNX: deploy and run on Pi* (runs `sudo ./servotest -g` over an interactive SSH),
*QNX: clean*. Deploy first stops the auto-started copy (`sudo slay -f servotest`), otherwise two copies would fight
over the servos/pad and `scp` would fail with "unable to open".

## Deploy
The Pi is at `169.254.251.3` (direct cable, link-local), user `qnxuser`.

Interactive / VS Code tasks (OpenSSH on Windows needs a MAC override or you get "Corrupted MAC"):
```
scp -o MACs=hmac-sha2-256 build\aarch64le-debug\servotest qnxuser@169.254.251.3:servotest
ssh -t -o MACs=hmac-sha2-256 qnxuser@169.254.251.3 "chmod +x servotest && sudo ./servotest -g"
```
(`ssh -m hmac-sha2-512` also works.)

Non-interactive (used by AI agents; no password prompt possible with OpenSSH):
```
plink -ssh -batch -pw qnxuser -hostkey SHA256:10wdWpEoxTSTYaMK/sxETrJHxoFuGiAXfaJjYtEfp1E qnxuser@169.254.251.3 "<command>"
pscp  -batch -pw qnxuser -hostkey SHA256:10wdWpEoxTSTYaMK/sxETrJHxoFuGiAXfaJjYtEfp1E <local> qnxuser@169.254.251.3:<remote>
```
`plink`/`pscp` are PuTTY tools (in `C:\Program Files\PuTTY`). The host key above is the Pi's ed25519 key;
if it changes (re-flashed SD card), verify before trusting a new one.

## Gotchas
- `pscp` fails with "unable to open" if the old `servotest` is still running: `sudo slay -f servotest` first.
- Run the program with `sudo` (root) — see [06-pi-system-notes.md](06-pi-system-notes.md).
- The Windows folder is not a git repo, so there is no history; make a copy before large edits.
- Do not run the arm-moving program just to "test" while someone is near the arm. Prefer tests that do not
  move servos (speed-level change, `hidprobe`, start/stop).

## Helper test programs on the Pi (home directory, not in this repo)
`hidprobe` (prints raw HID reports from every pad), `hidinit`, `hidmap`, `tfttest`, `bbtest`, `idtest`
(display experiments). They are throwaway diagnostics.
