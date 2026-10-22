# 11 — Priority roadmap (owner's priorities, set 2026-10-22)

**Reminder protocol:** at the start of every session the AI shows the OPEN items below (short list) and asks which one to
work on. Update the status here whenever something moves. Legend: [ ] pending, [~] in progress, [x] done.
Effort: S = under an hour, M = a session, L = several sessions.

## Owner's priority list (in the owner's words, then my suggested order)
1. RTOS: tasks, scheduling and RTOS concepts, "as much as possible" — **most important**
2. Limits on all joints
3. Emergency stop
4. Display (7" HDMI) + on-screen UI
5. Gripper movement: reduce step size
6. Controller calibration

### Suggested working order (adjustable)
| # | Item | Why this position |
|---|---|---|
| 0 | **Gripper protection (URGENT, see item 0)** | a gripper servo's gears were already destroyed by stalling against a thick object; prevent a repeat before anything else |
| 1 | RTOS architecture (design + skeleton) | owner's top priority; everything else becomes a task in it |
| 2 | Emergency stop (software button, see item 2) | safety; built as the highest-priority event-driven task of the new design |
| 3 | Controller calibration | quick, needs the Pi + pad; the UI menus depend on correct buttons |
| 4 | Gripper fine control (step size) | belongs with item 0 |
| 5 | Limits on all joints (+ soft limits for the base) | needs the config/limits plumbing; the UI edits them |
| 6 | Display + UI (phases 0–5, see 10) | biggest; uses everything above |

---

## 0. Gripper protection (anti-stall)  [~] (S–M)  — URGENT, owner 2026-10-22
**Incident:** a gripper servo was destroyed. The arm was picking a slightly thick object; the gripper kept being commanded to
close (the program moved it "more steps" than the object allowed), the servo pushed against the object without being able to
move, and its gears broke. The arm has NO position or current feedback for the gripper, so the program cannot know that the
fingers have touched the object — the commanded angle simply keeps running ahead of the real one and the servo keeps pushing.

Why it happens in the code today: LT/`V` closes by driving the commanded angle down towards `GRIPPER_MIN` (10 deg) at up to
150 deg/s, and Auto/Learn playback replays recorded gripper angles. Nothing stops the command at the object's width.

Protection layers (do the software ones first, hardware sensing is the real fix):
- [x] (2026-10-23, default 40°, presets 30/50/75°, Settings > Gripper) **Grip-stop angle:** a runtime-adjustable "closed on object" limit for the gripper; closing never commands past it.
      Quick presets for object size (small / medium / large) selectable from the pad/UI; default = conservative (not 10 deg).
- [~] (close speed capped at 30°/s; fine mode still to do) **Slow close + small steps:** much lower gripper close speed and a fine-adjust mode (see item 5) so the operator stops in time.
- [x] (2026-10-23, 2° default) **Squeeze budget / back-off:** after closing stops (trigger released, or the commanded travel reaches the stop), back the
      command off 1–3 deg to relieve load; never hold the servo at/after stall.
- [x] (2026-10-23, 3 s default) **Time limit:** if close is held continuously longer than N seconds, stop and warn.
- [~] (recorded angles clamped to the live limits incl. grip stop; speed cap in playback not checked) **Playback safety:** Auto/Learn clamp the recorded gripper angles to the grip-stop and never exceed the close speed limit.
- [ ] **Hardware (recommended):** current sensing on the gripper servo supply (e.g. INA219/INA226 on I2C — NOTE the INA219 default
      address 0x40 clashes with the PCA9685; set A0/A1 for 0x41+) -> a stall threshold stops closing and backs off. Optional:
      compliant/rubber finger pads, a metal-gear servo with a torque limit, or a servo with built-in current limiting.
- [~] Grip-stop angle shown on the display and a toast at every stop/timeout; no log file yet.
Needs from the owner: servo model, the gripper's angle when closed empty / on a typical object, which direction closes
(code: trigger RT/`X` opens = angle up, LT/`V` closes = angle down), the thickest object you pick, the desired close speed.
**Do not test closing on a real object until this is in place.**

## 1. RTOS: tasks, scheduling, real-time concepts  [ ] (L)
QNX is a true RTOS; `servotest` already uses SCHED_FIFO threads, mutexes and `clock_nanosleep` periods. Goal: restructure it
as an explicit set of real-time **tasks** and use as many RTOS mechanisms as makes sense, and *measure* them.

Proposed task set (name, priority, release, deadline):
| Task | Prio | Release | Deadline / budget |
|---|---|---|---|
| `estop` | 60 | event (GPIO edge interrupt -> pulse) | stop within 5 ms |
| `stepper` | 50 | periodic / step timer | step edge jitter < 100 µs |
| `control` | 40 | periodic 100 Hz (10 ms) | finish < 3 ms |
| `pad_input` | 30 | event (HID report ~125 Hz) | handle < 2 ms |
| `ui` | 20 | periodic 30 Hz | frame < 30 ms |
| `persist` / `logger` | 10 | periodic 2 Hz / on demand | best effort |
| `watchdog` | 55 | periodic 50 ms, checks heartbeats of the others | trips e-stop on a missed heartbeat |

Concepts to implement and demonstrate (tick when done):
- [ ] Task table (struct per task: name, priority, period, deadline, stack, CPU affinity) and one `task_create()` helper
- [ ] Periodic tasks driven by **timers + pulses** (`timer_create`, `SIGEV_PULSE`, `MsgReceive`) instead of sleeping loops
- [x] **Message passing** (2026-10-23): screen -> servotest commands via name_attach/MsgSend/MsgReceive/MsgReply (command task, FIFO 25)
- [x] **Pulses** (2026-10-23): servotest -> screen button presses while the menu is open (MsgSendPulse); e-stop pulse still to do
- [x] **Shared memory** (2026-10-23): live arm state /arm_state with a seqlock (no lock shared between processes)
- [ ] **Hardware interrupt** handling for the e-stop GPIO (`InterruptAttachEvent`) — or a fast polling task if IRQ is not practical
- [ ] **Priority inheritance** mutexes (`PTHREAD_PRIO_INHERIT`) on the shared state; document and demo priority inversion
- [ ] **Condition variables / semaphores / message queues** where a task waits for work
- [ ] **Watchdog task** with per-task heartbeats and a safe-state action
- [ ] **Timing measurement:** `ClockCycles()` per task: period, execution time, jitter, deadline misses, CPU load
- [ ] **Task monitor screen** on the HDMI UI (see item 4) showing those numbers live
- [ ] CPU affinity (`ThreadCtl(_NTO_TCTL_RUNMASK)`): e.g. stepper + estop on core 3, UI on core 0
- [ ] Tracing with QNX tools (`tracelogger`, IDE System Profiler) to *see* the scheduling
- [~] Split into processes: the screen is its own process (armui.sh + uidash) talking to servotest by shm, pulses and messages
- [ ] Optional: adaptive partitioning budgets if the image supports it
- [ ] Docs: update 02-software-architecture.md; a "RTOS concepts used" table mapping concept -> where in the code
Rules: keep the command-byte protocol working; keep limits/speeds unchanged; test each step without moving the arm first
(dry-run flag, see suggestions).

## 2. Emergency stop  [~] (M)  — SPEC from the owner, 2026-10-22
**Decision:** do NOT cut the motor power. It is a **software e-stop** with a single **normally-open push button**:
- Wiring: button between a Pi GPIO input and **3.3 V** (not 5 V!), input with the internal **pull-down**; pressed = pin goes **HIGH**.
  Put ~330 ohm–1 kohm in series with the pin. Suggested pin GPIO22 (header pin 15), 3.3 V on header pin 17, any GND.
  (Fail-safe note: a normally-open button cannot detect a broken wire. Optional later: a second NC contact or a dedicated
  "button wired" check. Owner chose normally-open.)
- Behaviour when the pin goes high:
  1. The e-stop is the **highest-priority task** in the system (prio above stepper/control/UI; event or fast-poll driven,
     debounced ~20 ms, reaction target < 5 ms).
  2. Stage 1 — **STOP EVERYTHING:** all other tasks stop commanding motion; base step rate to 0; servos frozen at the last
     commanded angle; pad, Auto, Learn and menu commands are ignored; state = `ESTOP`.
  3. Stage 2 — **go to the safe position:** a controlled, limit-checked, slow move to the **safe pose**, joint order and gripper
     behaviour to be defined (see below), then hold there in state `ESTOP_SAFE`.
  4. Stays stopped (even across a power cycle if the button is held) until a deliberate **reset** (e.g. button released + hold
     Start+Back 2 s); the reset does not move the arm.
- Visible everywhere: big red banner on the HDMI UI, log line with timestamp and the pose at the moment of the stop.
- [x] Safe pose (owner 2026-10-23): **the home pose** (X button pose: shoulder 110, elbow 10, wrist 1 180, wrist 2 95, base step 0),
      gripper left as it is. Stage 2 is active: after the stop the arm moves there at speed level 2 (all joints and the base
      together), then holds (`ESTOP_SAFE`). Stored as `homepose` in arm_config.txt, NOT in the limits.
- [~] Safe-move rules: slow (level 2) [x]; second press aborts the move and freezes [x]; gripper never moved [x];
      joint ordering (to avoid dragging through the table) not done — all joints move together; tell me an order if needed.
- [x] (2026-10-23, GPIO22, e-stop task FIFO 60 at 1 kHz, 20 ms debounce, latch, START+BACK 2 s reset, red overlay, "Test the e-stop" on the Safety page — tested from the screen; **button itself not wired/tested yet**) GPIO input with pull-down via the BCM2711 pull-up/down registers (mmap, like the other GPIO code), polled by the e-stop task
      at 1 kHz (or an interrupt via `InterruptAttachEvent` if practical).
- [ ] Watchdog: if any task misses its heartbeat, the same stop is triggered.
- [ ] Gamepad shortcut (e.g. Back+Start) and pad-lost-while-moving trigger the same latched stop.
- [ ] Test plan without moving the arm first (dry-run mode), then with motors un-powered, then live at low speed.
- Optional (owner may skip): GPIO outputs to the A4988 EN pin and the PCA9685 OE pin so the drivers can also be disabled by software.
Caveat to remember: a software stop relies on the Pi and the program being alive; the watchdog and the highest priority reduce the
risk but are not a substitute for a hardware cut-off if one is ever needed.

## 3. Controller calibration  [~] (S–M)
- [x] Guided capture tool built (`tools/padmap`, VS Code task) and run once (run 1 had sensor-noise errors -> redo)
- [ ] Re-run the guided test (corrected tool is deployed) when the Pi cable is connected
- [ ] Decode: face buttons, bumpers/triggers, 4 extra buttons (which is Back/Start/Home), stick axes and directions
- [ ] Calibrate: stick centre offsets, min/max, dead zone, trigger thresholds (use the per-button pressure bytes b7–b18)
- [ ] Per-pad profile file (so Blitz and Ares can have different mappings); keep `backups/known-good-controller-*` as fallback
- [ ] Fix mode shortcuts (Back+left/bottom/right) once the real Back button is known
- Known so far: left stick X=b3, Y=b4; right stick X=b5, Y=b6; stick clicks b1 bit 04/08; D-pad hat in b2 (0/2/4/6, 0f=none);
  face buttons in b0 (X 01, A 02, B 04, Y 08); b19–26 are motion-sensor noise (ignore)

## 4. Display (7" HDMI) + UI  [~] (L) — plan in 10-display-ui-plan.md
- [x] UI design preview (2026-10-22): orange/white/black theme, dashboard + mode + limits + gripper + controller + safety + system/RTOS pages, gamepad navigation. File: `docs/ui-preview/arm-control-screen.html` (artifact https://claude.ai/artifact/Nc7bxdav6hdbWKaV4GZr7u). v4 (2026-10-22): Settings tab per motor, real-controller support (browser Gamepad API + button mapping), drivable simulated arm, Learn records a trail and Auto replays it, on-screen help (H). **On the Pi:** the same screen will be drawn natively by servotest (QNX Screen + C, no browser on the image as far as known); servotest already auto-starts at boot (post_start.~99.arm), so the UI runs at boot automatically once built. Needs the Pi cable to build/test.
- [x] Phase 0 test pattern, [x] 1 live dashboard (Learn trail, Auto progress, base dial), [x] 2 menu + Mode page by pad, [x] 4 Controller (live input) / Safety (e-stop test) / System (live timing, IPs) pages + help card, [x] 5 starts at boot (seen after a restart 2026-10-23)
- [x] 3 editing in Settings (limits, home, speeds, gripper protection, base soft limits) with Save / Reset to factory (2026-10-23; tested from the screen with pulses — owner still to try with the real controller)
- [ ] Retire the SPI TFT code
- [~] Task monitor: System page shows priorities and live control-task timing; per-task numbers for every task come with item 1
- Decisions needed: limits narrow-only vs widen, touch yes/no, keep TFT code

## 5. Gripper: reduce movement step size  [ ] (S) — part of item 0
- [ ] Owner confirmed the need: smaller steps / finer, slower gripper movement (and see the incident in item 0)
- [ ] Options (can combine): lower close speed (`GRIPPER_MAX_DPS` is 150 deg/s today; owner explicitly asked to change gripper
      movement), **fine mode** (each tap ~1 deg, or a held fine button ~15–20 deg/s), nonlinear trigger curve (small pull = very slow)
- [ ] Optional: remember gripper presets (open / object sizes)
- Needs: desired fineness (e.g. 1 deg per tap?), max close speed wanted

## 6. Limits on all joints  [~] (M)
- [x] (2026-10-23) Limits editor for every joint on the Settings page, stored in `arm_config.txt`, reset to factory; narrow-only for now
- [x] (2026-10-23, off by default; Settings > Base: Set zero here, min/max steps, on/off) **Base has no limits today** (no feedback): add soft limits in steps relative to a zero (set-zero command), enforced in the
      control task for manual and for playback
- [x] Validate: min < max (>= 5° gap), inside 0–180°, elbow pair stays in range; arm moved inside new range only after confirmation
- [~] Limits applied to Learn/Auto: playback clamped (done); flag recordings made under other limits (to do)
- Decisions needed: widen beyond factory? default base range?

---

## Suggestions (not requested, my recommendations)
1. **Dry-run mode** (`-n`): runs everything but doesn't drive servos/stepper — lets us test the RTOS refactor, UI and limits without
   moving the arm. High value, small effort. Suggest doing it first.
2. **Soft start at boot:** the servos currently snap to the saved pose at power-up; ramp to it slowly instead.
3. **Base homing/zero:** hall sensor or limit switch for an absolute zero, or at least a "set zero here" button; steps drift without feedback.
4. **Config file** for limits, dead zones, pad profiles (instead of `#define`s) — needed by the limits UI and calibration anyway.
5. **Black-box log:** last N seconds of commands/positions saved when an e-stop or crash happens.
6. **Pad-loss and brown-out handling:** stop (not coast) if the pad disconnects; watch for under-voltage (servo + Pi on one supply is risky).
7. **S-curve acceleration** for the base stepper (A4988) and a documented microstep setting; check motor current (Vref).
8. **Git milestones:** the folder is now a git repo — commit after each item (known-good tags) so rollbacks are one command.
9. **Auto backup script:** pull `arm_record.bin`, `arm_state.txt`, `arm_limits.txt`, logs from the Pi to `backups/` in one command.
10. **Unit tests for pure logic** (limits math, recording interpolation, pad decoding) that run on the laptop without the Pi.
11. Fix Wi-Fi (router channel 1/6) so you do not depend on the cable; consider a reliable Ethernet-over-USB fallback.
12. Keep the doc set current (it doubles as LLM context); add a "RTOS concepts used" page when item 1 progresses.
