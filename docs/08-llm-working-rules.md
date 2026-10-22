# 08 — Rules for AI agents working on this project

Read [README.md](README.md) first. These rules apply to any LLM or tool editing code or the Pi.

## Hard rules
1. **Never change joint limits, home poses or speed constants** (`*_MIN`, `*_MAX`, `*_HOME`, `GRIPPER_START`,
   `*_MAX_DPS`, `BASE_*`) unless the owner asks for exactly that change. The factory limits stay in the code; the planned limits UI (see 10) stores user limits in a SEPARATE file and must offer "reset to factory". The owner asked for that UI on 2026-10-15.
2. **The arm is physical.** Do not start `servotest` on the Pi for experiments that move servos unless the
   owner says the arm area is clear. Prefer non-moving checks (speed-level change, `hidprobe`, logs).
3. **Back up before large edits** — there is no git repo. Copy `src/servotest.c` somewhere safe first.
4. **Do not edit `/` (IFS) on the Pi expecting it to persist**; persistent config is under `/usr/etc`.
   Back up any system file before editing (`.bak` next to it) and tell the owner what you changed.
5. **Don't expose or reuse credentials** beyond this project's Pi.
6. **The gripper servo has already been destroyed once** (it kept being commanded to close on a thick object, stalled and stripped
   its gears; there is no gripper feedback). Never drive the gripper against an object or to its end stop, never replay a
   recording that closes the gripper on a real object, and ask the owner before any gripper test. See 11-priority-roadmap.md item 0.
7. Ask before: rebooting the Pi, deleting `arm_record.bin` / `arm_state.txt`, changing wiring assumptions,
   anything that publishes outside this machine.

## Code conventions
- Match the existing style: C99/GNU C, 4-space indent, `/* ... */` comments, section banners, short helpers,
  `static` everything, no new dependencies.
- Shared state is protected by `g_lock` (see [02-software-architecture.md](02-software-architecture.md));
  never do I2C, file I/O or `printf` while holding it.
- Keep the build warning-free (`-Wall`). Build with the commands in [03-build-and-deploy.md](03-build-and-deploy.md).
- Keep the command-byte protocol backwards compatible (serial/UDP bridges depend on it).

## Workflow
1. Read the relevant doc, then the code (`grep` for the banner of the section).
2. Make the change; rebuild; fix warnings.
3. Deploy (`pscp`), run only safe tests unless cleared, and verify output on the Pi.
4. **Update the docs in this folder** (hardware, mapping, status, to-do) in the same task.
5. Leave the Pi as you found it (e.g. restore `arm_state.txt` speed if a test changed it) and report what
   you did, what you verified, and what is still untested.

## Handy facts for quick orientation
- Entry point: `main()` at the end of `servotest.c`. Gamepad code: `pad_*` functions. Persistence:
  `state_*` and `persist_thread`. Motion: `updateAxis`, `rampBase`, `autoControl`. Commands: `handleByte`.
- Owner is building step by step and prefers short, plain-language summaries.
