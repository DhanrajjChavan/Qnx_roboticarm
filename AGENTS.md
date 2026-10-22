# Agent entry point

This is a QNX 8.0 + Raspberry Pi 4 robotic-arm controller (C, `src/servotest.c`).
**Read `docs/README.md` first**, then `docs/08-llm-working-rules.md` before changing anything.
Key rule: never change joint limits or speeds without the owner's explicit request.

**At the start of every session:** read `docs/11-priority-roadmap.md`, tell the owner briefly which priority items are still open
(reminder protocol), and ask which one to work on. Update that file whenever an item moves.
