# 05 — Persistence and recording

Both files live in the **working directory the program is started from** (normally `/home/qnxuser`).

## `arm_state.txt` — settings kept across restarts
One text line:
```
ARMSTATE1 <speedLevel> <shoulder> <elbow> <wrist1> <wrist2> <gripper> <baseSteps>
ARMSTATE1 5 90.0 60.0 80.0 60.0 63.0 0
```
- Written by `persist_thread` (checks every 0.5 s; saves when the values were unchanged for a full interval
  and differ from the file) and once more on clean exit. Write is atomic (temp file + `fsync` + `rename`).
- Read at start-up by `state_load()`: speed level is clamped to 1–10, every angle is clamped to that joint's
  limit, then the servos are driven to those angles (so the arm does not jump to the home pose).
- Missing or malformed file → defaults (home pose, speed 5, base 0).
- **Limits are never stored**; they always come from the `#define`s. Do not add them to this file.
- Not saved if power is cut mid-move (the last still position is what is stored).
- Delete the file to reset to defaults.

## `arm_record.bin` — the learned path
Header `RecHeader { uint32 magic = 0x41524D31 ("ARM1"), uint32 count, uint32 sampleSize = 24 }` followed by
`count` × `Sample { float pos[5]; int32 base; }` (axis order shoulder, elbow, wrist 1, wrist 2, gripper;
`base` = cumulative step count). One sample per 20 ms, max 30 000 samples (10 min). Learn erases the
previous recording. Loaded at start; the TFT/console shows the sample count.

Because the base has no encoder, recordings are only valid if the base starts at the same physical angle as
when recorded. Persisting `baseSteps` keeps this true across program restarts, **but not if the base is
turned by hand while the program is off.**

## Backing up
Copy both files off the Pi (`pscp`) before experimenting; they are small.
