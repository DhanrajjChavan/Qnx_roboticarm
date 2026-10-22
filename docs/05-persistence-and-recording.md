# 05 — Persistence and recording

Both files live in the **working directory the program is started from** (normally `/home/qnxuser`).

## `arm_state.txt` — settings kept across restarts
One text line:
```
ARMSTATE2 <speedLevel> <shoulder (2-servo pair)> <elbow (ch 2)> <wrist1> <wrist2> <gripper> <baseSteps>
ARMSTATE2 5 60.0 90.0 80.0 60.0 63.0 0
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

## `arm_config.txt` — settings from the screen (added 2026-10-23)
Written only by **Save all settings** on the Settings page (atomic: temp file + rename). Missing file = factory values.
```
ARMCFG1
joint <i> <lo> <hi> <home> <maxdps>      (i = 0 shoulder pair, 1 elbow, 2 wrist 1, 3 wrist 2, 4 gripper)
gripper <grip_stop> <close_speed> <backoff> <hold_s>
base <on 0/1> <lo_steps> <hi_steps> <max_steps_per_s> <steps_per_deg>
homepose <shoulder> <elbow> <wrist1> <wrist2> <gripper> <base_steps>     (X button target; gripper value kept but not moved)
```
Default home pose (owner's photo, 2026-10-23): 110 10 180 95 120, base 0. Older files without the line use the default.
Loaded at start (`cfg_load`) and **clamped to the factory values in the code** (limits only narrower, speeds only lower),
so a bad file can never widen a limit. Factory defaults for the new items: grip stop 40°, close speed 30°/s, back-off 2°,
max closing time 3 s, base soft limits off (-4000..4000 steps), steps/degree not set. Delete the file to go back to factory.

## Backing up
Copy the files off the Pi (`pscp`) before experimenting; they are small.

## Old formats (before 2026-10-23)
ARMSTATE1 files and ARM1 recordings stored the 1-servo joint first. Both are still read and converted (columns 0 and 1 swapped); new files are written as ARMSTATE2 / ARM2. The known-good controller binary in backups/known-good-controller-2026-10-15 cannot read ARM2 recordings. Copies of the files from before the change are in backups/2026-10-23-before-swap/.
