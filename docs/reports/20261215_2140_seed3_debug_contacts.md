# Seed 3 pick, debug of the finger pads against the beaker (truth grasp, row M861)

Written for: David. Run: `experiments/pick_contact_debug.py --seed 3 --perception` (read-only wrapper of the pipeline run; code at the commit before M862). Output: `data/pick_end_20261215/s3_debug/pick_contacts.csv` (750 rows, 84 to 89 s, one per control tick). Log: `data/logs/pick_end_20261215/seed3_debug_20261215_2118.log`.

## Reproduction

The run is the same as the earlier seed-3 run: CLOSE at 85.54 s, UP at 86.55 s, the drop monitor fires at 87.12 s ("finger opening 4.0 mm, held width 32.9 mm"). So the run is repeatable.

## What the pads did

Distances are from the beaker's axis to each finger's collision geom (mm). Pad A is `left_left_finger_collision`, pad B is `left_right_finger_collision`. Height is above the beaker's base.

| time (s) | pad A dist | pad B dist | pad A height | beaker tilt | normal force A / B (N) | note |
|---|---|---|---|---|---|---|
| 85.44 | 88.7 | 93.8 | 57.1 | 0.0 deg | 0 / 0 | open, before CLOSE |
| 85.55 | 87.5 | 92.6 | 57.1 | 0.0 | 0 / 0 | first contact |
| 86.00 | 87.1 | 88.6 | 57.1 | 3.1 | 8.6 / 8.8 | 8 N each, both held |
| 86.50 | 87.1 | 90.5 | 56.3 | 4.9 | 11.0 / 7.8 | UP starts at 86.55 |
| 87.00 | 87.3 | 90.6 | 56.6 | 4.6 | 9.4 / 7.9 | slip begins |
| 87.10 | 84.1 | 83.5 | 48.9 | 21.0 | 0 / 0 | beaker rolls out |

## Findings

1. **The pinch was off-centre before CLOSE.** With the fingers open, pad B is 5 mm further from the beaker's axis than pad A (93.8 against 88.7 mm). If the two pads sit on a line through the axis, the midpoint of the pads is about 2.5 mm off the axis toward pad A. So the closing target (the pad centre on the beaker's axis, set in `plan_pick` as `move("IN", [b[0], b[1], hg])`) was not where the finger geoms actually were.
2. **The closing turned the beaker.** The beaker's tilt rose from 0 to 4.9 degrees between 85.55 and 86.5 s, before UP. The beaker moved about 4 mm in x during the close (earlier table).
3. **The lift let it roll out.** Once UP started, the tilt grew from 4.6 to 21 degrees in 0.07 s (87.00 to 87.10 s). Both pads lost their normal force within 0.1 s. Forces were about 8 N each before the slip, which is 3.3 times the beaker's weight in friction, so the cause is the geometry of the grip, not the grip force.
4. **The pads sat about 4.6 mm higher than the target.** The pad geoms are at 57 mm above the base. The target is 52.5 mm (`grasp_height_frac` 0.525, `task_config.py`). The grip is still inside the grasp band (45 to 60 %), but it is not where the plan intended.

## What this does not settle

- **Why the pad midpoint is 2.5 mm off.** The arm's kinematics use the robot's base estimate (M861), so a base-estimate error would move the pads by the same amount. Another candidate is the pad-centre model used by `pad_pose` differing from the real geom midpoint. The logs do not record the estimate at the pick. Both would show as an off-centre pinch in every run that uses that approach heading. Seeds 1 and 2 finished cleanly (37.6 mm stall, no beaker motion), so the offset must be smaller there, or it does not matter at that heading.
- **Whether the 2.5 mm offset is typical.** A debug run on seed 2 (same code, same logging) would show the pad distances there. That is the cheap test: 15 minutes, read-only.

## Next

- The re-pick run (M862) is running now in tmux `seed3_repick`, log `data/logs/pick_end_20261215/seed3_repick_20261215_2120.log`, output `data/pick_end_20261215/s3_repick`. It was admitted at 21:36:01.
- Decision for David: run the same debug on seed 2 to compare the pad midpoint offset? (read-only, 15 min)
