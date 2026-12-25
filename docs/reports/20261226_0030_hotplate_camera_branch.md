# Hotplate learned from the camera (branch hotplate-camera, not merged)

Written for: David, to review the branch before deciding on a merge.

## What was built (branch `hotplate-camera`, worktree `~/projects/ot-hotplate-camera`)
Commits e7b8a28f (WIP, the build) and 253b12a8 (two test expectations). Rows M1063 to M1067, all PROVISIONAL.

- In a perception run the world model has no hotplate entry until the camera has confirmed it (3 sightings). No placeholder. The truth source and the stance search are unchanged (flag `PERCEPTION_CFG["hotplate_from_camera"]`).
- The entry: x, y from the fused estimate; top = estimate z + catalogue height; sd carried; facing unknown (no `quat`).
- A step that names an object with no entry starts a neck-only sweep (pan -90 to +90 deg in steps of half the horizontal field of view; tilts to cover the bench; 3 frames per aim; travel time from the head speed limit). The base never moves.
- If the object is still unfound: a warning, the step and its dependents are skipped, the rest runs, the result is FAILURE "object not found, its steps skipped".
- Facing from the knob: not built (the stand-in sees no knob). The readers use the unrotated box.

## Tests before and after (perception, forced, hotplate success; `forced_failed_pick_test` skipped on both sides)
Identical except two expectations that name the new default: `perception_switch_test` (the truth source now has `hotplate: False`; was `{'objects': False}`, now `{'objects': False, 'hotplate': False}`) and `perception_kinds_test` (its config now sets `hotplate_from_camera: False` so it still tests the older overwrite path). Both pass after the edit. `forced_drop_held_test` (17/20) and `forced_finger_push_test` (7/9) fail the same way on both sides and at 02a65ddc.
Manual bench on the branch: byte-identical to `manual_a361468d.csv`.

## Smoke test (throwaway script)
Handoff stance: no entry before the first tick; 1.55 cm horizontal error after 2 s. Facing 110 and 140 deg away from the bench: the sweep (13 aims, 39 frames, 21 s) found it (errors 0.6 to 13 cm). Facing 170 deg away: not found, the entry stays absent.

## End-to-end run, seed 1 (`pipeline_pick_place_run.py --perception`, 6 GB)
| | outcome | place offset |
|---|---|---|
| main (hotplate from truth) | SUCCESS | 9.44 mm |
| hotplate-camera | FAILURE | 100.71 mm |
| hotplate-camera, throwaway run with `MARGIN_SD_FACTOR = 0` (no code change) | SUCCESS | 18.76 mm |

In the branch run the search never started: the hotplate was seen while driving and confirmed at about 40 s. At the place start its estimate was 1.5 cm off with sd 15.3 mm. M941 widens every pair margin by 3 x sd (46 mm), so the held beaker's OVER transit stalled 60.3 mm from its waypoint; the recovery opened the gripper and the second attempt failed. Any fix (smaller margin for a work surface, waiting for a smaller sd, another sd rule) is a new choice, so it is NOT done. Logs: `data/logs/dec25/p2_e2e/{main_s1,branch_s1,branch_s1_nosd}.log`.

## Needs a decision
1. How an estimated work surface (the hotplate) should enter the margin rule (M1067). Until then I do not recommend merging.
2. Whether a knob detection should exist in the stand-in (facing).
3. The PROVISIONAL choices of M1063 to M1066.
