# Part 4: p3g4-lost-sweep merged with the stepped turn limited to the lost robot

Date 2026-12-24. Rows M1048 to M1050. Checkpoint before the build: docs/reports/20261224_2205_p3g4_checkpoint.md (d520296a).

## What was built
- Branch `p3g4-lost-only` from `p3g4-lost-sweep` (commit b286808d): `SelfOrientation._stepped()` = camera present and `remembered_pose is None` (lost: whole-map start, failed full turn,
  lost again). Stepped turn, stops, sweep check and the deferred camera confirmation run only when `_stepped()`. When not stepped, main's code is back as it was: continuous turn,
  strip check on each creep scan, `_turn_clear_or_stop` before a later try's turn and before the face turn, camera confirmation when the lidar tests declare confidence, corridor
  check before the retry drive. `begin_look()` is called before each of those camera calls (the branch caches views until `begin_look()`).
- Merged into main with `--no-ff` (8fa68e0e). Conflicts only in docs/design_plan.md, docs/mpvi_decisions.md, docs/progress.md: both sides kept (the design plan's item 3g line keeps main's
  no-peeking wording and gets the branch's status plus a new 2026-12-24 status).
- Guard (8d49bae3): 14 reads in `depth_check.upper_body_points` approved, label "own model geometry / private scratch copy at the home pose" (category ROBOT MODEL). Checked by reading the
  function: it makes its own `MjData(model)`, sets it to the home pose and reads only that copy and the model's geom tables. The branch's changes to `self_orientation.py` and
  `robot_specs.py` add no read the guard lists. The guard stays red on exactly `localizer_log.py:67` and `odometry_log.py:41`, as before.
- "Four doors" rename: no use of the old name in the lines the merge brought in outside reports, progress entries and the NAV-115 to NAV-119 rows (row M1050). Nothing renamed.

## Tests (one at a time, `run_capped.sh`, CAP_GB 4)
| test | before: main 2dd4b39f | after: main 260f50e9 |
|---|---|---|
| self_orientation_test | exit 0, 22 PASS | exit 0, 22 PASS |
| localizer_test | exit 0, 10 PASS | exit 0, 10 PASS |
| nav_n7_forward_gate_test | exit 0, 17 PASS | exit 0, 17 PASS |
| camera_position_check_wiring_test | exit 0, 9 PASS | exit 0, 9 PASS |
| head_test | exit 0, 12 PASS | exit 0, 12 PASS |
| neck_drive_clamp_test | exit 0, 7 PASS | exit 0, 7 PASS |
| no_peeking_guard_test | exit 1 (red: localizer_log.py:67, odometry_log.py:41) | exit 1 (the same two reads, nothing else) |
These tests build `SelfOrientation` without a camera, so they do not run the stepped path. The same seven also ran on the branch tree b286808d (guard test not there: it is still named four_doors_guard_test on that branch).

## Which turn ran, and how long (experiments/self_orientation_turn_kind_demo.py; start 0 of the study; camera on; remembered pose = true pose + 0.05 m along x and 3 degrees, a demo choice)
| start | tree | stepped turn ran | stops | stopped time | time to handover | camera renders | handover error |
|---|---|---|---|---|---|---|---|
| normal (remembered) | main d520296a (before) | no | 0 | 0 s | 7.5 s | 4 | 0.16 cm |
| normal (remembered) | main 260f50e9 (after) | no | 0 | 0 s | 7.5 s | 4 | 0.16 cm |
| lost | main d520296a (before) | no (continuous turn) | 0 | 0 s | 24.06 s | 6 | 0.11 cm |
| lost | main 260f50e9 (after) | yes (5 deg steps, 0.5 s stops) | 71 | 35.5 s | 59.78 s | 494 | 0.19 cm |
Logs: data/logs/dec24h/p4main_demo.*, p4after_demo.*, p4final_demo.*.

## Not shown / limits
- The demo's normal start does not exercise the remembered start's creep, the later tries, the face turn, the retry drive or the fall-back to the whole-map start; those paths were restored to main's code
  and checked by reading, not by a run. The fall-back switches a run from not stepped to stepped in the middle (state idle, `remembered_pose` None).
- The 30-start study (about 66 minutes) was not rerun on the merged tree. The branch's own study (27 of 30 confident, 1 false confidence at start 25, 17.55 cm) stands for the lost starts; it is not repeated for the lost-only gate.
- Start 25 stays OPEN. The blind start stays OFF.
- The camera confirmation in the lost path keeps the branch's `_camera_confirm` branch for `remembered_pose is not None` (never taken now); not removed (not in the brief).
- `upper_blocks` rows have five fields on both paths (before: three on main).
