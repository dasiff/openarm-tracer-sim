# Item 5d: viewpoint plan with the map (planning only, not wired)

Date: 2026-12-15 (UTC 05:01 start of the report; numbers from the runs below). Worker, Dec 14 run, item 5d (BUILD). Branch p5d-viewpoint-plan, worktree ot-p5d, from main 883ac43e. Rows M850 to M859. Not pushed, not merged. Read-only for the robot: no change to the episode, the controller or the neck table.

## Headline

- One stand and one set of neck angles are enough, on the map alone, for the eagle camera to see at least 95 % of each of the three work surfaces of the default lab map: bench top 96.5 %, back counter top 98.8 %, hood worktop 100 %. The plan picks one viewpoint for each (the greedy stops as soon as the target is met).
- The plan is map data only, and it does not know where the objects are. With the Dec 3 layouts' beaker and hotplate on the bench, the same stand sees 93.4 % to 94.1 % of the bench top (layouts 0 to 2). So the 95 % is met on the empty map and not with the objects in place: see Needs a decision 2.
- The neck table in force forbids the working pose (pan 0 at tilt 50): the chosen angles are pan 68 / tilt 10 (bench), pan -12 / tilt 15 (back counter), pan -75 / tilt 0 (hood).
- Sensitivity: with the stance checks' 10 % edge margin, the bench still needs one viewpoint (96.4 %), the back counter needs two (99.7 %), the hood one (99.96 %).
- Nothing is wired into the episode. The look (M580) stays DECIDED and NOT BUILT.

## What was built

| File | What |
|---|---|
| src/viewpoint_plan.py | The plan. `work_surfaces`, `fixture_boxes`, `surface_points`, `camera_poses` (vector form), `camera_pose`, `neck_candidates`, `plan_viewpoints`. Map data (src/fixture_map.py) and the neck table through src/neck_drive.load_table; no simulator read. |
| src/task_config.py | `VIEWPOINT_CFG` (18 keys, each with its row id and PROVISIONAL). |
| experiments/viewpoint_plan_test.py | The test (map and table only, no MuJoCo). 7 checks. Result: PASS, exit 0 (log data/logs/p5d_plan_test_20261215.log). |
| experiments/viewpoint_camera_test.py | The camera model against MuJoCo at six poses, through run_capped. Result: see the section "Camera cross-check" (pending the sim run). |
| experiments/viewpoint_plan_report.py | The numbers in this report (pure numpy). Log: data/logs/p5d_report_20261215.log. |
| experiments/run_tests.sh | Both tests added to the full list (not the quick set). |
| experiments/four_doors_guard_test.py | Unchanged; passes (exit 0, log data/logs/p5d_fourdoors_20261215.log). The new module reads no simulator state. |
| docs/mpvi_decisions.md | Rows M850 to M859. |
| docs/design_plan.md | Section 14.5: a bullet for the plan (planning only, not wired). N1 status row: M580 DECIDED, NOT BUILT; the plan exists, not wired. |

## Method (short)

1. Work surfaces: map fixtures whose names end in `_top` or `_worktop`, with the top between 0.4 and 1.2 m (the heights of M300). Three on the default map: bench_top (top 0.96 m, 4.4 x 1.6 m), back_counter_top (0.98 m, 5.2 x 1.1 m), hood_worktop (0.97 m, 2.4 x 1.8 m).
2. Stands: a 0.5 m grid of floor positions, flood-filled from the approach (TASK_CFG spawn_xy, (0.70, 3.40) m). A stand's origin keeps 0.46 m from every fixed fixture (a circle). Stands within 2.5 m of the surface centre, 8 headings (45 deg steps). The reachable stands: 232 (bench), 240 (back counter), 200 (hood).
3. Neck candidates: tilts 0 to 82 deg below level in 5 deg steps; pans every 5 deg inside each allowed interval of the table, the ends always. 289 candidates. Every candidate is inside the built range and the table.
4. Camera: from the robot's numbers (src/head.py `camera_geometry`, HEAD_CFG, EAGLE_FOVY_DEG 67.67, EAGLE_RESOLUTION 640 x 360 so 100 deg horizontal). Base rest height 0.1527 m, torso 0.3048 m above the pedestal base plus the pedestal command 0.155 m (TASK_CFG pedestal_q), all fixed for the plan.
5. Seen: inside the full image, more than 5 cm in front, and no fixed fixture box on the sight line (exact slab test). Cells: 10 cm for the greedy ranking, 2 cm for the stop test and the reported coverage (the look study's cell size).
6. Greedy: each step takes the view with the most new cells minus 0.5 % of the surface per metre of drive from the last stand (or the approach). Stop when the 2 cm coverage reaches 95 %, when nothing adds, or at 12 views.

## Numbers

### A. Default lab map (edge margin 0: full frame)

| Surface | Viewpoints | Coverage (2 cm cells) | Reached | Views tried | Viewpoint (base x, y; heading; pan; tilt below level) | Time |
|---|---|---|---|---|---|---|
| bench_top | 1 | 96.48 % | yes | 67,048 | (1.46, 1.96); 180; pan 68; tilt 10 | 42 s |
| back_counter_top | 1 | 98.77 % | yes | 69,360 | (0.96, -1.54); 270; pan -12; tilt 15 | 14 s |
| hood_worktop | 1 | 100.00 % | yes | 57,800 | (2.96, -0.04); 0; pan -75; tilt 0 | 20 s |

Every neck angle is inside the built range and the table (checked in the test). The stands are on free floor (base radius checked in the test).

### B. Sensitivity: 10 % edge margin (the stance checks' view margin)

| Surface | Viewpoints | Coverage | Viewpoints |
|---|---|---|---|
| bench_top | 1 | 96.39 % | (1.96, 1.46); 225; pan 7; tilt 25 |
| back_counter_top | 2 | 99.67 % | (1.96, -2.54); 225; pan 7; tilt 25 (91.48 %); (1.96, -2.54); 0; pan -85; tilt 5 (+8.20 %) |
| hood_worktop | 1 | 99.96 % | (2.96, -0.04); 0; pan -70; tilt 0 |

### C. Dec 3 layouts (first three of layouts30_seed20261203.json)

The plan does not read the layout. The objects are not map fixtures, and at the first visit (M580) their positions are not known. This table applies the default plan's first bench viewpoint (1.46, 1.96; 180; pan 68; tilt 10) to each layout, with the beaker (0.07 m box) and hotplate (0.18 m box, top 1.028 m) as occluders.

| Layout | Beaker (x, y) m | Hotplate (x, y) m | Bench top seen, objects in | Bench top seen, no objects |
|---|---|---|---|---|
| 0.0 | (-1.10, 0.36) | (-1.32, 0.37) | 93.36 % | 96.48 % |
| 0.1 | (-0.60, 0.43) | (-0.78, 0.37) | 94.07 % | 96.48 % |
| 0.2 | (-1.70, 0.52) | (-1.44, 0.67) | 93.82 % | 96.48 % |

The loss is more than the objects' footprints (about 0.5 % of the bench): their shadows on the bench behind them count as not seen.

## Tests

- experiments/viewpoint_plan_test.py: exit 0. Checks: 1 the work surfaces; 2 coverage recounted per surface (independent pass) >= 95 % (all three); 3 neck angles in range and allowed; 4 stands on free floor; 5 deterministic (bench plan run twice, identical); 6 order and count; 7 camera axes (pan left by the tilt subassembly's yaw, tilt 0 level, tilt 50 down 50 deg).
- experiments/four_doors_guard_test.py: exit 0 (the new module is scanned and reads nothing).
- experiments/viewpoint_camera_test.py: exit 0 (MuJoCo, run_capped): the camera model matches the simulator at six poses.
- Not run: the full suite (about 3 h); the quick set is unchanged. The new tests are in run_tests.sh.

## Camera cross-check (MuJoCo)

experiments/viewpoint_camera_test.py, through run_capped (log data/logs/p5d_camera_test_20261215_b.log, exit 0, RESULT PASS). Six poses (pedestal 0 to 0.418 m, pan -80 to 90 deg, tilt 0 to 82 deg below level, base at several places and headings): the plan's camera centre and axes equal the simulator's to 0.000 mm and 0.0000 deg at every pose. The check is run after the module's last change (sparse occlusion, footprints, grid 0.5 m do not touch the camera model). A first queued attempt (log data/logs/p5d_camera_test_20261215.log) was stopped by my own 25 min timeout while waiting for the memory budget; it did not run.

## Needs a decision (David)

1. **How look-first uses the plan (M580).** The plan needs no object positions, so it can run at the first visit: (a) once per target surface from the approach, then the robot drives the viewpoints in order before the stance search; (b) only the first viewpoint, as the look; (c) the plan runs again after each move. Wiring is a separate decision; nothing is wired. The world-model stance source (2d) depends on this choice: until a look runs first, the stance search has no sighting.
2. **Do the objects count against the 95 %?** With the Dec 3 objects in place, one viewpoint gives 93 % to 94 % of the bench top. Options: (a) count the bench top with the objects absent (the plan as built); (b) plan a second viewpoint once the objects are seen (a plan with objects as occluders needs two stands); (c) count the cells the objects hide as seen (their top faces).
3. **The neck table for looks.** The table (src/neck_allowed_angles.json, NAV-81 to NAV-83) was made for driving. It forbids pan 0 at tilt 50 (the working pose) and every tilt of 80 and over. The brief said the look uses it too, so the plan does. Options: (a) keep the table for looks (as built); (b) the table for driving only, so a look may use any built-range angle, the working pose included. The table is being rebuilt by another worker; the numbers here are from the file in force on 2026-12-15 (variant without_pan_part_shoulder).
4. **Edge margin.** The plan counts the full frame (edge margin 0). The stance checks use a 10 % margin. With 10 %, the back counter needs two viewpoints (99.7 %). Which rule should a look use?
5. **Occlusion scope.** Not counted: the robot's own body (arms at home, torso, neck) and loose furniture (not in the map). The look study (docs/reports/20261213_1205_look_coverage.md) found 599 of 21,120 approach-union bench cells blocked by other furniture in front of the bench. So the plan's coverage is optimistic. Counting loose furniture needs its positions (the scene file or a sensed map), a decision.
6. **Which surfaces count.** The rule is the name and the height (`_top`, `_worktop`, 0.4 to 1.2 m). The back counter and the hood are far from the approach; the task is the bench. Confirm the list.
7. **Pedestal.** One fixed pedestal command (0.155 m, the reference stance). Whether the plan should choose the pedestal too.

## Simplifications (later list)

- Greedy, one pass, no look-ahead. The order is the pick order, not a drive route optimised for length.
- Stands on a 0.5 m grid (0.25 m ran in about 3 min per surface); headings every 45 deg; pan every 5 deg; tilt every 5 deg.
- The base is a circle of 0.46 m (the footprint is not checked against the furniture beyond that).
- The occluders are the map's boxes; cylinders and capsules of the map are boxes (the map's fixtures are all boxes).
- The pedestal is fixed; the camera model is the robot's numbers (checked against MuJoCo, see above).
- No check that the drive to a stand keeps the neck inside the table (the neck is set after the drive).

## PROVISIONAL values

All of VIEWPOINT_CFG (rows M850 to M858): coverage 0.95 is David's brief; the rest is the worker's. Work-surface rule (M851), full-frame rule and 5 cm near limit (M852), camera model and pedestal (M853), occluder scope (M854), stand rules (M855), neck steps (M856), greedy and travel weight (M857), output (M858).

## Not done

- Wiring the plan into the episode or the look (not asked; a decision).
- The full suite run (about 3 h). The two new tests are in run_tests.sh; the plan test takes about 1.5 min, the camera test waits for the memory budget before it runs.
- The loose-furniture tally (the study's open item).
- The layouts with the plan run per layout (the plan does not use the layout: only the objects' occlusion, table C).

## Runs

| Log | What | Result |
|---|---|---|
| data/logs/p5d_plan_test_20261215.log | viewpoint_plan_test.py | exit 0 |
| data/logs/p5d_report_20261215.log | viewpoint_plan_report.py | exit 0 (tables A, B, C) |
| data/logs/p5d_fourdoors_20261215.log | four_doors_guard_test.py | exit 0 |
| data/logs/p5d_camera_test_20261215_b.log | viewpoint_camera_test.py (run_capped) | exit 0, PASS (six poses, 0.000 mm, 0.0000 deg) |
| data/logs/p5d_camera_test_20261215.log | the first queued attempt (stopped by my timeout while waiting for budget) | did not run |
| data/logs/p5d_try*_20261215.log | development runs of the plan (slower versions, grid 0.25 m, the footprint fix) | superseded |

## Commits

69d799f9 (WIP: module, config, tests, rows), 7c81edd1 (fixes, report script), then the report and progress commit (see git log). Not pushed and not merged (worker rule; the manager reviews the diff).
