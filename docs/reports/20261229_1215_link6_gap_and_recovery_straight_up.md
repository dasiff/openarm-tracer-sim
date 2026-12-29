# Link 6 gap (read-only) and the straight-up recovery (seed 2, tag m12)

Times are EST (VM clock minus 5 h). Branch hotplate-camera. No full suite, no push, no merge. No time limit, speed, margin or other number changed.

## Plain-language summary

**Part 1: why the filter and my observer disagreed.** They measure different things.
- **The filter** takes the one simplified "capsule" (a rod with a 38 mm radius) that stands for link 6, places the robot at the COMMAND the stand-in sent that tick (not where the arm really is), and measures the gap to a single box that stands for the hotplate, placed at the hotplate's ESTIMATED position (30.4 mm away from the true one).
- **My observer** measures the real link 6 collision shape against the two real hotplate boxes, with the robot and hotplate exactly where they are in the simulator.
- **Why the filter said 17 to 63 mm and the observer 89 to 101 mm** (medians, in mm): the filter's own gap was 39.1. Using the true hotplate position it was 58.4 (+19.2). Using where the arm really was instead of the command it was 84.7 (+24.6; this part grows from 9 mm at 84.0 s to 53 mm at 87.4 s, because the arm was held still while the command kept running ahead of it by up to 0.43 rad). Using the real link shape instead of the capsule it was 87.8 (+3.2). Using the real two-box hotplate instead of the filter's one box it was 93.4 (+5.8). The observer's number is 92.2.
- **Should the filter have held?** By its own rule, at the command it saw, yes: 39 mm is less than the 74.5 mm margin (10 mm + 3 times a 21.5 mm uncertainty). Against the true geometry, no: the real arm was 82 to 102 mm away, outside even the 74.5 mm margin, and the command was 41 to 81 mm away from the true hotplate, more than the plain 10 mm margin of a hotplate whose position is known. The hold exists because of the 64.5 mm uncertainty allowance, and it fed itself: the held arm stayed still while the command ran ahead, which shrank the command's gap each tick.

**Part 2: straight up first.** Built as you worded it: after a failed or timed-out place DOWN with the beaker still held, the recovery first goes straight up (same x and y, the hand's own orientation, at the slow speed the recovery's BACK already used) to the height where DOWN started, then BACK and HOME as before; the gripper still opens first only when the beaker touches the surface. Seed 2 still fails, and the UP did not help for two reasons:
1. During the stalled DOWN the filter pushed the wrist UP (link 7 frame from 1.1209 m at the start of DOWN to 1.1337 m at the stall). The height where DOWN started is therefore 13 mm below the hand, so the "straight up" move moved the hand 1.5 mm down.
2. The beaker did not touch the plate during UP (smallest distance 39.2 mm) or BACK (30.6 mm). It touched the plate during HOME, the move to the zombie pose, which carries the held beaker across the plate's corner while the filter pushes the arm; peak force 45.4 N.

The beaker ended 119.7 mm from the plate centre, overhanging the plate edge by 53.3 mm. A later attempt (a second place plan from 105.47 s) did not succeed: the beaker slipped out of the grip on its way to OVER (drop monitor at 108.41 s) and the plan ended failed.

## Technical block

**Commits (branch hotplate-camera):** 688798c3 (Part 1 data and script), 18ee19ef (code and row M1089, the Part 1 finding is in the same row), ee722733 (row M1090, results), this report. The code was built by a Haiku subagent from my brief; I read the diff: `src/mpvi_modules.py` only, function `recover()`, +16 lines, one changed line; syntax checked. Main: report copy only.

**Part 1 (saved run m11 seed 2, filter record `data/safety_filter/plugin_runs/run_20261229_142423.npz`, 73 sampled ticks 84.0 to 87.4 s; script `docs/reports/20261228_build_task2_data/gap_decompose.py`, output `gap_decompose_m11_seed2.txt`):**

| what | link 6 shape | hotplate shape and position | robot pose | median gap | min | max |
|---|---|---|---|---|---|---|
| filter, logged (`worst_gap`, `kong_style.py` line 292, via `tick.py` line 229 and `tick_arrays.py` line 160 `exact_gap`; reproduced to 0.0 mm) | capsule, radius 38.0 mm (`data/safety_filter/robot_shapes.json` id `left_link6`) | one box, half sizes 0.09 x 0.09 x 0.034 m (`config.py` OBJECT_CATALOG "hotplate"), centre 0.034 m above the fused entry z 0.96 m (spans bench top to 1.028 m), at the ESTIMATED xy (30.4 mm from true), not rotated (the world model's catalogue primitive, `world.py` lines 148 to 153) | RAW COMMAND joints, base pose from the world model (equal to the true base to 9 digits here), sensed pedestal | 39.1 | 17.4 | 63.4 |
| B | same | same box at the TRUE position | raw command | 58.4 | 40.9 | 80.8 |
| C | same | same | MEASURED joints | 84.7 | 81.7 | 94.2 |
| D | true collision mesh (MuJoCo `mj_geomDistance`) | the filter's box at the true position | measured | 87.8 | 84.9 | 96.4 |
| E | true mesh | the true two boxes: base 0.09 x 0.09 x 0.03 m, plate 0.075 x 0.075 x 0.004 m on top | measured | 93.4 | 90.6 | 102.5 |
| observer (outside the repo, `seedobs_part2.py` lines 15, 32 to 33, 64: geoms of body `openarm_left_link6` against geoms `task_hotplate_base` and `task_hotplate_top_plate`, `mj_geomDistance`, true simulator state) | | | true | 92.2 | 89.3 | 101.4 |

Steps (median of the per-tick differences, mm): hotplate position error +19.2, raw command against measured arm +24.6, capsule against mesh +3.2, filter box against true shape +5.8, E against the observer 1.2 (my reconstruction checks to 1.2 mm). Margin in the window 74.5 mm (10 mm + 3 x 21.5 mm sd). The filter's decision came from the raw command at 17.4 to 63.4 mm and the 64.5 mm sd allowance; nothing in the filter was changed or exempted.

**Part 2 results, seed 2 only, tag m12 (`data/m7/m12_seed2`, 16:21 to 16:40 UTC = 11:21 to 11:40 am EST; peak memory 6.09 GB):**

| | m11 (before) | m12 (UP first) |
|---|---|---|
| outcome | FAILURE | FAILURE |
| place offset | 112.67 mm | 119.74 mm |
| beaker end | overhangs by 47.0 mm | overhangs by 53.3 mm, at (0.8932, 0.7350) |
| beaker touches the plate during UP | n/a | no (smallest distance 39.2 mm) |
| during BACK | no (41.9 mm) | no (30.6 mm) |
| during HOME | yes (first contact 98.64 s) | yes (first contact 98.85 s, 138 touching ticks, up to 5.3 mm overlap) |
| peak beaker-plate force | 40.0 N | 45.4 N |
| later attempt | dropped at 107.24 s | OVER from 105.47 s; dropped at 108.41 s (finger opening 34.1 mm against 37.5 mm held); plan finished, step failed |
| second hotplate track | no | no |

Log: "STALL ... 52.0 mm from its waypoint" at 89.17 s, "recover: the place DOWN failed with the beaker held: the hand goes straight up to z=1.120 m first", "recover (zombie pose): UP -> BACK -> HOME -> HOME". Filter during UP: KONG_PUSH 105 ticks, PASS 46 (worst link left_link6); during HOME: KONG_PUSH 1233, STEP_SHORTENED 244, PASS 204 (worst pair left_link7_2 against the torso on 1128 ticks).

**Test:** `landing_cue_test` exit 0, 4/4 cases (5.34 GB). Not run: the other tests that exercise the recovery (`mpvi_retry_sim_test`, `release_gripper_fixes_test`, `forced_failed_pick_rule_test`, `orchestrator_retry_test`, `plan_failed_pick_test`): this change was not covered by a named test; I recommend running them (the next suite will).

**Not built / not changed:** the filter, the forearm exemption, the margin, the HOME path, the success check, main.

**Needs a decision:**
1. The UP target: as worded ("the height where DOWN started") it is below the hand whenever the filter pushed the hand up during DOWN (13 mm here). One option is the higher of that height and the hand's current height. Not built.
2. The HOME move, not UP or BACK, is where the held beaker meets the plate. Options: leave, or retract by a different route after a failed DOWN. Not built.
3. PROVISIONAL choices in row M1089: the UP speed is the existing slow speed; the UP also follows an open on the surface; failures in OVER, LIFT or BACK, and places with nothing held, keep the old retreat.
4. The root cause of the stall is unchanged: the filter holds link 6 inside the 74.5 mm margin (the sd allowance of 64.5 mm and the command running ahead of the arm).
