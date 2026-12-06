# Filter gap, world-model reroute (task aa62 follow-up)

Written for: David (the team lead who set the task). Branch cheating-audit-build; nothing merged into main; no full test suite run.

## Status
- **Part 1 (filter gap): done.** Tilt fix committed as 9a807c8 (decisions row M432). New identity baselines taken after the fix (M433).
- **Part 2 (fixtures from the lab map): done, identity passes.** Commit 4b4fbf8.
- **Part 3 (movable reads to the world model): not started.**
- **Part 4 (practice copy from the candidate base pose): not started.**
- **Part 5 (whole-state copies): not started.**

Everything not done is listed under "Not done" below.

## Part 1: the filter's gap and the world model

### Where the -2.65 mm came from
The recorded worst gap of -2.65 mm (run_20261206_154755, before the fix) is the gap at the **raw command** (the pose the arm was commanded to reach), not at the sensed pose. The simulator's closest approach of 29.34 mm is measured at the **real** poses. The two numbers measure different poses. At the sensed pose the filter's gap was 30.6 to 37.8 mm against the simulator's 29.7 to 36.6 mm.

The real disagreement with the world model was the held beaker's **tilt**. The filter built the held beaker's shape upright (rotation identity from `catalog_object`), while the world model (equal to the simulator) has the beaker tilted about 2.75 degrees in the hand. The held centre was 6.3 to 7.6 mm off.

### Picture table (pre-fix code, diagnostic run run_20261206_195902; analysis in data/logs/aa62/p1/analyze.py)

| picture | post (centre, radius, half height) | held beaker centre (m) | held beaker axis | held beaker shape |
|---|---|---|---|---|
| simulator, first hold tick (t 69.120) | (0.900, 0.600, 1.080), r 0.030, h 0.120 | (0.9813, 0.6638, 1.1053) | (0.0377, 0.0086, 0.9993) | cylinder, r 0.035, half h 0.050 (sim body + R @ (0,0,0.05)) |
| world model, same tick | (0.900, 0.600, 1.080), r 0.030, h 0.120; max error vs simulator 0.0000 mm | position (0.9794, 0.6634, 1.0554) = bottom centre; axis (0.0377, 0.0086, 0.9993) | same as simulator | (the model stores bottom centre, axis and quaternion) |
| filter, before the fix | same as simulator | (0.9814, 0.6637, 1.1116) | (-0.0005, -0.0205, 0.9998) | upright cylinder, r 0.035, half h 0.050: **6.3 mm centre error, 2.75 degree axis error** |
| filter, after the fix (9a807c8) | same | model position + R(quat) @ (0,0,0.05): about 0.7 mm from the simulator (checked with the first tick's quaternion; approximate) | follows the world model | tilted cylinder enclosing the beaker (radius 35 mm = outer radius; half height 50 mm = half of 100 mm) |

Second and third hold ticks (before the fix): t 69.627, centre error 6.8 mm, axis 2.76 degrees; t 70.133, centre error 7.6 mm, axis 2.76 degrees.

In-hand offset at the grasp (attach, t 61.813): the filter's hand-frame offset (-0.0041, 0.0001, 0.1899) m. The sensed hand pose agrees with the simulator's link7 to 0.07 mm.

Gap at the first hold tick, pre-fix: simulator 36.63 mm (exact cylinder and MuJoCo agree), filter at the sensed pose 37.75 mm.

### Fix
`catalog_object` takes the world model's orientation when the entry has one (only the beaker does). The shape is rotated to it and its centre is offset along the object's own axis. Objects without an orientation (hotplate, fixtures) stay upright, as before. The beaker's cylinder (radius 35 mm, half height 50 mm, from BEAKER_CFG outer diameter 70 mm and height 100 mm) still encloses the beaker at any tilt. Decision row M432.

### Holds and gaps after the fix (run_20261206_224332 = the Part 2 transit run; identical to run_20261206_210236 on 37 fields)

| quantity | before (run_20261206_154755) | after (run_20261206_210236) |
|---|---|---|
| hold ticks | 154 | 158 |
| BRANCH_GUARD ticks | 90 | 95 |
| SHAPE_RECHECK ticks | 64 | 63 |
| worst gap at the raw command (min) | -2.65 mm | -2.09 mm |
| filter gap at the checked pose (min, where the check ran) | (not recorded) | 9.20 mm |
| simulator closest approach | 29.34 mm | **29.83 mm** (MuJoCo and exact cylinder agree) |
| outcome | TIMEOUT (stall reported, recovery attempted) | TIMEOUT (same) |
| transit checks | 15/15 | 15/15 |

### BRANCH_GUARD joint jump (recorded per tick since 6f2ae1e)
- Joint: **left arm, joint index 6 (joint 7)** in every BRANCH_GUARD tick, both runs.
- Before the fix: 90 ticks, jump 0.2503 to 0.2879 rad (threshold 0.25 rad).
- After the fix: 95 ticks, jump 0.2512 to 0.2917 rad (threshold 0.25 rad).

### Baseline
Transit baseline: run_20261206_210236, closest 29.83 mm, 158 hold ticks, outcome TIMEOUT. Decisions rows: M432 (the fix), M433 (the new baselines). The 29.34 mm of M431 is superseded for the identity checks.

## New identity baselines (M433)
Control: the same mpvi and transit tests with the tilt switched off for those two runs (data/logs/aa62/baselines_20261206/queue3_*.out) match the pre-fix recordings on all 32 common fields. So the tilt fix is the only change in those recordings. world.py was restored byte for byte.

| run | result | comparison with the old baseline |
|---|---|---|
| stance 811929025 | 43 accepted of 54 candidates | identical candidate list to the Dec 4 baseline |
| stance 3007079506 | 38 accepted of 52 candidates | identical candidate list to the Dec 4 baseline |
| mpvi_pipeline_test, default seed 20261204 (5a1d6be) | 14/14 | recording differs from run_20261204_180138 only through the tilt (control matches exactly) |
| forced_failed_pick_test, default seed | 6/6 | recording identical to run_20261204_180731 on all 32 common fields |
| transit_clearance_test | 15/15 | recording differs from run_20261206_154755 only through the tilt (control matches exactly) |

**Seed correction.** My earlier wrapper pinned mpvi and forced to stance seed 811929025. The old baselines use the 5a1d6be default, 20261204, which is still in the code. The wrapper-pinned runs (20:43 to 21:00, logs data/logs/aa62/baselines_20261206/mpvi_pipeline_20261206_2036.log and forced_failed_pick_20261206_2036.log) are not baselines. The default-seed runs above replace them.

## Part 2: fixtures from the lab map

- Accessor: `src/fixture_map.py` (`fixtures()` over data/safety_filter/lab_map.json via `LabMapSource`; centre, half, rot, top_z, has). The lab map's 23 fixtures match the scene's geom positions exactly; box sizes match too.
- Reroutes (17 reads):
  - src/stance_select.py: 3 bench-top sites (lines about 101, 458, 561), 9 reads.
  - src/stance_finder.py: bench slab (about line 129), 5 reads.
  - src/task_beaker_hotplate.py: `bench_top_z` (line about 66), 3 reads.
- Not rerouted (listed for Part 2 follow-up): home_clearance_map, furniture_map, nav_footprint, staging_source and elbow_clearance_log. Their loops select every contact geom outside the robot, so they mix fixed fixtures with loose objects. Staging's bench-body set and elbow_clearance_log include frame geoms (bench_frame_front/back/left/right) that the lab map does not have.
- Identity (against M433): stance candidate lists identical (43 and 38); mpvi, forced and transit recordings identical to the new baselines on all 37 common fields.
- Guard: open reads 296 to 279; the guard's known-open counts and ROBOT MODEL line numbers are updated (experiments/four_doors_guard_test.py).

## Tests (after Part 2)

| test | result now | Dec 6 checks queue (before this task's fixes) | changed? and why |
|---|---|---|---|
| four_doors_guard_test | PASS (279 reads listed as known open) | PASS (296) | yes, counts only: Part 2 rerouted 17 reads |
| safety_filter_cylinder_test | exit 0 | exit 0 | no |
| safety_filter_sleep_mask_test | 5/5 | 5/5 | no |
| safety_filter_plugin_test | exit 0, ALL PASS (after test fix 77ebb3e) | ALL PASS | **yes, temporarily**: failed with AttributeError at 22:56 because commit 6f2ae1e added recording fields the fake status did not have; test double fixed; no filter change |
| safety_filter_plugin_smoke | exit 0 (474 ticks, PASS 17, KONG_PUSH 457, no FILTER_ERROR) | exit 0 | no |
| full_check_test | 31/31 | 31/31 | no |
| path_in_test | ALL PASS, exit 0 | ALL PASS | no |

Logs: data/logs/aa62/part2_20261206/test_*_20261206_2256.log (and test_safety_filter_plugin_test_fixed.log).

## Commits (this task)
- 9a807c8: the held beaker's shape follows the world model's tilt (M432)
- e2ac41f: progress log, tilt fix committed, baselines queued
- 064a30a: progress log, seed correction
- e47bfa2: decisions M433 and progress (new baselines)
- 4b4fbf8: Part 2, bench-top reads moved to the lab map (identity pending)
- 7c5dc35: progress log, Part 2 note
- 77ebb3e: plugin test double fix
- this report's commit: see git log

## Not done
- **Part 3** (movable reads: beaker, hotplate, loose furniture, test-added objects): not started. Needs the oracle door for success, scoring and logging reads.
- **Part 4** (practice copy from the candidate base pose, scratch_state base-pose argument): not started.
- **Part 5** (whole-state copies: mink_arm, gravity_ff, weight_estimate, ghost_robot, trajectory_dryrun, stance_checks, mpvi_modules, elbow_guard, stance_failure_log): not started. sag_layer.py:157 is not dead code; it is called from experiments/sag_blocked_arm.py:121 (not deleted).
- **Part 2 remainder**: the five loop-based modules listed above.
- **Push**: not done yet (see the final message).

## Decisions needed
- The loop reroutes in Part 2 need a fixed-versus-loose split of the contact geoms. Is "every static body not in the lab map" the right set, or should the lab map grow to include the bench frame geoms?
- The stance seed for mpvi and forced is the 5a1d6be default (20261204). Confirmed by the old baselines.

## Read counts
Guard open reads: 296 before this task's Part 2, 279 now. Per module (guard output at commit 77ebb3e):

| module | open reads now | kinds (guard) | proposed door |
|---|---|---|---|
| src/arm_collision.py | 15 | MjData copy, model geometry, sim state | to classify (Parts 3 to 5) |
| src/bench_stance.py | 7 | MjData copy, model geometry, name lookup, segmentation render, sim state | to classify (Parts 3 to 5) |
| src/control_loop.py | 4 | name lookup, sim state | to classify (Parts 3 to 5) |
| src/elbow_clearance_log.py | 4 | model geometry, name lookup | to classify (Parts 3 to 5) |
| src/elbow_guard.py | 4 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/full_check.py | 35 | MjData copy, model geometry, name lookup, sim state | to classify (Parts 3 to 5) |
| src/furniture_map.py | 13 | model geometry, sim state | to classify (Parts 3 to 5) |
| src/ghost_robot.py | 8 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/gravity_ff.py | 7 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/gripper_geometry.py | 6 | MjData copy, model geometry, sim state | to classify (Parts 3 to 5) |
| src/home_clearance_map.py | 14 | model geometry, sim state | to classify (Parts 3 to 5) |
| src/mink_arm.py | 7 | model geometry, sim state | to classify (Parts 3 to 5) |
| src/mpvi_modules.py | 6 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/nav_footprint.py | 9 | model geometry, name lookup | to classify (Parts 3 to 5) |
| src/pour_scene.py | 6 | name lookup, sim state | to classify (Parts 3 to 5) |
| src/robot_helpers.py | 3 | model geometry | to classify (Parts 3 to 5) |
| src/safety_filter/arm_conversion.py | 4 | sim state | to classify (Parts 3 to 5) |
| src/safety_filter/arm_fk.py | 1 | model geometry | to classify (Parts 3 to 5) |
| src/safety_filter/robot_model.py | 9 | model geometry, name lookup | to classify (Parts 3 to 5) |
| src/safety_filter/shapes.py | 9 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/sag_layer.py | 1 | MjData copy | to classify (Parts 3 to 5) |
| src/staging_source.py | 15 | model geometry, name lookup, sim state | to classify (Parts 3 to 5) |
| src/stance_checks.py | 35 | MjData copy, model geometry, name lookup, segmentation render, sim state | to classify (Parts 3 to 5) |
| src/stance_finder.py | 9 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/stance_passes.py | 1 | sim state | to classify (Parts 3 to 5) |
| src/task_beaker_hotplate.py | 19 | model geometry, name lookup, sim state | to classify (Parts 3 to 5) |
| src/task_points.py | 4 | MjData copy, model geometry, name lookup, sim state | to classify (Parts 3 to 5) |
| src/trajectory_dryrun.py | 5 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/weight_estimate.py | 6 | MjData copy, sim state | to classify (Parts 3 to 5) |
| src/world_collision.py | 13 | MjData copy, model geometry, sim state | to classify (Parts 3 to 5) |
| **total** | **279** | | |

## Permission prompts
None. Bash, git and tmux ran under bypassPermissions.
