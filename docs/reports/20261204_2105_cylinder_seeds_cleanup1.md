# Task aa62: cylinder exact distance, seeded tests, cleanup 1 of the direct simulator reads

Written for: David (project owner), who decides the open items at the end.
Branch: cheating-audit-build (worktree /home/vboxuser/projects/cheating-audit). Not pushed, not merged into main. No full test suite was run.
The four-doors rule is called "the no-peeking rule" here; file and code names are unchanged.

## Commits

| Part | Commit | What |
|---|---|---|
| 1 | a829e54 | Cylinder against cylinder by GJK in the object, array and look-ahead forms; capsule rule only as a logged fallback (row M430) |
| 2 | 5a1d6be | Fixed default sampler seed for the stance search, BENCH_STANCE_CFG run_seed 20261204 (row M429) |
| 3 | d243cf2 | Guard: allowed categories (simulator tools, sensor simulators, allowed to cheat); no change in those 13 files |
| 4 | 17ec853 | Oracle reads: monitor and log reads moved behind the oracle door; two robot-decision reads left in place |
| 5 | b63d8b2 | Robot state through robot_sensors (link and geom poses added to the door; joints and fingers routed) |

Progress notes are in docs/progress.md (task pm2 entry, P2 results and P5 entries).

## Part 1: cylinder against cylinder

Method: the same GJK on the Minkowski difference as cylinder against box, in all three forms.

- Object form: `touch.gap_between` -> `touch._cylinder_pair_gap` -> `geometry.cylinder_cylinder`.
- Array form: `tick_arrays.exact_gap` -> `cylinder_cylinder`.
- Look-ahead form: `pair_jit.pair_geometry` -> `geometry_jit.cyl_cyl_contact` (inside `look_kernel`, used by `braking.py`).
- Compiled and Python switch: `cfg.GEOMETRY["compiled"]`.
- Fallback: when GJK does not converge, the enclosing-capsule rule (M427) is used and the pair and the time are logged (`geometry.FALLBACKS`, event "a|b" at t).
- Push: moves the first shape away (as the capsule rule does).

Unit test: `experiments/safety_filter_cylinder_test.py`, both modes. "True" is the exact distance, computed independently of GJK as a penalty minimisation (min over p of d_B(p) + 10 d_A(p)). The earlier SLSQP reference failed on the stacked pair; the penalty reference was checked against the side-by-side and stacked cases before use.

| Case | Object | Array | Look-ahead | True | Error vs true |
|---|---|---|---|---|---|
| Side by side (0.040) | 0.040000 | 0.040000 | 0.040000 | 0.040 | +0.000 mm |
| Stacked 5 cm (0.050) | 0.050000 | 0.050000 | 0.050000 | 0.050 | +0.000 mm |
| Crossed (0.070) | 0.070000 | 0.070000 | 0.070000 | 0.070 | +0.000 mm |
| 40 random pairs | agree 40/40 to 1e-7 m | | | sampled minus exact: -0.000 mm, 0 outside | within 1 mm |

Both orders agree; box against box still raises (unchanged); capsule against cylinder is unchanged (0.450 = 0.450). Enclosing capsule holds the solid cylinder (largest excess 1.39e-17 m). Fallback check 5 passes in Python mode with GJK_MAX_IT = 0 (one event logged).

Not done: the compiled (numba) GJK fallback is not exercised, because numba freezes the iteration limit; the fallback is tested in the Python path only.

`experiments/safety_filter_jit_test.py`: ALL PASS (cylinder against box and capsule pairs still agree with the Python reference to 1e-6 m; compiled and Python switch agree on 240 calls).

Transit effect: see the test table (transit_clearance_test). Part 1 changed nothing in the transit recording.

## Part 2: fixed seeds

`stance_select.apply_stance_selection` with no seed used the clock. It now uses `BENCH_STANCE_CFG["run_seed"] = 20261204` (row M429). The full checks inside the search derive their seeds from it.

Two runs each (recordings from `data/safety_filter/plugin_runs/`):

| Test | Run | Recording | Ticks | HOLD | FILTER_ERROR | SHAPE_RECHECK | Checks |
|---|---|---|---|---|---|---|---|
| mpvi_pipeline_test | 1 | run_20261204_180138 | 6253 | 0 | 0 | 0 | 14/14 |
| mpvi_pipeline_test | 2 | run_20261204_181645 | 6253 | 0 | 0 | 0 | 14/14 |
| forced_failed_pick_test | 1 | run_20261204_180731 | 3830 | 0 | 0 | 0 | 6/6 |
| forced_failed_pick_test | 2 | run_20261204_182645 | 3830 | 0 | 0 | 0 | 6/6 |

Run 1 and run 2 are identical on t, status, reason, worst_pair, sent, filtered, q_meas (mpvi), and t, status, reason, worst_pair (forced).

These are the Part 5 baselines. Note the earlier forced-pick divergence (8362 vs 6572 ticks) is gone with the fixed seed.

Counts in these recordings: 814 KONG_PUSH (mpvi) and 423 KONG_PUSH (forced) ticks, all PASS otherwise. The SHAPE_RECHECK events recorded in the earlier mpvi run (9 ticks, run_20261204_141314) do not appear in these runs.

## Part 3: guard categories

`experiments/four_doors_guard_test.py`: `ALLOWED_CATEGORIES` with one-line reasons. Counted and printed, not listed as open.

| Category | Modules (reads) |
|---|---|
| SIMULATOR TOOLS | episode_runner (1), glfw_viewer (5), viewer_composite (4), viewer_layout (1), run_record (2), signal_trace (15): 28 |
| SENSOR SIMULATORS | cameras (1), lidar (8): 9 |
| ALLOWED TO CHEAT | cat_demo (8), face (7), keyboard_source (1), mock_policy (3), safety_filter/config (5): 24 |

Open reads: 465 -> 404.

## Part 4: oracle reads

Moved behind the oracle door (src/oracle.py `beaker_free_qadr`, `beaker_qpos`), logs only:
- `src/mpvi_monitors.py` carry-slice monitor: lines 96, 133, 139 (3 reads). Log only: the orchestrator acts only on the drop monitor's "dropped" entries (orchestrator.py:40).
- `src/task_beaker_hotplate.py` `log_extras` (episode log columns beaker_x, beaker_y, beaker_z): 2 reads. The new formatting was checked equal on a loaded task (0.123456789, -0.5, 0.25).

Not moved, because a robot decision uses them (listed, as the task requires):

| File:line | Decision |
|---|---|
| src/task_beaker_hotplate.py:296-302 (`check_success`) | The oracle door's place verdict (src/oracle.py:95) is the completion check: the orchestrator fails the step on it (src/orchestrator.py:331) and retries or asks the operator. The oracle door's docstring already sanctions the success check as a decision input. |
| src/oracle.py:84 (`rs.joint_angle`, finger travel in the pick and place verdicts) | The same completion verdict (pick: finger travel; place: gripper open). Inside the door. |
| src/mpvi_modules.py:6 and src/mpvi_pipeline.py:83 | The oracle is the default checker (`checker="oracle"`), so the step pass/fail above is the default run's decision. |

Not oracle, left as they are: `src/mpvi_modules.py` 230-240 (6 reads) are scratch kinematics for motion: the home and commanded pad poses (`home_pad_pose`, `commanded_pad_pose`), used at lines 303, 325, 477 and 522. The guard entry now says so.

Open reads: 404 -> 399.

## Part 5: robot state

Added to `src/robot_sensors.py`: `link_pose(data, body_id)` and `geom_pose(data, geom_id)` (the robot's own link and collision-geom frames).

Routed (value-identical; the checks below show it):
- `src/mink_arm.py`: `reset` (joints), `pad_pose` (link pose), `step` (unchanged: whole-vector copy, see below).
- `src/sag_layer.py`: `pad_pose` (link pose), arm joints (`q_meas`), gripper travel and speed (`joint_angle`, `joint_velocity`).
- `src/sag_nudge.py`: arm joints.
- `src/gripper_geometry.py`: `_geom_vertices_world` (geom pose).
- `src/teleop_source.py`: arm joints for the session reset and the posture read (5 reads).

Open reads: 399 -> 381.

Not moved in Part 5 (listed, with the reason):

| Module | Reads | Why not moved | Proposed door |
|---|---|---|---|
| src/arm_collision.py | 19 | Scratch copy (MjData(m) and contacts on it); model geometry | scratch_state; ROBOT MODEL for geometry |
| src/base_control.py | 5 | Writes `data.qvel` (base velocity command in the sim, lines 82-87); command, not a read | decision: a command door |
| src/control_loop.py | 8 | Spawn writes (452, 454), `data.qvel` kill-swing write (483), scratch reads (433, 700) | robot_sensors for the scratch sources; spawn is setup |
| src/elbow_clearance_log.py | 9 | Live contacts (57-58) and bench geoms (33, 41) | contacts: decision needed; bench geoms: world_model |
| src/elbow_guard.py | 4 | Scratch copy and writes | scratch_state |
| src/gravity_ff.py | 12 | Whole-vector copy `d.qpos[:] = data.qpos` (96, 109) | scratch_state (state from sensed joints) |
| src/mink_arm.py | 7 | Whole-vector copies `data.qpos.copy()` (80, 85, 141, 191); model geometry (106, 107) | scratch_state; ROBOT MODEL |
| src/robot_helpers.py | 9 | Live contacts (97-102); model geometry (84-86, 103-104) | contacts: decision needed; ROBOT MODEL |
| src/safety_filter/arm_conversion.py | 5 | Scratch (`self.data`, set by set_state; lines 56, 70, 118, 124) | scratch_state |
| src/safety_filter/arm_fk.py | 1 | Robot description (body inertia position) | ROBOT MODEL |
| src/safety_filter/robot_model.py | 9 | The robot's fixed description (by design) | ROBOT MODEL |
| src/safety_filter/tick.py | 1 | Body name lookup (robot) | ROBOT MODEL |
| src/weight_estimate.py | 6 | Scratch copies (61-62, 94-95); the docstring says the function does not touch live state, so line 136 reads the scratch too (not verified against every caller) | scratch_state |
| src/gripper_geometry.py | 9 (after) | Scratch tcp read (MjData(model), line 56-58); ROBOT MODEL geometry (24-30, 72) | scratch_state; ROBOT MODEL |

Base pose via world model: no live base-pose read exists in the 18 files. base_control.py writes the base velocity (command) and control_loop.py spawn writes the base pose (setup). Nothing to route.

World and room reads in the 18 files (for the world batch): `src/elbow_clearance_log.py:33, 41` (bench geoms, body "bench"); `src/arm_collision.py:78` (bench pedestal geom position edit) and `:87` (beaker pose written into the scratch). The world reads in the other modules are in the per-module table above.

## Open reads: before, after, and the remaining table

| Point | Open reads |
|---|---|
| Before Part 3 (the KNOWN_OPEN total at the Part 3 start, verified by the 13-module sum) | 465 |
| After Part 3 | 404 |
| After Part 4 | 399 |
| After Part 5 (current, HEAD b63d8b2) | 381 |

Remaining, per module (current guard counts; proposed door from the read kinds, not verified per read):

| Module | Count | Proposed door |
|---|---|---|
| src/full_check.py | 37 | scratch_state; world_model (objects) |
| src/stance_checks.py | 40 | scratch_state (state given by caller); world_model; segmentation render: decision needed |
| src/stance_finder.py | 21 | scratch_state; world_model |
| src/staging_source.py | 19 | world_model; ROBOT MODEL |
| src/arm_collision.py | 19 | scratch_state; ROBOT MODEL |
| src/home_clearance_map.py | 16 | world_model; ROBOT MODEL |
| src/world_collision.py | 13 | world_model; scratch_state |
| src/furniture_map.py | 13 | world_model |
| src/ghost_robot.py | 10 | scratch_state; ROBOT MODEL |
| src/gravity_ff.py | 12 | scratch_state; ROBOT MODEL |
| src/nav_footprint.py | 11 | ROBOT MODEL |
| src/pour_scene.py | 10 | world_model |
| src/bench_stance.py | 9 | scratch_state; world_model; segmentation: decision needed |
| src/control_loop.py | 8 | robot_sensors (scratch sources); setup |
| src/elbow_clearance_log.py | 9 | contacts: decision needed; world_model |
| src/robot_helpers.py | 9 | contacts: decision needed; ROBOT MODEL |
| src/gripper_geometry.py | 9 | scratch_state; ROBOT MODEL |
| src/mink_arm.py | 7 | scratch_state; ROBOT MODEL |
| src/stance_select.py | 9 | scratch_state; world_model |
| src/task_beaker_hotplate.py | 32 | world_model (heights, poses); oracle (check_success kept, decision); robot_sensors (spawn hold read) |
| src/safety_filter/shapes.py | 14 | scratch_state; world_model |
| src/base_control.py | 5 | decision: a command door |
| src/trajectory_dryrun.py | 5 | scratch_state |
| src/safety_filter/arm_conversion.py | 5 | scratch_state |
| src/weight_estimate.py | 6 | scratch_state |
| src/task_points.py | 4 | world_model |
| src/elbow_guard.py | 4 | scratch_state |
| src/safety_filter/robot_model.py | 9 | ROBOT MODEL |
| src/usable_edges.py | 3 | world_model; ROBOT MODEL |
| src/stance_passes.py | 1 | robot_sensors (decision: check) |
| src/sag_layer.py | 1 | scratch_state (MjData copy at line 154) |
| src/safety_filter/tick.py | 1 | ROBOT MODEL |
| src/safety_filter/arm_fk.py | 1 | ROBOT MODEL |
| src/teleop_source.py | 1 | ROBOT MODEL (actuator name lookup) |
| src/pedestal.py | 2 | ROBOT MODEL; world_model |
| src/mpvi_modules.py | 6 | scratch_state (not oracle) |

No ROBOT MODEL category was added to the guard in this task; the ROBOT MODEL reads above are counted within each module.

## Test runs

Identity checks: "identical" means the outputs equal the baseline on every compared field.

| Test | Result | Counts | Changed vs before? | Why |
|---|---|---|---|---|
| four_doors_guard_test | PASS | open reads 381 | yes | counts and categories changed in Parts 3, 4, 5 |
| safety_filter_cylinder_test | PASS (both modes) | side by side 0.040, stacked 0.050, crossed 0.070, all +0.000 mm; 40/40 agree | yes | extended in Part 1 |
| safety_filter_jit_test | ALL PASS | 400 cylinder-box, 300 cylinder-capsule, 240 public-function calls | yes (rerun) | Part 1 changed geometry_jit |
| safety_filter_sleep_mask_test | 5/5 | | no code change in its path; rerun after Parts 1-5 | |
| safety_filter_plugin_test | ALL PASS | | no code change in its path; rerun after Parts 1-5 | |
| safety_filter_plugin_smoke | exit 0 | | no; rerun after Part 5 | |
| full_check_test | 31/31 | | no; rerun after Part 5 | |
| path_in_test | ALL PASS | | no; rerun after Part 5 | |
| stance seed 811929025 | selection OK; candidates, full-check solutions, dryrun trajectories identical to the pre-Part-5 baseline | | identical: yes | |
| stance seed 3007079506 | selection OK; identical to the pre-Part-5 baseline | | identical: yes | first baseline run segfaulted (exit 139) while the other seed ran at the same time; rerun alone was exit 0 |
| mpvi_pipeline_test (seeded, P2 runs x2) | 14/14, 6253 ticks | HOLD 0, FILTER_ERROR 0, SHAPE_RECHECK 0 | the baseline | |
| mpvi_pipeline_test (seeded, after Part 5) | 14/14, 6253 ticks | HOLD 0, FILTER_ERROR 0, SHAPE_RECHECK 0 | identical to P2 run 1 on every field: yes | |
| forced_failed_pick_test (seeded, P2 runs x2) | 6/6, 3830 ticks | HOLD 0, FILTER_ERROR 0, SHAPE_RECHECK 0 | the baseline | |
| forced_failed_pick_test (seeded, after Part 5) | 6/6, 3830 ticks | HOLD 0, FILTER_ERROR 0, SHAPE_RECHECK 0 | identical to P2 run 1 on every field: yes | |
| transit_clearance_test (HEAD b63d8b2) | 15/15 | 4708 ticks; PASS 3891, KONG_PUSH 663, HOLD 154 (BRANCH_GUARD 90, SHAPE_RECHECK 64), FILTER_ERROR 0; GJK fallbacks 0; closest approach 29.34 mm (margin 10 mm); outcome TIMEOUT | yes (see below) | |
| transit_clearance_test (a829e54, Part 1 only) | 15/15 | 4646 ticks; PASS 3870, KONG_PUSH 776, no holds; fallbacks 0; closest approach 29.34 mm; TIMEOUT | identical to the earlier transit recording run_20261204_140009 on every field: yes | Part 1 changed nothing in transit |

Transit, detail:
- The earlier recording (140009, P3+P4) and a829e54 (Part 1) match on t, status, reason, worst_pair and sent. So Part 1 does not change transit.
- HEAD (b63d8b2) differs: 62 more ticks and 154 holds (90 BRANCH_GUARD, 64 SHAPE_RECHECK) that the a829e54 run does not have. The change is in Part 2, 3, 4 or 5. Not isolated (see Not done).
- The 364 FILTER_ERROR holds in the old baseline (125322) were already KONG_PUSH by the P3+P4 run (140009) and remain 0.
- Closest approach: the printed 29.34 mm for the identical a829e54 trajectory differs from the 41.76 mm recorded in progress.md for run 140009. I did not find the cause (the test's closest-approach measurement, or the note). Not resolved.
- Fallback count: 0 (the wrapper prints GJK fallbacks; `experiments/transit_clearance_test.py` unchanged).

Seeds used: stance seeds 811929025 and 3007079506 (driver `aa62_stance_seed.py`); the transit test pins SEED = 1; the seeded mpvi and forced tests use the fixed default (run_seed 20261204).

## Commits in this task

a829e54 (Part 1), 5a1d6be (Part 2), d243cf2 (Part 3), 17ec853 (Part 4), b63d8b2 (Part 5), and this report's commit. None pushed.

## Not done

1. Transit change at HEAD (Parts 2-5): 154 holds and the 62-tick difference from a829e54 are not isolated. Next step: run transit at 5a1d6be (Part 2), then at 17ec853 (Part 4), about 13 minutes each. Decision: run the bisect now, or accept.
2. Part 5 is partial. Not moved: contacts (robot_helpers, elbow_clearance_log; decision: which door), whole-vector qpos copies (mink_arm, gravity_ff; scratch_state), base velocity writes (base_control; decision: command door), spawn and reset writes (control_loop, task_beaker_hotplate), scratch-copy reads. Each is listed above with a proposed door.
3. The ROBOT MODEL guard category was not added (counts are in the per-module table).
4. Compiled GJK fallback is not exercised by a test (numba freezes the iteration limit).
5. The closest-approach discrepancy (29.34 mm now, 41.76 mm in progress.md for the identical trajectory) is unexplained.
6. Stance seed 3007079506 segfaulted once when run concurrently with another stance run; the rerun alone passed. Not reproduced; not investigated.
7. The open question on the tighter cylinder bound (M427) stays open.

## Decisions needed

- Keep `check_success` (task_beaker_hotplate.py:296-302) as a decision input (it is the oracle's completion verdict and the orchestrator acts on it)? The oracle door's docstring already sanctions this. Proposed: keep.
- Which door holds contacts (robot_helpers, elbow_clearance_log)?
- A command door for base velocity writes (base_control.py)?
- Run the transit bisect (Not done 1)?
- Add the ROBOT MODEL category to the guard, per read or per module?
