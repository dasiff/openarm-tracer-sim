# Holds, geometry reads, whole-state copies and the stance contacts (task aa62 follow-up)

Date: 2026-12-06, 19:16. Branch: cheating-audit-build (worktree /home/vboxuser/projects/cheating-audit). Not merged into main. The four-doors rule is called "the no-peeking rule" in this report; the code and file names keep the four-doors names.
Written for: David (owner of the rule and of the decisions in docs/design_plan.md section 0).

## Summary

| Part | Result | Commit |
|---|---|---|
| 1. New transit baseline | DONE: the a829e54 recording (run_20261206_154755, 29.34 mm, 4708 ticks) replaces the Dec 4 65353d6 recording (run_20261204_204142, 41.76 mm, 4646 ticks). Decisions-log row M431. | 7afc84a |
| 2. Holds (read-only) | DONE: 154 extra HOLD ticks, all in one block at t 69.12 to 70.14 s, caused by the beaker-vs-post pair. No code changed. | (this report) |
| 3. Model geometry and name reads | DONE by rule: 55 robot reads labelled per line as ROBOT MODEL in the guard; 148 fixture and object reads listed (appendix). No reroutes: no door holds the fixture or object shapes yet (decision needed). | 6364acb |
| 4. Whole-state copies | NOT SPLIT: every whole-state copy also carries object positions, so per the rule all are listed, none changed. Decision needed. | (this report) |
| 5. Stance-check contacts | DONE: the contacts come from the checker's own scratch copy, not the live simulation. The read moved behind the scratch door (scratch_state.scratch_collision_hit). Value-identical. | edad1ba |
| Checks | ALL PASS or identical; no change in any test result. The transit recording is identical to a829e54 on every numeric field. | (table below) |

Open reads in the four-doors guard: 355 at the start of this task, 351 after Part 5, 296 after Part 3. Guard PASS.

## Part 1: transit baseline (row M431)

The Dec 4 recording was made on 65353d6, not a829e54 (see the Dec 6 bisect report, docs/reports/20261206_1652_transit_bisect_commands_contacts.md). The new baseline is the a829e54 recording, run_20261206_154755: closest approach 29.34 mm (MuJoCo geom distance and exact cylinder gap agree at the same step), 4708 ticks, 154 HOLD ticks. Recorded in docs/mpvi_decisions.md (M431) and docs/progress.md.

## Part 2: the extra holds (read-only, nothing fixed)

The Dec 4 recording (65353d6) has no HOLD ticks: 3870 PASS and 776 KONG_PUSH. The a829e54 recording has 154 HOLD ticks in one block: 3891 PASS, 663 KONG_PUSH.

| # | Reason | Ticks | t (s) | Duration | Worst pair | Post involved | Held beaker involved | Minimum worst gap (filter's model) | Largest filter push in the block (rad) | Largest command step in the block (rad/tick) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | SHAPE_RECHECK | 4326 to 4388 | 69.120 to 69.533 | 63 ticks, 0.42 s | carry_post \| left_held | yes | yes | +3.34 mm | 0.178 | 0.0026 |
| 2 | BRANCH_GUARD | 4389 to 4478 | 69.540 to 70.133 | 90 ticks, 0.59 s | carry_post \| left_held (also hotplate \| left_link7_1 and _2 in some ticks) | yes | yes | -2.65 mm | 0.399 | 0.0028 |
| 3 | SHAPE_RECHECK | 4479 | 70.140 | 1 tick | left_link5_1 \| right_finger_right | no | yes (not the worst pair in the filter's sense; 104 mm) | +104.42 mm | 0.401 | 0.0027 |

The brake pair for the whole block is left_held | carry_post. The block ends at 70.14 s and the run continues in KONG_PUSH to the end, still holding the beaker.

Answers:
- **Are the extra 154 hold ticks caused by the beaker-vs-post pair?** Yes. 153 of 154 hold ticks have carry_post | left_held as the worst pair; the other tick is an arm-finger pair 104 mm apart.
- **Does the arm push harder near the post?** Somewhat. Before the block (30 ticks) the command step is 0.0018 rad per tick on average; in the block it is 0.0026 (about 45 % more). The filter's push (sent minus raw) grows from 0.041 rad (mean, 30 ticks before) to 0.217 rad (mean in the block, max 0.40), because the filter holds the last sent value while the raw command keeps moving, so the difference grows. The growth is the held output, not a larger filter correction.
- **Did the move still finish the same way?** It finished in the same end state: KONG_PUSH with the beaker held, from the block to the end of the run. It is not the same trajectory: the old run had no hold and its closest approach was 41.76 mm at t 69.08 s; the new run's closest approach is 29.34 mm at t 69.43 s, inside the hold block.
- **Proposed explanation.** The GJK distance (M430) and the trajectory change from t 63.83 s (brake pair change, Part 1 of the bisect report) bring the new trajectory closer to the post while the beaker is held. The filter's own model then reports a contact in the carry_post pair (3.34 mm, then -2.65 mm) and holds the arm. This is the fail-safe working as designed, not a fault in the hold itself.
- **Symptom or expected?** Expected fail-safe for the hold itself. But there is an open question that needs a check before accepting it: at the time of the block, the filter's worst gap for carry_post | left_held is negative (-2.65 mm, overlap in the filter's model), while MuJoCo's closest post-to-beaker distance over the whole run is 29.34 mm (checked against both the MuJoCo geom distance and the exact cylinder gap). The filter's carry_post shape and the MuJoCo post geom are not the same model, or the filter's held-beaker shape is larger. This is not resolved here (nothing changed).
- **Not recorded:** the BRANCH_GUARD joint jump (the candidate joint vector compared with the last tick, threshold 0.25 rad). On HOLD the recording keeps filtered equal to the last sent, and the candidate is not saved. The raw command step in the block is only 0.0028 rad per tick, so the jump is not in the raw command; it must be a candidate from the filter. Needs instrumentation if David wants it.

## Part 3: model geometry and name-lookup reads

The guard scan finds 203 reads of model geometry or name lookup outside the doors (192 unique file:line keys). They are now classified as follows.

- **ROBOT MODEL: 55 reads in 20 modules**, labelled per line in the guard (ROBOT_MODEL table, experiments/four_doors_guard_test.py). Each line has a one-line reason: the robot's root body (base_link), its own subtree, arm and finger bodies, the arm actuators, the base wheels, the pedestal, the battery. Only the geometry and name-lookup reads on those lines are exempt; a line that also reads a fixture or object stays open. A stale line fails the test.
- **Open (listed): 148 reads in 21 modules**, appendix below (file:line, kind, what it reads). Proposed door per module is in the table below.
- **Rerouted: none.** The world model does hold shapes for the beaker (src/world_model.py:407 to 409, 434) and the hotplate (line 439), and the map holds only the occupancy and the fixed-geom list, not fixture shapes. A reroute is value-identical only where the world model's stored shape equals the scene file's geom size; that check was not made for each read in this pass. Decision needed (see below).

Open reads by module (after Part 3), with the proposed door:

| Module | Open reads | Proposed door and reason |
|---|---|---|
| src/full_check.py | 35 | WORLD for the beaker and hotplate reads; scratch for the slot boxes it writes; MAP for the bench |
| src/stance_checks.py | 35 | WORLD for the beaker and hotplate; MAP for the world and fixture geoms; scratch otherwise |
| src/task_beaker_hotplate.py | 22 | WORLD for the beaker and hotplate; MAP for bench_top |
| src/home_clearance_map.py | 14 | MAP for fixtures; WORLD for objects; mixed, listed |
| src/stance_finder.py | 14 | MAP for bench_top; scratch for the rest; listed |
| src/staging_source.py | 15 | MAP for fixtures; WORLD for loose furniture; scratch |
| src/world_collision.py | 13 | WORLD (objects) and MAP (fixtures) |
| src/furniture_map.py | 13 | MAP for fixed furniture; WORLD for loose furniture |
| src/stance_select.py | 9 | MAP for bench_top; scratch for the rest |
| src/nav_footprint.py | 9 | MAP (fixtures in the footprint); listed |
| src/safety_filter/robot_model.py | 9 | No door: a fingerprint of the whole model (hash of the model arrays); listed |
| src/arm_collision.py | 15 | Scratch (the checker's own copy: switches and lookups); MAP for the bench geoms |
| src/bench_stance.py | 7 | MAP (bench); scratch (sim reads) |
| src/gripper_geometry.py | 6 | SENSORS for the robot's finger links; listed for the geometry reads |
| src/mink_arm.py | 7 | Whole-state copies (carry objects, listed); the robot joints are through the sensors already |
| src/gravity_ff.py | 7 | Whole-state copy at lines 96 and 109 (carries objects, listed) |
| src/weight_estimate.py | 6 | Whole-state copy of the live qpos (carries objects, listed) |
| src/trajectory_dryrun.py | 5 | Whole-state copy (carries objects, listed) |
| src/mpvi_modules.py | 6 | Copies of the scratch state (carry objects, listed) |
| src/ghost_robot.py | 8 | Whole-state copy of the live qpos (carries objects, listed) |
| src/elbow_guard.py | 4 | Scratch from the loop's full qpos (carries objects, listed) |
| src/elbow_clearance_log.py | 4 | MAP (bench geoms); ORACLE for the logging reads |
| src/pour_scene.py | 6 | WORLD (hotplate and beaker, setup) |
| src/task_points.py | 4 | WORLD (hotplate plate) |
| src/safety_filter/shapes.py | 9 | Scratch (the filter's own state); listed |
| src/safety_filter/arm_conversion.py | 4 | SENSORS for the robot's joints (sim-state reads, listed) |
| src/robot_helpers.py | 3 | Contact partner names (mixed; listed) |
| src/control_loop.py | 4 | Name lookup helper and sim-state reads; listed |
| src/safety_filter/arm_fk.py | 1 | Whole-model inertia copy (listed) |
| src/sag_layer.py | 1 | Scratch copy from the caller's qpos (no caller found; listed) |
| src/stance_passes.py | 1 | Sim-state read (listed) |

Whole-model and mixed reads are listed, not moved.

## Part 4: whole-state copies

No copy could be split without also carrying object positions, so none was changed (the rule: a copy that also carries object positions is listed). The copies, from the grep of qpos copies in src/:

| File:line | What it copies | Carries object positions? | Status |
|---|---|---|---|
| src/gravity_ff.py:96, 109 | live data.qpos (torques, torques_arm_only) | yes (free bodies in qpos) | listed |
| src/weight_estimate.py:62, 95 | the qpos argument of the caller (live_held_weight passes the live state) | yes | listed |
| src/mink_arm.py:81, 86, 142, 193 | data.qpos.copy() (the arm's configuration and post state) | yes | listed |
| src/ghost_robot.py:52 | data.qpos of the caller (home state) | yes | listed |
| src/cat_demo.py:115 | data.qpos (cat demo, ALLOWED TO CHEAT category) | yes | listed (allowed category) |
| src/trajectory_dryrun.py:51 | d.qpos of the caller (the commanded pad) | yes | listed |
| src/stance_checks.py:189, 219 | data.qpos of the caller (None gives qpos0); 219 copies the stored copy | yes | listed |
| src/mpvi_modules.py:231, 239 | sense().qpos (scratch from sensed joints and the world model) | yes (world-model objects) | listed |
| src/elbow_guard.py:61 | the loop's full qpos (sense_kin, scratch) | yes | listed |
| src/sag_layer.py:157 | other_qpos of the caller (no caller found) | unknown | listed |
| src/mock_policy.py:132 | other_qpos from the cheat input (ALLOWED TO CHEAT) | cheat input | listed (allowed category) |
| src/stance_failure_log.py:76 | restore of the full physics state (mj_setState) | yes | listed |
| src/viewer_composite.py:150 | cache of data.qpos for the tile reuse check | yes | listed |
| src/safety_filter/shapes.py:186, 208 | the filter's own RobotState (joints, pedestal, base; no live read) | no live read | not changed (no live read; listed) |

Robot joints through the sensors module and the base pose through the world model: the split is possible in principle for each copy (the joints are read with robot_sensors.joint_angles, the base with world_model.base_pose), but it changes the copy's source and was not made because each copy still carries object positions. Decision needed.

## Part 5: where the stance check's contacts come from

src/arm_collision.py (ArmCollisionChecker.check, used by src/full_check.py:420) reads the contacts of its own copy of the task model. The copy is built once per arm: the model is copied, the scratch geoms are switched on for the arm under test, the other arm is held at its pose, and the pedestal and base are set from the stance (bench base pose, pedestal command). The live simulation is never read. So it is a scratch read, not a live read, and it is a prediction of the arm at that stance.

Change (edad1ba): the collision test (mj_collision, contact read, threshold on the margin) moved to src/scratch_state.py as scratch_collision_hit, behind the scratch door. The arithmetic is the same and the value is identical (the stance checks and the full check's seeds give identical outputs, see the checks). Guard: arm_collision open reads 19 to 15.

Note: the checker's copy is not built by scratch_state(model, world, q) (it takes the stance's base pose, not the world model's), so it is a second way of building a scratch state. Making it use the world model would change values where the stance's pose differs from the world model's, so it was not done. Decision needed.

## Guard counts

| Step | Open reads |
|---|---|
| Start of this task (after Part 4 of the previous task) | 355 |
| Part 5 (arm_collision contact read behind the scratch door) | 351 |
| Part 3 (55 robot reads labelled per line) | 296 |
| Final (31 modules, 296 reads; listed in the guard's KNOWN_OPEN) | 296 |

## Checks

Stance seeds: each run one at a time, candidates, full-check solutions and dry-run trajectories compared with the pre-P5 baselines (data/logs/aa62/p5/base_run_811929025_20261204_1835 and base_run_3007079506_retry_20261204_1835) with data/logs/aa62/compare_stance.py. Timing fields are ignored.

| Check | Result | Compared with | Identical? | Changed from before this task? |
|---|---|---|---|---|
| stance seed 811929025 | stance selection OK | pre-P5 baseline | yes (candidates, full-check solutions, dry-run trajectories) | No |
| stance seed 3007079506 | stance selection OK | retry baseline | yes (same three files) | No |
| mpvi_pipeline_test (seeded) | 14/14; recording run_20261206_184324 | run_20261204_180138 | yes: all numeric fields equal (run name, save time, and wall-clock filter_time and braking_time differ) | No |
| forced_failed_pick_test (seeded) | 6/6; recording run_20261206_185106 | run_20261204_180731 | yes, same rule | No |
| transit_clearance_test | 15/15; closest 29.34 mm; recording run_20261206_190511 | a829e54 recording run_20261206_154755 | yes, same rule (4708 ticks) | No (same as before: 15/15, 29.34 mm) |

The "identical" check compares every saved array of the recording: t, raw, sent, filtered, status, reason, worst_pair, brake_pair, held_name, worst_gap, brake_gap and the rest (35 fields). NaN positions match. Only meta (run name and save time), filter_time and braking_time (wall-clock) differ.

Tests (exit codes from data/logs/aa62/checks_20261206/):

| Test | Result | Changed from before this task? and why |
|---|---|---|
| four_doors_guard_test | PASS (both checks); open reads 296; ROBOT MODEL 55 reads | Yes: the counts and the ROBOT MODEL table changed (Parts 3 and 5). This is the intended change, not a behaviour change. |
| safety_filter_cylinder_test | PASS, exit 0 | No (no safety_filter code changed) |
| safety_filter_sleep_mask_test | 5/5 | No |
| safety_filter_plugin_test | ALL PASS | No |
| safety_filter_plugin_smoke | exit 0; 474 ticks recorded | No |
| full_check_test | 31/31 | No: arm_collision (used by full_check) changed only in where its contact test lives; the results are the same. |
| path_in_test | ALL PASS, exit 0 | No |
| mpvi_pipeline_test (seeded) | 14/14 | No |
| forced_failed_pick_test (seeded) | 6/6 | No |
| transit_clearance_test | 15/15 | No |

The full test suite was not run (instructed).

## Commits

- 7afc84a Transit baseline is the exact cylinder run (a829e54, 29.34 mm), row M431 (Part 1)
- edad1ba Stance check's contact test behind the scratch door (Part 5)
- 6364acb Robot-model geometry and name reads labelled per line in the guard (Part 3)
- d19f88f Progress log: task aa62 holds, geometry reads and whole-state copies (status before the checks)
- this report commit: the report, the progress entries for the checks (see git log)

No commit message starts with WIP; no Co-Authored-By line.

## Decisions needed

1. Part 3 reroutes: whether the beaker and hotplate reads (about 30 lines) may be rerouted through the world model's stored shapes, after a per-read value check; and whether fixture shapes (bench, walls, furniture) should go into the map door.
2. Part 4: whether a copy that carries object positions may be split (joints through the sensors, base through the world model, objects still read directly) or must wait for an object-positions interface in the world model.
3. Part 5: whether the stance checker should build its scratch from the world model (scratch_state) instead of its own pose; this changes values where the stance pose differs from the world model.
4. Part 2: whether to instrument the filter to record the BRANCH_GUARD candidate jump and the filter's carry_post gap, and to check the -2.65 mm filter gap against the 29.34 mm MuJoCo distance at the same step.
5. The earlier decision list (bench_top / carry_post value that moved the brake minimum at t 63.83 s) is still open.

## Appendix: open geometry and name reads (148)

Generated from the guard scan after the ROBOT MODEL exemptions (kind: "model geometry" or "name lookup").

| File:line | Kind | What it reads |
|---|---|---|
| src/arm_collision.py:35 | model geometry | `model.geom_conaffinity` |
| src/arm_collision.py:35 | model geometry | `model.geom_contype` |
| src/arm_collision.py:67 | model geometry | `m.geom_bodyid` |
| src/arm_collision.py:68 | model geometry | `m.geom_conaffinity` |
| src/arm_collision.py:68 | model geometry | `m.geom_contype` |
| src/arm_collision.py:78 | model geometry | `m.geom_pos` |
| src/arm_collision.py:82 | model geometry | `m.geom_contype` |
| src/arm_collision.py:83 | model geometry | `m.geom_conaffinity` |
| src/arm_collision.py:84 | model geometry | `m.geom_margin` |
| src/bench_stance.py:79 | name lookup | `model.body('base_link')` |
| src/bench_stance.py:189 | model geometry | `model.geom_rgba` |
| src/control_loop.py:387 | name lookup | `mj_name2id(...)` |
| src/elbow_clearance_log.py:33 | model geometry | `model.geom_bodyid` |
| src/elbow_clearance_log.py:33 | model geometry | `model.geom_conaffinity` |
| src/elbow_clearance_log.py:33 | model geometry | `model.geom_contype` |
| src/elbow_clearance_log.py:33 | name lookup | `model.body('bench')` |
| src/full_check.py:99 | model geometry | `m.geom_conaffinity` |
| src/full_check.py:99 | model geometry | `m.geom_contype` |
| src/full_check.py:100 | model geometry | `m.geom_bodyid` |
| src/full_check.py:101 | name lookup | `m.body('task_beaker')` |
| src/full_check.py:104 | model geometry | `m.geom_bodyid` |
| src/full_check.py:104 | model geometry | `m.geom_bodyid` |
| src/full_check.py:104 | model geometry | `m.geom_type` |
| src/full_check.py:132 | model geometry | `m.geom_rbound` |
| src/full_check.py:132 | model geometry | `m.geom_rbound` |
| src/full_check.py:331 | name lookup | `m.joint('task_beaker_free')` |
| src/full_check.py:377 | model geometry | `m.geom_pos` |
| src/full_check.py:378 | model geometry | `m.geom_size` |
| src/full_check.py:379 | model geometry | `m.geom_rgba` |
| src/full_check.py:381 | model geometry | `m.geom_pos` |
| src/full_check.py:381 | model geometry | `m.geom_rgba` |
| src/full_check.py:381 | model geometry | `m.geom_size` |
| src/full_check.py:382 | model geometry | `m.geom_rbound` |
| src/full_check.py:382 | model geometry | `m.geom_size` |
| src/full_check.py:401 | name lookup | `model.body('task_hotplate')` |
| src/full_check.py:686 | name lookup | `model.body('task_hotplate')` |
| src/furniture_map.py:42 | model geometry | `model.geom_type` |
| src/furniture_map.py:43 | model geometry | `model.geom_size` |
| src/furniture_map.py:51 | model geometry | `model.geom_dataid` |
| src/furniture_map.py:82 | model geometry | `model.geom_bodyid` |
| src/furniture_map.py:82 | model geometry | `model.geom_conaffinity` |
| src/furniture_map.py:82 | model geometry | `model.geom_contype` |
| src/furniture_map.py:172 | model geometry | `model.geom_bodyid` |
| src/furniture_map.py:173 | model geometry | `model.geom_conaffinity` |
| src/furniture_map.py:173 | model geometry | `model.geom_contype` |
| src/gripper_geometry.py:25 | model geometry | `model.geom_type` |
| src/gripper_geometry.py:28 | model geometry | `model.geom_dataid` |
| src/gripper_geometry.py:31 | model geometry | `model.geom_size` |
| src/home_clearance_map.py:58 | model geometry | `model.geom_conaffinity` |
| src/home_clearance_map.py:58 | model geometry | `model.geom_contype` |
| src/home_clearance_map.py:60 | model geometry | `model.geom_bodyid` |
| src/home_clearance_map.py:63 | model geometry | `model.geom_type` |
| src/home_clearance_map.py:68 | model geometry | `model.geom_size` |
| src/home_clearance_map.py:135 | model geometry | `model.geom_size` |
| src/home_clearance_map.py:135 | model geometry | `model.geom_type` |
| src/home_clearance_map.py:150 | model geometry | `model.geom_dataid` |
| src/mink_arm.py:107 | model geometry | `model.geom_bodyid` |
| src/mink_arm.py:108 | model geometry | `model.geom_conaffinity` |
| src/mink_arm.py:108 | model geometry | `model.geom_contype` |
| src/nav_footprint.py:47 | model geometry | `model.geom_bodyid` |
| src/nav_footprint.py:47 | model geometry | `model.geom_conaffinity` |
| src/nav_footprint.py:47 | model geometry | `model.geom_contype` |
| src/nav_footprint.py:72 | name lookup | `mj_name2id(...)` |
| src/nav_footprint.py:82 | model geometry | `model.geom_conaffinity` |
| src/nav_footprint.py:82 | model geometry | `model.geom_contype` |
| src/nav_footprint.py:82 | model geometry | `model.geom_type` |
| src/nav_footprint.py:84 | model geometry | `model.geom_bodyid` |
| src/nav_footprint.py:85 | name lookup | `mj_id2name(...)` |
| src/pour_scene.py:133 | name lookup | `model.body('task_hotplate')` |
| src/robot_helpers.py:85 | model geometry | `model.geom_bodyid` |
| src/robot_helpers.py:103 | model geometry | `model.geom_bodyid` |
| src/robot_helpers.py:104 | model geometry | `model.geom_bodyid` |
| src/safety_filter/arm_fk.py:163 | model geometry | `model.body_ipos` |
| src/safety_filter/robot_model.py:71 | model geometry | `model.geom_bodyid` |
| src/safety_filter/robot_model.py:71 | model geometry | `model.geom_pos` |
| src/safety_filter/robot_model.py:71 | model geometry | `model.geom_quat` |
| src/safety_filter/robot_model.py:71 | model geometry | `model.geom_size` |
| src/safety_filter/robot_model.py:71 | model geometry | `model.geom_type` |
| src/safety_filter/robot_model.py:72 | model geometry | `model.geom_conaffinity` |
| src/safety_filter/robot_model.py:72 | model geometry | `model.geom_contype` |
| src/safety_filter/robot_model.py:72 | model geometry | `model.geom_dataid` |
| src/safety_filter/robot_model.py:81 | name lookup | `mj_id2name(...)` |
| src/staging_source.py:523 | model geometry | `model.geom_bodyid` |
| src/staging_source.py:524 | model geometry | `model.geom_conaffinity` |
| src/staging_source.py:524 | model geometry | `model.geom_contype` |
| src/staging_source.py:524 | model geometry | `model.geom_type` |
| src/staging_source.py:525 | model geometry | `model.geom_bodyid` |
| src/staging_source.py:525 | model geometry | `model.geom_bodyid` |
| src/staging_source.py:525 | model geometry | `model.geom_bodyid` |
| src/staging_source.py:526 | model geometry | `model.geom_bodyid` |
| src/staging_source.py:526 | name lookup | `model.body('bench')` |
| src/staging_source.py:548 | model geometry | `model.geom_rbound` |
| src/staging_source.py:548 | model geometry | `model.geom_rbound` |
| src/stance_checks.py:84 | model geometry | `model.geom_bodyid` |
| src/stance_checks.py:119 | model geometry | `model.geom_bodyid` |
| src/stance_checks.py:204 | model geometry | `model.geom_conaffinity` |
| src/stance_checks.py:204 | model geometry | `model.geom_contype` |
| src/stance_checks.py:204 | model geometry | `model.geom_type` |
| src/stance_checks.py:205 | model geometry | `model.geom_bodyid` |
| src/stance_checks.py:253 | model geometry | `m.geom_rbound` |
| src/stance_checks.py:253 | model geometry | `m.geom_rbound` |
| src/stance_checks.py:273 | name lookup | `m.body('task_beaker')` |
| src/stance_checks.py:273 | name lookup | `m.geom('task_hotplate_top_plate')` |
| src/stance_checks.py:277 | model geometry | `m.geom_size` |
| src/stance_checks.py:278 | name lookup | `m.joint('task_beaker_free')` |
| src/stance_checks.py:281 | model geometry | `m.geom_bodyid` |
| src/stance_checks.py:281 | model geometry | `m.geom_conaffinity` |
| src/stance_checks.py:281 | model geometry | `m.geom_contype` |
| src/stance_finder.py:129 | name lookup | `model.geom('bench_top')` |
| src/stance_finder.py:130 | model geometry | `model.geom_pos` |
| src/stance_finder.py:130 | model geometry | `model.geom_pos` |
| src/stance_finder.py:130 | model geometry | `model.geom_size` |
| src/stance_finder.py:130 | model geometry | `model.geom_size` |
| src/stance_select.py:101 | name lookup | `model.geom('bench_top')` |
| src/stance_select.py:102 | model geometry | `model.geom_size` |
| src/stance_select.py:458 | name lookup | `model.geom('bench_top')` |
| src/stance_select.py:459 | model geometry | `model.geom_size` |
| src/stance_select.py:561 | name lookup | `model.geom('bench_top')` |
| src/stance_select.py:562 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:67 | name lookup | `model.geom('bench_top')` |
| src/task_beaker_hotplate.py:68 | model geometry | `model.geom_pos` |
| src/task_beaker_hotplate.py:68 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:81 | name lookup | `model.geom('task_hotplate_top_plate')` |
| src/task_beaker_hotplate.py:82 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:99 | name lookup | `data.site('beaker_base')` |
| src/task_beaker_hotplate.py:137 | name lookup | `model.body('task_hotplate')` |
| src/task_beaker_hotplate.py:139 | name lookup | `model.joint('task_beaker_free')` |
| src/task_beaker_hotplate.py:141 | name lookup | `model.joint('task_beaker_free')` |
| src/task_beaker_hotplate.py:300 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:306 | name lookup | `model.joint('task_beaker_free')` |
| src/task_beaker_hotplate.py:337 | name lookup | `mj_name2id(...)` |
| src/task_beaker_hotplate.py:353 | name lookup | `data.body('task_beaker')` |
| src/task_beaker_hotplate.py:355 | name lookup | `data.body('task_hotplate')` |
| src/task_beaker_hotplate.py:356 | name lookup | `model.geom('task_hotplate_base')` |
| src/task_beaker_hotplate.py:357 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:357 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:357 | model geometry | `model.geom_size` |
| src/task_beaker_hotplate.py:358 | model geometry | `model.geom_size` |
| src/task_points.py:45 | name lookup | `model.geom('task_hotplate_top_plate')` |
| src/task_points.py:46 | model geometry | `model.geom_size` |
| src/world_collision.py:65 | model geometry | `model.geom_size` |
| src/world_collision.py:65 | model geometry | `model.geom_type` |
| src/world_collision.py:75 | model geometry | `model.geom_dataid` |
| src/world_collision.py:103 | model geometry | `model.geom_bodyid` |
| src/world_collision.py:103 | model geometry | `model.geom_conaffinity` |
| src/world_collision.py:103 | model geometry | `model.geom_contype` |
| src/world_collision.py:132 | model geometry | `model.geom_type` |
| src/world_collision.py:133 | model geometry | `model.geom_size` |
