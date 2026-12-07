# Transit bisect, closest approach, command channel, contact reads (task aa62)

Date: 2026-12-06, 16:52. Branch: cheating-audit-build. Written for: David (the owner of the four-doors rule and the decisions in docs/design_plan.md section 0).

The rule is named "the no-peeking rule" in this report; the code and file names keep the four-doors names.

## Summary

| Part | Result |
|---|---|
| 1. Transit bisect | The change is the cylinder-vs-cylinder GJK distance (commit a829e54, row M430). Not a rerouted read, so no code was reverted. The Dec 4 baseline was made on 65353d6, not a829e54 (see Part 1). |
| 2. Closest approach | 41.76 mm and 29.34 mm are both correct for their own trajectories. The trajectories split at t 63.83 s when the safety filter's brake pair changes. The test now reports two labelled numbers, and they agree at the closest step. |
| 3. Command channel | Done (f5a339b). Arm and gripper targets, the feedforward offset and base velocity go through src/command_channel.py (COMMANDS). Spawn and setup writes go through src/episode_start.py (SIMULATOR TOOLS). |
| 4. Contact reads | Done (8788014). Logging contact reads go behind the oracle door. One contact read used by a robot decision (arm_collision, stance check) is listed, not changed. |
| 5. Robot model labels | NOT DONE. 203 model-geometry and name-lookup reads outside the doors are listed below. Each needs a one-line reason and an exact entry; some are world or task geometry, which are not the robot's description, so the classification needs David's review first. |
| 6. Scratch and whole-state copies | NOT DONE. Listed below. |
| Checks | All pass or identical (table below). Transit HEAD is identical to a829e54 on every recorded field. |

## Part 1: the transit bisect

Commits checked (temporary worktrees under scratch/aa62_bisect, all with the same transit_clearance_test, run with the wrapper transit_wt.py):

| Tag | Commit | Recording | Ticks | Closest (MuJoCo) |
|---|---|---|---|---|
| p0 | 65353d6 (before Part 1) | run_20261206_164120 | 4646 | 41.76 mm, t 69.08 |
| Dec 4 original | 65353d6 (run started 20:41:42 on 65353d6) | run_20261204_204142 | 4646 | 41.76 mm, t 69.08 |
| p1 | a829e54 (Part 1 of pm2, M430) | run_20261206_154755 | 4708 | 29.34 mm, t 69.43 |
| p2 | 5a1d6be (Part 2, seed M429) | run_20261206_130225 | 4708 | 29.34 mm |
| p4 | 17ec853 (Part 4) | run_20261206_123442 | 4708 | 29.34 mm |
| HEAD b63d8b2 (Dec 4) | b63d8b2 | run_20261204_205426 | 4708 | 29.34 mm |
| HEAD now | 42283d3 (with Parts 3 and 4) | run_20261206_162825 | 4708 | 29.34 mm |

Findings:

- p0 (65353d6) reproduces the Dec 4 baseline on every recorded field (identical). The Dec 4 baseline was made on 65353d6, not a829e54: the reflog shows the checkout moved from 65353d6 to a829e54 at 20:52:12, after the run started at 20:41:42. My earlier label "a829e54" for that run was wrong.
- a829e54 and every later commit (5a1d6be, 17ec853, b63d8b2, HEAD) give the same recording as each other (identical on every field).
- The first changed commit is a829e54. Its responsible change is src/safety_filter/touch.py:143-149 (`_cylinder_pair_gap`): the cylinder-vs-cylinder gap changes from the enclosing-capsule bound (M427) to `geometry.cylinder_cylinder` (GJK, src/safety_filter/geometry.py:565), with the capsule fallback only on non-convergence.
- The 5a1d6be seed change (M429) is not the cause; it was my first suspicion, and it was based on the wrong baseline.
- First difference (65353d6 vs a829e54/HEAD, tick numbers from 0):
  - tick 3646 (t 63.8333): brake_pair changes from `left_held|carry_post` to `left_held|bench_top`; brake_gap 0.04048 to 0.02567. This is the first difference in any field. I have not isolated which pair value moved the minimum: the bench_top gap is a box pair, which the commit does not touch directly, so this needs a follow-up.
  - tick 4270 (t 68.7467): sent and filtered first differ (about 1e-6 in the first joint, then larger); brake_stop first differs.
  - tick 4282 (t 68.8267): status first differs, KONG_PUSH to PASS.
  - tick 4326 (t 69.12): reason first differs, '' to SHAPE_RECHECK. Totals: 175 status ticks, 154 reason ticks differ; the record now has 4708 ticks instead of 4646.
- Fix: none. The cause is a decided change (M430), not a rerouted read returning a different value, so the instruction "fix only if" does not apply. Proposal for David: accept the new trajectory as the transit baseline, and replace 41.76 mm with 29.34 mm in docs/progress.md (both labels in Part 2).
- Worktrees p0, p1, p2, p4 are under scratch/aa62_bisect and are removed at the end of this task.

## Part 2: closest approach

Why the two numbers differ: the two runs are different episodes. They share the first 3646 ticks but not the safety filter's decision at t 63.8 s, so the arm moves differently afterwards and the closest approach happens at another time (69.08 s vs 69.43 s). Both values are correct for their own trajectory.

What the test reports now (experiments/transit_clearance_test.py, commit 54ab067):

- MuJoCo geom distance: `mj_geomDistance` between the post and every collision geom of both arms and the beaker, on every physics step. Result on HEAD: 29.34 mm at t 69.427 s, geom task_beaker_bottom of body task_beaker.
- Exact cylinder gap: `cylinder_cylinder` (the safety filter's method) for the cylinder pairs (the beaker's bottom disc is a cylinder; the beaker walls are boxes and have no exact value here). Result: 29.34 mm at the same step, over the run, so both methods agree.
- The margin check uses the smaller of the two. Result: PASS, 15/15.
- The watched set now includes both arms (before: left arm only). The closest geom is still the beaker's bottom disc.

## Part 3: one command channel (DECIDED)

- New src/command_channel.py (category COMMANDS in the guard): set_target, set_targets, live_targets, offset_targets (the feedforward clip and offset, used by src/gravity_ff.py), set_base_velocity (the body of base_control.apply_base_velocity).
- Routed through it, same writes: src/control_loop.py (warmup targets, rest re-settle targets, the main-loop targets and feedforward, the scratch copy of the commands), src/base_control.py, src/gravity_ff.py, src/task_beaker_hotplate.py (hold targets and the base held still during the setup run).
- New src/episode_start.py (category SIMULATOR TOOLS): set_qpos and set_qvel for the spawn, the rest setup and the scene setup. Used by src/control_loop.py (spawn pose, rest velocities), src/task_beaker_hotplate.py (beaker and robot spawn, rest setup) and src/pour_scene.py (scene setup).
- src/sag_layer.py reads its own commands through robot_sensors.commanded (door 1), not data.ctrl.
- Guard: `ctrl` is now a counted field, so any write outside the channel is an open read. Open reads 381 to 361 (control_loop 8 to 5, pour_scene 10 to 6, task_beaker_hotplate 32 to 24, base_control removed). Guard PASS.

## Part 4: contact reads (DECIDED: behind the oracle door)

Moved behind the oracle door (src/oracle.py: contact_count, contact_at, contact_geoms, contact_force), logging only, values unchanged:

- src/robot_helpers.py make_contact_monitor (robot contact log, used by src/episode_runner.py:163 and :208 for the run record).
- src/elbow_clearance_log.py (contacts and forces on the bench).
- src/signal_trace.py `_pad_contacts` (SIMULATOR TOOLS; the reads are now through the door too).

Not changed, listed as a robot decision:

- src/arm_collision.py:115-118 (ArmCollisionChecker.check, `mj_collision` on a scratch). Used by src/full_check.py:420 for the stance check, which decides where the robot parks. Left in place, because it is a robot decision input. This needs David's decision on whether the stance check may read contacts on its scratch copy.

Guard: open reads 361 to 355. Guard PASS.

## Part 5: robot model labels (NOT DONE)

Reads of model geometry and names outside the doors, from the guard scan: 203 reads. The list is printed by the scan (experiments/four_doors_guard_test.py, `scan_all`). They are not all the robot's description: many are the bench, the hotplate, the beaker or the furniture (for example src/task_beaker_hotplate.py, src/stance_select.py `model.geom('bench_top')`, src/furniture_map.py, src/world_collision.py). Each robot-description read needs an exact (file, line, expression) entry with its reason, and each world or task read stays open. This classification needs David's review, so I did not exempt any of them. The guard counts are unchanged for these reads.

## Part 6: scratch-scene reads and whole-state copies (NOT DONE)

- Scratch copies made from the live state (open): src/full_check.py, src/stance_checks.py, src/stance_finder.py, src/mpvi_modules.py, src/arm_collision.py, src/gravity_ff.py (`d.qpos[:] = data.qpos`, lines 96 and 109), src/mink_arm.py, src/weight_estimate.py, src/ghost_robot.py, src/trajectory_dryrun.py, src/elbow_guard.py, src/world_collision.py, src/safety_filter/shapes.py, src/cat_demo.py.
- Whole-state copies (mink_arm, gravity_ff, weight_estimate): not routed. The robot joints could go through sensors; the base pose and objects belong to the world model, so these are a split decision for David (listed for the world batch).
- Not changed: src/control_loop.py:433 (`kin.data.qvel[...]`, scratch copy of sensed velocities).

## Checks

| Check | Result | Changed by this task? |
|---|---|---|
| four_doors_guard_test | exit 0; open reads 381 to 355 | Yes: counts and categories (Parts 3 and 4) |
| safety_filter_cylinder_test | exit 0 | No (no safety_filter change in this task) |
| safety_filter_sleep_mask_test | 5/5 | No |
| safety_filter_plugin_test | ALL PASS | No |
| safety_filter_plugin_smoke | exit 0 | No |
| full_check_test | 31/31 | No (full_check.py not changed) |
| path_in_test | exit 0 | No |
| stance seed 811929025 | identical to the pre-P5 baseline (candidates, full-check solutions, trial paths) | No |
| stance seed 3007079506 | identical to the pre-P5 baseline (retry folder, the first attempt was empty) | No |
| mpvi_pipeline_test (seeded) | 14/14; recording run_20261206_160331 identical to the P2 baseline run_20261204_180138 on every field | No |
| forced_failed_pick_test (seeded) | 6/6; recording run_20261206_161159 identical to the P2 baseline run_20261204_180731 on every field | No |
| transit_clearance_test (HEAD) | 15/15; closest 29.34 mm (both labels); recording run_20261206_162825 identical to a829e54 (run_20261206_154755) on every field | Yes vs the Dec 4 baseline (Part 1, from a829e54); no vs a829e54 |

Note on the transit check: the instruction asked for "identical to a829e54 if the cause was fixed". The cause was not fixed (it is M430), so the first difference is reported above. HEAD is identical to a829e54, which is the baseline that matters for this task.

## Decisions needed

1. Accept the GJK trajectory (29.34 mm, 4708 ticks) as the transit baseline, replacing 41.76 mm (65353d6).
2. Which bench_top / carry_post pair value moved the brake minimum at t 63.83 s (follow-up; not isolated).
3. Part 5: which of the 203 model reads are the robot's description (the list is in the scan).
4. Part 6: the split of whole-state copies between sensors and the world model.
5. arm_collision contact read in the stance check (listed as a robot decision).

## Commits

54ab067 (Part 2 test), d7f92d8 (progress), f5a339b (Part 3), 8788014 (Part 4), 42283d3 (progress). No WIP prefix. Staged by explicit path.
