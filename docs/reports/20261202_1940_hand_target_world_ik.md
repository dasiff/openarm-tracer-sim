# Hand exempt from its target, test objects in the world model, grasp IK, placed-beaker clearance, confirmed values, one filter default (task 4d5f, second round)

Date 2026-12-02 (runs 18:29 to 19:36; full suite running from 19:36). Previous report: docs/reports/20261202_1812_filter_trial_occlusion.md.
Commits local, then pushed only if the full suite gate in section 9 is met (see section 9).

## 1. What changed (one commit per item)

| Item | Commit | Content | Decision row |
|---|---|---|---|
| 1 | aabe09a | A hand (palm and fingers, TARGET_PARTS) is exempt from its own target object while the target is set. The target is the scripted routine's manipulated object for the pick or place, sent as target_object with the arm command; cleared at the place's OPEN and when the skill ends or fails. Filter: WorldObject/PlacedShape field exempt_arms, set per tick in the plug-in; part of every cache key. | M384 |
| 2 | b2fc412, 2d2fbb5 | Objects a test adds to the scene go into the world model through the same route as the beaker and hotplate: body scene_<id> is read by SimGroundTruthSource as an object entry (footprint and height range for navigation, filter_geometry for the filter). experiments/sampler_scene.post_hook adds the post this way. 2d2fbb5 fixes the entry's shape property (the stance code reads radius or half sizes; the transit test crashed with KeyError 'radius' before the fix). | M385 |
| 3 | 6cfa14f | Full check's grasp-band IK (path "grasp") uses the precise-move class: stop_tol_pick_m 5 mm (src/move_rules.stop_tolerance) instead of ik_pos_tol 0.5 mm. Global ik_pos_tol unchanged (reach maps use it). Other pick path points (over, standoff, lift, back) keep 0.5 mm: not decided, reported. | M386 |
| 4 | e3c1f4a | placed_beaker_min_clearance computed: MARGINS arm_world_m + BENCH_STANCE_CFG path_in_margin_m = 20 mm (was literal 0.040). | M387 |
| 5 | 8203c95 | Confirmed values (dated notes): hand_stall_speed_m_s 2 mm/s (M358); trial place DOWN bound = 15 mm open-air bound (M380); home clearance 20 mm (M381); occlusion 60 % visible (M382). | notes on M358, M380, M381, M382 |
| 6 | 56c5172 | transit_clearance_test section 4: the home clearance check uses the computed value, not the literal 0.04. | M388 |
| 7 | 56c5172 | One filter default: SAFETY_FILTER_PLUGIN_CFG["mode"] "on"; --safety-filter defaults of demo_video.py and combined_controller.py "on"; safety_filter_plugin_test asserts "on". | M388 |
| (fix) | 2d2fbb5 | scene-object shape property carries its geometry (item 2 follow-up). | M385 |

Files changed in this round: src/safety_filter/{shapes,touch,world,braking,tick}.py, src/safety_filter_plugin.py, src/control_loop.py, src/commands.py, src/mpvi_modules.py, src/world_model.py, src/full_check.py, src/task_config.py, src/move_rules.py (docstring), experiments/sampler_scene.py, experiments/transit_clearance_test.py, experiments/demo_video.py, experiments/combined_controller.py, experiments/safety_filter_plugin_test.py, docs/mpvi_decisions.md, docs/progress.md. Deleted: nothing.

Config values now: safety_filter_mode "on" (LOOP_CFG); SAFETY_FILTER_PLUGIN_CFG mode "on"; stop_tol_transit_m 0.015; stop_tol_pick_m 0.005; stop_dwell_s 0.5; hand_stall_dwell_s 2.0; hand_stall_speed_m_s 0.002; blend_radius_m 0.020; STANCE_REQUIREMENTS home_min_clearance 0.020 (computed); placed_beaker_min_clearance 0.020 (computed); occlusion_min_visible 0.60; occlusion_max_hidden 0.40 (computed); view_min_margin 0.10.

## 2. Does the grasp work with the filter on?

Pipeline runs (the scripted routine, the real pick and place): the pick is clean. In the pick window (IN to UP) the filter's pushes are on forearm links against bench_top (link6, the forearm): 401 to 466 ticks, and 0 palm pairs in all three pipeline runs. The palm against the beaker is not pushed in the pipeline (the target exemption applies there).

Place window (DOWN to OPEN): the forced and default runs show palm pushes against the hotplate: hotplate|left_palm_2, 45 ticks (forced) and 55 ticks (default). The hotplate is not the hand's target during the place, so the exemption does not cover it (the palm-surface rule applies). This is a push on the palm against the hotplate, not against the beaker or the bench, and both place runs succeed.

gripper_force_test: the test drives the gripper directly and never runs the scripted pick, so no target is set and the exemption does not apply. Its palm pushes are unchanged: bench_top|left_palm_2 278 ticks and beaker|left_palm_2 62 ticks, HOLD 30 ticks. Result 19 PASS, 15 FAIL (exit 1), the same as before this round. The grasp in this test is blocked by the filter; in the pipeline it is not.

## 3. What happened at the post (transit test, filter on, test rerun 19:29 to 19:35)

Outcome PLAN_FAILED with a labelled stop: stall reported, recovery attempted, closest approach 39.43 mm (margin 10 mm) to geom task_beaker_bottom of body task_beaker (the held beaker). Check: PASS by the clean-stop rule (no margin breach, stall and recovery reported). Section 4 held-beaker height check: FAIL (no pedestal height where the arms are clear but the beaker is not, at 20 mm: unchanged from the previous round).

Timeline (episode log data/logs/transit_episode_20261202_193533.log): pick OVER 49.83 s; DOWN 54.11; IN 57.77 (stopped 3.1 mm short, accepted, bound 5 mm); CLOSE 61.71; UP 62.72 (stopped 3.7 mm, accepted, bound 15); place OVER starts 68.51 s (3.4 s planned). The filter's HOLD starts at 69.23 s (the carry_post|left_held pair: the held beaker against the post) and runs to 71.67 s (368 HOLD ticks). The arm stops: OVER stall at 71.68 s, 185 mm from its waypoint; retry; recovery BACK stalls at 71.69 s, 50 mm from its waypoint; segment 4/4 FAILED. Closest approach 39 mm, so the post was not hit.

Filter counts (run_20261202_193200): 4710 calls, PASS 3921, HOLD 369, KONG_PUSH 420. Before this round the filter did not know the post and the held beaker reached 0.6 mm into it; now the filter knows the post and stops the arm before contact, but the scripted routine has no way to route around it, so the place fails.

Verdict: the post now blocks the carry in the test. The stop is safe (no contact), but the task fails. Whether the place should route around the post or the test should move the post is a decision for David.

## 4. Stance runs (filter on; drop from the trace, landing to lowest point after open)

| Run | Outcome | Weight | Error | Landing | Release drop | Max tilt after open | Stalls | Filter (calls, KONG, HOLD) |
|---|---|---|---|---|---|---|---|---|
| Forced (stance 0.9738, 1.0785, -2.3152, 0.0775; full-check seed 1) | SUCCESS | 0.2249 kg | +12.5 % | 72.16 s, blocked cue | 1.20 mm | 1.58 deg | none | 6150, KONG 805, HOLD 1 |
| Default (sampler clock seed) | SUCCESS | 0.2342 kg | +17.1 % | 73.89 s, blocked cue | 2.60 mm | 1.84 deg | none | 6339, KONG 497 (default run), HOLD 0 |

Default stance: (1.1493, 1.0456), pedestal 0.1131, yaw -2.376 (changed from the previous round's default (1.0119, 1.0910) because the sampler rules changed). Place window palm pushes against the hotplate: 45 (forced) and 55 (default) ticks, see section 2.

## 5. Sampler, seed 811929025, PLAN4, all 50 candidates (before = report 20261202_1812; after = this round)

Gate: 54 draws; 4 rejected (finger vs hotplate top plate 1, body_link0 vs bench_top 2, path-in 1); 50 to the full check. Same before and after.

| Check | Before (1812, after the trial and home changes) | After (this round) |
|---|---|---|
| Full-check PASS | 12 | 12 |
| home_clearance | 13 | 13 |
| ik (task 1 pick, grasp band) | 11 | 11 |
| place_angle_window | 7 | 7 |
| occlusion | 2 | 2 |
| placed_beaker | 2 | 2 |
| body | 2 | 2 |
| view | 1 | 1 |
| Trial run ran | 12 | 12 |
| Trial run PASS | 11 | 11 |
| Trial run FAIL | 1 (draw 48, pick IN STALL 8.2 mm, bound 5 mm) | 1 (same) |

No more stances pass for this seed from items 3 and 4. Why: item 3 (grasp band 5 mm) only changes draws whose grasp solution misses by between 0.5 and 5 mm; the 11 IK failures are "no collision-free solution in any approach direction", which the tolerance does not affect. Item 4 (placed-beaker 20 mm) moves only draws whose distance lies between 20 and 40 mm; the two placed failures are at -7 mm and 5 mm, so they fail at both limits.

Stance found: yes, candidate 1 (draw 1; the first pass in the generator order: "candidate 1 full check PASS, dryrun PASS" in the log). The record's chosen field is the last pass (a drain artefact of the diagnostic run).

Record: data/logs/sampler_records/sampler_filter_seed_all_811929025_20261202_192827_602567.json; log data/logs/t4d5f2_c_sampler_all_20261202_1829.log (exit 0).

## 6. Test results

| Test | Result | Exit | Log |
|---|---|---|---|
| a. gripper_force_test (filter on) | 19 PASS, 15 FAIL of 34 (no target in the test, so the exemption does not apply; palm pushes unchanged) | 1 | data/logs/t4d5f2_a_gripper_20261202_1829.log |
| b. transit_clearance_test (filter on, scene post in the filter world) | 15 PASS, 1 FAIL of 16 (post check passes by clean stop, closest 39 mm; section 4 held-height check fails) | 1 | data/logs/t4d5f3_b_transit_20261202_1928.log |
| c. Sampler, all 50 candidates | see section 5 | 0 | data/logs/t4d5f2_c_sampler_all_20261202_1829.log |
| d. Forced stance | SUCCESS | 0 | data/logs/t4d5f2_d_forced_20261202_1829.log |
| d. Default stance | SUCCESS | 0 | data/logs/t4d5f2_d_default_20261202_1829.log |
| e. path_in_test | 5 of 5 PASS, PASS ALL | 0 | data/logs/t4d5f2_e_pathin_20261202_1829.log |
| Full suite (run_tests.sh), three runs (tags 20261202_1936, _resume, _resume_b) | see section 9 | | data/logs/suite_20261202_1936*_summary.txt |

mpvi_text_test was not run (Gemini reruns later, per the request).

## 7. Decisions needed from David

1. Gripper_force_test: the test drives the gripper without a pick, so the hand exemption does not apply to it. Should the test set a target, or stay as a direct grasp test with the filter's palm pushes against the beaker and bench (15 of 34 fail)?
2. The place window's palm pushes against the hotplate (45 and 55 ticks): should the hotplate also be exempt while the hand's target is the beaker placed on it?
3. Transit: with the post in the filter's world, the carry stops and the place fails. Should the scripted routine route around a blocking obstacle, or should the test move the post?
4. Grasp-band IK: the other pick path points (over, standoff, lift, back) still use 0.5 mm. Move them to the move classes too?
5. The stance rejection counts do not change for this seed (section 5). Is the 20 mm placed-beaker limit right, given it does not change the seed's result?
6. Full suite result and push (section 9).

## 8. Not done

- mpvi_text_test (not run by request).
- Whether the link 7 (wrist) should be in the hand exemption (the spec says palm and fingers only).
- Transit route-around behaviour (decision 3).
- The other pick path points' IK tolerance (decision 4).
- The untracked file docs/reports/20261202_1734_cheating_audit.md is not mine and is not committed.

## 9. Full suite and push

The full suite did not complete in one run. The driver died twice in the tmux session at command_bridge_test (the session was gone; the log ends after check 20). The rest ran in two resumed runs. command_bridge_test was then run alone under the 6 GB cap: it was killed (exit 143) at check 21, the pedestal check, with the filter on; with the filter forced off it passes 21/21 (scratch wrapper, log data/logs/t4d5f4_cb_filteroff_20261202_2139.log). mpvi_text_test was stopped after its planner reply came from the cache and before any live call (not run, by request).

Results (run 20261202_1936: 23 exit 0, 4 failures; run _resume: command_bridge killed; run _resume_b: 41 exit 0, 6 failures, of which 4 were fixed by 354c188 and rerun):

| Test | Result | Cause (where known) |
|---|---|---|
| gripper_force_test | 19 of 34 (exit 1) | filter on; the test has no pick target, so the exemption does not apply |
| grasp_lift_test | 1 of 4 | filter on (not yet attributed; direct grasp, no target) |
| target_mode_test | 14 of 16 | filter on (not yet attributed; command ramp) |
| landing_cue_test | 2 of 4 | filter on (not yet attributed; load cue alone) |
| command_bridge_test | killed at check 21 (6 GB cap) with filter on; 21 of 21 with filter off | filter default on: memory in the pedestal run |
| full_check_test | 30 of 31 | this round: at pedestal 0.120 the candidate is rejected by placed_beaker (-14 mm), not home_clearance; the test expects home_clearance (items 4 and 5 changed the limits); expectation needs David's decision |
| mpvi_text_test | not run (stopped, no live calls) | by request |
| safety_filter_braking_b_test, safety_filter_touch_test, safety_filter_spec_test, safety_filter_sequential_push_test | failed before 354c188 (AttributeError: adapter read entry.properties; test fakes have none) | fixed: rerun exit 0 (braking_b, touch, spec); sequential_push 43 of 43 |
| transit_clearance_test (separate run) | 15 of 16; clean stop (PLAN_FAILED, stall and recovery reported, closest 39 mm); section 4 held-height check fails | the post is now in the filter's world, which stops the carry (section 3) |

Gate: NOT MET. The suite has failures that are not resolved (gripper_force, grasp_lift, target_mode, landing_cue, command_bridge, full_check). Nothing is pushed. The local commits (about 15 this round) are ready for David to review.

Decision asked of David before any push: (a) the filter default "on" makes several direct tests (gripper, grasp lift, landing cue, target mode, command bridge memory) fail; accept those as known, change those tests to set a target or run with the filter off, or change the filter; (b) full_check_test expectation; (c) whether the post should be routed around.
