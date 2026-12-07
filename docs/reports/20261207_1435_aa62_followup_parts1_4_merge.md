Written for: David (task aa62 follow-up, Parts 1 to 4; the final results).

# Task aa62 follow-up: Parts 1 to 4 and the merge

## Results
- **Part 1, navigation:** the bench is not lost. Navigation takes its obstacles from the live model's geoms (src/staging_source.py:469-476, src/nav_footprint.py obstacles_from_model), not from the lab map or the world model. Planner run from x -3.5 to x +3.5 across the bench: with the model geoms, with the map's fixtures, and with the map plus the loose furniture, all found a route around the bench (closest sample 0.62 m from its outline, none inside). Test updated: experiments/nav_core_test.py (world-model list check now expects the bench plus the ten loose entries, the bench matching the map; new check for the route with the map's fixtures). nav_core_test --sim 32/32. Side finding, not fixed: on the model-geom and map-plus-loose sets, plan_route returns ok with smoothed False and the final heading 135 deg off the goal heading; the map-only set ends correctly.
- **Part 2, tests:** safety_filter_braking_test and _b_test: recording fields added to the doubles (both pass). grounding_test: 5 checks now say the decided behaviour (no precondition check, M424): 65/65. mpvi_monitor_test: 2 checks changed (drop during the pick advances the plan, not retried; drop during the carry stops the plan, operator not asked): 15/15. orchestrator_retry_test rewritten for no retry: 12/12 (its no-routine check depends on Part 3; it sits in the Part 3 commit).
- **Part 3, VLM checker:** cause: src/orchestrator.py:335 called mod["check_failed"] for any failed manipulation check; the VLM test's module has no such key, so KeyError. The checker's return fields (passed, reason, details) already match what the orchestrator reads. Fix: hand the check to the routine only when the module has check_failed (default routine has it, so default path unchanged); otherwise the plan stops (decision M435, our choice, needs David). vlm_checker_test 48/48, file unchanged.
- **Identity runs (faf6289 code; queue data/logs/aa62/final_20261207/):** stance 811929025 (43 of 54) and 3007079506 (38 of 52): candidate lists identical to M433 ignoring wall-clock fields and the run folder path. Mpvi run_20261207_111731: 37 of 37 common fields identical to run_20261206_211931. Forced run_20261207_111734: 37 of 37 identical to run_20261206_214638. Transit run_20261207_113229: 37 of 37 identical to run_20261206_210236; 15/15 checks; closest 29.83 mm; TIMEOUT as before. No new baselines.
- **Suite (Part 4):** full experiments/run_tests.sh on c9f15f9 under run_capped.sh, CAP_GB=5, beside the transit run: 75 of 75 exit 0, nothing skipped, ALL_DONE. Summary data/logs/suite_20261207_final_summary.txt. Started 11:38, finished about 14:35.
- **Merge:** main had 4 commits not on the branch (b0ceb3a, d55c933, 284f83d, ff01003; David's calc-only reports and figures, marked "Not pushed"); no file overlap with the branch, so no conflicts and no test reruns. main merged into the branch (a8e39ad), then the branch into main with a merge commit (--no-ff, 69fccf5), and git push origin main: 3118d62..69fccf5. main head before: ff01003; after: 69fccf5. The push published those 4 calc commits too.

## Commits (this task)
- 49c73db Part 1: nav_core_test (navigation check)
- 10f3fad Part 2: tests out of date (braking doubles, grounding, mpvi_monitor)
- faf6289 Part 3: orchestrator M435 and orchestrator_retry_test rewrite
- c9f15f9 progress: identity queue started
- ec27d42 suite runner header (corrects the one-process wording) and suite result
- a8e39ad merge main into cheating-audit-build
- 69fccf5 merge into main (pushed)

## Open items and decisions for David
1. M435: a failed manipulation check with no routine to take it stops the plan (our choice; row in docs/mpvi_decisions.md). Confirm or change.
2. Navigation reads the live model, not the map or world model (staging_source nav_build). Step 2 reroutes (home_clearance_map, furniture_map, nav_footprint, staging_source, elbow_clearance_log) and parts 3 to 5 of the earlier task are not done; loose-shape storage (decision 4) still open.
3. plan_route fallback: ok with a wrong final heading on the model-geom and map-plus-loose sets (start (-3.5,0,0), goal (3.5,0,0)). Not fixed; needs a look at the polyline fallback.
4. The four calc commits on main were pushed with the merge; they were marked "Not pushed".
5. The branch backup push (origin cheating-audit-build) was not needed after the merge; the branch is not pushed separately.

## Suite table (75 tests, run on c9f15f9; code identical to the final main)
| test | exit | result (last line of its log) |
|---|---|---|
| lidar_test | 0 | PASS  8 the scan rate is 10 per second at 150 command ticks per second: scans in 150 ticks: 10 (scan_every_tic |
| search_timeline_test | 0 | PASS  moved: accepted candidate 15's ghost sits at its logged stance |
| search_display_isolation_test | 0 | PASS  the ghost really was drawn (extra geoms appended to the viewer scene)  233 geoms |
| arm_kinematics_test | 0 | 18/18 checks passed |
| grasp_rules_test | 0 | 33/33 checks passed |
| arm_collision_test | 0 | 17/17 checks passed |
| gripper_geometry_test | 0 | 23/23 checks passed |
| furniture_map_test | 0 | 31/31 checks passed |
| stance_finder_test | 0 | 28/28 checks passed |
| pour_scene_test | 0 | 21/21 checks passed |
| home_pose_test | 0 | 34/34 checks passed |
| gripper_force_test | 0 | 34/34 checks passed |
| grasp_lift_test | 0 | 4/4 checks passed |
| beaker_hollow_test | 0 | 21/21 checks passed |
| target_mode_test | 0 | 16/16 checks passed |
| held_mass_ramp_test | 0 | RESULT: PASS |
| held_mass_clear_test | 0 | PASS ALL |
| landing_cue_test | 0 | 4/4 cases passed |
| held_load_valid_test | 0 | PASS ALL |
| lift_weigh_test | 0 | PASS ALL |
| path_in_test | 0 | PASS ALL |
| release_relax_test | 0 | PASS ALL |
| script_release_feedback_test | 0 | PASS ALL |
| release_gripper_fixes_test | 0 | PASS ALL |
| sequential_policy_test | 0 | 15/15 checks passed |
| beaker_hotplate_correction_test | 0 | 9/9 cases as expected |
| beaker_hotplate_success_test | 0 | 5/5 cases PASS |
| command_bridge_test | 0 | 21/21 checks passed |
| pedestal_lift_test | 0 | 19/19 checks passed |
| rest_contacts_test | 0 | 22/22 checks passed |
| robot_vs_urdf_test | 0 | 25/25 checks passed |
| reach_map_holes_test | 0 | (no summary line; exit 0) |
| reach_map_restamp | 0 | (no summary line; exit 0) |
| cc_loop_tests | 0 | (no summary line; exit 0) |
| cc_mode_tests | 0 | 39/39 checks passed |
| mpvi_postprocess_test | 0 | 54/54 checks passed |
| grounding_test | 0 | 65/65 checks passed |
| llm_calls_test | 0 | 35/35 checks passed |
| vlm_checker_test | 0 | 48/48 checks passed |
| orchestrator_retry_test | 0 | 12/12 checks passed |
| gaussian_sampling_test | 0 | 33/33 checks passed |
| edge_sampling_test | 0 | ALL PASS |
| mpvi_monitor_test | 0 | 15/15 checks passed |
| full_check_test | 0 | 31/31 checks passed |
| nav_core_test | 0 | 32/32 checks passed |
| nav_follow_test | 0 | 10/10 checks passed |
| nav_follow_sim_test | 0 | 5/5 checks passed |
| nav_pipeline_follow_test | 0 | 14/14 checks passed (follow on) |
| weight_reading_timing_test | 0 | PASS  one tick at 0.006 rad/s inside the window: not still |
| gravity_ff_test | 0 | 13/13 checks passed |
| stance_select_pipeline_test | 0 | 7/7 checks passed |
| stance_select_moved_test | 0 | 9/9 checks passed |
| scene_heights_test | 0 | 12/12 checks passed |
| approach_angle_list_test | 0 | 14/14 checks passed |
| support_test | 0 | 18/18 checks passed |
| mpvi_pipeline_test | 0 | 14/14 checks passed |
| safety_filter_model_check | 0 | CROSS-CHECK combined model: 600 configs, solver FK (helper) vs MuJoCo geometry: max |dS| 9.0e-12  |dE| 2.6e-11 |
| safety_filter_distance_test | 0 | PASS |
| safety_filter_shapes_test | 0 | PASS |
| safety_filter_plugin_test | 0 | ALL PASS |
| safety_filter_sleep_mask_test | 0 | 5/5 checks passed |
| safety_filter_braking_test | 0 | PASS look-ahead: stopped at the stop target (no room) stays stopped while the command closes |
| safety_filter_braking_b_test | 0 | PASS ceiling pair: room is the distance to the margin boundary (gap - margin, not gap - margin / 2) |
| safety_filter_braking_c_test | 0 | PASS closing component: the closest hand point's own velocity (5 cm/s toward the bench) sets the stopping dist |
| safety_filter_braking_d_test | 0 | ALL PASS |
| safety_filter_braking_e_test | 0 | ALL PASS |
| safety_filter_never_touch_test | 0 | ALL PASS |
| safety_filter_touch_test | 0 | PASS |
| safety_filter_structure_test | 0 | PASS |
| safety_filter_link_rules_test | 0 | PASS |
| safety_filter_gap_rule_test | 0 | PASS |
| safety_filter_resolver_test | 0 | PASS |
| safety_filter_spec_test | 0 | PASS |
| safety_filter_kong_style_test | 0 | PASS |
| safety_filter_sequential_push_test | 0 | PASS |
