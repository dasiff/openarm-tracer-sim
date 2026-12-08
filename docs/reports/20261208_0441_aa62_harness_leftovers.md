Written for: David (results of the aa62 harness-leftovers task, Dec 7 to 8, branch audit-harness-leftovers).

# aa62 harness leftovers: results

Branch audit-harness-leftovers, from main 69fccf5. Merged into main with --no-ff as 3a069ed and pushed (`git push origin main`, 69fccf5..3a069ed, no force push). Merging main into the branch changed nothing: main was already an ancestor, no conflicts. Full suite 75 of 75 exit 0 on d53bc7c, through run_capped.sh (CAP_GB=5); summary data/logs/suite_20261208_followups_summary.txt.

## Parts and follow-ups

| item | commit | result |
|---|---|---|
| Part 1: failed check with no routine = not done yet (M436, supersedes M435) | dd1e0e9 | done |
| Part 2: gravity_ff and weight_estimate copy only robot joints and base pose (M437) | cfd79fc | done |
| Part 3: elbow_clearance_log live reads behind the oracle door, labelled (M438) | aef6035 | done |
| Part 4: known objects stored as their catalog shape (M434, David's decision) | 7284b61 | done as follow-up 1 (M439) |
| Part 5: check_success to oracle; apply_task_poses and spawn_and_settle to episode_start | e4a71ba | done; plate_top_z, scene_heights, view_points, home_targets listed, not moved |
| Follow-up 1: filter reads known-object shapes from the world model entry (M439) | 7284b61 | done |
| Follow-up 2: task_beaker_hotplate reads from world model and map | none | NOT DONE: interface decision needed |
| Follow-up 3: gravity_ff base pose from the world model | none | NOT DONE: interface decision needed |
| Follow-up 4: guard counts the missed world-pose fields | 5db99a0 | done: open reads 272 to 322 |
| Follow-up 5: exact baseline folders in M433 | 7c6dc0a | done |
| Lab-map answers of David (Dec 6) | 7284b61 (M440) | recorded |

## Open reads (four-doors guard)

| step | open reads | modules |
|---|---|---|
| task start | 279 | 30 |
| after Part 1 | 279 | 30 |
| after Part 2 | 279 | 30 |
| after Part 3 | 279 | 30 |
| after Part 5 | 272 | 30 |
| after follow-up 1 | 272 | 30 |
| after follow-up 4 (guard extended) | 322 | 34 |

Follow-up 4 added the data fields xanchor, xaxis, cam_xpos, cam_xmat, light_xpos, light_xdir, cdof, cdof_dot, cfrc_ext, cfrc_int, subtree_angmom, and the model fields body_pos, body_quat, site_pos, site_quat, jnt_pos, jnt_axis, cam_pos, cam_quat, light_pos, light_dir, qpos0. They reveal 58 reads: 50 open in 15 modules (counts updated; arm_kinematics, eagle_view, mpvi_monitors and safety_filter/tick newly listed), and 8 in door or allowed-category modules.

## Identity (seeded mpvi_pipeline_test, forced_failed_pick_test, transit_clearance_test vs M433)

| after | mpvi | forced | transit |
|---|---|---|---|
| Part 1 (dd1e0e9) | identical (reported at the time; data/logs/aa62/harness_20261207) | identical | 37 of 37 identical |
| Part 2 (cfd79fc) | 14/14; 72 of 72 replay chunk fields identical | 6/6; 180 of 180 identical | 15/15; run_20261207_202827, 37 of 37 identical to run_20261206_210236 |
| Part 3 (aef6035) | 14/14; 72/72; elbow_clearance.json identical | 6/6; 180/180 | 15/15; run_20261207_212439, 37/37 |
| Part 5 (e4a71ba) | 14/14; 72/72; elbow JSON identical | 6/6; 180/180 | 15/15; run_20261207_225813, 37/37 |
| Follow-up 1 (7284b61) | 14/14; 72/72; elbow identical; recording run_20261208_005914 vs run_20261206_211931: 37 of 37 | 6/6; 180/180; recording run_20261208_010833 vs run_20261206_214638: 37 of 37 | 15/15; recording run_20261208_011836 vs run_20261206_210236: 37 of 37 |

Caveat: for Parts 2, 3 and 5, mpvi and forced were compared on replay chunks against the M433 keep folders, not the M433 recordings; only transit was compared against a recording. Follow-up 1 compared the mpvi and forced recordings too. Part 1 identity is as reported at the time; not re-checked here.

## Tests run

| test | result | changed from before | why |
|---|---|---|---|
| four_doors_guard_test | pass at each step | yes | KNOWN_OPEN counts, ROBOT_MODEL re-keys, field lists (follow-up 4) |
| orchestrator_retry_test | 13/13 | yes | section 3 rewritten for M436 |
| vlm_checker_test | 48/48 | yes | two checks now "not done yet" (M436) |
| grounding_test | 65/65 | no | |
| mpvi_monitor_test | 15/15 | no | |
| gravity_ff_test | 13/13 | no expectation changed | Part 2 code change |
| lift_weigh_test | PASS | no | Part 2 |
| weight_reading_timing_test | PASS | no | Part 2 |
| held_mass_ramp_test | PASS | no | Part 2 |
| held_mass_clear_test | PASS | no | Part 2 |
| beaker_hotplate_success_test | 5/5 | no | Part 5; this run was NOT capped (noted by David, no action) |
| beaker_hotplate_correction_test | 8 PASS, 0 FAIL, exit 0 | no | Part 5; capped; data/logs/aa62/part5_harness_correction_20261207_2153.log |
| stance_select_moved_test | 9/9 | no | identity queues, Parts 3 and 5 |

## Full suite

Run on d53bc7c, tag 20261208_followups: 75 of 75 exit 0. An earlier run (tag 20261207_harness, on 7ef870c) was stopped by David's instruction after 33 passes with no failures; cc_loop_tests was interrupted and no end marker was written.

| test | exit | at | last output line |
|---|---|---|---|
| lidar_test | 0 | 01 | 31:01: PASS  8 the scan rate is 10 per second at 150 command ticks per second: scans in 15 |
| search_timeline_test | 0 | 01 | 31:01:   PASS  moved: accepted candidate 15's ghost sits at its logged stance |
| search_display_isolation_test | 0 | 01 | 31:16:   PASS  the ghost really was drawn (extra geoms appended to the viewer scene)  233  |
| arm_kinematics_test | 0 | 01 | 31:20: 18/18 checks passed |
| grasp_rules_test | 0 | 01 | 31:29: 33/33 checks passed |
| arm_collision_test | 0 | 01 | 31:36: 17/17 checks passed |
| gripper_geometry_test | 0 | 01 | 31:42: 23/23 checks passed |
| furniture_map_test | 0 | 01 | 31:48: 31/31 checks passed |
| stance_finder_test | 0 | 01 | 31:50: 28/28 checks passed |
| pour_scene_test | 0 | 01 | 35:55: 21/21 checks passed |
| home_pose_test | 0 | 01 | 42:17: 34/34 checks passed |
| gripper_force_test | 0 | 01 | 52:00: 34/34 checks passed |
| grasp_lift_test | 0 | 02 | 01:03: 4/4 checks passed |
| beaker_hollow_test | 0 | 02 | 01:09: 21/21 checks passed |
| target_mode_test | 0 | 02 | 01:29: 16/16 checks passed |
| held_mass_ramp_test | 0 | 02 | 01:34: RESULT: PASS |
| held_mass_clear_test | 0 | 02 | 01:38: PASS ALL |
| landing_cue_test | 0 | 02 | 24:22: 4/4 cases passed |
| held_load_valid_test | 0 | 02 | 24:22: PASS ALL |
| lift_weigh_test | 0 | 02 | 24:23: PASS ALL |
| path_in_test | 0 | 02 | 26:50: PASS ALL |
| release_relax_test | 0 | 02 | 26:50: PASS ALL |
| script_release_feedback_test | 0 | 02 | 26:53: PASS ALL |
| release_gripper_fixes_test | 0 | 02 | 26:57: PASS ALL |
| sequential_policy_test | 0 | 02 | 26:57: 15/15 checks passed |
| beaker_hotplate_correction_test | 0 | 02 | 46:43: 9/9 cases as expected |
| beaker_hotplate_success_test | 0 | 02 | 46:50: 5/5 cases PASS |
| command_bridge_test | 0 | 02 | 48:02: 21/21 checks passed |
| pedestal_lift_test | 0 | 02 | 49:05: 19/19 checks passed |
| rest_contacts_test | 0 | 02 | 49:11: 22/22 checks passed |
| robot_vs_urdf_test | 0 | 02 | 49:15: 25/25 checks passed |
| reach_map_holes_test | 0 | 02 | 49:16: |
| reach_map_restamp | 0 | 02 | 49:19: |
| cc_loop_tests | 0 | 02 | 51:10: |
| cc_mode_tests | 0 | 03 | 26:41: 39/39 checks passed |
| mpvi_postprocess_test | 0 | 03 | 26:41: 54/54 checks passed |
| grounding_test | 0 | 03 | 26:42: 65/65 checks passed |
| llm_calls_test | 0 | 03 | 26:43: 35/35 checks passed |
| vlm_checker_test | 0 | 03 | 26:44: 48/48 checks passed |
| orchestrator_retry_test | 0 | 03 | 26:45: 13/13 checks passed |
| gaussian_sampling_test | 0 | 03 | 26:46: 33/33 checks passed |
| edge_sampling_test | 0 | 03 | 27:02: ALL PASS |
| mpvi_monitor_test | 0 | 03 | 27:06: 15/15 checks passed |
| full_check_test | 0 | 03 | 29:04: 31/31 checks passed |
| nav_core_test | 0 | 03 | 29:13: 32/32 checks passed |
| nav_follow_test | 0 | 03 | 29:20: 10/10 checks passed |
| nav_follow_sim_test | 0 | 03 | 33:49: 5/5 checks passed |
| nav_pipeline_follow_test | 0 | 03 | 53:50: 14/14 checks passed (follow on) |
| weight_reading_timing_test | 0 | 03 | 53:51:   PASS  one tick at 0.006 rad/s inside the window: not still |
| gravity_ff_test | 0 | 03 | 53:58: 13/13 checks passed |
| stance_select_pipeline_test | 0 | 04 | 06:24: 7/7 checks passed |
| stance_select_moved_test | 0 | 04 | 19:03: 9/9 checks passed |
| scene_heights_test | 0 | 04 | 19:11: 12/12 checks passed |
| approach_angle_list_test | 0 | 04 | 19:12: 14/14 checks passed |
| support_test | 0 | 04 | 19:13: 18/18 checks passed |
| mpvi_pipeline_test | 0 | 04 | 34:13: 14/14 checks passed |
| safety_filter_model_check | 0 | 04 | 34:20: CROSS-CHECK combined model: 600 configs, solver FK (helper) vs MuJoCo geometry: max |
| safety_filter_distance_test | 0 | 04 | 35:02: PASS |
| safety_filter_shapes_test | 0 | 04 | 35:20: PASS |
| safety_filter_plugin_test | 0 | 04 | 35:21: ALL PASS |
| safety_filter_sleep_mask_test | 0 | 04 | 35:32: 5/5 checks passed |
| safety_filter_braking_test | 0 | 04 | 35:46: PASS look-ahead: stopped at the stop target (no room) stays stopped while the comma |
| safety_filter_braking_b_test | 0 | 04 | 36:04: PASS ceiling pair: room is the distance to the margin boundary (gap - margin, not g |
| safety_filter_braking_c_test | 0 | 04 | 36:17: PASS closing component: the closest hand point's own velocity (5 cm/s toward the be |
| safety_filter_braking_d_test | 0 | 04 | 36:47: ALL PASS |
| safety_filter_braking_e_test | 0 | 04 | 36:55: ALL PASS |
| safety_filter_never_touch_test | 0 | 04 | 37:04: ALL PASS |
| safety_filter_touch_test | 0 | 04 | 37:12: PASS |
| safety_filter_structure_test | 0 | 04 | 37:14: PASS |
| safety_filter_link_rules_test | 0 | 04 | 37:14: PASS |
| safety_filter_gap_rule_test | 0 | 04 | 37:15: PASS |
| safety_filter_resolver_test | 0 | 04 | 37:36: PASS |
| safety_filter_spec_test | 0 | 04 | 38:42: PASS |
| safety_filter_kong_style_test | 0 | 04 | 38:52: PASS |
| safety_filter_sequential_push_test | 0 | 04 | 40:16: PASS |

## Not done and decisions needed

1. **Follow-up 2** (src/task_beaker_hotplate.py): plate_top_z and scene_heights should read the hotplate from the world model and the bench from the map; view_points from the world model; home_targets from the robot description or the map. Interface decision needed: pass the world model into plate_top_z, scene_heights and view_points (callers: src/task_points.py, src/stance_select.py:215, src/world_model.py via task_heights, experiments), or keep the signatures and add an optional world argument. For home_targets: is it the robot's own pose (robot description) or relative to the bench (map)?
2. **Follow-up 3** (src/gravity_ff.py base pose): needs an explicit base-pose argument on torques and torques_arm_only, with about 25 call sites (src/control_loop.py:1078 already has the world base in its scratch; src/weight_estimate.py; experiments). Interface decision needed.
3. Remaining reads in the task module (12, listed in the guard): plate_top_z, scene_heights, view_points, home_targets.
4. Staging's distance method: left to the navigation conversation (David, Dec 6).
5. Guard limit: it matches MjData and MjModel pose fields by name, so a field read through a differently named variable is not seen.

## Permission prompts

None recorded in this session.

## Commits (69fccf5..3a069ed, in order)

- dd1e0e9 Part 1: failed check with no routine = not done yet (M436)
- cfd79fc Part 2: gravity feedforward and weight estimate copy only robot joints and base (M437)
- aef6035 Part 3: elbow clearance log behind the oracle door (M438)
- e4a71ba Part 5: check_success to oracle; setup writes to episode_start
- 7ef870c progress: Parts 2 to 5 identity
- 0e99ede progress: suite started (first run, stopped)
- 7284b61 follow-up 1: known-object shapes in the world model (M439, M440)
- 5db99a0 follow-up 4: guard counts the missed world-pose fields
- 7c6dc0a follow-up 5: exact M433 baseline folders
- d53bc7c progress: follow-ups 1, 4, 5 done; 2 and 3 waiting
- 427f429 progress: overnight suite 75 of 75 on d53bc7c
- 3a069ed merge of audit-harness-leftovers into main (--no-ff), pushed
