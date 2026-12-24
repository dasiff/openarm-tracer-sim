# Experiments index

`experiments/` holds the test scripts, the launchers and one-off studies. This page lists only the ones that are still in use.

**Counts.** `experiments/` has 337 top-level scripts (329 `.py`, 8 `.sh`). 142 are listed below. The other 195 are one-off scripts; see git history.
The subfolders `experiments/baselines/` (reference CSVs and their notes), `experiments/llm_cache/` (cached Gemini replies that tests read),
`experiments/video_export_timing/` (outputs of a video-export timing study) and `experiments/test_patches/` (two patch files) hold data, not scripts, and are not listed.

**A script is listed when one of these is true:**
- another tracked `.py` file imports it (in `src/`, `experiments/`, `tools/`, `scripts/` or `legacy/`; imports from `docs/reports/` do not count);
- `experiments/run_tests.sh` runs it (81 scripts; the full suite is about an hour);
- a report in `docs/reports/` shows the command that ran it (`python experiments/<name>`, `bash ...`, or `run_capped.sh ... <name>`). The report named after each entry is the first such report. This check is a lower bound: a script whose report shows no command is counted, not listed.

Known failing: `reach_map_restamp` (see `experiments/known_failing.txt`). Lanes runner: `run_tests_lanes.sh` is on branch `suite-speedup`, not on `main`.

A listed `*_test.py` that is not in `run_tests.sh` is not run by the full suite. Run it by hand before relying on it.

## Stance (where the base stands, reach and view)

Listed: 41. Counted, not listed: 33 one-off scripts; see git history.

- `experiments/approach_angle_list_test.py`: Analytic tests of the per-task approach-angle lists (David, 2026-11-08; decision M279). (in run_tests.sh)
- `experiments/beaker_hotplate_staging_search.py`: Old staging search. Superseded by the reach maps and broken on the current beaker (its header says so). (imported by beaker_hotplate_layout_search.py)
- `experiments/edge_sampling_test.py`: Tests of the edge sampler (David, 2026-11-10; decisions-log M300): usable edges, support chain, region geometry, overlap... (in run_tests.sh)
- `experiments/full_check_test.py`: Tests of the faster full check (src/full_check.py), the clearance map of the quick search (src/home_clearance_map.py) and... (in run_tests.sh)
- `experiments/furniture_map_test.py`: Tests of src/furniture_map.py (the layered furniture map, B2.9), on a made-up scene and on the real task scene. (in run_tests.sh)
- `experiments/gaussian_sampling_test.py`: Analytic tests of the Gaussian stance sampler (Revision 3: polar draw) and the place-angle middle rule (David, 2026-11-10; decision M299). (in run_tests.sh)
- `experiments/grasp_ik_targets.py`: Arm targets of the test-only scripted grasp moves, computed by inverse kinematics from the beaker's position at the stance... (imported by episode_test_sources.py)
- `experiments/home_pose_test.py`: Tests of the home pose ("zombie pose") the staging ends in: both arms at home at the handoff, clear of everything, the... (in run_tests.sh)
- `experiments/layouts30_generate.py`: The 30-layout generator (task brief section 2, 2026-12-03): draws the beaker and hotplate positions from a fixed seed and... (imported by layouts30_test.py)
- `experiments/path_in_test.py`: Test of the sampler's path-in check (src/stance_select.path_in_clear_at, DECIDED 2026-12-01, decisions-log M370). (in run_tests.sh)
- `experiments/pour_helpers.py`: Test helpers for the pouring scene (B3): a kinematic pour of one beaker over the other, and the settling of the scene. (imported by pour_scene_test.py, pour_timing_test.py)
- `experiments/pour_scene_test.py`: Tests of the pouring scene (src/pour_scene.py, B3). (in run_tests.sh)
- `experiments/reach_map_build.py`: B2.5/B2.6/B2.7/B2.8 build of the grasp reachability maps: both arms, all 12 approach bins, collision filter on (design plan 3.1). (imported by reach_map_restamp.py)
- `experiments/reach_map_holes_test.py`: Synthetic test of src/reach_map.fill_small_pockets and the map file round trip (no MuJoCo). (in run_tests.sh)
- `experiments/reach_map_pilot.py`: B2.3 pilot of the grasp reachability map: one arm, one approach bin, built by IK flood fill (src/reach_map.py). (imported by reach_map_build.py)
- `experiments/reach_map_restamp.py`: Updates the staleness stamp of the existing reach maps deliberately (decisions-log M160), keeping every voxel. (in run_tests.sh)
- `experiments/reach_model_fit.py`: Fit the Gaussian reach model (src/reach_model.py) to the filtered left maps (data/reach_map_before_bench) and score it. (imported by reach_model_fit_asym.py, reach_model_fit_r.py and more)
- `experiments/reach_model_plot.py`: PNG: the maps' reachable region against the Gaussian model's, in the shoulder frame, at the vertical offsets of the standard... (imported by reach_model_plot_asym.py)
- `experiments/sampler_scene.py`: Test helper (M370 retarget, 2026-12-01): puts extra cylinder posts into the scene that the sampler's full check builds. (imported by transit_clearance_test.py)
- `experiments/scene_heights_test.py`: Test of the single source of heights (David 2026-11-08): the bench top, the hotplate's plate top, the beaker's z and the... (in run_tests.sh)
- `experiments/search_display_isolation_test.py`: Isolation test of the stance-search display (decisions-log M321; design plan 7.1): the ghost, the panel, the clock and the... (in run_tests.sh)
- `experiments/search_timeline_test.py`: Tests of the stance-search display data (decisions-log M321; src/search_timeline.py). (in run_tests.sh)
- `experiments/search_video.py`: Renders the stance-search video of a successful run (decisions-log row M321): the ghost robot imagining candidate stances... (imported by safety_filter_cat_video.py; report video_export_speed_20261116.md)
- `experiments/stance_calc.py`: The pipeline's calculated checks as HARD rules for the stance optimizer (M532, PROPOSED 2026-12-09). (imported by missed_stance_check.py, missed_stance_grid_calc.py and more)
- `experiments/stance_failure_six_run.py`: The six-candidate run of M281 (David, 2026-11-09): the stance checks of the three overnight order-test flips and three other... (imported by stance_failure_order_test.py, stance_group_replay_test.py)
- `experiments/stance_finder_test.py`: Tests of src/stance_finder.py (B2.10) on made-up cases only: ball-shaped arm maps, empty or simple furniture maps, a made-up robot. (in run_tests.sh)
- `experiments/stance_from_map.py`: Stance finder on the built grasp maps for the current layout, four cases, and IK verification of the top stances (David... (imported by full_check_test.py, stance_check_profile.py and more)
- `experiments/stance_optimizer.py`: Stance optimizer: cross-entropy method on score v2 (2026-12-09; M527 settings, M528 region, M529 scope; all PROPOSED, David to decide). (imported by missed_stance_check.py, missed_stance_grid_calc.py and more)
- `experiments/stance_optimizer_exact.py`: Exact check of the optimizer's stances (2026-12-09; M527/M529, rerun for M532/M533). (imported by missed_stance_check.py, missed_stance_grid_calc.py)
- `experiments/stance_score_arm_model.py`: Writes data/stance_score/arm_model.json: the left arm, the resting arms, the eagle camera and the base footprint for the... (report 20261209_0330_stance_score_weights.md)
- `experiments/stance_score_followup2.py`: Follow-up 2 (2026-12-09, David's answers): the same set C (898 labelled stances, data/stance_score/setc_labels) scored with... (imported by stance_score_v2.py)
- `experiments/stance_score_setc.py`: Set C and the follow-up study of the stance score (2026-12-09). (imported by stance_score_followup2.py, stance_score_v2.py)
- `experiments/stance_score_study.py`: Weight study for the heuristic stance score (design_plan.md section 19; decision rows M487-M501). (imported by missed_stance_check.py, place_diagnosis_cad.py and more; report 20261209_0330_stance_score_weights.md)
- `experiments/stance_score_test.py`: Unit tests for src/stance_score.py (design_plan.md section 19; rows M487-M501). (report 20261209_0330_stance_score_weights.md)
- `experiments/stance_score_v2.py`: Score v2 analysis (2026-12-09, David's decisions 1-7; decision rows M515 to M519, M517 is the X study). (imported by missed_stance_check.py, place_proxy_study.py and more)
- `experiments/stance_search_proof.py`: ONE real stance search on the staging layout (TASK_CFG), called from a run folder: the real full check and the real dry run, no stub. (imported by stance_search_exception_check.py, stance_search_logging_test.py)
- `experiments/stance_select_moved_test.py`: The bench region stance selection on a moved layout (David 2026-10-25): the beaker and the hotplate shifted 15 cm along the... (imported by gravity_ff_compare.py, moved_place_diag.py and more; in run_tests.sh; report 20261129_2310_m121_moved_layout_far_apart.md)
- `experiments/stance_select_pipeline_test.py`: The bench region stance selection in the live pipeline (David 2026-10-23, C3): the plan "navigate to the beaker, pick it up... (in run_tests.sh)
- `experiments/stance_sensitivity.py`: D2 sensitivity check (report only): the stance search of experiments/stance_two_points.py rerun with ONE thing changed at a time. (imported by stance_check_profile.py, stance_checker_build_time.py and more)
- `experiments/stance_two_points.py`: D2: can ONE stance of the base reach both the beaker's grasp band and the place point above the hotplate with the left arm? Direct IK checks (no map). (imported by stance_check_profile.py, stance_checker_build_time.py and more)
- `experiments/support_test.py`: Tests of the support chain and the stance method choice (src/support.py, addendum G, decisions-log M174) on made-up world... (in run_tests.sh)

## Navigation (localizer, route, self-orientation)

Listed: 13. Counted, not listed: 11 one-off scripts; see git history.

- `experiments/beaker_hotplate_correction_test.py`: Force disturbances of the base during the staging (src/staging_source.py) and check what the staging does. (in run_tests.sh)
- `experiments/lidar_test.py`: Tests of the simulated lidar (navigation stage 1; design plan 13.1; rows M328, M336, M341). (imported by lidar_slice_picture.py, localization_map_picture.py and more; in run_tests.sh)
- `experiments/localization_map_test.py`: Tests of the localization map (navigation stage 2; design plan 13.1; decision row M345). (in run_tests.sh)
- `experiments/localizer_physics_checks.sh`: Physics checks of the particle filter (navigation stage 4, follow-up): the staging drives at three odometry error levels (no... (report 20261208_2035_localizer_stage4_followup.md)
- `experiments/localizer_staging_run.py`: Test C (navigation stage 4): the particle filter in a staging drive, at one odometry error level. (report 20261208_2035_localizer_stage4_followup.md)
- `experiments/localizer_test.py`: Tests of the particle filter (navigation stage 4; design plan 13.1; decision rows NAV-3 and NAV-4). (imported by localizer_bias_source_check.py, localizer_field_timing_check.py and more; in run_tests.sh)
- `experiments/localizer_variant_comparison_check.py`: Read-only comparison of particle-filter scoring variants on real lidar scans (navigation stage 4; the lean follow-up). (imported by localizer_field_timing_check.py)
- `experiments/nav_core_test.py`: Tests of the navigation core (src/nav_grid.py, src/nav_planner.py, src/nav_smooth.py, src/nav_footprint.py): plain Python on... (imported by nav_follow_test.py; in run_tests.sh)
- `experiments/nav_follow_sim_test.py`: The follower in the simulator: the whole staging (ARMS, PEDESTAL, DRIVE, CREEP_IN) with NAV_CFG["follow"] off (today's... (in run_tests.sh)
- `experiments/nav_follow_test.py`: Tests of the follower (src/nav_follower.py) on a kinematic unicycle at the 150 Hz control tick (no simulator): the bench... (in run_tests.sh)
- `experiments/nav_pipeline_follow_test.py`: The minimal end-to-end MPVI pipeline (experiments/mpvi_pipeline_test.py: go to the bench, pick up the beaker, place it on... (in run_tests.sh)
- `experiments/self_orientation_check.py`: Self-orientation study (navigation stage 5; NAV-8 and NAV-9): 30 new seeded starts drawn under the parking rule (20... (imported by guess_cloud_study.py)
- `experiments/self_orientation_test.py`: Quick checks of the self-orientation pieces (navigation stage 5; src/self_orientation.py; no physics stepped). (in run_tests.sh)

## Safety filter (and the command bridge)

Listed: 25. Counted, not listed: 29 one-off scripts; see git history.

- `experiments/command_bridge_test.py`: Test of the command bridge (src/control_loop.py, COMMAND_BRIDGE_CFG in src/task_config.py, design plan section 1, row M193)... (imported by bridge_shrink_test.py; in run_tests.sh)
- `experiments/safety_filter_braking_b_test.py`: Braking layer Phase B (steps 7 to 9): held objects against the world, allowed-contact surfaces, widened pruning, bridge override. (in run_tests.sh)
- `experiments/safety_filter_braking_c_test.py`: Braking Phase C (David's fixes after the Phase B review): unit tests per step. (in run_tests.sh)
- `experiments/safety_filter_braking_d_test.py`: Braking Phase D (David's fixes after the Phase C review): unit tests per fix. (in run_tests.sh)
- `experiments/safety_filter_braking_e_test.py`: Braking Phase E (David's fixes after the Phase D review): unit tests per fix. (in run_tests.sh)
- `experiments/safety_filter_braking_episode.py`: Braking integration run (Part 2 Phase B, step 10): the scripted pick and place of the beaker with the safety filter ON and... (report 20261117_0312_braking_policy_part2d.md)
- `experiments/safety_filter_braking_test.py`: Braking layer (src/safety_filter/braking*.py, config BRAKING): unit tests, steps 1 to 6 of the Part 2 Phase A brief. (in run_tests.sh)
- `experiments/safety_filter_cat_run.py`: The cat demo run (headless, no render): the scripted pick and place of the moved layout (the layout of the stance-search... (imported by safety_filter_speed_util.py)
- `experiments/safety_filter_distance_test.py`: Safety filter: capsule-capsule and capsule-box distances against MuJoCo's own mj_geomDistance (no stepping). (in run_tests.sh)
- `experiments/safety_filter_gap_rule_test.py`: Safety filter Stage 2: gap rule numbers (M294, SF-29), the mode switch, the lever rule, the push direction. (in run_tests.sh)
- `experiments/safety_filter_kong_style_test.py`: Safety filter Stage 2b (kong_style): the resolver on fixed poses and scripted command streams (no physics). (in run_tests.sh)
- `experiments/safety_filter_link_rules_test.py`: Safety filter Stage 2: link categories (SF-28) and the config explanation test (every Stage 2 setting has a plain-word comment and a decision row). (in run_tests.sh)
- `experiments/safety_filter_never_touch_test.py`: Safety filter: never-touch objects (SF-65). (in run_tests.sh)
- `experiments/safety_filter_pick_scene.py`: Shared scene and IK setup for the pick-and-place measurements (kinematics only; nothing is stepped). (imported by safety_filter_link7_beaker_check.py, safety_filter_rule_check.py and more)
- `experiments/safety_filter_plugin_test.py`: Safety filter plug-in (src/safety_filter_plugin.py): modes, hold policy, last-sent bookkeeping, recording. (in run_tests.sh)
- `experiments/safety_filter_resolver_fixtures.py`: Shared fixtures of the Stage 2 resolver tests and the Kong comparison: the robot-only model, the shapes, the resolver with... (imported by camera_head_filter_test.py, safety_filter_kong_style_test.py and more)
- `experiments/safety_filter_resolver_test.py`: Safety filter Stage 2: the resolver on fixed poses and scripted command streams (no physics). (in run_tests.sh)
- `experiments/safety_filter_roundtrip.py`: Can geo_kin's collision ("safety") filter filter ROBOT joint positions? The filter is part of the teleop solver, so its... (imported by branch_jump_demo.py, elbow_snap_sweep.py and more; in run_tests.sh; report 20261110_1229_safety_filter_stage1.md)
- `experiments/safety_filter_rule_check.py`: SF-16 rule check and the real-geometry torso test (kinematics only; nothing stepped). (imported by safety_filter_link_counts.py, safety_filter_never_close_check.py)
- `experiments/safety_filter_sequential_push_test.py`: Safety filter Stage 2g (kong_style, SF-52 to SF-58): the one-pair-at-a-time sweep, on fixed poses and small scenes (no physics). (in run_tests.sh)
- `experiments/safety_filter_shapes_test.py`: Safety filter: the shapes from robot_shapes.json enclose the real collision geometry (no stepping). (in run_tests.sh)
- `experiments/safety_filter_sleep_mask_test.py`: Regression test for the safety filter's sleep-mask error (task aa62 follow-up; the ValueError "operands could not be... (in run_tests.sh)
- `experiments/safety_filter_spec_test.py`: Safety filter Stage 2: the resolver (kong_style, the only resolver) against the spec: gap rule numbers, pass-through, the... (in run_tests.sh)
- `experiments/safety_filter_structure_test.py`: Safety filter: structural checks (no simulation, no MuJoCo). (in run_tests.sh)
- `experiments/safety_filter_touch_test.py`: Safety filter: touch rules table, held objects (attach, release, fallback), broad phase, catalog and config. (in run_tests.sh)

## Neck and camera

Listed: 1. Counted, not listed: 11 one-off scripts; see git history.

Counted, not listed: the neck and camera scripts (`head_test.py`, `camera_head_*.py`, `neck_*.py`, `camera_*.py`). None of them is run by the suite or cited by a report command. `head_test.py` is the one to run first if the neck is changed.

- `experiments/safety_filter_neck_margin_test.py`: Safety filter: the left shoulder against the neck (David 2026-12-11; M547). (in run_tests.sh)

## Grasp, hold and release

Listed: 17. Counted, not listed: 19 one-off scripts; see git history.

- `experiments/beaker_hollow_test.py`: Tests of the hollow beaker (src/beaker.py, BEAKER_CFG in src/task_config.py) and of the contact friction it gets. (in run_tests.sh)
- `experiments/grasp_lift_test.py`: Grasp test of the hollow beaker: close the left gripper on it at the grip force table's value and lift it about 10 cm. (in run_tests.sh)
- `experiments/grasp_rules_test.py`: Tests of src/grasp_rules.py (the rules that make a hand pose a map grasp, design plan §3.1). (in run_tests.sh)
- `experiments/gravity_ff_test.py`: The gravity feedforward (src/gravity_ff.py, M185): ctrl = q_target + tau_ff / kp, gravity of the arm's OWN bodies at the measured pose. (imported by gravity_base_pose_test.py; in run_tests.sh)
- `experiments/grip_pad_contact.py`: Where the beaker touches the finger pads: MEASUREMENT ONLY (David, Oct 26, step 4; hypothesis: the fingers hold the beaker by their tips). (imported by grip_failure_weight_model.py, grip_pad_cause.py)
- `experiments/gripper_force_test.py`: Tests of the gripper force limit (the "max_force" of a gripper command). (in run_tests.sh)
- `experiments/gripper_geometry_test.py`: Tests of src/gripper_geometry.py (the approach axis, the finger-closing axis and the pad centre derived from the model, not assumed). (in run_tests.sh; report marker_cleanup_20261103.md)
- `experiments/held_load_valid_test.py`: Test of the held-load validity flag (src/held_load_valid.py, M362 revised 2026-12-01). (in run_tests.sh)
- `experiments/held_mass_clear_test.py`: Test (Part 3, DECIDED 2026-12-02): every episode starts with no held-mass ramp records (src/held_mass_ramp.clear_records... (in run_tests.sh)
- `experiments/weight_support_clock_test.py`: Regression test (row M1005, fix eef78c2f, 2026-12-24): the arm's weight support reads the held-mass ramp at the robot's clock. A short run_loop with a 0.2 kg ramp and a spy on the gravity feedforward: the scratch clock equals the robot's clock on every call, and the torque differs between two times inside the ramp. About 8 s, no task. Fails on the code before eef78c2f. (in run_tests.sh)
- `experiments/held_mass_ramp_test.py`: Test of the held-mass ramp (rate and target ramps), the freeze of the load change, the lift-off weighing functions, and the... (in run_tests.sh; report 20261102_1806_held_weight_freeze_part1.md)
- `experiments/landing_cue_test.py`: Each landing cue lands the beaker on its own (David, 2026-11-30; M360). (in run_tests.sh)
- `experiments/lift_weigh_test.py`: Test of the weighing at the controller's own lift (src/lift_weigh.py, DECIDED 2026-12-01, decisions-log M369). (in run_tests.sh)
- `experiments/pedestal_lift_test.py`: Headless test of the placeholder pedestal lift actuator on the imported pedestal (src/pedestal.py... (in run_tests.sh)
- `experiments/release_gripper_fixes_test.py`: Tests of the release and gripper fixes (2026-12-01, items 1 to 4 of the brief; decision rows M365 amended, M364 amended, M366, M367). (in run_tests.sh)
- `experiments/release_relax_test.py`: Test of the relax-at-release rule (src/release_relax.py, M364, David 2026-12-01). (in run_tests.sh)
- `experiments/script_release_feedback_test.py`: Test of the scripted place's release feedback (src/mpvi_modules.release_feedback, M365, David 2026-12-01). (in run_tests.sh)
- `experiments/weight_reading_timing_test.py`: When the handoff weight reading may be taken (src/weight_estimate.reading_status, WEIGHT_READING_CFG["max_wait_s"], decisions-log M192). (in run_tests.sh)

## Pipeline (MPVI, planner, world model, episodes)

Listed: 14. Counted, not listed: 5 one-off scripts; see git history.

- `experiments/beaker_hotplate_success_test.py`: Test check_success() (src/task_beaker_hotplate.py) on hand-placed beaker states (the hollow glass beaker of src/beaker.py). (in run_tests.sh)
- `experiments/demo_video.py`: The demo video: one real, unstaged run of the moved layout (the beaker and the hotplate 15 cm toward smaller x, as in... (imported by bounce_freeze_run.py, bounce_handoff_run.py and more; report 20261027_1125_demo_video_and_steps_1_4.md)
- `experiments/episode_test_sources.py`: Test-only helpers for exercising the episode runner (src/episode_runner.py). (imported by beaker_hotplate_correction_test.py, beaker_hotplate_episode.py and more)
- `experiments/grounding_test.py`: Tests of the world model, the grounding and the orchestrator's use of them (src/world_model.py, src/grounding.py... (in run_tests.sh)
- `experiments/llm_calls_test.py`: Tests of the Gemini calls (src/llm_gemini.py, src/mpvi_planner.py) with a fake client, plain Python, no API call and no simulator. (in run_tests.sh)
- `experiments/mpvi_monitor_test.py`: Tests of the drop monitor (src/mpvi_monitors.py, D7) and of the oracle's place check with a two-condition criterion (design... (in run_tests.sh)
- `experiments/mpvi_pipeline_test.py`: The minimal end-to-end MPVI pipeline (design plan 8, D3 + D4 skeleton): a full run to success, recorded and replayed. (imported by nav_pipeline_follow_test.py; in run_tests.sh)
- `experiments/mpvi_postprocess_test.py`: Tests of the post-processing of the MPVI plan (src/mpvi_postprocess.py, src/mpvi_schemas.py), plain Python, no simulator. (in run_tests.sh)
- `experiments/mpvi_text_test.py`: The MPVI pipeline from text: an instruction goes through the one Gemini planner call (the plan with the primitive and the... (report 20261022_2252_fixed_camera_step2.md)
- `experiments/orchestrator_retry_test.py`: Tests of the orchestrator's failure handling and the group text (design plan 8 D4 item 2, F1 to F5 of the close-out), plain... (imported by mpvi_monitor_test.py; in run_tests.sh)
- `experiments/plans.py`: Shared task plans for the experiment harnesses (moved 2026-12-02 from experiments/stance_select_test.py, which is deleted).. (imported by drop_trace.py, gravity_ff_compare.py and more)
- `experiments/replay_run.py`: Replay a recorded run: verify the states against the live run and render its cameras to video, offline. (imported by gripper_force_test.py, mpvi_pipeline_test.py and more; report 20261203_2302_layouts30_batch.md)
- `experiments/sequential_policy_test.py`: Tests of src/sequential_policy.py with made-up stages (no simulation). (in run_tests.sh)
- `experiments/vlm_checker_test.py`: Tests of the VLM completion checker (src/mpvi_vlm.py) and the image call of src/llm_gemini.py with a fake client, plain... (in run_tests.sh)

## Control loop, sag, arms and tools

Listed: 31. Counted, not listed: 87 one-off scripts; see git history.

- `experiments/arm_collision_test.py`: Tests of src/arm_collision.py (the collision filter for one arm's joint vectors, design plan §3.1). (in run_tests.sh)
- `experiments/arm_kinematics_test.py`: Tests of src/arm_kinematics.py (batch forward kinematics, the analytic Jacobian and the bounded damped-least-squares IK). (in run_tests.sh)
- `experiments/cc_bench_compare.py`: Compare a CC_BENCH_LOG CSV with the CURRENT baseline of a scenario: max absolute difference per column. (imported by env_record_test.py; report 20261208_1900_odometry_stage3.md)
- `experiments/cc_bench_index.py`: Reads and updates experiments/baselines/INDEX.csv, the list of which baseline file is the CURRENT one for each bench scenario. (imported by cc_bench_compare.py)
- `experiments/cc_bench_regen.sh`: Makes a new reference baseline for ONE bench scenario (manual, teleop or policy) from a clean copy of a commit. (report baseline_index_20261103.md)
- `experiments/cc_bench_scenarios.sh`: Scripted before/after scenarios for the control-loop refactor (see experiments/cc_bench_compare.py). (report 20261123_0730_prepush_verification.md)
- `experiments/cc_loop_tests.py`: Tests of src/control_loop.py without a window (viewer=None). (in run_tests.sh)
- `experiments/cc_mode_tests.py`: Tests of the controller modes (auto / teleop) with the beaker-on-hotplate task policy, headless, with scripted keys. (in run_tests.sh)
- `experiments/climb_analysis.py`: Analysis for experiments/climb_perturb_diag.py: the correction-on climb (mode climb) and the teleop gap (mode teleop). (imported by climb_perturb_diag.py)
- `experiments/climb_perturb_diag.py`: Diagnostics for the correction-on climb, the teleop gap, and a deliberate model error (analysis and test only; the layer and the loop are not changed). (imported by climb_static.py)
- `experiments/climb_static.py`: Static holds for experiments/climb_perturb_diag.py (mode static): the settled hand droop at five poses with a deliberate... (imported by climb_perturb_diag.py)
- `experiments/combined_controller.py`: Scene-agnostic unified controller for MuJoCo robots: the launcher. (imported by cc_bench_policy.py; report baseline_drift_20261103.md)
- `experiments/comp_gap_report.py`: Measurement only (David, 2026-10-28, item 1b): the gap between the commanded and the measured joints of the left arm at the... (report 20261028_1600_held_comp_ramp_pedestal.md)
- `experiments/elbow_snap_sweep.py`: Characterise the solver's "snap": near a straight elbow (joint 4 close to 0) the OpenArm retargeting solver can return... (imported by elbow_snap_readable.py)
- `experiments/env_record.py`: Environment record for the bench baselines (decision M534). (imported by cc_bench_compare.py, env_record_test.py)
- `experiments/env_record_test.py`: Test of the environment record and the baseline comparison's environment check (decision M534). (in run_tests.sh)
- `experiments/experiments_loader.py`: Model loading shared by the loop-level tests that run without cameras (the scene and spawn of experiments/cc_loop_tests.py).. (imported by arms_stall_trace.py, climb_analysis.py and more)
- `experiments/no_peeking_guard_test.py`: Guard of the no-peeking rule (DECIDED 2026-12-02, task aa62, Part 6): the runtime modules read the robot's own state only... (in run_tests.sh)
- `experiments/left_arm_motion_report.py`: Measurement only: peak jerk at the phase boundaries and inside the phases, pulses inside a phase, jumps of the commanded... (imported by boundary_cmd_steps.py, carry_boundary_analysis.py)
- `experiments/perturb_error.py`: The deliberate model error of the perturbed runs (shared by experiments/climb_perturb_diag.py and... (imported by climb_perturb_diag.py, policy_stream_test.py)
- `experiments/policy_stream_source.py`: Test-only command stream for the sag trim: a policy-like source (SF-119 part 3, 2026-11-22). (imported by policy_stream_test.py)
- `experiments/predictor_compare.py`: Offline comparison of three arm predictors for the sag layer's expected joints (analysis only; the layer is not changed). (imported by climb_static.py)
- `experiments/rest_contacts_test.py`: The robot at rest on the imported model: contacts, lean and the clearances that changed with the new pedestal. (in run_tests.sh)
- `experiments/rest_grid_tables.py`: Tables for the at-rest grids (2026-11-29): five static poses and move-and-stop, three cases (no correction / integrating rule / smoothing rule). (report 20261129_1450_rest_grids_five_poses_move_stop.md)
- `experiments/robot_vs_urdf_test.py`: Test that the generated robot file (models/robot/combined_robot.xml, from tools/import_openarm_description.py) matches the... (in run_tests.sh)
- `experiments/run_capped.sh`: Runs one heavy job inside the shared memory budget (`sim.slice`, 8 GB). The job waits until its cap fits. Tool, not a test. Usage: `bash experiments/run_capped.sh <log> <command...>`.
- `experiments/run_tests.sh`: Runs the full test suite, one test after the other, each through `run_capped.sh`. Tool, not a test. Usage: `[SKIP="..."] bash experiments/run_tests.sh [TAG]`.
- `experiments/sag_solver_free_test.py`: Tests of the solver-free sag layer (SF-122 stage 2, David 2026-11-23, amended 2026-11-24): the learned offset from the error... (imported by climb_static.py, sag_blocked_arm.py and more)
- `experiments/sag_timing_probe.py`: Timing probe for the staged rebuild (SF-122): seconds per call of the sag layer (SagLayer.correct, every arms command) and... (report 20261123_2300_staged_rebuild_stage1_fix.md)
- `experiments/stage2_teleop_offset_analysis.py`: Analysis of the teleop offset after motion stops (stage 2 follow-up, David 2026-11-25, item 1). (report 20261129_1450_rest_grids_five_poses_move_stop.md)
- `experiments/target_mode_test.py`: Tests of the arm and gripper target modes of src/control_loop.py (cfg["target_mode"]) and of the per-source command rate ("hz"). (in run_tests.sh)

## Folder notes

- `experiments/known_failing.txt`: tests known to fail, with the reason. `experiments/baselines/README.md`: how the reference CSVs are made.
- Retired scripts (deleted 2026-10-26, restorable from the tag `before-script-cleanup`): `docs/retired_scripts.md`.
