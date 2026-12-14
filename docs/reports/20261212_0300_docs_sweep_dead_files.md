# Docs sweep: possibly dead files (needs a decision)

Date: 2026-12-12 03:00 UTC. Job 14 (docs sweep), branch `docs-update`, based on `278a220`.

**Nothing was deleted, moved or renamed.** This is a list for David to decide on. Each item has the reason it is on the list.

## How the lists were made

- **Code, tests and tools** (`src/`, `tools/`, `scripts/`, `legacy/`, `models/`, `experiments/`): a file is "dead" when
  no other tracked `.py` file imports it, `experiments/run_tests.sh` does not run it, and no tracked text file (code, docs, README,
  CLAUDE.md, reports) names it. The name is matched as a whole word, without the extension.
- **Data folders** (`data/`, git-ignored, in the main checkout): a folder is listed when no tracked code file reads it, and either
  its name says it is superseded, or only reports and the progress log name it. Sizes are from `du`.
- Not checked: whether someone outside the repository still uses a folder or a script.

## A. Files that nothing names (10)

| File | Last commit | Why it may be dead |
|---|---|---|
| `experiments/bounce_freeze_metrics.py` | 2026-11-02 | Metrics for the bounce freeze runs (`data/bounce_freeze_20261102`). The bounce branch was closed by the sag decisions. |
| `experiments/reach_model_plot_asym.py` | 2026-11-08 | Plot for the asymmetric reach model. Its input script `reach_model_fit_asym.py` is not run by the suite either. |
| `experiments/replay_verify.py` | 2026-11-13 | Older replay check. `experiments/replay_run.py` verifies the states itself. |
| `experiments/safety_filter_cat_analysis.py` | 2026-11-13 | Analysis of the cat demo. `safety_filter_cat_run.py` (still imported) is the live part. |
| `experiments/safety_filter_cat_still.py` | 2026-12-10 | Still picture of the cat demo. Edited on 12-10 (NAV-12 pin to sim truth), so someone still maintains it. Keep or delete: David. |
| `experiments/safety_filter_cat_video.py` | 2026-11-13 | Video of the cat demo. Same family as the two above. |
| `experiments/safety_filter_never_close_check.py` | 2026-11-10 | Older never-close check. The never-close lists are now built by `tools/never_close_dc.py` and `tools/build_never_close.py`. |
| `experiments/sag_rule_run.py` | 2026-11-27 | Runner of the sag rule study. The rule was switched (SF-139, SF-140). |
| `experiments/scene_viewer.py` | 2026-09-10 | The oldest script. A scene viewer; `experiments/combined_controller.py` replaces it. |
| `experiments/stance_optimizer_relpos.py` | 2026-12-09 | A variant of the stance optimizer (relative positions). The optimizer decisions (M527 to M533) are still open. Keep until David decides. |

## B. Scripts that say they are superseded or retired

- `experiments/beaker_hotplate_staging_search.py` and `experiments/beaker_hotplate_layout_search.py`: the staging search's header says
  "SUPERSEDED ... BROKEN" (it reads the old solid beaker). Proposal: delete both. The first is imported by the second.
- `legacy/camera_mount_search.py`: marked RETIRED on 2026-12-07 and kept "for its record only". Git history keeps it. Proposal: delete.
- `legacy/controller.py`, `legacy/actuator_mapping.py`, `legacy/joint_addressing.py`: imported by `experiments/safety_filter_roundtrip.py`
  (which the suite runs, so these stay while it does) and by three old scripts the suite does not run: `experiments/test_controller.py`,
  `experiments/arm_hold_drive_test.py` and `experiments/branch_jump_demo.py`. Decide the four scripts first.
- `experiments/run_basic_sim.py` and `experiments/visualize_workspace.py`: old (September 2026). The old README listed them; the rewritten README does not.
  They are named only in old reports now.

## C. Old scripts named only by reports or the progress log (66)

These are not dead by the rule above, but nothing runs them and no code reads them. Candidates for a later sweep (names only):
`arms_hotplate_check`, `bounce_diag_extract`, `bounce_diag_plot`, `bounce_handoff_metrics`, `bounce_ramp_metrics`, `bounce_zonly_detail`,
`checker_start_report`, `comp_jerk_table`, `count_run`, `f4_full_check`, `forced_slip_test`, `full_check_profile`, `gap_split_pose_search`,
`gravity_ff_report`, `gravity_static_check`, `held_offset_ablation`, `j0_held_clearance`, `layouts30_summary`, `measure_tables`,
`measure_teleop_hand`, `move_stop_test`, `nav_lean_sweep`, `neck_clearance_study`, `neck_pair_diag`, `neck_switch_run`,
`odometry_path_picture`, `pad_runs_report`, `panel_stills`, `pick_joint_probe`, `pick_rot_attrib`, `policy_compare_table`,
`policy_rest_table`, `reach_inverse_scene`, `reach_map_mirror_check`, `rule_rescore`, `run_basic_sim`, `safety_filter_perf_bench`,
`safety_filter_plugin_summary`, `safety_filter_tick_bench`, `safety_filter_tick_profile`, `safety_filter_tick_replay`,
`safety_filter_tick_timing`, `sag_feedforward_check`, `sag_rule_h2h_tables`, `sag_trace_run`, `scratch_dryrun_setdown_diag`,
`scratch_real_place_offset`, `solver_posture_sweep`, `stage2_baseline_compare`, `stage2_release_report`, `stage2_release_vs_plan`,
`stage2_tables`, `stance_optimizer_warm`, `stance_search_regression_check`, `stance_two_points_by_heading`, `start_hotplate_analyse`,
`static_breakdown_table`, `teleop_tick_log`, `uniform_scaling_episode`, `visualize_workspace`, `wrist_sag_analysis`;
and `scripts/diag/check_bridge_identity.py`, `scripts/diag/compare_runs.py`, `scripts/diag/verify_20261101.py`,
`scripts/safety_filter_dc_summary.py`, `scripts/safety_filter_push_size_evidence.py`.

## D. Tests that the suite does not run (44 of 121 `*_test.py`)

This is not dead code, but it matters for the suite. `experiments/run_tests.sh` runs 77 test scripts. These 44 are not in it, and
nothing in the suite calls them. Several cover live code (for example `head_test`, `sag_layer_test`, `stance_score_test`, `odometry_test`,
`transit_clearance_test`, `open_catch_test`). Decision needed: add them to the suite, or retire them.

`arm_hold_drive_test`, `arm_sag_test`, `bridge_clamp_test`, `bridge_shrink_test`, `camera_head_episode_test`, `camera_head_filter_test`,
`forced_failed_pick_test`, `forced_slip_test`, `gravity_base_pose_test`, `head_test`, `layouts30_test`, `mock_policy_test`, `move_stop_test`,
`mpvi_retry_sim_test`, `mpvi_text_test` (shelved on Dec 3; it skips), `odometry_test`, `open_catch_test`, `place_back_lift_test`,
`policy_stream_test`, `pour_timing_test`, `run_capped_test`, `safety_filter_braking_f_test`, `safety_filter_braking_g_test`,
`safety_filter_braking_h_test`, `safety_filter_braking_i_test`, `safety_filter_cylinder_test`, `safety_filter_fk_test`,
`safety_filter_held_identity_test`, `safety_filter_jit_test`, `safety_filter_no_layered_test`, `safety_filter_object_detector_test`,
`safety_filter_release_reversal_test`, `sag_feedback_test`, `sag_layer_test`, `sag_relax_test`, `sag_solver_free_test`, `source_view_test`,
`stance_failure_order_test`, `stance_group_replay_test`, `stance_score_test`, `stance_search_logging_test`, `trajectory_dryrun_test`,
`transit_clearance_test`, `wrist_sag_test`.

## E. Data folders that look superseded (git-ignored; sizes in MB)

**Named as superseded, no tracked file reads them:** `data/_superseded_pre_lean_fix` (40), `data/_superseded_pre_home_pose` (5), `data/joint_tests` (1, September 2026).

**Temporary or one-off copies:** `data/baselines_tmp` (1), `data/baselines_tmp_20261020_050942` (1), `data/e2e_gauss_20261110_024154`,
`data/e2e_gauss2_20261110_024923`, `data/e2e_gauss3_20261110_025000` (1 each), `data/liftoff_sweep_20261103` (1), `data/liftoff_20261102` (1),
`data/held_weight_freeze_20261102` (1), `data/trim_handoff_20261102` (1), `data/trim_zonly_20261102` (1), `data/oomd_check_20261103` (1),
`data/reach_map_determinism_check` (1), `data/reach_map_nobench_pilot` (1).

**Early beaker and stance runs (before the current reach maps and the stance search):** `data/beaker_hotplate_staging` (201),
`data/beaker_hotplate_eagle` (1), `data/beaker_hotplate_layout` (1), `data/reach_map_pilot` (1), `data/reach_map_pre_ped016` (2),
`data/home_pose_candidates` (2), `data/home_pose_search` (9; the chosen home pose is in `task_config.py`), `data/d2` (3, the D2 stance study),
`data/stance_map` (1). `data/beaker_hotplate_episodes` (4) is the default output folder of `beaker_hotplate_episode.py`: keep the folder,
review the old runs.

**Arm-swing and bounce work (the sag decisions replaced it):** `data/arm_hold` (7), `data/arm_swing_diagnostics` (80; read only by
`experiments/arm_hold_drive_test.py`, which the suite does not run), `data/bounce_check_20261103` (62), `data/bounce_freeze_20261102` (27),
`data/bounce_handoff_20261102` (15), `data/bounce_liftoff_20261102` (81), `data/bounce_ramp_20261102` (84), `data/bounce_tests_20261103` (96),
`data/bounce_tests2_20261103` (62), `data/bounce_zonly_20261102` (29), `data/signal_trace_20261103` (50), `data/signal_trace_1b_20261103` (51),
`data/held_baseline_20261103` (42; the current held baseline is `experiments/baselines/held_200g_20261104_m258`), `data/preload_20261103` (18).

**Old one-off runs:** `data/mpvi_run` (12), `data/mpvi_text_run` (125; the text planner test is shelved), `data/moved_x_20261105` (149),
`data/moved_place_diag` (1), `data/moved_place_split_diag` (1), `data/e2e_pedestal_20261110_001858` (14), `data/e2e_pinned_20261110_033257` (12),
`data/e2e_staging_20261110_002222` (15; before the pedestal override was removed, M284), `data/place_over_angle` (1), `data/pad_parallel` (1),
`data/grip_pad` (1), `data/grip_pad_cause` (2), `data/grip_failure` (12), `data/handoff_weight` (3), `data/held_beaker` (28),
`data/wrist_sag` (1), `data/gravity_ff` (4), `data/elbow_snap` (1), `data/checker_start` (2), `data/closed_loop` (27), `data/panel_stills` (8).

Rough total of the groups above: about 1.4 GB. None of these is read by a tracked code file except where noted.

**Large folders to review, not obviously superseded:** `data/logs` (2.7 GB; the oldest logs and suite summaries), `data/diag` (783 MB),
`data/import_cache` (227 MB; a cache that `tools/import_openarm_description.py` rebuilds), `data/notebook` (154 MB), `data/videos` (116 MB),
`data/arm_motion` (228 MB; read by `comp_gap_report.py` and `comp_jerk_table.py`, which are not run by the suite).

**Keep (named by code or by CLAUDE.md):** `data/cc_baseline` (written by `experiments/cc_loop_tests.py`, which the suite runs; CLAUDE.md
names it as a baseline location), `data/reach_map` and `data/reach_map_ext` (the stance search), `data/reach_map_before_bench` (read by
`experiments/reach_model_fit.py`), `data/safety_filter` (tracked fixtures and the plug-in recordings), `data/demo_record`, `data/camera_head`,
`data/stance_score`, `data/stance_optimizer`, `data/localization_map`, `data/bench_region_cache`, `data/overnight`, `data/layouts30`, `data/recordings`,
`data/camera_snapshots`, `data/locks`.

## F. Stale statements found during the sweep (not dead files; for David)

- `CLAUDE.md` says the eagle camera is fixed and "there is no neck". The code has a pan-tilt neck (`src/head.py`, called from
  `src/simulator.py`), and `design_plan.md` section 14.5 describes it. CLAUDE.md was not edited.
- `docs/design_plan.md` section 16 is headed "design only, not built", but the safety filter is on `main` and on by default in the
  control loop (`safety_filter_mode` = `"on"`, M379). The status marker needs an update.
- `docs/openarm_control_gains.yaml` cites `assets/robot/openarm_v1.0/...`, which is not in this repository.
- `experiments/known_failing.txt` lists one test. An older full-suite report (`c292a35`, on `main`) lists seven failures. Check which list is current.
- The old README said there is no neck and gave the eagle camera's field of view as 86 x 55 degrees. The new README drops the field of view,
  because the neck commit (`88a475e`) used 100 degrees.
