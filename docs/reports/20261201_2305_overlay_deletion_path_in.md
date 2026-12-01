# Overlay deleted; the sampler checks the path in (M370)

Date 2026-12-01. DECIDED by David (2026-12-01): delete the overlay (the old grid stance search), move its footprint sweep into the sampler as a path-in check, and retarget the stance checks. Decision row M370 in docs/mpvi_decisions.md. Commits (local, not pushed): 85f323b (the deletion, on its own), abed7a6 (the path-in check, decision row, test), then the record fix and the test stub (see git log). Inventory this builds on: docs/reports/20261201_1435_overlay_inventory_creep_in_baseline.md.

## 1. The overlay is deleted (commit 85f323b)

- `src/bench_stance.py`: `overlay` and its region helpers (`get_region`, `build_region`, `counts`, `count_at`, `support_ok`, `filter_obstacles`, `spec_in_base_frame`, `widest_run`, `self_blockers`, `_place`, `hidden_fraction`, `box_distance`, `cylinder_distance`, `_view_ok`, `_axes`, `_key`, `_pixels`, `maps_stamp`), `make_extra_blocked`, and the class `BenchStanceError`. Kept (reachable from the sampler, found by a call-graph walk from the sampler's roots): `load_maps`, `bench_frame`, `camera_poses`, `pedestal_commands`, `creep_blocked` (the sweep, reused), `_shift`, `robot_silhouettes`, `gripper_view_ok`, `arm_points`, `box_surface_samples`, `cylinder_surface_samples`.
- `src/stance_select.py`: `select_bench_stance` with `_two_pass`, `_log_two_pass_failure`, `_grasp_z`, `_overlay`, `_best_stance`, `carry_blocked_mask` and `_extra_held` (the held-beaker extra mask). The context no longer builds `extra` or `bench`. Kept: `apply_stance_selection` and everything it reaches (`_plan_for_runs`, `_sampler_objects`, `_nav_before`, `make_context`, `step_target`, the points helpers).
- `src/task_config.py`: 17 `BENCH_STANCE_CFG` keys that no code reads any more (`max_run_steps`, `full_check_fallbacks`, `grid_m`, `forward_range`, `lateral_range`, `stance_check_mode`, `two_pass_full_check_cap`, `two_pass_tol_m`, `two_pass_iters`, `two_pass_log_dir`, `world_margin_m`, `hand_standoff_m`, `hidden_tolerance`, `home_clearance_m`, `rank_keep`, `rank_min_distance_m`, `chain_samples`). 27 keys are left.
- Scripts deleted (12, with `git rm`; history keeps them): `bench_stance_test`, `bench_stance_validate`, `bench_stance_diag`, `checker_start_compare`, `g0_raised_check`, `g0_reach_band`, `h_validate`, `layout_sweep`, `nudge_ladder`, `place_over_angle_measure`, `place_theta_logic_test`, `place_theta_report`. `bench_stance_test` and `place_theta_logic_test` are removed from the suite list.

## 2. The path-in check in the sampler (commit abed7a6, record fix after)

- Driving path (read from `src/staging_source.py` and `src/task_config.py`): DRIVE goes to the approach spot, which is the staging pose moved back along its heading by `staging_approach_back_m` (0.2063 m, the existing staging setting). CREEP_IN then creeps straight along the heading from the approach spot to the staging pose, with the arms at home. The check sweeps that path.
- The sampler's candidates each have their own heading (the edge sampler's "mid direction plus sigma"), and the chosen heading becomes the staging yaw, so the check uses each candidate's own heading.
- `src/stance_select.path_in_clear_at(furn, footprint, stance, back_m, margin_m, heading_err_deg)`: `bench_stance.creep_blocked` (the overlay's sweep, unchanged) with the base footprint grown by `path_in_margin_m` (0.01 m) and swept at the heading +- `path_in_heading_err_deg` (1 deg) along the path, against the furniture map's base layer (bench legs, walls, other fixed furniture). A stance outside the map counts as blocked.
- Position in the sampler: in the candidate gate, right after the draw, before the body check and the full check (the arm checks). A rejected candidate is recorded with the pair `path-in`. Path-in rejections do not count toward the body-check cap (`sampler_gate_max_failures`); only body-check failures do.
- Stop reason: if no drawn candidate has a clear path in, the sampler stops with "no stance with a clear path in", written into the run record (`rec["stop"]`; the file is rewritten with it). The path-in counts (`checked`, `passed`, the margins, the creep distance) are in `rec["path_in"]`.
- Config: `BENCH_STANCE_CFG["path_in_margin_m"] = 0.01`, `["path_in_heading_err_deg"] = 1.0`, each with a comment.

## 3. Tests

| Test | Result |
|---|---|
| `experiments/path_in_test.py` (new, 5 checks, no simulation step; in the suite list) | 5 of 5 PASS: the staging pose's path is clear; a spot whose path runs into the bench is rejected and the same spot turned away is clear; on a 5 cm grid both kinds occur (232 of 896 blocked at the staging yaw); margins 1 cm and 1 deg, creep distance TASK_CFG's; a stance outside the map is blocked |
| Pipeline run, default layout, `drop_trace.py --layout default --keep-recording`, sampler seed 4202395932 (path-in active; before the record fix) | SUCCESS, landed 68.45 s (log `data/logs/overlay_pathin_default_20261201_2212.log`) |
| Pipeline run, default layout, seed 1822624326 (after the record fix; log `data/logs/overlay_pathin_default_20261201_2219.log`) | SELECTION STOPPED: the sampler's existing reason "no candidate passed both the full check and the dry-run (50 candidates)"; the path-in check gated 56 candidates and rejected 2 |

Notes on the pipeline runs:
- The first run after the deletion failed at import: `drop_trace.py` takes its plan `PLAN4` from `stance_select_test.py`, which imported the removed `select_bench_stance`. Fixed by a stub in that test module that raises a clear message if called; `PLAN4` stays importable (commit after abed7a6).
- The seed is different per run unless `--sampler-seed` is given, so the two outcomes compare different draws. No run was made of the pre-M370 code at the same seed, so the effect of the check on the outcome is not measured.

## 4. Not built (for David)

1. Retarget of `experiments/stance_select_test.py` and `experiments/transit_clearance_test.py`. Their checks use the old selection (ranked fallbacks, place-angle windows, injected full checks). `apply_stance_selection` does not take an injected full check, so the fakes do not apply. The retarget spec in the paste was cut off after item (d); item (e) is missing. Both tests are out of the suite list. `stance_select_test` still defines `PLAN4` (used by about 12 scripts); its `select_bench_stance` is a stub that raises. `transit_clearance_test` still imports `carry_blocked`, `run_transit_blocked`, `carry_bottom_z`, and the removed `carry_blocked_mask`; it is broken.
2. The creep-in check of `stance_select_test` (the sweep with and without `creep_back_m`) is replaced by `path_in_test`, not retargeted in place.
3. `stance_select.py` still has the transit helpers (`carry_blocked`, `run_transit_blocked`, `carry_bottom_z`, `shoulder_xy`, `slice_distance`) used only by the parked transit test. Kept until the retarget decision.
4. The `docs/retired_scripts.md` retire log (CLAUDE.md) is not updated: David asked for deletion with git history kept.
5. The full suite was not run (not asked). The baselines (`experiments/baselines/`, `data/cc_baseline/`) were not re-checked: stance choices change with the path-in check where a candidate's path is blocked.
6. The seed-dependence of the sampler result (one seed succeeded, one stopped) is not analysed. An A/B at the same seed needs the pre-M370 code.
7. The check is not verified end to end on a path that is actually blocked by the bench in a sampler run (the 2 rejections in the run were not inspected).
8. Nothing pushed.
