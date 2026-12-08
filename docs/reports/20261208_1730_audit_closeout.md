# Audit closeout (aa62, branch audit-final), 2026-12-08 17:30

Written for: David (the closeout decisions 1 to 6, the merge gate, and the handoff to the stance/nav conversation).

Code under test: commit `3a7f0c9` (run_capped admission fix, on top of `5fe30a3`, the closeout code). Commits after it (`81c85ca` handoff report, `bb5a7bb` progress) change docs only; `git diff --stat 3a7f0c9 HEAD` shows only `docs/progress.md` and the handoff report.

## Harness verdict after this task

- Cheating reads in the harness (every door except the stance/nav modules): **0**.
- Open reads in the guard: **315 before the labels, 83 after** (`experiments/four_doors_guard_test.py`, `LABELS`). 232 reads are labelled, and the guard passes. The 83 open reads are all in the stance/nav/full-check modules: 69 CHEATING and 14 UNSURE (`docs/reports/20261208_1624_nopeeking_handoff.md`, sections 1 and 2).
- Still cheating in the harness: none. Still cheating in stance/nav: 69 reads, listed line by line in the handoff, section 1. They are not changed here (the stance/nav conversation owns those files).
- Blind spot: `src/stance_checks.py:82` (variable-name lookup) is not counted by the guard. Listed in the handoff, section 4.

## Decisions (David, 2026-12-08)

1. **Base pose from the world model is not cheating.** The labels WORLD MODEL cover the reads: 23 safety-filter reads (`arm_conversion` 13, `shapes` 8, `tick` 2), 4 `gravity_ff` reads (`src/gravity_ff.py:101` and `:134`), and `src/weight_estimate.py:29`. Identity: the weight-estimate reroute (`src/weight_estimate.py`, commit `004fb57`) gave identical output; the gravity and safety-filter changes are label-only, and the identity runs below confirm nothing moved.
2. **Identity-only object names are allowed.** `src/full_check.py:101` and `:401` are NAME ONLY. `src/full_check.py:402` (the hotplate position in the cache key) is not identity-only and stays open. Needs David: see Open items.
3. **Legacy functions stay until the stance/nav conversation moves their callers, marked DEPRECATED.** `src/task_beaker_hotplate.py` `plate_top_z` (about line 75) and `view_points` (about line 206) carry DEPRECATED comments naming `plate_top_z_world`, `scene_heights` and `view_points_world` (commit `27b881f`).
4. **Unused code deleted after checking for callers.**
   - Deleted: `src/safety_filter/tick.py` `_static_lever_vector` and `_static_lever_loop` (43 lines, commit `0b511c3`). Callers: none in `src/` or `experiments/`.
   - Kept, with a caller: `src/world_collision.py` `bench_boxes` and `src/stance_passes.py` `evaluate_cell`. Caller: `src/stance_select.py:40-41` imports both. That file is in the stance conversation, so it cannot be changed here. The stance conversation must drop the imports first.
   - The live `_static_lever` (about `src/safety_filter/tick.py:523`) is used at lines 651 and 653 and stays.
5. **Tilt path (M442) stays NOT ADOPTED.** Identity failed on mpvi, forced and transit (1e-6 N·m torque difference at tick 0, divergence at 65.9 s). The gravity base pose is read through the world model.
6. **`src/mink_arm.py` 3 reads (lines 107, 108) are ALLOWED TO CHEAT (VLA stand-in).** Guard label ALLOWED TO CHEAT (VLA stand-in), 3 reads.

## Guard label counts

| | Open | Labelled |
|---|---|---|
| Before labels (after tick deletion) | 315 | 0 |
| After labels (`7cf6911`, guard keys fixed `b354ec1`) | 83 | 232 |

Labels by kind: SENSORS 14, ROBOT MODEL 69, SCRATCH 76, ORACLE 30, SIMULATOR TOOLS 10, WORLD MODEL 28, ALLOWED TO CHEAT (VLA stand-in) 3, NAME ONLY 2.

## Tests on the final code (3a7f0c9)

Each test's own `=== exit` line in its log is the result (see the queue note below).

| Test | Result |
|---|---|
| gravity_ff_test | PASS, exit 0 |
| gravity_base_pose_test | PASS (largest torque difference over base x, y, heading 5.3e-15 N·m; tilted base 4.4e-15 N·m), exit 0 |
| scene_heights_test | PASS 12/12, exit 0 |
| lift_weigh_test | PASS 13/13, exit 0 |
| weight_reading_timing_test | PASS 8/8, exit 0 |
| held_mass_ramp_test | PASS 63/63, exit 0 |
| home_pose_test | PASS 34/34, exit 0 |
| beaker_hotplate_success_test | PASS 6/6, exit 0 |
| run_capped_test | PASS 11/11, exit 0 |
| four_doors_guard_test | PASS (83 open, 232 labelled), exit 0 |
| safety_filter_braking_episode | PASS 4/4, exit 0 |
| safety_filter_pick_place_check | exit 0 (report-only measurement; all 9 moments solved, residuals under 1 mm) |
| safety_filter_pick_scene | exit 0 (shared setup module, no verdict) |

## Identity (against M433, `data/logs/aa62/baselines_20261206/` and `data/safety_filter/plugin_runs/run_20261206_210236.npz`)

| Run | Test | Identity |
|---|---|---|
| mpvi | mpvi_pipeline_test, 14/14 PASS | YES: 72/72 chunk fields, elbow_clearance.json identical; recording metadata differs only in wall-clock times, paths, git id, seed |
| forced | forced_failed_pick_test, 8/8 PASS | YES: 180/180 chunk fields; same metadata-only differences |
| transit | transit_clearance_test, exit 0 | YES: 4706 ticks vs 4706; 37 of 37 common fields identical (`exact_compare.py`) |

The identity runs were on 3a7f0c9: they include decision 1, the deletions and the labels.

Transit history: the first transit run (`identity_transit_1628`, 4 GB cap) was killed by the kernel OOM killer at 16:58:53 (4 GB peak, swap off). It is invalid and is not counted. The rerun at CAP_GB=5 (`identity_transit_cap5_1706`) is the result above.

## Bugs found during the closeout

1. **Admission counted its own subshells as an old job** (`experiments/run_capped.sh`): the `$(committed)` subshell carries the wrapper's command line, so `pgrep -f` counted it at SIM_OLD_JOB_GB (7.5 GB). Every queued job waited while nothing else ran. Fixed in `3a7f0c9`: processes whose parent is the wrapper are skipped. Verified: a 1 s job was admitted at once.
2. **The wrapper exits 0 whatever the job did.** `run_capped.sh` ends with `echo JOB_DONE`, so a queue's `rc 0` line does not mean the test passed. The job's real status is the `=== exit N` line in its log. Not fixed (it changes the code under test): needs a decision, and a fix would need every test rerun.
3. **Memory caps are larger than real use.** Peak RSS of the tests run here: 2.1 to 2.3 GB; transit ran at about 3.5 GB RSS under its 5 GB cap. Caps of 4 to 5 GB leave room for only two jobs in the 8 GB budget (`sim.slice`). Options for David: lower the per-job caps to measured peaks, or raise `MemoryMax`. Not changed.

## Merge gate

All required tests (the listed set plus every experiment this branch changed, plus `run_capped_test`) passed on 3a7f0c9, and all three identity runs are YES. The gate passes; the merge and push steps follow in the closeout run.

## Open items (need David)

- `src/full_check.py:402`: the hotplate position goes into the stance cache key. Identity-only does not cover it. Decide: allow (NAME ONLY would be wrong), or move the cache key to the world model.
- `episode_start.py:139` and `task_heights`: the simulator's plate-top height is read at setup and feeds the world model's config heights, which robot decisions use. SIMULATOR TOOLS covers the module, so this is not counted as cheating. Decide whether setup heights must come from the world model.
- `src/world_collision.py` `bench_boxes` and `src/stance_passes.py` `evaluate_cell`: kept because `src/stance_select.py:40-41` imports them. The stance conversation drops the imports, then these can go.
- Queue exit codes (bug 2 above).
- Memory budget (bug 3 above).

## Stance/nav handoff

Full detail in `docs/reports/20261208_1624_nopeeking_handoff.md`:
- Section 1: 69 CHEATING reads in stance/nav, line by line, with the decision each feeds.
- Section 2: 14 UNSURE reads and what each needs.
- Section 3: legacy `plate_top_z` and `view_points` and their callers (`experiments/reach_inverse_scene.py:65` and others).
- Section 4: guard blind spot `src/stance_checks.py:82`.
- Section 5: dead code kept for the stance imports.

Stance/nav files were not changed in this task.

## Commits (branch audit-final)

`0b511c3` deletions · `27b881f` DEPRECATED · `7cf6911` guard labels · `b354ec1` guard key fix · `5fe30a3` progress · `3a7f0c9` run_capped admission fix (test commit) · `81c85ca` handoff report · `bb5a7bb` progress · this report (next commit).
