# Follow-up (David, 2026-12-01): old weighing leftovers, weighing diagnosis, retargeted stance checks, refresh seed pin, gripper_force_test

Date 2026-12-02. Commit locally only; nothing pushed. Work order as briefed (items 1 to 6).

## 1. The rate-ramp mode (explanation, no change)

`src/held_mass_ramp.py` moves the held-mass value in two ways. A target ramp moves it to a set value over a set time. A rate ramp raises it by a fixed kg/s each tick until `stop_rate` is called. The rate mode was added for the old lift-off weighing (M236), which ramped the held mass up until the pad rose. The only user left after the retirements is `experiments/sag_layer_test.py`, case b, which checks that the sag estimate freezes while a ramp runs and resumes after it. It belonged to the old weighing. It was kept because case b still uses it; David decides whether to remove it with case b.

## 2. Old weighing leftovers

- The scripted handoff reading (M196) does not set the held weight. Its branch needs a step of kind `held`, and no pick produces one since the CHECK step was removed (M237). The branch is dead code, so it was not removed; M196 has a dated note (commit 5f32f2b). The lift weighing (M369) is the only source of the held weight. The dead branch is flagged for David.
- Retired (deleted; history keeps them): `experiments/bounce_liftoff_run.py`, `experiments/bounce_liftoff_metrics.py`, `experiments/liftoff_breakaway_gripper.py`, `experiments/liftoff_preload_analysis.py` (commit 5f32f2b). Kept, because they study the held-weight ramp and the sag trim rather than the weighing: `bounce_handoff_*`, `bounce_ramp_*`, `bounce_freeze_*`, `bounce_zonly_detail.py`, `bounce_diag_extract.py`.
- Reruns (report e452c76 settings), `drop_trace.py`, one at a time:

| Run | Weight (kg) | True (kg) | Error | Release drop (mm) | Outcome |
|---|---|---|---|---|---|
| Forced, moved layout, 2026-12-02 01:01 (log `data/logs/fu_forced_20261202_0101.log`) | 0.2256 | 0.200 | +12.8 % | 1.60 | SUCCESS |
| Default layout, 01:01 (log `data/logs/fu_default_20261202_0101.log`; sampler clock seed) | 0.2362 | 0.200 | +18.1 % | 3.00 | SUCCESS |

Before (the earlier lift-weighing runs, same settings): forced 0.2256 kg and 1.60 mm (identical, the forced stance is deterministic); default 0.2348 kg and 2.50 mm (a different default stance, since the default layout draws the stance from the clock). Before M369 (the lift-off weighing): forced 0.162 kg and 1.00 mm; default 0.122 kg and 0.50 mm.

## 3. Diagnosis (run because the estimate is more than 5 % off and the drop is above 1.0 mm)

Three runs with `scratch/4d5f/gf_pause/lw_diag.py`, a wrapper that logs every input and state of `LiftWeigh` per tick (outside the repo; no src change):
- `diag/forced_20261202_0118`: forced stance. Reproduces the logged weight exactly (0.2256 kg, pause 0.75 s).
- `diag/default_20261202_0118`: default layout pinned to the stance of the 01:01 run (0.2362 kg, pause 0.77 s).
- `diag/override_20261202_0118`: forced stance with the weight support forced to 0.200 kg (scratch override only; the reading is still logged).

Decomposition of the weight (net = mean load in the read window − zero; true = 0.200 kg × g = 1.962 N):

| Quantity | Forced | Default |
|---|---|---|
| Zero (mean load over the 0.2 s before the close, hand empty) | −0.130 N | −0.137 N |
| Mean load in the 0.3 s read window | 2.084 N | 2.181 N |
| Net = read mean − zero | 2.213 N (0.2256 kg) | 2.317 N (0.2362 kg) |
| Error vs 1.962 N | +0.251 N | +0.355 N |
| of which zero part | +0.130 N | +0.137 N |
| of which read-mean part | +0.122 N | +0.219 N |

Motion in the read window: the stillness flag is on for every read tick in both runs. Hand speed (from the traced hand position) averages 2.4 mm/s (forced) and 4.9 mm/s (default), with a maximum of 10.6 mm/s. The load's standard deviation in the window is 0.057 N (forced) and 0.018 N (default). The correlation of the load with the vertical hand acceleration in the window is +0.02 (forced) and −0.03 (default): no inertial effect in the average. So the motion contributes essentially nothing to the averaged value. The bias is static: about half from the zero (the hand-empty reading at the grasp pose is −0.13 N, so subtracting it adds 0.13 N), and the rest from a static read-mean offset (+0.12 N forced, +0.22 N default) that is not motion.

The explicit-brake question, with evidence: after the trigger the hand decelerates from about 90 to 100 mm/s to about 7 mm/s within 0.2 to 0.3 s (forced: 64.31 to 64.75 s; default: 61.90 to 62.11 s), with a small rebound of −30 to −37 mm/s, and it is still by the time the read window opens (0.2 s of stillness are required before the window). The stop comes from the held target alone, with no explicit brake. So a brake is not needed for the reading in these runs; the rebound delays the still flag (55 % of the still-wait ticks flag still in the forced run, 43 % in the default) but does not enter the average.

Release drop with the weight forced to 0.200 kg: 0.90 mm (override run, landing at 70.57 s), against 1.60 mm at 0.2256 kg. The weight error moves the drop, in the direction expected (the heavier support gives the larger drop). The landing time also differs (70.57 s against 72.49 s), so the two effects are not separated here.

Limits of the diagnosis: the wrapper reproduces the forced run bit-for-bit in weight; the default run was pinned to the stance of the 01:01 run, and its weight is reproduced (0.2362 kg). The trace has no actuator-force column, so the hold verdict is read from the wrapper, not from the trace.

## 4. Retargeted stance checks (M371)

- `experiments/transit_clearance_test.py`: sections 2 and 3 (the overlay's ranked list and carry filter) replaced by one check: the stance the sampler chooses has a clear carry path past a post between the beaker and the hotplate. The post is in the sampler's scene through `experiments/sampler_scene.py` (a test-side wrapper of `FullCheck`'s `load_task`; no src change). The grid-mask check is removed (it tested `carry_blocked_mask`, which the overlay deletion removed). Sampler seed 1.
  - Result: 15 of 16 checks pass. FAIL: the sampler chose stance (1.020, 1.132), heading −2.020, and the carry is blocked by the post (distance 0 mm against a 120 mm margin). The sampler has no carry check of its own (the carry filter lived in the overlay), so this is the expected outcome of the retarget, not a test bug.
- `experiments/stance_select_test.py`: rewritten around one check (the obstacle near the bench): with a pillar at (1.0, 0.80), 0.20 m tall, radius 0.04 m, the sampler returns a stance that passes the full check and the dry run. The higher-pedestal expectation is dropped. The overlay sections (ranked stances, fallbacks, place windows, obstacles between objects) are removed. The creep-in check points to `experiments/path_in_test.py` (M370).
  - Result: 0 of 3. FAIL: the sampler found no stance (50 candidates; none passed both the full check and the dry run). The test reports the sampler's stop.

Both are results of the retargeted checks; neither was made to pass.

## 5. Refresh seed pinned (M372)

- `experiments/mpvi_text_test.py` pins the sampler seed: `--stance-seed`, default 811929025 (the seed of the run whose two VLM replies are stored).
- Refresh (log `data/logs/final_mpvi_refresh_20261202_0131.log`, out `scratch/4d5f/mpvi_e`): "no live call: every reply was stored" (no live calls). 10 of 12 checks. The episode stops at segment 4/4 (the VLM says NO at the place, the oracle says PASS): the same result as the earlier run 3. Exit 1.
- Run b (log `data/logs/final_mpvi_b_20261202_0131.log`, out `scratch/4d5f/mpvi_f`): not a replay. The same seed gives the same 50 candidates, but the dry run differs: candidate 9 passed the dry run in the refresh and failed in run b ("pick OVER: not reached"). So the dry run is not deterministic, and the stance sampler stopped with "no candidate passed both the full check and the dry-run" before the episode. The test then crashed with an uncaught `StanceSelectionError` (exit 1, traceback). The test does not catch this error; that is a test bug, not fixed here.
- No Gemini error occurred in these runs, so the "stop if Gemini is still unavailable" rule was not triggered.

## 6. gripper_force_test

34 of 34 checks pass (exit 0; log `data/logs/final_gfpc_20261202_0131.log`). The weighing does not run in this test (its stage does not lift the beaker 2 cm).

## Not built / open

1. The sampler has no carry check; the transit retarget fails on the sampler's own choice (M371, decision for David: add a carry check to the sampler, or accept the transit test as a failing expectation).
2. The sampler finds no stance with a pillar near the bench (stance_select_test, 0 of 3). Whether the bench-side pillar should block the sampler or be handled differently is David's call.
3. The dry run is not deterministic for the same stance and seed (candidate 9). The refresh cannot replay exactly until the dry run is pinned or made deterministic.
4. `experiments/mpvi_text_test.py` does not catch `StanceSelectionError`; run b crashed. Not fixed.
5. The dead handoff branch (M196, `src/mpvi_modules.py`, kind `held`) is still in the code; flagged.
6. The rate-ramp mode is kept for `sag_layer_test`; David decides with case b.
7. The weight error is +13 to +18 % (about half of it from the zero measured at the grasp pose, half a static offset in the read window). Cause of the static offset not established.
8. The release drop depends on the weight (1.60 mm at 0.2256 kg, 0.90 mm at 0.200 kg), but the landing time also changes, so the size of the effect is not isolated.
9. The full suite was not run. The baselines were not re-checked.
10. Nothing pushed.

## Commits

- 5f32f2b: retire four lift-off scripts; M196 dated note.
- 94c7efc: M371 and M372 rows; retargeted tests; `experiments/sampler_scene.py`; refresh seed pin.
- This report and the progress entry: committed together after this file.
