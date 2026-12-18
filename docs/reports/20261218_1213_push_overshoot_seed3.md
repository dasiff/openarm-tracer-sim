# Push overshoot 1 mm, seed 3 (M865)

Written for: David (review of the seed 3 stall fix). Date: 2026-12-18.

## What changed
- `src/safety_filter/config.py` RESOLVER `push_overshoot_m` = 0.001 m (PROVISIONAL, row M865, amends SF-31).
- `src/safety_filter/kong_style.py` `_sweep`: each push is the shortfall plus the overshoot. Stop, re-check, rate rule and hold are unchanged.
- Commit 29d13606 (code, tests, row). Tests: kong_style, resolver and link_rules exit 0. sequential_push_test still fails six saved-output comparisons (golden fixtures from before M865, not regenerated).

## Result, seed 3 (true base, --perception)
Run: `python experiments/pipeline_pick_place_run.py --seed 3 --perception --out data/pick_end_20261215/s3_overshoot1mm`, tmux stall_s3ov2, CAP_GB=6, log `data/logs/sweep_stall_diag_20261217/s3_overshoot1mm_20261218_115617.log` (exit 0).

| | before (run_20261217_123040) | after (run_20261218_115801) |
|---|---|---|
| Outcome | TIMEOUT (DOWN stalled 44 mm short) | SUCCESS, place offset 7.27 mm |
| HOLD ticks, 81.0-83.7 s | 375 (2.50 s) | 3 (first at 81.320 s, SHAPE_RECHECK) |
| First HOLD | 81.113 s, SHAPE_RECHECK | 81.320 s, SHAPE_RECHECK |
| Ticks at the 10-sweep cap, 81-84 s | 382 | 6 |

The run reached the grasp: lift-weigh at 88 s and creep-in later.

## Not yet checked
- Seeds 1 and 2 with the overshoot (regression check). Not run.
- Baselines (experiments/baselines/, data/cc_baseline/): pick outputs change by design; not checked.
- Golden fixtures of safety_filter_sequential_push_test: not regenerated.
- The 3 remaining HOLD ticks at 81.32 s (not analysed).
- The overshoot is 1 mm, a starting value. Other values not tried.

## Files
- Recording: data/safety_filter/plugin_runs/run_20261218_115801.npz (old: run_20261217_123040.npz).
- Earlier diagnosis: docs/reports/20261217_sweep_stall_diagnosis.md.
