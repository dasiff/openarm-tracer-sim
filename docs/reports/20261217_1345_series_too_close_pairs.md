# Series of the 10 pushes: too-close pairs (seed 3, tick 81.073 s)

Written for: David and the next session on the seed 3 stall fix. Handoff: docs/reports/20261217_1332_sweep_stall_handoff.md.

## Files (data/safety_filter/stall_views/, git-ignored)

- series_00_start.png: before any push (the pose the sweeps start from)
- series_01_after_push_1.png ... series_10_after_push_10.png: after each push
- series_too_close_pairs.csv: the chart (rows = start and each push; columns = the pairs; cells = filter gap in mm; blank = not too close; then count, largest shortfall, largest-shortfall pair)
- Source: capture_sweeps.py (window 81.0-81.2 s, 241 poses in sweep_capture.pkl), render_series.py (the 10-push tick, 81.073 s)

## Which tick the series shows

The series is the tick at 81.073 s. It runs 10 sweeps and ends KONG_PUSH (passes): worst residual after the 10th sweep is 0.492 mm (head_tilt_bracket | left_link1_2). The tick that is held (HOLD) is 81.113 s, not this one. The series therefore shows the push sequence of a tick that passes, not the one that stalls. A series for 81.113 s is not yet rendered.

## The chart (as written in series_too_close_pairs.csv)

Gap in mm between the pair at that pose. Too close = shortfall of at least 0.5 mm (stop_m). Shortfall is what triggers a push; the gap is what the chart reports.

| row | beaker vs link5 capsule 2 | bench top vs link4 | bench top vs link5 capsule 1 | bench top vs link5 capsule 2 | bench top vs link6 | bench top vs link7_1 | bench top vs link7_2 | bench top vs palm_1 | bench top vs palm_2 | count | largest shortfall (mm) | largest-shortfall pair |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| start | - | 75.54 | 96.52 | 13.77 | 14.89 | 25.05 | 27.55 | 41.10 | 23.66 | 8 | 31.23 | bench_top \| left_link5_2 |
| after push 1 | - | - | - | 106.71 | 39.76 | 39.78 | 50.46 | 52.96 | - | 6 | 5.45 | bench_top \| left_link6 |
| after push 2 | 174.50 | - | - | - | 43.35 | 43.26 | - | - | 52.61 | 4 | 12.80 | beaker \| left_link5_2 |
| after push 3 | 178.47 | - | - | - | 42.83 | 42.76 | - | - | 52.07 | 4 | 8.83 | beaker \| left_link5_2 |
| after push 4 | 180.90 | - | 106.44 | - | 43.21 | 43.13 | - | - | 52.43 | 5 | 6.40 | beaker \| left_link5_2 |
| after push 5 | 182.79 | - | 106.93 | - | 44.46 | - | - | - | - | 3 | 4.51 | beaker \| left_link5_2 |
| after push 6 | 185.10 | - | - | - | 44.68 | - | - | - | - | 2 | 2.20 | beaker \| left_link5_2 |
| after push 7 | 186.30 | - | 106.64 | - | 44.36 | - | - | - | - | 4 | 1.00 | beaker \| left_link5_2 |
| after push 8 | 186.48 | - | - | - | - | - | - | - | - | 1 | 0.82 | beaker \| left_link5_2 |
| after push 9 | - | - | 106.94 | - | - | - | - | - | - | 1 | 0.54 | bench_top \| left_link5_1 |
| after push 10 | - | - | - | - | - | - | - | - | - | 0 | - | - |

Gap cells are in mm (the CSV's own values). The shortfall column is the largest shortfall that remained before that push. After push 10 no pair is at or over 0.5 mm.

## Things to check before reading the chart as contact

1. The cells are gaps, not shortfalls. Several too-close pairs have gaps of 40 to 186 mm, far from contact. A pair is "too close" when the gap is below the gap rule's required gap (last sent gap minus the allowed approach over the tick, above the margin). So large gaps can still trigger. For beaker | left_link5_2 the gap is 174 to 186 mm and the shortfall is 13 to 1 mm, so the beaker pair is driven by the approach rule, not by physical proximity. Check this against gap_rule.py and the beaker margin before using it to decide anything.
2. The pair that moves most is bench_top | left_link5_2 (shortfall 31 mm at start, gone after push 2). The other pairs (link6, link7, palm, beaker) are pushed in turn.
3. Push directions are not in the chart. For bench_top pairs the earlier analysis (push_directions_output.txt) gave straight up; for beaker the direction is unreliable.

## Checks

- The capture run (tmux seed3_capture2, log data/logs/pick_end_20261215/seed3_capture_20261217_1420.log) saved 241 poses and printed the outcome (TIMEOUT). Its exit code is 1, from an EGL renderer teardown error after the save (Renderer.__del__ at interpreter exit). The pickle was written and loads.
- The capture run's status and sent arrays equal run_20261217_123040 (checked against the newest plugin run run_20261217_132540): no behaviour change from the capture.
- render_series.py log: data/logs/pick_end_20261215/render_series_20261217_1340.log (exit 0).
- The start image (series_00_start.png) was viewed: the orange forearm is over the cyan bench top, as expected.
