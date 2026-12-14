# Localizer uncertainty honesty check (navigation follow-up, Job 7 Part C), 2026-12-12

Script: `experiments/localizer_uncertainty_honesty_check.py` (commit 70aade6). Filter: `src/localizer.py`, unchanged. Kinematic: no physics was stepped. Runs: quick and full, both exit 0 (01:01 and 01:03, 2026-12-12). Nothing was committed.

## Summary

- The full run did the whole set: 20 seeds, six conditions, 20,541 rows (18,558 filter updates and 1,983 standing scan ticks). It took 77.6 s because no physics is stepped.
- The reported spread is too large, not too small. Every group covers the true error more often than the 95 percent line asks. No group is over-confident at 2 or 3 sd.
- The spread is about 2 times (95th percentile) to 3 times (median) what a calibrated filter would report. So the filter is over-cautious.
- The spec's correction factor is 1.00 in every group, because the script clamps it at 1. The raw factors are all below 1 (largest 0.91).
- One factor does not fit all conditions. The raw factors vary by about 2 times for position and about 8 times for heading.
- The 95 percent position line cannot be met by a calibrated filter under the current definition (a calibrated 2-D filter covers 86.5 percent within 2 sd). This is a decision for David.

Headline numbers (full run, all conditions and phases pooled):

| | median error / spread | within 1 sd | within 2 sd | within 3 sd | raw factor, 2 sd (r95/2) | raw factor, 3 sd (r997/3) |
|---|---|---|---|---|---|---|
| position | 0.36 | 93.5 % | 99.4 % | 99.98 % | 0.54 | 0.75 |
| heading | 0.20 | 94.6 % | 99.7 % | 99.98 % | 0.51 | 0.66 |
| calibrated reference, position | 1.18 | 39.3 % | 86.5 % | 98.9 % | 1.22 | 1.14 |
| calibrated reference, heading | 0.67 | 68.3 % | 95.4 % | 99.7 % | 0.98 | 0.99 |

## What was measured

At every filter update, the script compares the true (oracle) error with the filter's reported spread. The true position error is the distance from the estimate to the true base position. The true heading error is the wrapped difference of headings. The filter never reads these oracle values.

- Reported position spread: one standard deviation, the square root of the larger eigenvalue of the x-y covariance (in metres).
- Reported heading spread: one standard deviation (in radians).
- Ratio: error divided by spread. A ratio at or below 1 means the error is inside one spread.
- Raw factor at 2 sd: the 95th percentile of the ratio divided by 2. Below 1 means the spread is larger than needed.
- Raw factor at 3 sd: the 99.7th percentile of the ratio divided by 3.
- The script's k2 and k3 are the raw factors clamped at 1 (`max(1, raw)`), as the spec's rule is written.

## Setup

- Seeds: 20 odometry seeds, 1001 + 37 k for k = 0 to 19 (`localizer_test.PULL_IN_SEEDS`). Odometry seed is the seed; filter seed is the seed + 1. Lidar noise is on, one lidar per seed.
- Start: 5 cm and 2 degrees off the true start (`localizer_variant_comparison_check`).
- Tick: 0.02 s. Scan every 5 ticks (0.1 s). Map: the localization map from the cache (full run) or rebuilt (quick run).
- Odometry levels: realistic and harsh (harsh is about double the realistic random error). The filter believes the realistic alphas in every run.
- Phase tags from the true path: driving (forward motion), turning (rotation only), standing (no motion).

| condition | drive | odometry | ticks (s) | phases | seeds | rows |
|---|---|---|---|---|---|---|
| a2_realistic | A2: 1 m, 90 degrees left, 1 m | realistic | 681 (13.6) | driving 500, turning 180 | 20 | 1294 |
| a2_harsh | same | harsh | 681 | same | 20 | 1298 |
| long_realistic | 8 m long drive (`PED.LONG_LEGS`) | realistic | 3261 (65.2) | driving 2000, turning 1260 | 20 | 6844 |
| long_harsh | same | harsh | 3261 | same | 20 | 6882 |
| standing_realistic | A2, then 10 s still (500 ticks) | realistic | 1181 (23.6) | standing rows only | 20 | 2000 (17 updates, 1983 scan-tick rows) |
| turn_realistic | in-place turns +90, -180, +90 | realistic | 721 (14.4) | turning 720 | 20 | 2223 |

Full run totals: 20,541 rows. The condition row counts add to this total.

## Run records

- Quick run: `data/logs/uncertainty_honesty_quick.log` and folder `data/logs/uncertainty_honesty_quick`. Two seeds (1001, 1038), conditions a2_realistic, a2_harsh, standing_realistic. 462 rows, 5.0 s script time, exit 0.
- Full run: `data/logs/uncertainty_honesty.log` and folder `data/logs/uncertainty_honesty`. Twenty seeds, six conditions, 20,541 rows, 77.6 s script time (1:18.67 wall), exit 0.

Completeness checks on the full run:

- Every condition has 20 seeds. In standing, 17 seeds have one filter update and 3 have none (their standing rows are all scan-tick rows).
- Updates per seed: 62 to 67 (A2), 109 to 113 (turn), 336 to 352 (long).
- Rows run to the last tick of each path (680, 720, 1180 and 3260).
- No NaN values. No zero-spread rows. No row with error above 10 cm (largest position error 5.6 cm, in long_harsh driving).
- No drive failed the free-room check.
- The quick run's 462 rows match the full run's rows exactly for seeds 1001 and 1038 (estimates, errors and spreads). This also shows the rebuilt map equals the cached map.

## Results

Columns: updates (rows) in the group; median ratio; share with ratio at or below 1, 2 and 3 (that is, error inside 1, 2 and 3 sd); raw factors at 2 and 3 sd. The 1-sd shares are not printed by the script. They were computed from `updates.csv` for this report. The calibrated reference rows are analytic.

| group | kind | updates | median ratio | <=1 sd | <=2 sd | <=3 sd | r95/2 (raw k2) | r997/3 (raw k3) |
|---|---|---|---|---|---|---|---|---|
| a2_realistic | pos | 1294 | 0.43 | 0.983 | 1.000 | 1.0000 | 0.44 | 0.40 |
| a2_realistic | head | 1294 | 0.17 | 0.993 | 1.000 | 1.0000 | 0.38 | 0.36 |
| &nbsp;&nbsp;driving | pos | 753 | 0.42 | 0.971 | 1.000 | 1.0000 | 0.47 | 0.43 |
| &nbsp;&nbsp;driving | head | 753 | 0.12 | 1.000 | 1.000 | 1.0000 | 0.35 | 0.31 |
| &nbsp;&nbsp;turning | pos | 541 | 0.44 | 1.000 | 1.000 | 1.0000 | 0.38 | 0.32 |
| &nbsp;&nbsp;turning | head | 541 | 0.29 | 0.983 | 1.000 | 1.0000 | 0.42 | 0.39 |
| a2_harsh | pos | 1298 | 0.59 | 0.842 | 0.992 | 1.0000 | 0.72 | 0.72 |
| a2_harsh | head | 1298 | 0.27 | 0.908 | 0.993 | 0.9992 | 0.65 | 0.75 |
| &nbsp;&nbsp;driving | pos | 759 | 0.65 | 0.801 | 0.986 | 1.0000 | 0.80 | 0.81 |
| &nbsp;&nbsp;driving | head | 759 | 0.17 | 0.992 | 1.000 | 1.0000 | 0.38 | 0.42 |
| &nbsp;&nbsp;turning | pos | 539 | 0.52 | 0.900 | 1.000 | 1.0000 | 0.65 | 0.50 |
| &nbsp;&nbsp;turning | head | 539 | 0.55 | 0.788 | 0.983 | 0.9981 | 0.80 | 0.79 |
| long_realistic | pos | 6844 | 0.29 | 0.985 | 1.000 | 1.0000 | 0.39 | 0.43 |
| long_realistic | head | 6844 | 0.17 | 0.989 | 1.000 | 1.0000 | 0.38 | 0.41 |
| &nbsp;&nbsp;driving | pos | 3012 | 0.34 | 0.974 | 1.000 | 1.0000 | 0.44 | 0.45 |
| &nbsp;&nbsp;driving | head | 3012 | 0.09 | 1.000 | 1.000 | 1.0000 | 0.21 | 0.30 |
| &nbsp;&nbsp;turning | pos | 3832 | 0.26 | 0.994 | 1.000 | 1.0000 | 0.32 | 0.38 |
| &nbsp;&nbsp;turning | head | 3832 | 0.31 | 0.980 | 1.000 | 1.0000 | 0.43 | 0.43 |
| long_harsh | pos | 6882 | 0.47 | 0.856 | 0.985 | 0.9993 | 0.71 | 0.85 |
| long_harsh | head | 6882 | 0.31 | 0.874 | 0.993 | 0.9996 | 0.68 | 0.76 |
| &nbsp;&nbsp;driving | pos | 3032 | 0.62 | 0.773 | 0.979 | 0.9984 | 0.82 | 0.90 |
| &nbsp;&nbsp;driving | head | 3032 | 0.13 | 0.994 | 1.000 | 1.0000 | 0.33 | 0.40 |
| &nbsp;&nbsp;turning | pos | 3850 | 0.40 | 0.922 | 0.990 | 1.0000 | 0.56 | 0.81 |
| &nbsp;&nbsp;turning | head | 3850 | 0.59 | 0.780 | 0.987 | 0.9992 | 0.78 | 0.82 |
| standing_realistic | pos | 2000 | 0.25 | 0.998 | 1.000 | 1.0000 | 0.41 | 0.33 |
| standing_realistic | head | 2000 | 0.07 | 1.000 | 1.000 | 1.0000 | 0.08 | 0.07 |
| turn_realistic | pos | 2223 | 0.30 | 0.998 | 1.000 | 1.0000 | 0.33 | 0.32 |
| turn_realistic | head | 2223 | 0.32 | 0.983 | 1.000 | 1.0000 | 0.44 | 0.41 |
| **overall** | pos | 20541 | 0.36 | 0.935 | 0.994 | 0.9998 | 0.54 | 0.75 |
| **overall** | head | 20541 | 0.20 | 0.946 | 0.997 | 0.9998 | 0.51 | 0.66 |
| calibrated reference | pos | | 1.18 | 0.393 | 0.865 | 0.989 | 1.22 | 1.14 |
| calibrated reference | head | | 0.67 | 0.683 | 0.954 | 0.997 | 0.98 | 0.99 |

By phase, all conditions pooled:

| phase | updates | pos median | pos <=1 sd | pos <=2 sd | pos <=3 sd | head median | head <=1 sd | head <=2 sd | head <=3 sd |
|---|---|---|---|---|---|---|---|---|---|
| driving | 7556 | 0.46 | 0.876 | 0.990 | 0.9993 | 0.11 | 0.997 | 1.000 | 1.0000 |
| turning | 10985 | 0.33 | 0.965 | 0.997 | 1.0000 | 0.38 | 0.901 | 0.995 | 0.9996 |
| standing | 2000 | 0.25 | 0.998 | 1.000 | 1.0000 | 0.07 | 1.000 | 1.000 | 1.0000 |

### Is the reported spread honest?

- Over-cautious in every group. Position r95 is 1.08 sd overall, against 2.45 sd for a calibrated filter (about 2.3 times too large). Heading r95 is 1.02 sd, against 1.96 sd (about 1.9 times). By the median, the spreads are about 3.3 times (position) and 3.4 times (heading) larger than calibrated.
- No under-confidence seen. The lowest share inside 2 sd is 0.979 (position, long_harsh driving). The lowest share inside 3 sd is 0.998 (position, long_harsh driving). The lowest heading share inside 2 sd is 0.983 (a2_harsh turning).
- Harsh odometry raises the error but not the spread. Driving position median error is 0.85 cm (a2 realistic) and 1.49 cm (a2 harsh). The median reported spread is 1.83 cm and 1.86 cm. For long drives the error is 0.55 cm and 1.07 cm, and the spread is 1.65 cm in both. The spread follows the believed alphas, not the true odometry level. The margin shrinks at harsh (2 sd share 0.979 to 0.992, against 1.000 at realistic), but it stays above the line.
- Standing still: the spread is 0.26 degrees (median) against an error of 0.02 degrees. Heading is very over-cautious here. The standing rows are mostly scan-tick rows that reuse one update's spread (see caveats).

### Does one factor fit?

- The script's `one_factor_fits` block says 1.00 for every entry. That is the clamp at work: every k is 1, so max/min is 1 by construction. It says nothing about fit. Use the raw factors below.
- Position raw factor at 2 sd (r95/2), by condition: 0.33 (turn) to 0.72 (a2_harsh), a ratio of 2.2. By phase: driving 0.67, turning 0.44, standing 0.41, a ratio of 1.6.
- Heading raw factor at 2 sd, by condition: 0.08 (standing) to 0.68 (long_harsh), a ratio of 8.4. By phase: driving 0.30, turning 0.63, standing 0.08, a ratio of 7.7.
- So one factor does not fit. Phase and odometry level both change the answer.

### Correction factors (spec question)

- Clamped (k2 = max(1, r95/2) and k3 = max(1, r997/3)): 1.00 in every group, at 2 and 3 sd. No group needs widening.
- Raw: below 1 in every group. The largest raw factor is 0.91 (position at 3 sd, long_harsh driving). The overall raw factors are 0.54 and 0.75 (position) and 0.51 and 0.66 (heading).

## Peak memory (from the logs)

- Full run: maximum resident set 2,277,544 kB (2.17 GiB, about 2.33 GB). Log: `data/logs/uncertainty_honesty.log`.
- Quick run: maximum resident set 2,296,976 kB (2.19 GiB, about 2.35 GB). Log: `data/logs/uncertainty_honesty_quick.log`.
- Both ran under `run_capped.sh` with a 4 GB cap. By the memory rule (peak x 1.25 + 0.5 GB) the cap would have been about 3.4 GB, so 4 GB was above the rule.

## Caveats and problems found

1. The script's `one_factor_fits` always prints 1.00 because of the clamp. The printed line "1.00 = the same factor everywhere" is misleading. It should use the raw factors.
2. The clamp hides over-caution. The k columns only ever show widening. The raw columns in the script's table are the only view of over-caution.
3. The spec's 95 percent line for position is not reachable by a calibrated filter as defined. The script's own calibrated reference gives 86.5 percent within 2 sd (a 2-D isotropic Gaussian). The raw factor for a perfect filter is therefore 1.22, not 1.
4. The pass line (error within 2 sd 95 percent of the time) only tests under-coverage. A filter whose spreads are 3 times too large passes.
5. Standing condition: 1,983 of the 2,000 rows are scan-tick rows. Each repeats the last update's spread, so there is about one measurement per seed. Three seeds have no standing update.
6. Rows within a seed are correlated (consecutive updates). The shares pool all updates. No confidence intervals or per-seed spreads were computed, so the 98 to 99 percent shares carry an uncertainty I did not measure.
7. The position spread is the larger eigenvalue's square root (the major axis). The calibrated reference assumes an isotropic cloud. The script does not record the minor axis, so elongated clouds are not checked.
8. The 1-sd shares are not in the script's output. They were computed from `updates.csv` for this report.
9. The filter believes the realistic alphas in every run, including harsh. That is the configured filter, so the harsh rows test a mismatch. This is by design.
10. The script was not run again for this report (selftest passed at commit 70aade6 per the progress log). Nothing under `src/` or `experiments/` was changed.

## Decisions for David (not decided here)

All thresholds below are PROVISIONAL. The pass lines in `docs/design_plan.md` section 13.1 (scoring) are marked PROVISIONAL, and the NAV decision rows say every value is PROVISIONAL. No decisions row sets these numbers.

1. Position coverage line. The line is 95 percent within 2 sd. A calibrated filter gives 86.5 percent with the one-sd definition. Options: keep 2 sd and accept that a calibrated filter fails; use a radial multiple (about 2.45 sd for 95 percent in 2-D); or define the position spread differently (for example, RMS radius). Needs a decisions row.
2. One-sided line. Should the pass line also cap over-caution (spreads much larger than the error)? The current line never fails an over-cautious filter.
3. Correction rule. The spec's rule (k = max(1, r95/2)) can only widen. Should a shrink be allowed? That would be a filter change, a separate task.
4. Odometry dependence. The spread does not respond to the true odometry level (the filter believes realistic alphas). Should harsh-level margins be a design goal?
5. One factor or several. Phase and odometry level change the raw factor by 2 to 8 times. Should the uncertainty model depend on phase (driving, turning, standing)?
6. Standing counts. Should standing be measured on updates only, not on the repeated scan-tick rows?
7. Heading line. Heading 2 sd covers 95.4 percent when calibrated, against 99.7 percent measured. Should heading have its own line?

## Files

- `docs/reports/20261212_0115_localizer_uncertainty_honesty.md` (this report, not committed)
- `docs/design_plan.md` section 13.1: a status bullet for Part C (not committed)
- `README.md`: one line in the experiments tree with the run command (not committed)
- `docs/progress.md`: one DONE line (not committed)
- Outputs: `data/logs/uncertainty_honesty.log`, `data/logs/uncertainty_honesty/` (updates.csv, summary.json), and the quick equivalents
