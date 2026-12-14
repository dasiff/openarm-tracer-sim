# Filter bias versus noise (task F2): does the missing steady bias explain the harsh under-coverage? 2026-12-14

Worktree ot-f2, branch f2-filter-bias (from localizer-calibration, 60931fa). Read-only for src/ and config: nothing under src/ or config changed.
New script: experiments/localizer_filter_bias_vs_noise_check.py (selftest PASS). Driver: experiments/localizer_filter_bias_runs.sh.
Status: final. All runs exit 0. Nothing pushed.

## Verdict

The bias does not explain the harsh under-coverage. With the bias alone (random error off), the filter is over-covered at harsh (100 % at both pass lines on long_harsh). With the random error alone, coverage falls below the lines (85.7 % at 2.45 sd on long_harsh), and adding the bias to it raises that to 87.8 %. So the bias explains 0 of the 7.2 points of shortfall (95 % less 87.8 %). The shortfall is the random error at harsh, which is twice the filter's believed random error (factor 1). The factor of 1 was the realistic error, so this matches the calibration report's reading.

## The injected odometry model (confirmed in src/)

src/robot_specs.py ODOMETRY_SPECS and src/odometry.py (OdometrySensor.step_true):

| part | realistic | harsh |
|---|---|---|
| distance bias ratio (reported forward = true x ratio) | 1.005 (0.5 % long) | 1.01 (1 % long) |
| turn bias ratio (reported turn = true x ratio) | 1.01 (1 % large) | 1.02 (2 % large) |
| random error scale (multiplier of the targets) | 1.0 | 2.0 |
| random distance error | sd 3 cm after a 3 m drive (1 %), per tick sd sigma_d x sqrt(step), sigma_d = 0.03 / sqrt(3) | same x 2 |
| random turn error | sd 1.8 deg after a 90 deg turn (2 %), per tick sd sigma_t x sqrt(step) | same x 2 |

The bias is steady (applied to every tick's true motion, never cancelled). The random error is a random walk per tick. The filter's believed model (src/localizer.py believed_alphas) is the realistic random error times believed_error_factor (1.0, NAV-50), with the fixed cross terms. It has no bias term.

## Method

Variants (inside the new script only; the level entry is copied, not changed in src/):
- bias: the level's bias ratios, random error scale 0.
- noise: bias ratios 1.0, the level's random error scale.
- both: the level as configured (the Part C case).

Part C as committed (the six conditions: a2, long, standing, turn; 20 seeds, localizer_test.PULL_IN_SEEDS; filter seed = odometry seed + 1; the same lidar scans). Every condition runs at the case's level, so each case is one variant at one level over all six conditions. The "both" cases reproduce the Part C run partc_20261213_0431 (ot-loc-calib worktree) row for row: 36,859 rows matched, max difference 0.0. That confirms the variant code path is the same as Part C.

Run: experiments/localizer_filter_bias_runs.sh (stamp 20261213_2311), run_capped CAP_GB=4 (the case run and the staging runs; no rerun needed; no OOM). Case run: 385 s script time, peak RSS 2.29 GB, admitted after about 45 min of waiting for the shared budget. Staging runs: peak RSS 3.32 to 3.39 GB, one at a time, 150 s apart. Outputs: data/logs/filter_bias/cases_20261213_2311/ (updates.csv, summary.json), data/logs/filter_bias/staging_{bias,noise,both}_harsh_20261213_2311/, logs in data/logs/filter_bias/.

## 1. Six cases: coverage at the 2-D pass lines and median ratios

All six Part C conditions pooled (124,997 rows). Coverage in %. Target: position 95 % at 2.45 sd and 99.7 % at 3.41 sd; heading 95 % at 2 sd and 99.7 % at 3 sd. Median ratio = median of error / reported sd.

| case | pos 2.45 sd | pos 3.41 sd | head 2 sd | head 3 sd | median ratio pos | median ratio head |
|---|---|---|---|---|---|---|
| bias, realistic | 100.0 | 100.0 | 100.0 | 100.0 | 0.21 | 0.14 |
| noise, realistic | 99.1 | 100.0 | 99.3 | 100.0 | 0.45 | 0.28 |
| both, realistic | 99.9 | 100.0 | 99.4 | 100.0 | 0.46 | 0.29 |
| bias, harsh | 100.0 | 100.0 | 100.0 | 100.0 | 0.34 | 0.30 |
| noise, harsh | 88.0 | 95.4 | 87.1 | 95.4 | 0.94 | 0.58 |
| both, harsh | 90.2 | 96.2 | 86.3 | 94.7 | 0.92 | 0.59 |

Long drive (8 m; the worst case) and the A2 drive, the same six cases:

| case | long: pos 2.45 | long: pos 3.41 | long: head 2 | long: head 3 | long: med pos / head | A2: pos 2.45 | A2: pos 3.41 | A2: head 2 | A2: head 3 |
|---|---|---|---|---|---|---|---|---|---|
| bias, realistic | 100.0 | 100.0 | 100.0 | 100.0 | 0.19 / 0.14 | 100.0 | 100.0 | 100.0 | 100.0 |
| noise, realistic | 99.5 | 100.0 | 99.3 | 100.0 | 0.47 / 0.32 | 99.1 | 100.0 | 99.0 | 100.0 |
| both, realistic | 99.9 | 100.0 | 99.2 | 100.0 | 0.47 / 0.32 | 100.0 | 100.0 | 99.6 | 100.0 |
| bias, harsh | 100.0 | 100.0 | 100.0 | 100.0 | 0.33 / 0.31 | 100.0 | 100.0 | 100.0 | 100.0 |
| noise, harsh | 85.7 | 94.3 | 85.2 | 94.8 | 1.10 / 0.66 | 92.1 | 97.7 | 89.6 | 95.2 |
| both, harsh | 87.8 | 95.2 | 84.3 | 93.6 | 1.02 / 0.67 | 95.5 | 98.8 | 91.0 | 97.4 |

The both-harsh long row equals the Part C result (87.8 / 95.2 / 84.3 / 93.6). Standing and turn rows are in data/logs/filter_bias/cases_20261213_2311/summary.json.

Size of the errors against the spread (median over updates; positions in cm, headings in deg):

| case | long: median pos err / spread | long: median head err / spread | A2: median pos err / spread |
|---|---|---|---|
| bias, realistic | 0.20 / 1.03 | 0.06 / 0.44 | 0.44 / 1.16 |
| noise, realistic | 0.52 / 1.08 | 0.14 / 0.50 | 0.75 / 1.22 |
| bias, harsh | 0.34 / 1.04 | 0.14 / 0.45 | 0.54 / 1.18 |
| noise, harsh | 1.30 / 1.12 | 0.39 / 0.58 | 1.47 / 1.25 |
| both, harsh | 1.23 / 1.12 | 0.38 / 0.58 | 1.37 / 1.27 |

Bias alone gives almost no position error at the filter (median 0.34 cm at harsh on the long drive). Random error alone gives 1.30 cm, and the combination 1.23 cm. The filter's reported spread is about the same in all cases (1.0 to 1.3 cm), since the believed model does not change. So the error that matters is the random part.

## 2. Staging drive at harsh, one per variant (one draw each, same seeds: lidar and odometry 1001, filter 1002)

| variant | parking: along / across (cm) | parking position (cm) | parking heading (deg) | odometry alone, position (cm) | driving pos mean / worst (cm) | honest pos / head (target 95 %) | updates / resamples |
|---|---|---|---|---|---|---|---|
| bias | +0.68 / 0.00 | 0.68 (passes 2 cm) | -0.02 (passes 1 deg) | 14.76 | 0.45 / 0.74 | 100.0 / 100.0 % | 105 / 15 |
| noise | -2.46 / +0.99 | 2.65 (fails 2 cm) | -0.31 | 39.84 | 1.66 / 4.68 | 78.9 / 78.0 % | 123 / 22 |
| both | -1.60 / +0.20 | 1.61 (passes 2 cm) | -0.28 | 25.58 | 1.22 / 4.30 | 85.5 / 91.1 % | 124 / 19 |

For reference, the calibration report's harsh run (other seeds, same factor 1) gave 3.32 cm. One draw per variant is noisy: the same factor and level give 1.61 cm here (seeds 1001 and 1002) and 3.32 cm there (other seeds), so these numbers say the parking error at harsh is around 1 to 3 cm, not a precise value.

## 3. How much of the harsh under-coverage the bias explains

Shortfall on long_harsh at 2.45 sd (95 % less the coverage):
- both (bias and noise): 95.0 - 87.8 = 7.2 points.
- noise only: 95.0 - 85.7 = 9.3 points.
- bias only: none (100.0 %, over-covered).

Bias explains 0 of the 7.2 points. Removing the bias makes the shortfall larger, not smaller. The heading shortfall at 2 sd on long_harsh is 84.3 % (both) and 85.2 % (noise only): the bias again moves coverage the wrong way, and by less than one point.

Why, as a reading of the numbers (not tested directly): the bias is a steady scale error, and the scan-matching update pulls the particle cloud back onto the map, so its error stays small (0.34 cm median). The random error is different: it is about twice the believed size at harsh, and the cloud does not absorb it within its believed width.

## Needs a decision

The question for David is the same as in the calibration report (20261213_0620), and this run narrows it. The harsh under-coverage is the random error being twice the believed error, not the bias. Options, nothing chosen: (a) keep factor 1.0; (b) a factor between 1 and 2 (for example 1.5, not run here); (c) keep 1.0 and design for harsh as a separate case (needs David); (d) return to factor 2. Whether the bias should be modelled at all is a separate filter change with its own row. This run shows no coverage need for it at these drives; the choice is David's.

## Not run

- Staging drives at the realistic level (not asked); the harsh staging is one draw per variant, not a set of seeds.
- Bias tests on drives without map features (the bias would not be corrected by the scans there); the bias effect might be larger in such a place. Not tested.
- Any change to src/ or config (read-only task).
- The 99.7 % coverage at harsh is not a separate question here (the pass-line numbers above are the ones requested).

## Files and commits

- Script: experiments/localizer_filter_bias_vs_noise_check.py (commit 613e0f8, WIP; selftest PASS). Driver: experiments/localizer_filter_bias_runs.sh (36e05c4, WIP).
- Outputs (data/ is git-ignored): data/logs/filter_bias/cases_20261213_2311/ (updates.csv, summary.json); data/logs/filter_bias/staging_{bias,noise,both}_harsh_20261213_2311/; logs data/logs/filter_bias/*_20261213_2311.log and driver_20261213_2311.log.
- Smoke run (2 seeds, exit 0): data/logs/filter_bias/smoke_20261213_2305/.
- Progress: docs/progress.md.
