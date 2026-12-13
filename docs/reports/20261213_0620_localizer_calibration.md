# Filter calibration (NAV-50): believed odometry error factor 2 -> 1, 2026-12-13

Branch localizer-calibration (worktree ot-loc-calib, from nav-followup-ac). Rows: NAV-50 (new). Supersedes the 2025-11-25 factor 2 of M329.
Status (09:17 UTC): step 1 committed (ecf8cdf); step 2 (Part C rerun) done; step 3 done (list, nothing changed); step 4 (staging drives, self-orientation) QUEUED behind the shared sim budget, not run yet (see step 4 below); PROVISIONAL values as the rest of section 13.1.

## Summary

- The factor is now 1.0 (was 2.0). The filter's believed odometry error equals the injected realistic error.
- With the new pass line (position 2.45 sd for 95 % and 3.41 sd for 99.7 %, Mahalanobis in 2-D; heading 2 and 3 sd), the honest-uncertainty check (Part C, 20 seeds, 6 conditions, 20,541 rows) gives:
  - **Overall** position 95.6 % at 2.45 sd (passes 95 %) and 98.3 % at 3.41 sd (fails 99.7 %). Heading 93.8 % at 2 sd (fails 95 %) and 97.7 % at 3 sd (fails 99.7 %).
  - Before (factor 2), every overall line passed with room: position 99.8 % and 100 %, heading 99.7 % and 99.98 %. Over-caution was the finding then.
- The change fixed the realistic conditions only partly: they are still clearly over-cautious (position coverage 100 % at both lines; reported spread about 1.8 times the calibrated size, r95 1.39 against 2.45).
- The harsh conditions now fall below the lines. The filter believes the realistic error, and harsh odometry is about twice that. long_harsh position is 87.8 % at 2.45 sd and 95.2 % at 3.41 sd; heading 84.3 % and 93.6 %. a2_harsh position 95.5 % and 98.8 %.
- So a single factor does not fit: at factor 1 the realistic runs are too wide and the harsh runs too narrow. This is a decision for David (see Needs a decision).

## Step 1: change

- `src/robot_specs.py` LOCALIZER_SPECS `believed_error_factor` 2.0 -> 1.0, comment cites NAV-50 and M329.
- Docstrings in `src/localizer.py` (module and `believed_alphas`) say 1 since NAV-50; was 2.
- `experiments/localizer_test.py` `test_believed_model_spreads`: the targets had a literal 2.0 (twice the injected position and heading targets). They now read `believed_error_factor` from the config. The check itself is unchanged (the same measured-within-10-percent test against the same kind of target, now the config factor times the injected target). Stated here because it touches a test.
- `experiments/localizer_uncertainty_honesty_check.py`: `CONFIG["pass_sd"]` holds the pass line; each group now reports `pass_cov_95` and `pass_cov_997` (share of the ratio within the pass multiple), and the table has two columns for them. The old 2 sd and 3 sd columns are kept. The calibrated reference gives 95.0 % and 99.7 % at the position pass line (2-D, checked in the selftest: 0.9503 and 0.9970) and 95.4 % and 99.7 % for heading.
- Design plan 13.1 (stage 4 status, the separate setting, the pass line) and the NAV-50 row updated.

Tests after the change:
- `experiments/localizer_test.py`: exit 0 (log `data/logs/localizer/localizer_test_20261213_0431.log`). All checks PASS: believed spreads (position 0.0301 m vs 0.0300 target; heading 1.811 deg vs 1.8; cross terms unchanged), A1 standing (0.28 cm), A2 pull-in (0.82 cm, 0.03 deg), A3 replay, pull-in over 20 seeds (median 0.43 cm, worst 2.12 cm; 19 of 20 under 2 cm and 1 deg), A4 timing (average 4.9 ms), B loose-furniture share (2.5 % average).
- Part C selftest: PASS (14 checks).

## Step 2: Part C rerun (same six conditions, 20 seeds)

Run: `run_capped.sh` CAP_GB=4, tmux calib_partc, log `data/logs/localizer/partc_20261213_0431.log`, folder `data/logs/localizer/partc_20261213_0431` (updates.csv, summary.json). Exit 0, 80 s script time, peak RSS 2.28 GB. The run waited about 20 minutes for memory on the shared budget first.

Median ratio = true error / reported spread. Coverage = share of updates with error inside the multiple. Cells: before / after.

| group | updates | median pos (before / after) | pos 2.45 sd (before / after, %) | pos 3.41 sd (before / after, %) | median head (before / after) | head 2 sd (before / after, %) | head 3 sd (before / after, %) |
|---|---|---|---|---|---|---|---|
| a2_realistic | 1294 | 0.42 / 0.58 | 100.0 / 100.0 | 100.0 / 100.0 | 0.17 / 0.25 | 100.0 / 99.6 | 100.0 / 100.0 |
| a2_harsh | 1298 | 0.59 / 0.88 | 99.8 / 95.5 | 100.0 / 98.8 | 0.27 / 0.42 | 99.3 / 91.0 | 99.9 / 97.4 |
| long_realistic | 6844 | 0.29 / 0.47 | 100.0 / 99.9 | 100.0 / 100.0 | 0.17 / 0.32 | 100.0 / 99.2 | 100.0 / 100.0 |
| long_harsh | 6882 | 0.47 / 1.02 | 99.5 / 87.8 | 100.0 / 95.2 | 0.31 / 0.67 | 99.3 / 84.3 | 100.0 / 93.6 |
| standing_realistic | 17 | 0.25 / 0.42 | 100.0 / 100.0 | 100.0 / 100.0 | 0.07 / 0.09 | 100.0 / 100.0 | 100.0 / 100.0 |
| turn_realistic | 2223 | 0.30 / 0.32 | 100.0 / 100.0 | 100.0 / 100.0 | 0.32 / 0.57 | 100.0 / 99.4 | 100.0 / 100.0 |
| OVERALL | 18558 | 0.36 / 0.60 | 99.8 / 95.6 | 100.0 / 98.3 | 0.20 / 0.37 | 99.7 / 93.8 | 100.0 / 97.7 |
| calibrated reference | | 1.18 | 95.0 | 99.7 | 0.67 | 95.4 | 99.7 |

Before = the Job 7C run (factor 2), recomputed from its updates.csv with the same definitions (the position columns are at 2.45 and 3.41 sd, which the Job 7C report did not print; its 2 sd position figure was 99.4 % overall). After = this run.

Raw correction factors and the spreads (after, r95 and r997 = 95th and 99.7th percentile of the ratio): position r95 1.39 (a2 realistic), 2.35 (a2 harsh), 1.35 (long realistic), 3.37 (long harsh), 1.41 (standing), 0.85 (turn realistic). Heading r95 1.24, 2.53, 1.44, 3.26, 0.29, 1.58. The calibrated values are 2.45 and 1.96 (r95) and 3.41 and 2.97 (r997).

By phase, all conditions pooled (after): position driving 87.3 % at 2 sd, 92.4 % at 2.45 sd, 97.4 % at 3.41 sd; turning 96.9 % and 98.7 % (2.45 and 3.41 sd, position). Heading driving 97.4 % at 2 sd; turning 90.2 % at 2 sd (the turns of harsh runs are the worst group: 80.9 % in a2_harsh turning, 76.7 % in long_harsh turning).

## Step 3: what else adds caution (no change made)

The realistic runs are still over-cautious (coverage 100 % at both position lines), so the list below applies. Nothing was changed. Values are the current config (PROVISIONAL), with file:line.

| source | where | value | effect on the reported spread |
|---|---|---|---|
| Lidar likelihood width (hit sd) | src/robot_specs.py:286 (`hit_sd_m`), used in src/localizer.py:371 | 0.04 m, twice the lidar's 0.02 m noise (src/robot_specs.py:242) | a broader beam likelihood: weights differ less between particles, so more of the cloud survives each update and the cloud stays wider. Not measured separately. |
| Baseline floor (z_rand) | src/robot_specs.py:288, src/localizer.py:411 | 0.1 share, added to every beam as 0.1 / max range | flattens the weights (every beam scores something, even one off the map). Not measured separately. |
| Hit weight | src/robot_specs.py:287 | 0.9 | the rest of the score is the floor (above). |
| Off-map distance | src/robot_specs.py:289, src/localizer.py:~404 | 2.0 m | a beam ending off the map scores as a far miss; mild, weight only. |
| Sum-of-cubes score (AMCL heuristic) | src/localizer.py:391-392 (`pose_scores`) | per-beam cube, summed | not a likelihood; its effect on spread is not measured. |
| Believed cross terms (not multiplied by the factor) | src/robot_specs.py:292-293 (1 cm per 90 degree turn; 0.5 degrees per 1 m drive); src/localizer.py:121-124 | fixed targets | add believed spread during turns and drives at factor 1 too. Setting them to 0 would test this; not run. |
| Spread definition: larger eigenvalue | src/localizer.py:446-447 | sqrt of the largest eigenvalue of the x-y covariance | for an elongated cloud this is larger than the isotropic sd. Part C does not record the minor axis, so this is unmeasured. |
| Heading spread | src/localizer.py:448 | sqrt of the circular variance (weighted) | no known bias; heading is over-cautious at standing and turning. |

Not a source of caution: resampling (src/localizer.py:418-428, systematic, no jitter; it tends to shrink the cloud). Resampling threshold is 0.5 of the count (src/robot_specs.py:290, src/localizer.py:333). The lidar noise itself (src/lidar.py:185) is injected, not added in the filter. The start spread (0.05 m and 2 deg) only sets the first cloud.

Not measured here: which of these is the main cause. The natural next test is one change at a time (for example hit sd at 0.02 m, floor at 0) in Part C; not run because the task said change nothing further.

## Step 4: physics and self-orientation (see the section below, added when the runs finish)

Status at 09:17 UTC: NOT RUN YET. The driver (tmux calib_phys2, log data/logs/localizer/calib_driver_20261213_0552.log) is queued. Its first run, the staging drive with no odometry error (staging_none, CAP_GB=6), has waited since 06:56 UTC for a 6 GB slot: the shared budget (8 GB) has been held by another worker's 6 GB job the whole time. The driver was restarted once (its first version at CAP_GB=4 was stopped before it started anything, after the manager's memory rule). Nothing has been started twice. The remaining runs (staging realistic and harsh, the picture, the 30-start self-orientation study, and the self-orientation test) run after it, one at a time.

Comparison to be made when they finish (previous numbers):
- Staging, stage 4 follow-up, section 6 (docs/reports/20261208_2035_localizer_stage4_followup.md), one run per level, filter at factor 2: parking error 0.20 cm (none), 2.24 cm (realistic), 0.36 cm (harsh); honest share position 100 / 100 / 97.6 %.
- Self-orientation study, stage 5 wrap-up (docs/reports/20261209_1221_nav_stage5_wrap_up.md, section 3): 30 starts, 28 of 30 successes (realistic 19 of 20, none 5 of 5, harsh 4 of 5), 0 false confidence.
- Self-orientation test: see docs/reports/20261209_0040_nav_stage5_self_orientation.md (the previous test result).

## Needs a decision

1. The factor. Options, nothing chosen: (a) keep 1.0 and accept that realistic runs are over-cautious (fine) and harsh runs fall below the lines (the filter believes the realistic error, so a harsh drive is not covered at 99.7 %); (b) pick a factor between 1 and 2 (for example 1.5), which the data here cannot settle without another run; (c) keep 1.0 and change the filter's spread to cover the harsh case (a model change, not this task); (d) keep factor 2 (the Nov 25 value) with the new pass line, which passed every line before this change.
2. Pass line 99.7 % for overall position and heading. At factor 1 the pooled overall fails 99.7 % (98.3 % position, 97.7 % heading). Is the line pooled over all conditions, or per condition? The worst condition (long_harsh) fails both lines at factor 1.
3. Which harsh level is the design case. The factor only matters if harsh odometry error is expected on the robot. There is no real robot; the sim levels are the only reference (David's call).
4. The other caution sources in the list above. Any change to them is a filter change and needs a row.

## Files and records

- Commits: ecf8cdf (step 1: factor, pass line, test targets, NAV-50 row, design plan), 819757c (progress). This report: next commit.
- Outputs: data/logs/localizer/partc_20261213_0431 (updates.csv, summary.json), data/logs/localizer/localizer_test_20261213_0431.log. Not committed (data/ is git-ignored).
- Old Part C output used for "before": /home/vboxuser/projects/openarm-tracer-sim-nav-followup/data/logs/uncertainty_honesty (copied to the scratchpad).
