# Filter calibration (NAV-50): believed odometry error factor 2 -> 1, 2026-12-13

Branch localizer-calibration (worktree ot-loc-calib, from nav-followup-ac). Rows: NAV-50 (new). Supersedes the 2025-11-25 factor 2 of M329.
Status: final (2026-12-13). All steps done: step 1 committed (ecf8cdf), step 2 (Part C rerun), step 3 (caution list, nothing changed), step 4 (staging drives, picture, self-orientation study and test) all run and read. PROVISIONAL values as the rest of section 13.1.

## Summary

- The factor is now 1.0 (was 2.0). The filter's believed odometry error equals the injected realistic error.
- With the new pass line (position 2.45 sd for 95 % and 3.41 sd for 99.7 %, Mahalanobis in 2-D; heading 2 and 3 sd), the honest-uncertainty check (Part C, 20 seeds, 6 conditions, 20,541 rows) gives:
  - **Overall** position 95.6 % at 2.45 sd (passes 95 %) and 98.3 % at 3.41 sd (fails 99.7 %). Heading 93.8 % at 2 sd (fails 95 %) and 97.7 % at 3 sd (fails 99.7 %).
  - Before (factor 2), every overall line passed with room: position 99.8 % and 100 %, heading 99.7 % and 99.98 %. Over-caution was the finding then.
- The change fixed the realistic conditions only partly: they are still clearly over-cautious (position coverage 100 % at both lines; reported spread about 1.8 times the calibrated size, r95 1.39 against 2.45).
- The harsh conditions now fall below the lines. The filter believes the realistic error, and harsh odometry is about twice that. long_harsh position is 87.8 % at 2.45 sd and 95.2 % at 3.41 sd; heading 84.3 % and 93.6 %. a2_harsh position 95.5 % and 98.8 %.
- Physics (one draw per level, seeds not replayed): staging parking error at none 0.10 cm (was 0.20), realistic 0.10 cm (was 2.24, failed the 2 cm line), harsh 3.32 cm (was 0.36, fails the 2 cm line). Honest shares at harsh fall to 92.1 % (position) and 79.4 % (heading), below 95 %. Driving errors fall at none and realistic.
- Self-orientation: 29 of 30 starts succeed (was 28 of 30), 0 false confidence; the 95 % line is met. Self-orientation test 22 of 22 PASS.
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

## Step 4: physics and self-orientation (run 2026-12-13, all exit 0)

Driver: tmux calib_phys2 (the first driver was stopped before it started anything, after the manager's memory rule). Log: data/logs/localizer/calib_driver_20261213_0552.log. Every episode run at CAP_GB=6 (the manager's rule for pipeline and staging episodes; no OOM kill, no retry needed). Self-orientation runs at CAP_GB=4. The staging runs waited for the shared budget from 06:56 to 09:21 (none) and 09:25 to 13:22 (harsh). Peak memory: staging_realistic 3.44 GB, staging_harsh 3.42 GB, self-orientation study 3.26 GB, self-orientation test 2.29 GB.

Seeds: the staging runs draw their seeds fresh (not replayed). The earlier staging seeds are not on disk, so each comparison is one new draw against one old draw. The no-error level is nearly free of noise, so it is the cleanest comparison.

### Staging drive (one run per level; the scoring plan's parking line is 2 cm and 1 degree; one run per level is not the 95 %-of-runs line)

| level | parking error (cm) filter: along / across / heading (deg) | before (factor 2, Dec 9 run) | driving pos mean / worst (cm) | before | driving heading mean / worst (deg) | before | honest share pos / head (target 95 %) | before | updates / resamples to handoff | before |
|---|---|---|---|---|---|---|---|---|---|---|
| none | 0.10 (+0.09 / +0.03 / -0.001) | 0.20 | 0.29 / 0.62 | 1.25 / 5.18 | 0.04 / 0.10 | 0.42 / 3.10 | 100 / 100 % | 100 / 100 % | 103 / 14 | 103 / 18 |
| realistic | 0.10 (-0.10 / -0.02 / +0.045) | 2.24 (FAILS 2 cm by 0.24) | 0.32 / 1.39 | 0.92 / 6.15 | 0.13 / 1.25 | 0.36 / 3.81 | 100 / 100 % | 100 / 100 % | 107 / 17 | 108 / 21 |
| harsh | 3.32 (+3.31 / +0.30 / +0.38) (FAILS 2 cm) | 0.36 | 1.15 / 3.73 | 0.83 / 5.42 | 0.36 / 2.91 | 0.40 / 3.87 | 92.1 / 79.4 % (below 95 %) | 97.6 / 99.2 % | 126 / 19 | 127 / 25 |

Odometry-only parking (the same runs' odometry, no filter): none 0.30 cm, realistic 14.83 cm (before 30.11, a different draw), harsh 6.38 cm (before 15.70). Loose-furniture beam share 5.06 % mean, 11.54 % worst (same as before: the path is the same).

Reading: at none and realistic the filter is at or inside the 2 cm line and the drives are tighter than before. At harsh the parking error (3.32 cm) is over the 2 cm line, and both honest shares are below 95 %. That agrees with the Part C finding: at factor 1 the harsh error is under-covered. One draw per level, so this is not a verdict on 95 % of runs.

### Picture
docs/reports/20261213_0552_localizer_calibration_staging_realistic.png (realistic drive, rendered by experiments/localizer_path_picture.py; exit 0).

### Self-orientation study (30 starts, the same seeded starts as the Dec 9 study, START_SEED 20261209; script experiments/self_orientation_check.py on this branch; JSON data/logs/localizer/self_orientation_study_20261213_0552/self_orientation_check.json)

| group | runs | successes (now) | before (Dec 9 wrap-up) | false confidence | median time to confidence (s) | median error at handover (cm) | worst error at handover (cm) |
|---|---|---|---|---|---|---|---|
| realistic | 20 | 19 (95.0 %) | 19 | 0 | 9.6 | 0.25 | 1.56 |
| none | 5 | 5 (100 %) | 5 | 0 | 7.6 | 0.25 | 1.24 |
| harsh | 5 | 5 (100 %) | 4 | 0 | 14.8 | 1.02 | 9.82 |
| all | 30 | 29 (96.7 %) | 28 (93.3 %) | 0 | 9.7 | 0.26 | 9.82 |

Overall 29 of 30 (96.7 %) meets the 95 % line; the Dec 9 study had 28 of 30 (93.3 %) and missed it. The one realistic miss: "could not find position" (the endings count). Kidnap test (lost again after a kidnap): recovered, final error 0.61 cm and 0.27 deg. Blocked-turn cases: both refused correctly. Timing: 5000 guesses 27 ms mean lost and 52 ms mean located; 500 guesses 7 ms and 6 ms.

Note: the study script is this branch's version (the same starts and checks as the Dec 9 run). The nav-nopeeking branch version adds only the --allow-forward flag; it was not used.

### Self-orientation test
experiments/self_orientation_test.py: exit 0, 22 PASS, 0 FAIL (log data/logs/localizer/self_orientation_test_20261213_0552.log).

## Needs a decision

1. The factor. Options, nothing chosen: (a) keep 1.0: realistic runs over-cautious (fine), harsh runs under-covered; at harsh the staging parking is 3.32 cm, over the 2 cm line, from one draw; (b) a value between 1 and 2 (for example 1.5), not tested here; (c) keep 1.0 and change the spread or the believed model for harsh (a filter change, needs a row); (d) return to factor 2 (Nov 25), which met every Part C line before this change, with the over-caution found in Job 7C.
2. Pass-line scope: are the coverage lines pooled over conditions or per condition? Pooled, factor 1 fails 99.7 % (98.3 % position, 97.7 % heading); per condition, long_harsh fails both.
3. The design case for harsh odometry. The sim's harsh level is the only reference (no real robot yet). The result above depends on whether harsh is a case to design for.
4. The caution sources in step 3 (hit sd, floor, cross terms, spread definition). Any change is a filter change and needs its own row. Not tested one at a time.
5. Self-orientation: 29 of 30 starts succeed, with the 95 % line met (28 of 30 in Dec 9). Accept the result, or keep the Dec 9 reading open (the start mask allows cells with under 0.464 m clearance, as the wrap-up report noted)?

## Files and records

- Commits (branch localizer-calibration, not pushed): ecf8cdf (step 1: factor, pass line, test targets, NAV-50 row, design plan), 873c0e9 and 819757c and b728446 and d48fdc4 (progress), d3c4961 and 93eaa32 (report drafts and design plan status), and this report's commit (final). The last commit that changed src/ or config is ecf8cdf; nothing under src/ or config changed after it (byte-check at that commit).
- Outputs (data/ is git-ignored): data/logs/localizer/partc_20261213_0431 (Part C), data/logs/localizer/localizer_test_20261213_0431.log, data/logs/localizer/staging_none_20261213_0552 and staging_realistic_20261213_0552 and staging_harsh_20261213_0552 (folders), data/logs/localizer/self_orientation_study_20261213_0552 (folder), data/logs/localizer/self_orientation_test_20261213_0552.log, driver log data/logs/localizer/calib_driver_20261213_0552.log.
- Picture: docs/reports/20261213_0552_localizer_calibration_staging_realistic.png.
- Old Part C output used for "before": /home/vboxuser/projects/openarm-tracer-sim-nav-followup/data/logs/uncertainty_honesty (copied to the scratchpad).
- Not run: the manual baseline (the filter is not in that path; pinned to sim truth per NAV-11/12), the Part C quick run, and the staging runs at other seeds.
