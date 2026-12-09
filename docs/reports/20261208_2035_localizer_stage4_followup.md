# Navigation stage 4, follow-up: cross-term fix, 20-seed pull-in sweep, physics checks status

Branch navigation-localizer (worktree openarm-tracer-sim-navigation). Not pushed. This report follows docs/reports/20261208_2014_localizer_stage4.md, which
it updates in part (the earlier cross-term values are superseded here; the old text is kept in that report and in the NAV-4 row).

## Status

- Cross-term fix (alpha2 and alpha4): done, re-derived at the update spacing from AMCL's own split. The believed-model check passes 4 of 4.
- Pull-in with twenty seeds: run and reported. A2 (the single seed of the quick tests, seed 202) now reads 2.35 cm and FAILS its 2 cm line; before the fix it read 1.85 cm. The 20-seed sweep: median 2.61 cm, 4 of 20 under 2 cm and 1 degree.
- Physics checks: NOT RUN. At 20:28 the other worktree's neck job was still on the VM (run_capped pid 20966, queued for memory since 18:59). The VM rule says skip, not wait, so the driver skipped every simulation run and the picture. Nothing was stepped for the staging drives or the manual baseline.
- Baseline floor: no change (David). Its AMCL note is recorded in NAV-3.

## 1. Cross terms, re-derived at the update spacing

The updates use the filter's spacing: 0.05 m of travel or 3 degrees of turn. AMCL splits each update into a first rotation rot1, a translation trans and a second rotation rot2 (motion_split). Its noise, per update, is:

- heading variance = a1 (rot1^2 + rot2^2) + 2 a2 trans^2
- translation variance = a3 trans^2 + a4 (rot1^2 + rot2^2), along the direction yaw + rot1 (the translation is applied before rot2)

Each alpha is fixed by one rule: the believed spread of a reference motion, squared, over the coefficient that the real update sequence of that motion gives for that alpha. The sequences are built with motion_split, so an in-place turn (trans = 0) is included as AMCL does it.

| alpha | reference motion (update sequence) | believed target (from config) | coefficient for the sequence | value |
|---|---|---|---|---|
| alpha3 | 3 m straight drive (60 updates of 0.05 m) | position spread 2 x 0.03 m = 0.06 m | sum of trans^2 = 0.15 m^2 | 0.024 (unchanged) |
| alpha1 | 90 degree turn in place (30 updates of 3 degrees) | heading spread 2 x 1.8 deg = 3.6 deg | sum of (rot1^2 + rot2^2) = 0.0822467 rad^2 | 0.048 (unchanged) |
| alpha4 | 90 degree turn in place (30 updates of 3 degrees) | position spread 1 cm (cross term) | largest eigenvalue of sum of (rot1^2 + rot2^2) times u u^T = 0.0673169 m^2 (u = translation direction of each update) | 1.4855e-3 (was 4.0528e-5) |
| alpha2 | 1 m drive (20 updates of 5 cm) | heading spread 0.5 deg (cross term) | sum of 2 trans^2 = 0.1 m^2 | 7.6154e-4 (was 3.8077e-5) |

Formulas in the code:

- alpha3 = (2 sigma_d sqrt(3))^2 / lambda_max( sum_k trans_k^2 u_k u_k^T ) over the 3 m drive
- alpha1 = (2 sigma_t sqrt(pi/2))^2 / sum_k (rot1_k^2 + rot2_k^2) over the 90 degree turn
- alpha4 = (0.01 m)^2 / lambda_max( sum_k (rot1_k^2 + rot2_k^2) u_k u_k^T ) over the 90 degree turn in place
- alpha2 = (0.5 deg in radians)^2 / sum_k 2 trans_k^2 over the 1 m drive

sigma_d = 0.03 / sqrt(3) m per square root of metre and sigma_t = 1.8 deg / sqrt(pi/2) rad per square root of radian (src/odometry.py random_error_sizes). Here u_k = (cos(yaw_k + rot1_k), sin(yaw_k + rot1_k)), with yaw_k the heading at the start of update k. The reference motions are in LOCALIZER_SPECS (cross_term_turn_deg 90, cross_term_drive_m 1.0); the targets 0.01 m and 0.5 deg are unchanged.

Why the old values were too small: the old derivation treated the whole 90 degree turn and the whole 1 m drive as one update. In the filter's real updates the variance adds per update with the square of each update's motion, so the old alpha4 gave about 1.7 mm of believed position spread for the in-place turn (not 1 cm), and the old alpha2 gave about 0.11 degrees of heading spread for the 1 m drive (not 0.5 degrees). The new values were set so that the believed model over the real update sequences gives the targets; the check in section 2 confirms it.

## 2. Believed-model check (no lidar)

The believed model alone: 20000 particles, all starting at the origin, no lidar, seed 707. Each reference motion is applied through the filter's own motion step (_predict), using the real update sequence. The targets are written from config, not from the derivation. Tolerance: 10 percent.

| Motion (update sequence) | Quantity | Target | Measured | Error | Result |
|---|---|---|---|---|---|
| 3 m straight drive, 5 cm updates | position spread | 0.0600 m | 0.0602 m | 0.36 % | PASS |
| 90 degree turn in place, 3 degree updates | heading spread | 3.600 deg | 3.621 deg | 0.59 % | PASS |
| 90 degree turn in place, 3 degree updates | position spread (cross term) | 0.0100 m | 0.00999 m | 0.05 % | PASS |
| 1 m drive, 5 cm updates | heading spread (cross term) | 0.500 deg | 0.4998 deg | 0.04 % | PASS |

## 3. Pull-in with twenty seeds (the A2 drive, after the fix)

The same synthetic drive as A2: start 5 cm and 2 degrees off the true start, a 1.0 m forward leg, a 90 degree turn to the left, then 1.0 m forward (681 ticks, scans every 15 ticks), realistic odometry error. Odometry seeds 1001, 1038, ... (step 37), filter seed = odometry seed + 1. Error at the last update, against the true pose at that update. 46 updates per run in every case.

| Seed | Position error (cm) | Heading error (deg) |
|---|---|---|
| 1001 | 2.545 | 0.062 |
| 1038 | 2.551 | 0.044 |
| 1075 | 2.866 | 0.167 |
| 1112 | 1.947 | 0.059 |
| 1149 | 2.674 | 0.077 |
| 1186 | 2.804 | 0.044 |
| 1223 | 3.063 | 0.071 |
| 1260 | 3.446 | 0.168 |
| 1297 | 2.436 | 0.013 |
| 1334 | 3.505 | 0.256 |
| 1371 | 2.363 | 0.136 |
| 1408 | 2.839 | 0.132 |
| 1445 | 1.645 | 0.119 |
| 1482 | 2.463 | 0.190 |
| 1519 | 2.917 | 0.179 |
| 1556 | 3.028 | 0.207 |
| 1593 | 2.497 | 0.051 |
| 1630 | 1.861 | 0.132 |
| 1667 | 1.737 | 0.203 |
| 1704 | 3.307 | 0.141 |

Summary over the 20 seeds: median position error 2.61 cm, worst 3.51 cm (seed 1334); median heading error 0.132 deg, worst 0.256 deg (seed 1334). Under 2 cm and 1 degree: 4 of 20 (seeds 1112, 1445, 1630, 1667). The share is reported, with no pass line set.

Single seed (A2, seed 202, the quick tests): 2.35 cm, 0.09 deg. FAILS the 2 cm line. The fix is the only change to the filter's settings in this follow-up, so the change from 1.85 cm comes from the new believed noise (alpha4 is about 37 times larger, alpha2 about 20 times). I did not isolate which alpha causes it; the sweep shows the spread across seeds, not a cause.

## 4. Quick tests after the fix

Run: data/logs/localizer/quick_checks_20261208_2024.log (JSON with the same name). 9 of 10 checks pass.

- Believed-model check: 4 of 4 PASS (section 2).
- A1 standing still: PASS (position 0.277 cm, heading 0.015 deg, 0 updates; unchanged).
- A2 pull-in, seed 202: FAIL (2.35 cm, 0.09 deg; the limit is 2 cm and 1 degree).
- A3 replay: PASS (46 updates, identical).
- Pull-in over 20 seeds: reported (section 3); the check passes when every run makes updates, and all 20 do.
- A4 timing: PASS (average 8.65 ms, worst 14.49 ms over 200 updates; the earlier run gave 6.28 ms and 29.72 ms; the VM load differed, not analysed).
- B loose-furniture share: PASS, reported (average 2.51 percent, worst pose 7.69 percent, 0 of 50 poses above 20 percent; 2559 of 3000 beams usable; unchanged, since B does not use the alphas).

## 5. Physics checks: not run

Driver: experiments/localizer_physics_checks.sh (tmux localizer_physics, log data/logs/localizer/physics_checks_driver_20261208_2028.log). Before each simulation run it checks the VM for any other simulation (experiments/ or src/ Python, MuJoCo, teleop, and any run_capped job). At 20:28 the other worktree's neck job (run_capped pid 20966, waiting for memory) was present, so it skipped the first staging drive and every later run, including the manual baseline and the picture. Nothing waited.

| Staging drive, odometry error level | Status |
|---|---|
| no odometry error | NOT RUN (skipped: another simulation on the VM) |
| realistic odometry error | NOT RUN (skipped; the picture also not made) |
| harsh odometry error | NOT RUN (skipped) |

Manual baseline (byte-identical against the CURRENT reference, experiments/baselines/manual_reference_20261126_4d80d52.csv, sha256 038ef494...): NOT RUN (skipped). The reference file's sha256 was checked by hand against its INDEX.csv record: they match (038ef494...). The driver itself compares the bytes with cmp.

Picture of the realistic drive (experiments/localizer_path_picture.py): NOT MADE. It needs the realistic run's folder.

To run them when the VM is clear: `bash experiments/localizer_physics_checks.sh <TAG>` in a detached tmux session.

## 6. Stage 3 close item

The stage 3 turn-error derivation (sigma_t = 1.8 deg / sqrt(pi/2): the 90 degree turn as the reference) is confirmed correct by David. It is removed from the open items. The request text said "pi radians" in the parenthesis; the derivation in the code and in the stage 3 report uses pi/2 (90 degrees), which is what is recorded here.

## Commits (navigation-localizer, local only, not pushed)

- eb7d494 cross-term fix (src/localizer.py believed_alphas; src/robot_specs.py reference motions)
- 3a36938 localizer test: believed-model check and pull-in sweep over 20 seeds
- 17a7d5a decision rows NAV-3 and NAV-4: updated-by notes, old text kept
- 1b1a2c7 physics checks driver (replaces the waiting driver)
- the records commit that follows this report

## Not done / needs David

- Physics checks not run: the three staging drives, the manual baseline, and the picture. Cause: the VM rule (another simulation, the neck job, present at 20:28). Re-run with `bash experiments/localizer_physics_checks.sh <TAG>` once the VM is clear.
- A2 (single seed) fails its 2 cm line after the cross-term fix (2.35 cm). The twenty-seed median is 2.61 cm and 4 of 20 seeds are under 2 cm and 1 degree. For David: whether the 2 cm and 1 degree line still stands with the corrected cross terms, and whether to look into the cause. This is a design question, not changed here.
- The corrected cross terms are about 37 times (alpha4) and 20 times (alpha2) the old values. They follow from the stated targets; David to confirm the targets.


## 6. Physics checks, run 2026-12-09 (overnight follow-up; supersedes section 5)

Run through run_capped.sh, one at a time, on commit 87b2e9f (the stage 5 records; the filter code is the stage 4 fix: two-sided field NAV-5, scan timing NAV-6). Driver: experiments/localizer_staging_run.py, one run per odometry level. The drive is the scripted staging drive on the TRUE pose (NAV_CFG follow off), and the filter is a passive source. Its start is the TRUE start, read through the oracle (the stage 4 stand-in; stage 5 replaces it). Lidar noise on (2 cm). Run folders: data/logs/overnight_20261209/staging_none, staging_realistic, staging_harsh (summary.json, localizer_log.npz, meta.json with the seeds). Handoff at 46.5 s of sim time for all three levels (the drive is scripted, so the timing does not change with the odometry error). True distance driven 2.321 m.

Numbers (one run per level; no threshold applied here; the scoring plan's parking line is under 2 cm and 1 degree):

| level | parking error filter: along / across (cm), heading (deg) | parking position error (cm) | driving position error mean / worst (cm) | driving heading error mean / worst (deg) | honest share position / heading (target 95 %) | odometry-only parking: along / across (cm), heading (deg); position (cm) | loose-furniture beam share mean / worst | updates / resamples to handoff | scans to handoff |
|---|---|---|---|---|---|---|---|---|---|
| none | +0.09 / -0.18 / +0.028 | 0.20 | 1.25 / 5.18 | 0.42 / 3.10 | 100.0 % / 100.0 % | +0.30 / -0.04 / -0.00 ; 0.30 | 5.05 % / 11.54 % | 103 / 18 | 452 |
| realistic | -2.24 / +0.03 / -0.038 | 2.24 | 0.92 / 6.15 | 0.36 / 3.81 | 100.0 % / 100.0 % | -0.39 / -30.10 / -7.55 ; 30.11 | 5.05 % / 11.54 % | 108 / 21 | 452 |
| harsh | -0.04 / +0.35 / +0.048 | 0.36 | 0.83 / 5.42 | 0.40 / 3.87 | 97.6 % / 99.2 % | +10.19 / +11.94 / +3.04 ; 15.70 | 5.05 % / 11.54 % | 127 / 25 | 452 |

Odometry-only parking uses the same run's odometry (no filter). Loose-furniture share: the fraction of the scan beams that hit furniture the map leaves out (mean and worst along the drive). It is the same at all three levels, which is consistent with it depending only on the true path (the path is the same at each level); not checked further in code.

Reading:
- Parking line (2 cm and 1 degree): none (0.20 cm, 0.03 degrees) and harsh (0.36 cm, 0.05 degrees) pass; realistic misses by 0.24 cm (2.24 cm, mostly along the drive, -2.24 cm; heading -0.04 degrees). One run per level, so this is not the 95 percent-of-runs test of the scoring plan.
- Odometry alone: 0.30 cm (none), 30.1 cm (realistic), 15.7 cm (harsh). The filter reduces the parking error about 13 times at realistic (30.1 to 2.2 cm) and 44 times at harsh (15.7 to 0.4 cm); at none both are about 0.2 to 0.3 cm.
- Honest uncertainty (target 95 percent): position and heading 100 / 100 percent (none, realistic), 97.6 / 99.2 percent (harsh; position is above the target).
- Driving error mean and worst: position 1.25 / 5.18 cm (none), 0.92 / 6.15 cm (realistic), 0.83 / 5.42 cm (harsh); heading 0.42 / 3.10, 0.36 / 3.81, 0.40 / 3.87 degrees.

Pictures (rendered 2026-12-09; the path picture's title text overlaps at the top right: cosmetic, not fixed):
- docs/reports/20261209_localizer_path_realistic.png (realistic drive: true path, odometry path, filter path, 1-sigma ellipses, error against time).
- docs/reports/20261209_localization_map_two_sided.png (the localization map at 1 cm cells, its two-sided distance grid, and the start mask; picture re-rendered with the two-sided field, the old 20261129 picture is kept).

Manual baseline (byte-identical against the CURRENT reference, experiments/baselines/manual_reference_20261126_4d80d52.csv): NOT IDENTICAL. The candidate run (data/logs/overnight_20261209/manual_candidate.csv, run with CC_HEADLESS=1 through run_capped) differs from the reference from byte 15545 (line 56). experiments/cc_bench_compare.py (exit 0, prints the largest difference per column): largest joint differences right_joint1 31.53 degrees at 9.80 s, left_joint4 4.60 degrees at 7.20 s, right_joint4 4.96 degrees at 9.10 s; fingers up to 0.029 mm. The branch is 338 commits past 4d80d52 and src/control_loop.py has changed since (155 insertions, 69 deletions), so the difference is expected unless the change was not decided. Diagnostic: the same scenario at the reference's own commit 4d80d52, in a clean worktree (/home/vboxuser/scratch/ovn_base_4d80d52, .venv linked, submodules not initialised as on this branch), run 05:31 UTC through run_capped. RESULT: its output is byte-identical to the branch run (cmp: identical) and differs from the reference in the same place (byte 15545, line 56). So the reference does not reproduce at its own commit on this VM: the difference comes from the environment (the VM or its library versions since 2026-11-26), not from this branch's code. The cause is not found tonight; the reference is not regenerated (the baselines README says regeneration is deliberate, by David). The manual baseline check therefore does NOT pass on this VM, and it is not a regression of this branch relative to 4d80d52.
