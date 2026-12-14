# DRIVE bias build-up (creep-drift follow-up, task F5)

Date: 2026-12-14, 00:45 UTC. Branch f5-drive-bias (from creep-drift-diagnosis, 0ff608a). Read-only for src/ and config.
Script: experiments/drive_bias_buildup.py (reuses the hooks of experiments/creep_drift_diagnosis.py). Outputs: data/logs/drive_bias/seed<S>_d3_{ticks,updates,segments}.csv and _summary.json (git-ignored).
Run tag d3, seeds 3, 4, 1, 2, 5, each at CAP_GB=6 (all exit 0).

## Question

Where during DRIVE does the lateral filter bias (estimate minus truth, along the chosen stance heading, "goal-lateral") build up?

## Definitions

- Goal frame: lateral = perpendicular to the chosen stance heading, along = along that heading. This is the creep report's lateral.
- Bench frame: toward = -y (toward the bench), along = +x.
- Error = estimate minus truth. Positive lateral means the estimate is on the +lateral side.
- Segment = a run of one motion label from the TRUE pose over +-0.25 s: turn (yaw rate above 0.05 rad/s), straight (speed above 0.03 m/s), stop, or drive+turn. Runs shorter than 0.3 s are merged into the run before. These thresholds are PROVISIONAL (chosen here, not from the source).
- Scan part of a segment = the sum over its filter updates of (posterior minus prior), both at the scan pose and against the truth at the scan. Motion part = the rest of the change.

## Checks on the run

- The rerun reproduces the r4 creep-start state of every seed. The estimate minus truth at DRIVE end is -1.71 (s3), -2.65 (s4), +0.52 (s1), -0.77 (s2), +0.59 (s5) mm, the same as r4's creep-start values. The true goal-line position also matches (s3 +9.43 mm, s4 +9.86 mm).
- Two earlier runs were superseded and are not used: d1 (the tick table had the goal-lateral and along columns swapped, and speed came from noisy odometry) and d2 (the update shift compared the reported estimate, which is after the motion from the scan to now, with the scan-time truth; this created shifts of up to 587 mm). Both are fixed in cc58cdd and c9c6ac8.

## Result: DRIVE change in goal-lateral error, by seed

| seed | goal yaw (deg) | error at DRIVE start (mm) | error at DRIVE end (mm) | added in DRIVE (mm) |
|---|---|---|---|---|
| 3 | -159.4 | +1.26 | -1.71 | -3.0 |
| 4 | -134.9 | +7.41 | -2.65 | -10.1 |
| 1 | -133.7 | +1.63 | +0.52 | -1.1 |
| 2 | -105.9 | +8.64 | -0.77 | -9.4 |
| 5 | -136.7 | +4.03 | +0.59 | -3.4 |

Every seed drifts negative during DRIVE. The start values (+1.3 to +8.6 mm) are carried in from the earlier phases; DRIVE itself adds -1 to -10 mm.

## Per-segment change (goal-lateral, mm): change = scan part + motion part

| seed | segment | time (s) | true path (mm) | heading change (deg) | change | scan | motion | updates |
|---|---|---|---|---|---|---|---|---|
| 3 | turn | 24.3-29.3 | 7 | +65 | +0.6 | -3.0 | +3.5 | 22 |
| 3 | straight | 29.3-39.5 | 2414 | 0 | -4.5 | -33.8 | +29.3 | 48 |
| 3 | turn | 39.5-45.0 | 3 | -83 | +1.4 | +1.7 | -0.3 | 28 |
| 4 | turn | 23.6-29.5 | 7 | +84 | -3.9 | -4.9 | +1.0 | 28 |
| 4 | straight | 29.5-39.1 | 2265 | 0 | +4.1 | +18.1 | -14.0 | 45 |
| 4 | turn | 39.1-43.2 | 5 | -57 | -6.2 | -4.5 | -1.8 | 19 |
| 4 | turn (wrong way) | 43.8-51.4 | 5 | -123 | -4.8 | +0.8 | -5.6 | 41 |
| 4 | turn (back) | 52.0-59.4 | 4 | +123 | +1.1 | +3.4 | -2.2 | 42 |
| 4 | small turns and stops | 60.0-68.5 | 3 | about 0 net | -1.4 to +0.6 | | | 13 |
| 1 | turn | 23.4-29.4 | 7 | +88 | -2.9 | -4.9 | +2.0 | 28 |
| 1 | straight | 29.4-39.1 | 2275 | 0 | +13.2 | -3.0 | +16.1 | 46 |
| 1 | turn | 39.1-43.3 | 3 | -57 | -11.6 | -10.3 | -1.3 | 19 |
| 2 | turn | 26.1-30.2 | 6 | +48 | +0.9 | -1.2 | +2.1 | 17 |
| 2 | straight | 30.2-39.4 | 2100 | +1 | -11.1 | -3.4 | -7.7 | 41 |
| 2 | turn | 39.4-41.8 | 1 | -22 | +0.8 | +0.5 | +0.3 | 7 |
| 5 | turn | 26.1-30.4 | 6 | +51 | -2.2 | -2.8 | +0.6 | 17 |
| 5 | straight | 30.4-39.8 | 2174 | +1 | -4.5 | -17.3 | +12.8 | 44 |
| 5 | turn | 39.8-44.1 | 2 | -58 | +3.3 | +0.7 | +2.6 | 19 |

Segment changes are measured tick to tick inside each run, so the rows add to the DRIVE change up to gaps of at most 0.5 mm between runs.

Where the features are (the top geom names by beam count, per segment): straights hit walls (wall_e, wall_n, wall_w) and the back counter and hood base; turns in place hit the same set at fewer beams. Bench legs supply about 4% of usable beams in the straights (80 to 95 beams per straight) and 2 to 7% in the turns. Loose furniture supplies 2 to 5%.

## Where the bias builds

1. The straight leg is the main place for the net negative drift in 3 of 5 seeds (s2 -11.1, s3 -4.5, s5 -4.5 mm). In s1 it adds +13.2 mm, and the second turn removes -11.6 mm.
2. In s3 the straight's motion term (+29 mm) is cancelled by the scan (-34 mm). The error grows mostly in the first 2.3 s of the straight (29.9 to 32.2 s), while the speed ramps from 0.1 to 0.3 m/s (prior error from +2.7 to +20.5 mm). Each scan then returns about 1 to 2.5 mm per update at that point, roughly 10% of the prior error, a weak pull.
3. The in-place turns add the rest. s4's three turns add -15 mm (-3.9, -6.2, -4.8); s1's second turn adds -11.6 mm, mostly through the scan (-10.3 mm). The filter heading error in these turns reaches 0.7 to 1.3 deg (s3 1.33 deg, s4 1.26 deg, s1 0.68 deg at the largest point in the turn). At about 1 m lidar range that is roughly 10 to 20 mm of scan offset, enough to explain these shifts. That coupling is a plausible mechanism; the data show the correspondence is not one-to-one (s5 turn 2: -0.7 deg, +0.7 mm), so it is not verified.
4. The motion term has no single sign across seeds (s3 +29, s1 +16, s5 +13, s4 -14, s2 -8). So it is not a one-sided odometry scale error. It is variable along-track error that the scan corrects only partly.

Note on the lateral axis: the straight runs at -77 deg in every seed, and the goal-lateral direction differs by 7 deg (s3) to 33 deg (s1, s4). So in s3 the lateral error is almost all along-track error, and in the others it is a mix.

## Mechanism (likely, not verified)

The lateral error is built during the straight from odometry-driven along-track error (motion term, ±15 to 30 mm) that the scan corrects only in part (about 10% of the prior error per update in s3 at 31 to 32 s; the creep report found the filter moved 2 to 5% of the scan's pull). In-place turns move the estimate by a few mm through the heading error (scan term). The sign of the net change is negative in all five seeds, but the size varies (1 to 10 mm), and the start value from before DRIVE (1 to 9 mm) is larger than the DRIVE change in 2 of 5 seeds.

## Not run and not known

- The odometry reading itself was not logged. A d1 check showed large odometry forward values during turns (about -4 to +8 m/s averaged over 0.5 s, for example in seed 3 at t 25.1, 26.3 and 28.7 s). That d1 speed is not used here; the cause is not checked. Needs a check of the reported odometry per tick in DRIVE (not run).
- The stop-and-scan, the sharper-likelihood test and the heading-coupling test are not run.
- The seed 4 DRIVE contains a -123 deg turn followed by a +123 deg turn back (t 43.8 to 59.4 s). The run log has no label for it. Whether that is intended staging behaviour is not known.
- Seed 2 and seed 5 DRIVE durations are shorter; the runs stop at the first CREEP_IN tick.
- Peak memory was not measured (the run logs have no peak line).

## Needs a decision

- Whether DRIVE should be made to end with a stop-and-scan at the goal, so the lateral error is checked before CREEP_IN.
- Whether the seed 4 -123 deg / +123 deg sequence is intended (it adds about -5 mm in one turn and returns about +1 mm).
- Which of the carried-in DRIVE start errors (1 to 9 mm, from START) should be fixed first, since they are larger than the DRIVE change in 2 seeds.
