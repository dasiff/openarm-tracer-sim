# Localizer position error diagnosis (navigation stage 4, read-only)

Date: 2026-12-08, 21:08. Branch: navigation-localizer. Not pushed.
Script: experiments/localizer_position_error_diagnosis.py. Output: data/logs/localizer/diagnosis_20261208_2104/ (position_error_diagnosis.json, run log).
Synthetic scans and motion only. No simulator physics, no config value, no filter code changed. Nothing is a pass or fail line.

## 1. Stale run_capped entry (answer first)

- No registry entry was stale, so none was removed. The registry (/run/user/1000/openarm-sim-budget/jobs) holds two live jobs: 20966.wait (pid 20966, still alive) and 44329.cap (pid 44329, admitted 21:06 and running now).
- Job 20966 is not a job from this session's navigation work. It is the neck session's camera_head_episode_test, run from the openarm-tracer-sim checkout (log data/logs/neck/episode_cad_20261208_1902.log). My staging and physics runs were skipped under the VM rule and were never queued, so no job of mine is waiting and there is no job of mine to confirm as started.
- What the "7.5 GB held by 1 other job" is: the waiting log for 20966 shows it at 20:55, 21:00 and 21:05 (MemAvailable 5.0 to 7.0 GB), when no other run_capped job existed. committed() counted one run_capped match, which is the waiter's own $(committed) command-substitution subshell. It is not a registry file.
- Why it was left behind: the fix for this is commit 3a7f0c9 (admission no longer counts its own subshells). It is on navigation-localizer, main and audit-final, and the camera-head checkout's run_capped.sh has it too (imported in 783cea5). Job 20966 is most likely still running a copy of the wrapper from before the fix, because bash keeps the copy it started with. I did not inspect the process to confirm this.
- Left alone: 20966 and its .wait file. They belong to the neck session. Fix suggested: restart 20966 with the current wrapper (or the neck session does), which clears the phantom 7.5 GB.

## 2. Setup and reproduction

- Seeds: the 20 pull-in seeds (1001 + 37k); filter seed = odometry seed + 1.
- Drive: start 5 cm and 2 degrees off, 1 m forward, 90 degrees left, 1 m forward (the A2 drive). Final error is measured at the end.
- Current alphas: alpha1 0.048, alpha2 7.6154e-4, alpha3 0.024, alpha4 1.4855e-3.
- Reproduction check: current_settings median 2.613 cm, the same as the sweep. Seed 1001 gives 2.545 cm and 0.062 degrees, the same as the sweep.

## 3. Variants (20 seeds each, final error at the end of the A2 drive)

| Variant | Median position (cm) | Worst (cm) | Under 2 cm | Median heading (deg) | Median along / across (cm) | Median reported spread (cm) |
|---|---|---|---|---|---|---|
| current_settings | 2.61 | 3.50 | 4 of 20 | 0.132 | -0.41 / -2.49 | 3.24 |
| cross_terms_off (alpha2 = alpha4 = 0) | 2.21 | 3.88 | 4 of 20 | 0.106 | -0.26 / -2.12 | 3.19 |
| old_cross_terms (3.8077e-5, 4.0528e-5) | 2.34 | 3.50 | 5 of 20 | 0.128 | -0.17 / -2.13 | 3.24 |
| perfect_start (filter starts on the true pose) | 2.48 | 3.32 | 2 of 20 | 0.089 | -0.08 / -2.22 | 3.21 |
| no_odometry_error (odometry level none) | 2.25 | 2.96 | 5 of 20 | 0.107 | -0.34 / -2.21 | 3.26 |

Honest share (error within twice the reported spread) is 20 of 20 in every variant.

## 4. Long drive (current settings, 8 m: A2 drive then forward-turn-forward, 20 seeds)

| Metre | Median position error (cm) | Median reported spread (cm) |
|---|---|---|
| 1 | 3.77 | 3.97 |
| 2 | 2.62 | 3.19 |
| 3 | 1.27 | 2.89 |
| 4 | 1.32 | 2.68 |
| 5 | 1.85 | 2.67 |
| 6 | 1.98 | 2.91 |
| 7 | 1.61 | 2.79 |
| 8 | 1.56 | 2.72 |

The metre-8 row is measured at 7.98 m travelled (the nearest update to the mark).

## 5. Mean error vector (current settings, world frame, 20 seeds)

- Mean dx +1.92 cm, mean dy +1.58 cm; mean length 2.48 cm; median length 2.61 cm.
- Resultant fraction 0.946: the error direction is almost the same for all 20 seeds. This is a consistent bias, not scatter that averages out.

## 6. What this says

- Not the cross terms: switching alpha2 and alpha4 off gives 2.21 cm, and the old values give 2.34 cm. The cross-term fix is not the cause, and it is not what made the error worse.
- Not the start offset: starting exactly on the true pose still gives 2.48 cm.
- Not the odometry noise: with no odometry error the median is 2.25 cm. The error stays near 2.2 to 2.5 cm in every variant, so it comes from the scan and estimate stage, not the motion noise.
- The bias is mostly across the heading (median -2.5 cm across, -0.4 cm along) and is the same direction for every seed.
- It does not grow with distance. The error is largest at metre 1 (3.8 cm), then sits at 1.3 to 2.0 cm from metre 3 on. The reported spread stays at 2.7 to 4.0 cm, so the error stays inside it.
- Cause not isolated. Ruled out, each alone: cross terms, start offset, odometry noise. Not tested (leading candidates for the scan stage, to be checked in code without changing it): (a) a constant offset between the lidar origin the synthetic scan uses and the pose origin the likelihood assumes (lidar mount vs base origin); (b) the likelihood field's cell size and the 2 mm ray-march step; (c) the weighted mean of a broad posterior sitting between modes, where the best single particle may differ. A check that would settle it: score the particle cloud at the true pose against the estimate, and compare predicted ranges at the true pose with those at the estimate. A run with both the start offset and odometry noise removed was not done.

## 7. Not done and needs David

- Physics checks (staging drives none, realistic, harsh; manual baseline with cmp; picture) are still not run. The VM has neck jobs 20966 and 44329 running or waiting, so the driver stays skipped under the VM rule.
- The 2.6 cm cause is not isolated and nothing was fixed. Any fix to the filter or its config needs your decision.
- Stale entry: suggested restart of 20966 with the current wrapper (section 1). I did not touch 20966 or its .wait file.
- Not pushed. navigation-localizer stays local. docs/progress.md was not updated, because you asked for only the script and the report to be committed.
