# Navigation stage 4: the particle filter (tracking from a known start, logged only)

Written for: David (design owner), for the review of stage 4 and the decisions NAV-3 and NAV-4.
Branch navigation-localizer, worktree /home/vboxuser/projects/openarm-tracer-sim-navigation. Not pushed.

## Status

- Built: the filter (src/localizer.py), its config (LOCALIZER_SPECS), the oracle helpers, the four-doors guard registration, the logging and summary code for the staging drives, and the picture script.
- Quick tests A1 to A4 and the loose-furniture share B: run, 5 of 5 checks pass (synthetic scans, no stepping; B uses kinematics only).
- NOT RUN (physics checks, pending): staging drives C (none, realistic, harsh), the manual baseline D, and the picture for the realistic drive. The reason is in "Not done" below.

## What the filter does (summary)

- Starts from a KNOWN pose given through the oracle (a stage 4 stand-in; stage 5 self-orientation replaces it). 500 particles, start spread 0.05 m in x and y and 2 degrees in heading.
- Motion: AMCL's odometry motion model (split the motion into rotation, translation and rotation; each part gets its own noise), with alphas derived in code from the realistic odometry targets at the update spacing (believed error = 2 times the injected error, see the alphas below).
- Update only when the robot has moved 0.05 m or turned 3 degrees since the last update AND a new scan has arrived. Never while standing still.
- Correction: 60 of the 360 beams (every 6th), RANGE beams only; each endpoint is read in the distance grid of the localization map (Gaussian hit sd 0.04 m); the beam scores are combined as described below.
- Resampling: systematic, only when the effective particle count falls below half the particle count.
- Output (logged only, not written to the world model, nothing drives on it): the weighted mean pose (circular mean for heading), the weighted covariance, the position spread (square root of the larger eigenvalue of the xy covariance) and the heading spread.
- No-peeking: the filter reads only the lidar's measured ranges and beam states and the lidar mount and beam angles (sensor settings), the odometry's reported motion and odometry pose, and the localization map. The four-doors guard (experiments/four_doors_guard_test.py) lists src/localizer.py as robot code with no simulator reads: 0 reads, PASS.

## Quick tests (experiments/localizer_test.py)

Run: data/logs/localizer/localizer_test_20261208_1852.log (JSON: localizer_test_20261208_1852.json). Map: 1256 x 1256 cells at 1 cm. The synthetic scans are ray-marched through the localization map by the stage 2 function predict_ranges (2 mm steps on the occupancy grid), without any physics steps. The A2 path: from the start mask, seeded, start pose (2.535, 2.695) m heading 49.4 degrees; the planned path is 1.0 m forward, 90 degrees left, 1.0 m forward (681 ticks at 0.02 s); scans every 15 ticks; odometry at the realistic level; fixed seeds (odometry 101, filter 202).

| Check | What it tests | Result | Limit | Verdict |
|---|---|---|---|---|
| A1 | standing still, 50 scans, no motion | position error 0.277 cm, heading error 0.015 deg, updates 0 | 1 cm, 0.5 deg, 0 updates | PASS |
| A2 | start 5 cm and 2 deg off, drive 2.000 m with realistic odometry error | last update (tick 675; 46 updates, 6 resamples): position error 1.85 cm, heading error 0.09 deg | 2 cm, 1 deg | PASS (margin 0.15 cm on position) |
| A3 | replay with the same seeds | 46 updates, estimates bit-identical | identical | PASS |
| A4 | timing per update, 500 particles, 60 beams, 200 updates | average 6.28 ms, worst 29.72 ms | reported; passes if all 200 updates run | PASS (reported; the worst case was not analysed) |

## B: loose-furniture share at 50 start-mask poses

Setup: 50 poses drawn from the start mask (seed 303), random headings, arms at home, the base placed by kinematics only (no stepping). Noise-free lidar scans. ORACLE labels: which geoms belong to loose furniture (the bodies the map leaves out). The share is taken over the filter's 60 beams of each scan, counting RANGE beams only.

- Average share: 2.51 percent.
- Worst pose: 7.69 percent.
- Poses above 20 percent: 0 of 50 (0.0 percent).
- Usable beams: 2559 of 3000 (about 51 of 60 per pose; the remaining 441 were not RANGE: self-blocked, too close or no return; not broken down).
- Pose shares: 0.0 to 7.69 percent in steps of 1.92 percent (one beam of about 52).

## Alphas and their derivation (computed in code, src/localizer.py believed_alphas)

Inputs (realistic targets, src/robot_specs.py): sigma_d = 0.03 / sqrt(3) = 0.017321 m per square root of metre; sigma_t = 1.8 degrees in radians / sqrt(pi/2) = 0.025066 rad per square root of radian. Update spacing: d_u = 0.05 m; t_u = 3 degrees = 0.052360 rad. Believed error factor = 2.

- Believed distance sd per update = 2 x sigma_d x sqrt(d_u) = 0.0077460 m. alpha3 = (0.0077460 / 0.05)^2 = 0.024000.
- Believed turn sd per update = 2 x sigma_t x sqrt(t_u) = 0.0114715 rad. alpha1 = (0.0114715 / 0.052360)^2 = 0.048000.
- Cross term, turning adds position spread: a 90 degree turn in place must add 1 cm, so alpha4 = (0.01 / (pi/2))^2 = 4.0528e-5 (PROVISIONAL).
- Cross term, driving adds heading spread: a 1 m drive must add 0.5 degrees, so alpha2 = (0.5 deg in rad)^2 / 2 = 3.8077e-5 (PROVISIONAL).

Checks of the derivation (sums over the update spacing, by the model's own rule):
- A 3 m straight drive (60 updates) gives believed distance sd 0.06 m = 2 x the injected 0.03 m.
- A 90 degree turn in place (30 updates of 3 degrees) gives believed heading sd 3.6 degrees = 2 x the injected 1.8 degrees.
- A 90 degree turn in place adds 1.0 cm of believed position spread (alpha4).
- A 1 m drive adds 0.5 degrees of believed heading spread (alpha2).

## How the beam scores are combined

For each usable beam i of a particle (its endpoint read in the distance grid at distance d_i; beyond the map the distance is 2.0 m):

pz_i = 0.9 x exp(-d_i^2 / (2 x 0.04^2)) + 0.1 / 12.0 m

(0.9 = hit weight, 0.04 m = hit sd, 0.1 = baseline floor weight, 12.0 m = lidar maximum range; the floor term is 0.0083 per beam.)

The particle's score is the sum over its beams of pz_i cubed (AMCL's sum-of-cubes heuristic), and the particle's weight is multiplied by that score, then all weights are normalised.

Why the baseline floor (NAV-3, David's decision of 2026-12-08): a beam whose endpoint is in an unexplained place (loose furniture the map leaves out, a moved object, a person) still scores a small amount, so it cannot wipe out the true particles. The worst-10-percent fallback (AMCL's recovery step) is held in reserve and is NOT built.

## Physics checks: not run

- C, staging drives (none, realistic, harsh): not run. The driver (experiments/localizer_staging_runs.sh, tmux localizer_c) waits up to 30 minutes for any other simulation before each level, then skips it. The neck simulation of the camera-head worktree was running or queued from 18:55 onward (its run_capped job waited for memory, pid 20966, and a new neck session started at 20:13). "none" was skipped at 19:25 and "realistic" at 19:55. "harsh" was still waiting when the driver was stopped at about 20:14 on David's instruction. Nothing was stepped for C. The code is committed (5eff7a2) but has not produced a log.
- D, manual baseline byte-identical check (experiments/cc_bench_scenarios.sh manual; cc_bench_compare.py; cmp against the CURRENT reference manual_reference_20261126_4d80d52.csv): not run.
- Picture for the realistic drive (experiments/localizer_path_picture.py, committed e750ce8): not made. It needs the realistic run's folder.

## Notes and deviations

- The synthetic scans use the stage 2 ray march (predict_ranges, 2 mm steps) instead of sphere tracing; the earlier plan named sphere tracing. The reason: the function exists, is the one the stage 2 test uses, and is exact on the occupancy grid. A change of method, not of the design.
- The A and B runs were made before the covariance field was added to the update record (commit af3eb69). That change adds fields only (cov_xx, cov_xy, cov_yy); it does not change any estimate. The tests were not re-run afterwards, and no simulation was started after it.
- B and the test setup use kinematics only (lt.place runs mj_forward; no mj_step). A used the model compile and the map build only. Neither stepped the physics.
- The A2 margin is small (1.85 cm against 2 cm). It is one seed; the result is reported, not tuned.
- Stage 3 open items carried over: test 7 (manual baseline) not run; the sigma_t derivation uses pi/2 (90 degrees), to confirm with David.

## Commits (navigation-localizer, local only, not pushed)

- a1b8927 LOCALIZER_SPECS and rows NAV-3, NAV-4
- a5f7f64 src/localizer.py
- d8b4aea oracle helper loose_furniture_geom_mask
- 496384f four-doors guard registration
- 0f359ac experiments/localizer_test.py (A1 to A4, B)
- af3eb69 covariance in the update record
- 5eff7a2 test C code: src/localizer_log.py, experiments/localizer_staging_run.py, experiments/localizer_staging_runs.sh
- 60279fb progress entry (stage 4 plan)
- e750ce8 picture script (not run)
- the records commit that follows this report (design plan 13.1, NAV-4 note, progress, this report)

## Not done

- C: the three staging drives (none, realistic, harsh). None and realistic skipped on the 30-minute rule; harsh stopped while waiting.
- D: the manual baseline byte-identical check.
- The picture for the realistic drive.
- Carried over from stage 3: test 7 (manual baseline, same as D); sigma_t derivation to confirm with David.
- Push: not pushed (David decides).
