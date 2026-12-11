# Navigation no-peeking, Job 2 (plan steps 2a to 2d): final report

Date: 2026-12-11, 21:00. Branch nav-nopeeking (worktree openarm-tracer-sim-nav-nopeeking). Not pushed.

Plan: docs/reports/20261211_1304_navigation_nopeeking_plan.md (decisions N1 to N8, its section 6). Decision row: NAV-13. Follower fix row: NAV-17 (added in this pass; NAV-14 to NAV-16 are taken by Job 11 on nav-nopeeking-35; a plain bug fix, no David decision).

This pass changed documentation only. No file under src/ or experiments/ changed, no simulation ran, nothing was committed or pushed. The numbers below are the run manager's measurements, as given.

## 1. Summary

- Job 2 is done on the branch: 2a (guard and reports), 2b (N1, the simulated base moves on its true heading), 2c (N4 check, IDENTICAL), 2d (plain bug fix: the follower stops at route corners).
- Open for David: pipeline seed 3 under N1 (TIMEOUT) and the planner choices on the spawn route (section 4).
- Jobs for steps 3 to 5 (Job 11) are not started.

## 2. Steps

**2a, guard and reports (no behaviour change). Commits a88d94a, 3deba82.**
- `four_doors_guard_test` also lists the calls of the stand-in helpers (`base_yaw`, `robot_base_pose`, `make_sim_world_model`, `SimGroundTruthSource`), one label per site.
- Stale stand-in comments are fixed.
- The staging report gains ORACLE true values beside the believed ones (arrival, handoff, minimum bench clearance). Their keys end in `_ORACLE_true`.
- Check: the manual scenario on main (a727f31) and on nav (931e3e2) is byte-identical.

**2b, N1: the simulated base moves along its true heading (NAV-13). Commit c6cd3de.**
- `base_control.simulated_drive_velocity` projects the robot's body twist with the true heading, on the simulator side. The robot still only chooses the twist. The guard lists the call.
- Normal-run numbers change (section 3, table 1). NAV-12's parking numbers are superseded, as the plan said they would be.

**2c, N4 check: stance search with the remembered and the true start. Commits 931e3e2, ca49066.**
- `experiments/stance_start_independence_check.py` runs the stance search on the moved layout twice: with the remembered start (localizer) and with the true start (`sim_truth_stand_in`).
- Result: IDENTICAL. Both runs choose the same stance, with the same draws and the same checks. Output: `data/logs/job2_out/start_independence2/compare.json`.
- N4 (a) stands: the search stays before the staging turn. This also checks the plan's D6 claim, which before was from reading the code only.

**2d, route follower stops at each corner (NAV-17). Commit 7d18604.**
- Bug: `src/nav_follower.py` turned in place only when the base was already at rest. A moving base cut each stop-and-turn corner of the polyline route, went more than 5 cm off the route, braked, replanned, and failed after 3 replans.
- Fix: a corner stays pending until the base is at rest within 2 cm of it. Then the existing in-place turn runs. Speed is capped by the existing braking rule. No new setting or constant. Smooth spline routes are unchanged.
- It is a plain bug fix. It implements the stop-and-turn corners the navigation design already specifies. No design value changed.
- New pure test: `experiments/nav_follower_corner_test.py` (added to `run_tests.sh` after `nav_follow_test`).

## 3. Results

**Table 1. Pipeline seeds 1 to 3 (parking error in cm, place error in mm).**

| Run | Parking error, seeds 1 / 2 / 3 | Place error, seeds 1 / 2 / 3 | Result |
|---|---|---|---|
| NAV-12, Dec 10, no neck (old) | 0.59 / 0.55 / 0.98 | 10.0 / 5.9 / 5.8 | SUCCESS, all 3 |
| main, with neck | 0.58 / 0.55 / 1.19 | 2.2 / 7.0 / 7.0 | SUCCESS, all 3 (seed 3 handoff at 92.9 s) |
| nav, after N1 (2b) | 0.60 / 0.57 / 1.95 | 3.7 / 7.1 / - | Seed 3 TIMEOUT |

**Table 2. Follower tests (2d), before and after commit 7d18604.**

| Test | Before | After |
|---|---|---|
| `nav_follower_corner_test` (pure, 7 checks) | 1 of 7 | 7 of 7 |
| `nav_follow_test` (kinematic, 10 checks) | 10 of 10 | 10 of 10 |
| `nav_core_test` (planner, 27 checks) | 27 of 27 | 27 of 27 |
| `nav_pipeline_follow_test` (14 checks) | 5 of 14 | 14 of 14 (peak RSS 3.5 GB) |
| `nav_follow_sim_test` (5 checks) | not given | 5 of 5 (peak RSS 4.4 GB) |

## 4. Needs David's decision

**4.1 Pipeline seed 3 under N1 (2b).**
- On main, the believed drive-end error was 12.0 mm, so the re-approach spin fired. On nav it was 9.0 mm, inside the 10 mm tolerance, so no spin.
- On nav the true error grew from 9.4 mm to 19.5 mm during CREEP_IN. The localizer did not see the growth.
- The pick then sat on a safety-filter hold on `bench_top|left_link5_2`, and the run timed out.
- The run manager's diagnosis: a marginal case that N1 tipped, not an N1 bug.
- Two findings for David:
  - (a) The re-approach spin near the tolerance edge. Is a spin at 12.0 mm the right response when the same case at 9.0 mm passes?
  - (b) The localizer's error growth during CREEP_IN (9.4 to 19.5 mm, unseen).
- The manual baseline byte check covers 2b: nav 931e3e2 contains c6cd3de, and the manual scenario is byte-identical to main a727f31.

**4.2 Planner choices on the spawn route (2d).** The full options are in `docs/reports/20261211_1948_nav_route_spawn_2d.md`, section 6. With the fix, the scene tests pass (14 of 14 and 5 of 5). The planner is unchanged, so the choices are still open:
- The spline is rejected at every lead-in length, because the A* path arrives at the lead-in start about 73 degrees off the stance heading.
- The A* choice at the spawn is a tie. A 10 micrometre change of the start moves the first leg from -45 to -18 degrees.
- Options listed in the 2d report: (1) tie-break toward the current heading; (2) arrive aligned at the lead-in; (3) raise `kappa_max`; (4) change when a lead-in falls back; (5) a lead-out arc at the spawn; (6) fewer corners in the fallback; (7) a looser deviation limit or more replans (not recommended); (8) an earlier braking margin. The 2d report suggests options 2 and 1 first.

**4.3 Items the plan report lists as open.**
- Not started (Job 11): N2 (planner map and lidar near-field stop), N3 (tilt sensor for the lean check), N7 (follower on the estimate, D5), N8 (localizer test versions).
- Recorded only: N5 (viewer shows the estimate), N6 (safety margins widened by the pose uncertainty).
- Done in this job: T4 and T5 (2a), D1 (2b), D6 (2c).

**4.4 Records to fix (not done in this pass).**
- `experiments/nav_follower_corner_test.py` line 1 still has the withdrawn "generated by Claude" label line (rule withdrawn, M243). Experiments are out of scope for this pass, so it is not removed here.
- `experiments/run_tests.sh` line 1 has the same label line on main, from before this job.
- Commits 3deba82 and c6cd3de start with `WIP:`, but their work is complete. Rewording them needs a history rewrite, so it is not done.
- The 2d report (`docs/reports/20261211_1948_nav_route_spawn_2d.md`) still says "NOT committed". The fix is committed as 7d18604. It cites the design doc's stop-and-turn text at line 91; the text is at line 90. Its "N7" is the design doc's own N7 verification, not the plan's N7.

## 5. Commits on nav-nopeeking (not pushed)

| Commit | Step | What |
|---|---|---|
| 29c60a7 | plan | Plan report; NAV-13 row |
| a88d94a | 2a | Guard lists the stand-in calls |
| 3deba82 | 2a | Stale comments; ORACLE report keys (WIP prefix) |
| c6cd3de | 2b | N1 (WIP prefix) |
| 931e3e2 | 2c | Stance start independence script |
| ca49066 | 2c | Script fix: search time outside the compared record |
| 7d18604 | 2d | Corner stop; pure test; run_tests.sh entry; 2d report |

Not pushed (the Shabbat run does not push; David reviews first). Section 4.1 is a finding for David, not a missing check.
