# Timing breakdown of the stance search, and why trial runs fail (task 4d5f, timing task, read-only)

Date 2026-12-03 (runs 13:12 to 14:23). Read-only: no change to src/, experiments/ or config. Scratch tools (not in the repo): /home/vboxuser/scratch/4d5f/timing/ (timing_run.py, analyse.py). Nothing pushed.

Runs (one MuJoCo process at a time; each under experiments/run_capped.sh, 7.5 GB cap; tmux t4d5f7_chain2):
- PLAN4, seed 811929025 (the pipeline seed): data/logs/t4d5f7_t2_plan4_20261203_1312.log, timing data scratch/4d5f/timing/timing2_plan4_seed811929025_20261203_134541.json, sampler record data/logs/sampler_records/sampler_timing_run_811929025_20261203_134539_382810.json (the run's own record; 12 full-check passes, 10 trial passes). Total 1968.2 s, exit 0.
- Default layout (clock seed, PLAN4 with the clock seed): **seed 3007079506**; log data/logs/t4d5f7_t2_default_20261203_1312.log; timing data scratch/4d5f/timing/timing2_default_clock_20261203_142251.json; record data/logs/sampler_records/sampler_timing_run_3007079506_20261203_142250_335325.json. Total 2228.9 s, exit 0.

The first PLAN4 timing JSON (timing_plan4_seed811929025_20261203_131138.json) is invalid: its failure-logging re-runs were counted twice. Not used.

Method: timing wrappers around the stages (gate, full-check groups, IK warm and random batches, admissibility, occlusion render, trial dry run and its moves). Failing candidates re-run each check group alone (full_check.py _log_computed, STANCE_LOG_CFG independent_checks True); those re-runs are timed separately (rerun_*). The production pipeline has this on, so the re-run time is a real cost of the normal search.

## 1. Stage times (Part 1)

Shares are of the whole search. "Candidates" is how many candidates reached the stage.

| Stage | PLAN4 811929025: total s | candidates | mean s per candidate | share | Default 3007079506: total s | candidates | mean s | share |
|---|---|---|---|---|---|---|---|---|
| gate: path-in | 9.3 | 54 | 0.17 | 0.5 % | 8.4 | 52 | 0.16 | 0.4 % |
| gate: body | 1.1 | 53 | 0.02 | 0.1 % | 1.0 | 51 | 0.02 | 0.0 % |
| full: home clearance | 3.1 | 50 | 0.06 | 0.2 % | 3.5 | 50 | 0.07 | 0.2 % |
| full: placed-beaker | 0.3 | 50 | 0.01 | 0.0 % | 0.3 | 50 | 0.01 | 0.0 % |
| full: body | 5.1 | 35 | 0.14 | 0.3 % | 6.5 | 41 | 0.16 | 0.3 % |
| full: IK on grasp path (outside the place window) | 121.8 | 33 | 3.69 | 6.2 % | 157.7 | 39 | 4.04 | 7.1 % |
| full: place window (hand turns, includes its IK) | 570.9 | 22 | 25.95 | 29.0 % | 729.1 | 28 | 26.04 | 32.7 % |
| full: view margin | 0.0 | 15 | 0.00 | 0.0 % | 0.0 | 18 | 0.00 | 0.0 % |
| full: occlusion (includes rendering) | 8.6 | 14 | 0.61 | 0.4 % | 9.7 | 16 | 0.60 | 0.4 % |
| **full check, first pass (all groups)** | **710.1** | 50 | 14.20 | 36.1 % | **907.3** | 50 | 18.15 | 40.7 % |
| **failure re-runs of each group (rerun_*)** | **1043.8** | 38 failing | 27.5 per failing | 53.0 % | **1075.1** | 37 failing | 29.1 per failing | 48.2 % |
| **trial dry run** | **194.2** | 12 runs | 16.2 | 9.9 % | **228.3** | 13 runs | 17.6 | 10.2 % |
| other (draws, scoring, record writing) | 9.7 | | | 0.5 % | 8.8 | | | 0.4 % |
| **search total** | **1968.2** | | | | **2228.9** | | | |

Inside the first pass, nested timers (they overlap the stages above, so they are not added): IK warm-start batches 280.2 s (PLAN4) / 351.3 s (default); random-restart batches 263.5 s / 338.9 s; collision tests (admissibility) 139.8 s / 184.5 s; occlusion rendering 8.5 s / 9.6 s.

Per candidate (all 50): the full check including re-runs is 35.1 s (PLAN4) and 39.6 s (default). Trial moves, mean per move: PLAN4 pick OVER 2.46 s (11 of 12 ok), pick DOWN 2.70 (11/11), pick IN 3.00 (10/11), pick UP 2.64 (10/10), place OVER 2.44 (10/10), place DOWN 2.43 (10/10), place BACK 2.66 (10/10). Default: pick OVER 2.62 (12/13), pick DOWN 2.80 (12/12), pick IN 2.94 (12/12), pick UP 2.66 (12/12), place OVER 2.44 (12/12), place DOWN 2.56 (12/12), place BACK 2.75 (12/12).

Note: scratch analyse.py leaves the re-runs out of "other" and so shows 53 % "other" (PLAN4) and 49 % (default). That is a bug in the scratch script; the figures in this table are the corrected ones.

## 2. Check order, cost and rejections (Part 2)

Order in code (full_check.py FullCheck.check; GROUPS = ("clearance", "body", "ik", "place", "view", "occlusion")): home clearance and placed-beaker, body, IK on the pick points (_solve_stance), place window (_place_window), view margin, occlusion. The first failing group stops the check.

Rejections by first failing group:

| Group | PLAN4 (38 rejected) | Default (37 rejected) |
|---|---|---|
| home clearance | 13 | 9 |
| placed-beaker clearance | 2 | 0 |
| body | 2 | 2 |
| IK (pick, task 1) | 11 | 11 |
| place window (task 3) | 7 | 10 |
| view margin | 1 | 3 |
| occlusion | 2 | 2 |
| passed the full check | 12 | 13 |

Cheap checks after an expensive one: view (0.00 s) and occlusion (0.6 s) come after the place window (26 s mean). Every candidate the place window rejects pays 26 s before anything else is checked. The candidates that reach view and occlusion and fail there number 3 (PLAN4) and 5 (default); each paid 26 s for nothing. See PROPOSAL A.

## 3. Points solved independently or chained (Part 3, from the code)

- Points chain only within one path name. full_check.py _solve_stance: the previous solution is used as the warm start only when points[i-1] has the same "path" as the point and that solution is not NaN. The first point of a path, and every point after a path change, starts from the zombie pose (_solve_pose_point: starts = [prev] if prev is not None else [zombie_q]).
- The joint-change limit between consecutive points is checked only for the same-path predecessor: full_check.py _admissible, ok &= max|Q - prev| <= cfg["ik_flip_rad"] (1.0 rad, FULLCHECK_CFG).
- Collision and clearance checks (clear.arm_distances, _admissible) run only at each solved point. Nothing checks the poses between points in the full check.
- The trial run (trajectory_dryrun.py _move, via arm.step in mink_arm.py) follows each move with the mink tracker. That tracker's limits include joint limits (with a 10° margin, MINK_CFG joint_margin_rad), the joint speed limit and collision avoidance (mink_arm.py _collision_limits, lines 96-97). So collisions are avoided during trial motion, but no check rejects a candidate for a collision between points. A trial stop is judged only by the stop rules (blend, arrival bound, stall).

## 4. Trial-run failures (Part 4)

All three stalls are the same kind. In the trial, the pad position is computed from the commanded joints (no physics), so a stall is the tracker stopping: joint speed is exactly zero from about 3 s, with the hand still short of the waypoint. Checked against the model's joint ranges (models/robot/combined_robot.xml) with the 10° margin:

| Draw / candidate | Run | Subtask | Stall | Joint at the stop | Physical? | Would a chained kinematic check catch it? |
|---|---|---|---|---|---|---|
| draw 7 (seed 811929025; theta -25°) | PLAN4 | pick OVER | 34.4 mm, bound 15 mm | joint 4 (elbow) at exactly 10° from its upper limit | No (no physics in the trial) | Yes, if the chained check tracks the path with the trial's tracker. A point-only IK check cannot see it: the full check found a waypoint solution within 15 mm (it passed), but the tracker from the zombie pose reaches the margin first. |
| draw 48 (seed 811929025; theta -45°) | PLAN4 | pick IN | 8.2 mm, bound 5 mm (max 49 mm off during the move) | joint 2 at exactly 10° from its upper limit (0.0 rad) | No | Same as draw 7. |
| draw 21 (default seed 3007079506; theta -25°) | default | pick OVER | 20.2 mm, bound 15 mm | joint 1 at 10° from its upper limit and joint 6 at 10° from its lower limit | No | Same as draw 7. |

Other trial failures: the earlier report docs/reports/20261202_1812_filter_trial_occlusion.md lists four under the old stop rules (pick OVER 3.1 and 8.8 mm, pick IN 3.6 and 8.2 mm). Their traces are not in this folder, so they were not re-checked.

Physical effects (sag, tracking lag, stall under load) do not enter the trial, so none of these three stalls is physical in the trial. Whether the real arm would stall the same way is not tested here.

## 5. PROPOSALS (not implemented; David decides)

- A. Reorder the full check: view and occlusion before the place window. Saves about 26 s for each candidate that fails them (PLAN4: 3 candidates, about 78 s; default: 5, about 130 s). Changes which group is reported as the first failure for those candidates. Pass/fail of the full check for candidates that reach the place window is unchanged.
- B. Failure logging: the re-runs cost 48 to 53 % of the search (about 1050 s). Options: keep the logs but drop the per-group re-runs (STANCE_LOG_CFG independent_checks False), or re-run only the group that failed. Logging-only change; the answer does not change.
- C. Chained kinematic check: run the trial's tracker from the zombie pose inside the full check, for the first point of each path (it would have caught the three stalls above). Cost: about the trial's cost per candidate that gets there (16 to 18 s), so it only pays off if it replaces the trial run or runs before the place window.

## 6. Not done

- No change to src/, experiments/ or config. Nothing pushed.
- The earlier four old-rule trial failures were not re-analysed.
- The real run's tracker was not compared with the trial's.
