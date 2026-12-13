# Base clearance diagnosis: the nine DRIVE stops of the Shabbat 30-layout rerun

Date: 2026-12-13, 06:12 UTC. Branch base-clearance-diagnosis (from main). Read-only item: no change in src/ or config.
Source run: 9ac34ab (frozen copy ~/runs/layouts30_shabbat/code), records in ~/runs/layouts30_shabbat/layout_NN/ (not in the repo).
Scripts: experiments/base_clearance_from_logs.py (log part, no simulator), experiments/base_clearance_diagnosis.py (replay part).
Data: data/base_clearance/from_logs.json (git-ignored).

## Status: the geometry part is NOT done yet

The replay that names the closest geom pair per tick is queued (tmux session dec13_bc3, data/logs/base_clearance_queue_logs.txt) and has not been admitted. The shared VM held its 8 GB budget with other workers' jobs from 04:36 to past 06:10, and my layout 0 job waited with no slot. Its first two attempts failed for script reasons, both fixed and committed (see "Replay fixes"). The closest-object, geom-pair and per-tick columns below are marked PENDING. The log columns and the code reading are complete.

## Correction to the rerun report

The rerun report (20261212_0040) says eight of nine PLAN_FAILED stop in DRIVE. The run's own logs show all nine stop in DRIVE on the base clearance: the message "DRIVE: clearance too small (base X mm, arms Y mm; minimums 50 / 30 mm)" appears in run_episode_main_*.log for layouts 0, 1, 3, 4, 5, 7, 11, 16 and 19. The base values are 39.5 to 49.8 mm, as the report says. Layouts 9 and 14 are TIMEOUT (a placement miss), not in this item.

## Table: one row per failure

Columns from the run's logs: run DRIVE minimum (the run's own value, from the watch, which uses the localizer's estimated pose), the route position and base speed at the failure tick. PENDING columns come from the replay.

| layout | run DRIVE min base (mm) | closest object, geom pair | clearance at true min (mm) | route: m along from DRIVE start (straight leg) | route: m left to approach spot | lateral (mm) | base speed at fail (m/s, log finite difference) | planner knows that object? | path-in check knows it? |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 49.8 | PENDING | PENDING | 1.83 | 1.16 | -1.2 | 0.33 | PENDING (see code section) | PENDING |
| 1 | 49.4 | PENDING | PENDING | 1.29 | 1.42 | -1.3 | 0.28 | PENDING | PENDING |
| 3 | 49.5 | PENDING | PENDING | 1.28 | 3.65 | +1.5 | 0.35 | PENDING | PENDING |
| 4 | 43.5 | PENDING | PENDING | 1.27 | 3.61 | -4.1 | 0.30 | PENDING | PENDING |
| 5 | 43.7 | PENDING | PENDING | 1.28 | 3.54 | +0.6 | 0.33 | PENDING | PENDING |
| 7 | 39.5 | PENDING | PENDING | 1.29 | 3.88 | -4.0 | 0.29 | PENDING | PENDING |
| 11 | 46.5 | PENDING | PENDING | 1.27 | 1.21 | -2.7 | 0.32 | PENDING | PENDING |
| 16 | 44.3 | PENDING | PENDING | 2.69 | 1.68 | +0.6 | 0.32 | PENDING | PENDING |
| 19 | 41.9 | PENDING | PENDING | 1.28 | 1.35 | -1.4 | 0.29 | PENDING | PENDING |

Reading the log columns:

- The straight leg starts after an in-place turn of 47 to 79 degrees (first_turn_deg in the run). "m along" is measured from the DRIVE start point, along the straight line to the approach spot.
- Seven of nine failures stop at 1.27 to 1.29 m along. This suggests one fixed place on the route, probably one obstacle. The replay should confirm which.
- The commanded linear speed is 0.30 m/s in every case (drive_max_lin_vel). The log finite differences read 0.28 to 0.35 m/s; the spread is from the log's sampling, so the commanded value is the better speed figure.
- Layouts 0 and 16 stop at a different place (1.83 m and 2.69 m).

## Code: who sets and who knows each object

What the limit is and what it reads (src/staging_source.py, frozen 9ac34ab):

- correction_arms_min_base_clearance = 0.050 m (src/task_config.py:366, row M109, PENDING David). Read only at staging_source.py:986, in the phases ARMS, START, DRIVE and CREEP_IN, every watch_every_ticks = 5 control ticks.
- The base clearance is the smallest distance from any of the seven base_link geoms (base_names, line 516) to any "world" geom. World geoms are the non-robot collision geoms except free bodies that are not loose furniture (lines 536-541). So task_beaker is NOT in the base clearance, and task_hotplate, bench, back_counter, fume_hood, safety_station, storage_cabinet, the walls and the loose furniture (rolling_cart, lab_stool, and others) are.
- In localizer mode the watch uses the world model's base pose. START and DRIVE exist only in localizer mode, so the run's clearance came from the localizer's estimate, not the simulator's true pose. The run's DRIVE minimum (49.79 mm, layout 0) is therefore an estimated-pose value.
- SEARCH_CFG["min_clearance"] = 0.05 (src/task_config.py:288, row M107): read only by experiments/beaker_hotplate_staging_search.py (the old offline search). The live search (src/stance_select.py) does not read it.

Route planner (src/nav_footprint.py, obstacles_from_model, line 55):

- Its obstacle list is every static collidable geom except the robot, task_beaker and task_hotplate. So the planner knows the bench, the walls, the other furniture and the loose furniture (as their model poses), and does NOT know the hotplate or the beaker.
- It is used in DRIVE only when NAV_CFG["follow"] is True (staging_source.py:475 and 703). The rerun ran with follow = False (task_config.py:613), so in these runs the planner was not in the drive loop at all. DRIVE was the scripted go-to-pose controller.

Path-in check (src/stance_select.py:48 path_in_clear_at, src/bench_stance.py:116 creep_blocked):

- It uses the furniture map's BASE layer only: geoms whose height range overlaps 0 to 0.43 m (FURNITURE_CFG base_band, task_config.py:236). The bench top, the hotplate and any object above 0.43 m are in the arm layer and are NOT in the base layer. It excludes task_beaker.
- It sweeps only the creep-in path (staging_approach_back_m = 0.2063 m, behind the stance). It does not check the DRIVE leg from the spawn to the approach spot.

So for the table: the path-in check can only know a floor-level object (a leg, a wall, a low piece of furniture) on the creep-in leg. It cannot know a hotplate, the bench top, or a high object, and it never checks the DRIVE leg.

## Inputs for a speed-dependent limit

Values and sources. Each is a fact from the code or the logs unless marked.

| input | value | source | status |
|---|---|---|---|
| Localizer position error, realistic odometry | median 2.6 cm, worst 3.9 cm over a 2 m drive (synthetic scans) | docs/reports/20261208_2108_localizer_position_error_diagnosis.md | stage-4 synthetic test, not the Shabbat layouts |
| Localizer handover error in the 9 runs (estimate minus log pose) | 0.0 mm and 0.03 to 0.13 deg | from_logs.json, computed from episode_log.csv vs the handover event | suspicious: the log pose may be the estimate itself; the replay's true pose will say (PENDING) |
| Remembered-start error at the start of the localizer procedure | 10 cm and 5 deg (1 sigma) | NAV_CFG remembered_test_error_xy_m / _deg (task_config.py:611-612) | TESTS ONLY per the config comment; the rerun used it |
| Odometry bias, realistic | distance reads 0.5 % long, turn reads 1 % large | robot_specs ODOMETRY_SPECS (row M329) | config |
| Drive speed | 0.30 m/s, ramp 0.1 m/s^2 up | drive_max_lin_vel, drive_lin_accel (task_config.py:345-346) | row M109 PENDING |
| Braking, drive ramp | 0.15 m/s^2 | drive_lin_decel (task_config.py:347) | row M109 PENDING |
| Braking, hold stop | 1.875 m/s^2 | base_stop_lin_decel (control_loop.py:169) | row M121 PENDING |
| Stopping distance at 0.30 m/s | 0.30 m with the drive ramp; 0.024 m with the hold stop | v^2 / (2 a), computed | which one applies after a stage failure is NOT established (the source stops commanding; the loop's stop ramp is the hold path). Needs a check |
| Control tick | 150 Hz (6.7 ms); a source's command period is one tick at least | control_loop.py docstring, source_hz | config |
| Clearance sampling period | every 5 ticks = 33 ms; at 0.30 m/s the base moves 10 mm between samples | watch_every_ticks = 5 (task_config.py:370); creep_in_trace_mm = 10 | the watch can miss a dip of up to 10 mm, so the run's minimum is an upper bound of the true minimum |
| Stopping error used as a margin | 0.010 m (path-in widening); 0.010 m arm-vs-world margin | path_in_margin_m (task_config.py:644, decided M370); MARGINS arm_world_m (safety_filter/config.py:35, PROVISIONAL M288) | task_config.py:222 says the 1 cm is a stand-in for the base's stopping error; the real value is a hardware question |

A speed-dependent limit would be: required clearance(v) = localizer allowance + stopping distance(v) + sampling miss(v) + margin. The inputs exist; the choices (which deceleration, which allowance, what margin) are David's.

## Needs a decision (options, nothing chosen)

1. Keep the 50 mm fixed line and make the stance search check the DRIVE leg as well (the path-in check checks only the creep-in leg, and only the base band). Effect: fewer stances, none stopped in DRIVE.
2. Replace the fixed 50 mm with a speed-dependent limit as in the list above. Choices: which deceleration (0.15 or 1.875 m/s^2, or a measured value), which localizer allowance (2.6 cm median from the stage-4 test, or a worst case), and whether the sampling miss counts.
3. Make the watch use the true pose in the simulator, not the localizer estimate, for the check (the stop is then the true clearance). Or keep the estimate and say so in the limit.
4. Slow the drive near obstacles (the planner's cost-scaling is off in these runs because follow = False). Choice: whether DRIVE uses the planner (follow True) in the next run.
5. Lower the minimum to the home-pose value (20 mm, M381) for the base as well. Not recommended by the data here; listed for completeness.

## Replay fixes (committed, to explain the queue's history)

- 765fc42: script written.
- e443678: log part (experiments/base_clearance_from_logs.py).
- 52a7ce7: the frozen code defaults to the localizer base pose and refuses a replay with no localizer registered (NAV-12). The replay now pins the stand-in (sim truth) and records that in the output.
- 7ba98a2: the replay's settle check is exact array equality and fails by tiny amounts (qpos 2.7e-6, qvel 1e-4). The replay now runs with verify off and compares its poses with the run's logged poses per tick (replay_vs_log in the output). Whether that log pose is truth or estimate is answered by this comparison.

## Process notes

- A pkill -f by pattern at about 04:37 (to clear my own waiting job) exited with status 144 and printed no kill. It may have matched another worker's process with the same script and layout argument. The check straight after showed no other matching process. Nothing of another worker was seen to die from it, but this cannot be proven from the logs. I did not use pattern kills after that, and I stopped my own jobs only by PID or by my tmux session name.
- My first run's waiter was stopped by PID (337966) and the queue was restarted in tmux (dec13_bc, then dec13_bc2, dec13_bc3). Each restart's queue log is kept in data/logs/base_clearance_queue_*.txt.
- A stale log from the first attempt is data/logs/base_clearance_layout00_20261213_043056.log (killed while waiting).

## Next step (when a slot is admitted)

Run the replay for the nine layouts (queue dec13_bc3). Then fill the PENDING columns from data/base_clearance/layout_NN.json and layout_NN_ticks.csv, check replay_vs_log, and check which pose the run's log holds (the handover error will tell). Then commit this report again with the results.
