# Base clearance diagnosis: the nine DRIVE stops of the Shabbat 30-layout rerun

Date: 2026-12-13. Started 06:12 UTC, complete 07:50 UTC. Branch base-clearance-diagnosis (from main). Read-only item: no change in src/ or config.
Source run: 9ac34ab (frozen copy ~/runs/layouts30_shabbat/code), records in ~/runs/layouts30_shabbat/layout_NN/ (not in the repo).
Scripts: experiments/base_clearance_from_logs.py (log part, no simulator), experiments/base_clearance_diagnosis.py (replay part).
Data: data/base_clearance/layout_NN.json and layout_NN_ticks.csv for layouts 0, 1, 3, 4, 5, 7, 11, 16, 19; data/base_clearance/from_logs.json (all git-ignored).

## Result in short

- All nine runs stop with PLAN_FAILED in DRIVE on the 50 mm base clearance. The replays of all nine ran to the end (exit 0).
- Closest object: lab_stool in 8 layouts and waste_bin in 1 (layout 16). The lab_stool contact is a base foot of the stool: stool_base_3 in seven layouts, stool_base_2 in layout 0.
- Seven layouts (1, 3, 4, 5, 7, 11, 19) stop on the same stool foot (stool_base_3), at 1.28 to 1.31 m along the straight leg. Layout 0 stops at 1.87 m on stool_base_2. Layout 16 stops at 2.70 m at the waste bin.
- Both objects are on the route planner's obstacle list and in the path-in check's base layer. The planner was not in the DRIVE loop (follow = False), and the path-in check does not sweep the DRIVE leg, so neither could act on these stops.
- Base speed at the stop: 0.298 to 0.300 m/s in all nine (the commanded 0.30 m/s).
- The minimum of the true clearance is at the last recorded tick in all nine: the base was still closing at 0.30 m/s when the recording ends. The values below are the clearance at the stop, not the minimum after it. In layouts 4 and 11 the true clearance at the stop is above 50 mm (55 and 61 mm): the run's stop came from its estimated pose.

## Table: one row per failure

Run DRIVE min: the run's own value (watch, estimated pose, sampled every 5 ticks). The other columns are from the replay at the tick of the minimum, which is the last recorded tick for all nine (true pose, every tick). "Along" is measured from the DRIVE start point along the straight line to the approach spot; the straight leg starts after the in-place turn (about 6 to 7 s into DRIVE).

| layout | run DRIVE min base (mm) | closest object (body) | closest geom pair (base / world), world contact point | true clearance at stop (mm) | route: m along (straight leg) | route: m left to approach spot | lateral (mm) | base speed (m/s) | planner knows the object? | path-in check knows it? |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 49.8 | lab_stool | base_link_geom / stool_base_2, (-0.265, 1.613, 0.051) | 49.8 | 1.867 | 1.127 | -2.0 | 0.299 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 1 | 49.4 | lab_stool | base_link_geom / stool_base_3, (0.002, 1.870, 0.050) | 43.4 | 1.306 | 1.394 | -3.6 | 0.299 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 3 | 49.5 | lab_stool | base_link_geom / stool_base_3, (0.012, 1.866, 0.050) | 44.5 | 1.295 | 3.636 | -3.5 | 0.298 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 4 | 43.5 | lab_stool | base_link_geom / stool_base_3, (0.008, 1.868, 0.050) | 55.2 | 1.288 | 3.596 | -4.1 | 0.300 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 5 | 43.7 | lab_stool | base_link_geom / stool_base_3, (0.008, 1.868, 0.050) | 37.2 | 1.305 | 3.515 | -2.6 | 0.299 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 7 | 39.5 | lab_stool | base_link_geom / stool_base_3, (0.009, 1.868, 0.050) | 29.8 | 1.310 | 3.863 | -4.2 | 0.298 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 11 | 46.5 | lab_stool | base_link_geom / stool_base_3, (0.009, 1.868, 0.050) | 60.6 | 1.280 | 1.203 | -1.5 | 0.299 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 16 | 44.3 | waste_bin | base_link_geom / bin_body, (-1.565, 1.319, 0.054) | 38.5 | 2.698 | 1.676 | +7.4 | 0.299 | yes (on list) | yes, base layer; DRIVE leg not swept |
| 19 | 41.9 | lab_stool | base_link_geom / stool_base_3, (0.002, 1.870, 0.050) | 37.3 | 1.314 | 1.316 | -4.0 | 0.298 | yes (on list) | yes, base layer; DRIVE leg not swept |

Counts: lab_stool 8 of 9 (stool_base_3 in 7, stool_base_2 in 1); waste_bin 1 of 9.

Notes on the columns:

- "True clearance at stop" is the replayed true minimum. It is below 50 mm in seven layouts (0, 1, 3, 5, 7, 16, 19) and above 50 mm in two (4, 11). Only layout 7 is below the 30 mm home-pose minimum (29.8 mm).
- The WIP log-based route values agree with the replay to within about 0.05 m (for example layout 0: 1.83 vs 1.87 m along; layout 16: 2.69 vs 2.70 m). The replay values are used above.
- Planner "yes": the object is on the obstacle list of src/nav_footprint.py (obstacles_from_model), which is every static collidable geom except the robot, task_beaker and task_hotplate. The planner was not in the drive loop: NAV_CFG follow = False (task_config.py:613) in the frozen code. So the planner did not slow or steer for it.
- Path-in "yes, base layer": the stool foot (z 0.030 to 0.070 m) and the waste bin (z 0.000 to 0.500 m) both overlap the base band 0 to 0.43 m. The path-in check sweeps only the creep-in leg behind the stance, not the DRIVE leg, so it never looked at these stops.

## Closest pair: the same for the seven layouts at 1.27 to 1.29 m?

Yes. Layouts 1, 3, 4, 5, 7, 11 and 19 all have base_link_geom against lab_stool stool_base_3, with the world contact point within 1 cm of (0.00, 1.87, 0.05) m. The stool is at the same place in those layouts. The replay puts the stop at 1.28 to 1.31 m along; the run's log gave 1.27 to 1.29 m (the log pose is the run's estimate, see below). Layout 0 stops at 1.87 m on the other foot (stool_base_2 at (-0.27, 1.61) m), so it is not one of the seven.

## Replay checks

- Replay against the logged pose (episode_log.csv), inside DRIVE: median 2.8 to 8.0 mm and maximum 14.8 to 18.0 mm per layout. The largest gaps over the whole log (68 mm) are in the first seconds, before the base settles: the log's first row is at (0.635, 3.383) m and yaw 98 deg, the replay's first tick at (0.700, 3.400) m and yaw 90 deg. So the replay follows the run's motion through DRIVE.
- The logged pose is not the replayed true pose: in DRIVE they differ by 3 to 15 mm. At the localizer hand-over to DRIVE, the estimate differs from the true pose by 1.5 mm (layout 0), 4.3 (1), 4.1 (3), 6.9 (4), 2.1 (5), 1.7 (7), 2.9 (11), 5.9 (16) and 7.0 (19) mm. So the run's watch read the localizer estimate, and the logged pose is most likely that estimate.
- The run's DRIVE minimum and the replayed true clearance differ by 0 to 14 mm, either way. Where the run's value is higher (layouts 1, 3, 5, 7, 16, 19), the watch sampling explains part of it: the watch reads every 5 ticks, which is up to 10 mm of travel at 0.30 m/s. Where the run's value is lower (layouts 4 and 11, by 12 and 14 mm), the localizer estimate is closer to the stool than the true pose. Layout 0 agrees (49.8 mm both).
- replay_run returns no "ok" key (ok=None in all nine logs). The check is replay_vs_log above.

## What the recordings do not show: the stop

All nine recordings end at the failure tick with the base at 0.298 to 0.300 m/s. The clearance after the stop is therefore not in the data, and the true minimum may be lower than the table says. How far the base travels after the stop depends on the stop law, which is not established (see the inputs table): with the hold stop (1.875 m/s^2) it is about 2.4 cm; with the drive ramp (0.15 m/s^2) it is about 30 cm. At 30 cm, layouts 4 and 11 (55 and 61 mm at the stop) would reach the stool; at 2.4 cm they would not. Only a recording that continues past the failure answers this. It was not run here (a change to the recording, not a replay).

## Code: who sets and who knows each object

What the limit is and what it reads (src/staging_source.py, frozen 9ac34ab):

- correction_arms_min_base_clearance = 0.050 m (src/task_config.py:366, row M109, PENDING David). Read only at staging_source.py:986, in the phases ARMS, START, DRIVE and CREEP_IN, every watch_every_ticks = 5 control ticks.
- The base clearance is the smallest distance from any of the seven base_link geoms (base_names, line 516) to any "world" geom. World geoms are the non-robot collision geoms except free bodies that are not loose furniture (lines 536-541). So task_beaker is NOT in the base clearance, and task_hotplate, bench, back_counter, fume_hood, safety_station, storage_cabinet, the walls and the loose furniture (rolling_cart, lab_stool, and others) are.
- In localizer mode the watch uses the world model's base pose. START and DRIVE exist only in localizer mode, so the run's clearance came from the localizer's estimate, not the simulator's true pose.
- SEARCH_CFG["min_clearance"] = 0.05 (src/task_config.py:288, row M107): read only by experiments/beaker_hotplate_staging_search.py (the old offline search). The live search (src/stance_select.py) does not read it.

Route planner (src/nav_footprint.py, obstacles_from_model, line 55): see the table notes. It knows the lab stool and the waste bin, and it is not used in DRIVE in these runs (follow = False).

Path-in check (src/stance_select.py:48 path_in_clear_at, src/bench_stance.py:116 creep_blocked):

- It uses the furniture map's BASE layer only: geoms whose height range overlaps 0 to 0.43 m (FURNITURE_CFG base_band, task_config.py:236). The bench top, the hotplate and any object above 0.43 m are in the arm layer and are NOT in the base layer. It excludes task_beaker.
- It sweeps only the creep-in path (staging_approach_back_m = 0.2063 m, behind the stance). It does not check the DRIVE leg from the spawn to the approach spot.

So the path-in check knows a floor-level object such as a stool foot or a bin, but only on the creep-in leg. It cannot know a hotplate, the bench top, or a high object, and it never checks the DRIVE leg. In these nine failures the object is on the DRIVE leg.

## Inputs for a speed-dependent limit

Values and sources. Each is a fact from the code or the logs unless marked.

| input | value | source | status |
|---|---|---|---|
| Localizer position error, realistic odometry | median 2.6 cm, worst 3.9 cm over a 2 m drive (synthetic scans) | docs/reports/20261208_2108_localizer_position_error_diagnosis.md | stage-4 synthetic test, not the Shabbat layouts |
| Localizer estimate against true pose at handover, nine runs | 1.5 to 7.0 mm (replay, true pose at the handover tick) | base_clearance_diagnosis.py, localizer_handover in each layout JSON | replaces the earlier "0.0 mm" (which compared the estimate with the logged pose) |
| Logged pose against replayed true pose, inside DRIVE | median 2.8 to 8.0 mm, max 18 mm | replay_vs_log, DRIVE window, computed from the layout CSVs | the logged pose is most likely the localizer estimate |
| Remembered-start error at the start of the localizer procedure | 10 cm and 5 deg (1 sigma) | NAV_CFG remembered_test_error_xy_m / _deg (task_config.py:611-612) | TESTS ONLY per the config comment; the rerun used it |
| Odometry bias, realistic | distance reads 0.5 % long, turn reads 1 % large | robot_specs ODOMETRY_SPECS (row M329) | config |
| Drive speed | 0.30 m/s, ramp 0.1 m/s^2 up | drive_max_lin_vel, drive_lin_accel (task_config.py:345-346) | row M109 PENDING; replay peak 0.303 to 0.306 m/s |
| Braking, drive ramp | 0.15 m/s^2 | drive_lin_decel (task_config.py:347) | row M109 PENDING |
| Braking, hold stop | 1.875 m/s^2 | base_stop_lin_decel (control_loop.py:169) | row M121 PENDING |
| Stopping distance at 0.30 m/s | 0.30 m with the drive ramp; 0.024 m with the hold stop | v^2 / (2 a), computed | which one applies after a stage failure is NOT established (the source stops commanding; the loop's stop ramp is the hold path). Not in the recordings; see "What the recordings do not show" |
| Control tick | 150 Hz (6.7 ms); a source's command period is one tick at least | control_loop.py docstring, source_hz | config |
| Clearance sampling period | every 5 ticks = 33 ms; at 0.30 m/s the base moves 10 mm between samples | watch_every_ticks = 5 (task_config.py:370); creep_in_trace_mm = 10 | the watch can miss a dip of up to 10 mm, so the run's minimum can be above the true minimum |
| Stopping error used as a margin | 0.010 m (path-in widening); 0.010 m arm-vs-world margin | path_in_margin_m (task_config.py:644, decided M370); MARGINS arm_world_m (safety_filter/config.py:35, PROVISIONAL M288) | task_config.py:222 says the 1 cm is a stand-in for the base's stopping error; the real value is a hardware question |

A speed-dependent limit would be: required clearance(v) = localizer allowance + stopping distance(v) + sampling miss(v) + margin. The inputs exist; the choices (which deceleration, which allowance, what margin) are David's.

## Needs a decision (options, nothing chosen)

1. Keep the 50 mm fixed line and make the stance search check the DRIVE leg as well (the path-in check checks only the creep-in leg, and only the base band). Effect: fewer stances, none stopped in DRIVE. All nine failing objects sit on the DRIVE leg, which the check never sweeps.
2. Replace the fixed 50 mm with a speed-dependent limit as in the list above. Choices: which deceleration (0.15 or 1.875 m/s^2, or a measured value), which localizer allowance (2.6 cm median from the stage-4 test, or a worst case), and whether the sampling miss counts.
3. Make the watch use the true pose in the simulator, not the localizer estimate, for the check. With the true pose, layouts 4 and 11 would not have stopped at the 50 mm line at the stop tick (55 and 61 mm), and layout 7 would have stopped deeper (29.8 mm). Or keep the estimate and say so in the limit.
4. Slow the drive near obstacles (the planner's cost-scaling is off in these runs because follow = False). Choice: whether DRIVE uses the planner (follow True) in the next run.
5. Lower the minimum to the home-pose value (20 mm, M381) for the base as well. Not recommended by the data here; listed for completeness.

Open question (a measurement, not a choice; not run): what the base does after the stop call. Needs a recording that continues past the failure. See "What the recordings do not show".

## Replay fixes (committed, to explain the queue's history)

- 765fc42: script written.
- e443678: log part (experiments/base_clearance_from_logs.py).
- 52a7ce7: the frozen code defaults to the localizer base pose and refuses a replay with no localizer registered (NAV-12). The replay now pins the stand-in (sim truth) and records that in the output.
- 7ba98a2: the replay's settle check is exact array equality and fails by tiny amounts (qpos 2.7e-6, qvel 1e-4). The replay now runs with verify off and compares its poses with the run's logged poses per tick (replay_vs_log in the output).

## Run history and failures

- Layout 0 had two failed attempts before the good run: 043609 (NAV-12: no localizer registered, fixed in 52a7ce7 before it) and 055034 (the settle check, fixed in 7ba98a2 at 05:52 UTC, after this attempt had started). The good layout 0 run is data/logs/base_clearance_layout00_20261213_055208.log.
- The nine layouts in the queue (status file data/logs/base_clearance_queue_status.txt) all exited 0. Logs: data/logs/base_clearance_layout{00,01,03,04,05,07,11,16,19}_*.log.
- Waiting attempts with no result: data/logs/base_clearance_layout00_20261213_043056.log (killed while waiting, by PID) and data/logs/base_clearance_layout01_20261213_054840.log (still waiting when the queue was restarted; no replay from it).
- Queue history: data/logs/base_clearance_queue_logs.txt, data/logs/base_clearance_queue_logs_run1.txt.

## Process notes

- A pkill -f by pattern at about 04:37 (to clear my own waiting job) exited with status 144 and printed no kill. It may have matched another worker's process with the same script and layout argument. The check straight after showed no other matching process. Nothing of another worker was seen to die from it, but this cannot be proven from the logs. I did not use pattern kills after that, and I stopped my own jobs only by PID or by my tmux session name.
- My first run's waiter was stopped by PID (337966) and the queue was restarted in tmux (dec13_bc, then dec13_bc2, dec13_bc3). Each restart's queue log is kept in data/logs/base_clearance_queue_*.txt.
- No replay was run after 07:17 UTC; the queue ended with DONE.
