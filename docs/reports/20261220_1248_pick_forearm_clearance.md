# Forearm-to-beaker clearance during the pick, and a replay of the safety filter (measurement only)

Date 2026-12-20 12:48 UTC (the file name uses `date`; the brief's example name said 20261221_0600). Worktree `/home/vboxuser/projects/ot-night-1`, branch overnight-locator-fix, HEAD f707daa3. Nothing in the repo was changed or committed; this file is untracked. Decides nothing.

## 1. What was used

- Filter records (plug-in recordings, one row per filter call at 150 Hz, field names in `src/safety_filter_plugin.py`: t, raw, sent, status, reason, worst_pair, worst_gap, worst_shortfall, sweep_log, q_meas, base, pedestal, fingers, held_name): seed 1 `run_20261220_035713.npz`, seed 2 `run_20261220_041043.npz`, seed 3 `run_20261220_042216.npz` (all under `data/safety_filter/plugin_runs/`), healthy run `/home/vboxuser/projects/openarm-tracer-sim/data/safety_filter/plugin_runs/run_20261218_124924.npz`. The mapping seed to file was read from the "run_...npz" name each Gate 1 log prints; the healthy run is the one named in the diagnosis.
- Perception: `perception_log.csv` of each run (columns beaker_est_x/y/z_m, beaker_sigma_m, oracle_beaker_x/y/z_m, error_m; one row per 0.2 s). The healthy run's log is in `.../data/pick_end_20261215/s3_overshoot1mm`.
- Pick phase = from the first "2/3 PICK" row of `episode_log.csv` to the first "3/3 PLACE" row. "Pre-close" = until "PICK: CLOSE" starts (before the gripper closes; seed 3 never gets there). Pick windows (s): seed 1 55.9-74.8 (close 69.1), seed 2 59.8-75.3 (close 69.3), seed 3 71.0-84.7 (no close), healthy 71.0-92.5 (close 85.5).
- One control step = one filter call (150 Hz). "tick" below is the row index in the recording; time is the recorded sim time.
- Everything in sections 2-4 is **reconstructed** by a scratch script (`/tmp/claude-1000/s/468606581609/scratchpad/pickclr.py`), because the recordings do not store the world objects or the forearm-beaker gaps. What is logged vs reconstructed:
  - logged: status, reason, worst pair, worst gap, worst shortfall, sweep log, measured joints, base, raw and sent commands, sigma, estimate, truth.
  - reconstructed: all gaps between the left forearm and the beaker (filter geometry: the filter's own capsule fits of links 5 and 6 and the catalog cylinder, radius 35 mm, upright, bottom-centre = the logged position), computed with the repo's own `RobotShapes.place` and `touch.gap_between`. The beaker is placed at the logged estimate or at the interpolated logged truth.
  - The forearm shapes of the filter's pair set are `left_link5_1`, `left_link5_2` (link 5) and `left_link6` (link 6) (`src/safety_filter/link_rules.py`: forearm = links 5 and 6). The closest one is `left_link5_2` in most picks and `left_link6` in seed 3 (see tables). The picking arm is the left one.
- No simulation was run. The reconstruction is checked against the logs in section 5.

## 2. Finding that changes the question

The real forearm is never near the beaker (92 mm or more from it in every run, 164 mm in seed 3). The filter's beaker contact in seed 3 is not the arm touching the beaker. It is a **trial pose** of the push: the arm's forearm touches the bench (`bench_top|left_link5_2`, 30 mm short of its required gap at the commanded pose), the push moves the elbow, and at the pushed pose the forearm is 58 mm closer to the beaker than at the last command within one 6.7 ms tick. The gap rule limits closing to 20 percent of (gap - margin) per tick, so that trial pose fails the rule against the beaker although it is still 175 mm away.

Worked example, seed 3, tick 3070 (t 81.07 s), pair `beaker|left_link5_2`: gap at the last command 233.1 mm; required next gap = 233.1 - 0.2 x (233.1 - 10) = 188.5 mm (the rule is gap_last - 30 /s x (gap_last - margin) x dt, 30 /s x 1/150 s = 0.2); gap at the trial pose 175.1 mm; shortfall 13.4 mm (the logged sweep entry says 13.397 mm). The healthy run has the same event at the same time (t 81.067 s, shortfall 13.31 mm, g0 231.7 mm, gap 174.1 mm).

So "required distance" is not one clearance number. It is the margin (10 mm) plus a closing-speed limit that depends on the gap at the last command.

## 3. Numbers per pick

Gaps are surface to surface, in the filter's geometry. "Measured" = the arm's measured joints at that tick. "Raw" = the commanded pose. Sigma is the locator's reported 1-sigma per axis (isotropic model, `src/perception/depth_locator.py`); 2.45 sigma is the 2-D 95 percent radius (row M914). Error = |estimate - truth| in 3-D (the xy part is the same to 0.01 mm in seed 3, within 0.3 mm of it elsewhere before the close).

Closest approach before the gripper closes (pre-close):

| run | true distance, measured pose | estimated distance, measured pose | closest raw-pose distance (true / est) | sigma | 2.45 sigma | true error at that tick |
|---|---|---|---|---|---|---|
| seed 1 | 111.78 mm, tick 3530, t 69.093 s, PICK: IN, left_link5_2 | 109.84 mm, same tick | 111.76 (t 68.860) / 109.84 | 11.34 mm | 27.79 mm | 3.52 mm |
| seed 2 | 109.73 mm, tick 2970, t 69.293 s, PICK: IN, left_link5_2 | 98.00 mm, same tick | 109.76 (t 69.293) / 98.03 (t 68.873) | 16.49 mm | 40.40 mm | 11.86 mm |
| seed 3 | 164.16 mm, tick 2054, t 74.307 s, PICK: OVER, left_link6 | 170.25 mm, tick 2055, t 74.313 s | 172.51 (t 71.973) / 178.53 | 8.36 mm | 20.49 mm | 8.78 mm |
| healthy | 92.45 mm, tick 3684, t 85.173 s, PICK: IN, left_link5_2 | 96.28 mm, same tick | 92.65 (t 85.493) / 96.49 (t 85.167) | 8.01 mm | 19.63 mm | 3.93 mm |

Including the lift (beaker in the hand, UP phase; truth beaker assumed upright, so approximate): seed 1 110.97 mm true (tick 3846, t 71.200) / 109.60 mm est; seed 2 108.73 true (tick 3256, t 71.200) / 97.97 est (tick 2975, t 69.327); healthy 92.19 true (tick 4018, t 87.400), 83.87 mm at the raw pose (t 88.620) / 96.28 est. In seed 3 the arm moves away during DOWN (forearm 215-260 mm from the beaker) and never reaches the grasp.

Sigma is a single number per run for the whole pick (no new frames change it): the same value at every step. Per-tick columns (sigma, 2.45 sigma, estimate, truth, error, all gaps, filter status) are in `/tmp/claude-1000/s/468606581609/scratchpad/out/geom_s1.csv`, `geom_s2.csv`, `geom_s3.csv`, `geom_h.csv`.

Filter requirement and what the filter did to the beaker pair (from the instrumented replay at 0 mm, which reproduces the logs, section 5):

| run | margin | beaker-forearm pair needed action (shortfall above 1 micrometre) | smallest trial-pose gap the filter looked at | HOLD ticks in the pick window |
|---|---|---|---|---|
| seed 1 | 10 mm | never (largest shortfall -16.4 mm, i.e. 16 mm spare) | 107.6 mm | 0 |
| seed 2 | 10 mm | never (largest shortfall -14.2 mm) | 104.7 mm | 0 |
| seed 3 | 10 mm | 386 ticks, `beaker|left_link5_2`, 81.067 to 83.633 s; of these 370 HOLD (SHAPE_RECHECK; the logged worst pair of those ticks is `bench_top|left_link5_2`) and 16 KONG_PUSH | 170.0 mm (pre-grasp); 175.1 mm at the worst shortfall (13.42 mm) | 370 (first 81.16 s, longest unbroken run 2.447 s) |
| healthy | 10 mm | 55 ticks, `beaker|left_link5_2`, 81.067 to 81.427 s; 3 HOLD (81.32 s on) and 52 KONG_PUSH | 99.0 mm | 3 (first 81.32 s) |

Margin and bands for the forearm against the beaker: margin 10 mm (`MARGINS["arm_world_m"]`; the forearm is not exempt, only palm, fingers and link 7 of the target arm are, `touch.TARGET_PARTS`); nominal slowing band 10 mm above the margin, release 20 mm above (`PUSH_START_BEYOND_M`, `PUSH_STOP_BEYOND_M`); but those distances are raised to the derived stopping distance 163.5 mm (`worst_stop_dist_m`), so a forearm-beaker pair is looked at whenever it is within 163.5 mm. STEP_SHORTENED ticks (653 in seed 3) come from other pairs (the neck and head parts); the beaker pair appears only in the push sweeps.

Reported uncertainty against true error (item c). Filter ticks in the window, error inside 2.45 sigma:

| run | pre-close ticks | inside 2.45 sigma | whole pick ticks | inside 2.45 sigma | perception rows pre-close | inside |
|---|---|---|---|---|---|---|
| seed 1 | 1980 | 1980 (100 %) | 2725 | 1995 (73.2 %) | 66 | 66 |
| seed 2 | 1425 | 1425 (100 %) | 2211 | 1452 (65.7 %) | 48 | 48 |
| seed 3 | 2053 | 2053 (100 %) | 2053 | 2053 (100 %) | 69 | 69 |
| healthy | 2175 | 2175 (100 %) | 3113 | 2190 (70.3 %) | 73 | 73 |

Largest error / sigma before the close: seed 1 0.31, seed 2 0.72, seed 3 1.05, healthy 0.49 (so seed 3 is outside 1 sigma at every step: 8.78 mm against 8.36 mm; inside 2.45 sigma = 20.5 mm). The whole-pick shortfall comes only after the close: the beaker is lifted and the estimate and truth separate (largest error 62.5, 57.9, 59.4 mm in seeds 1, 2 and healthy; first row outside 2.45 sigma at 69.2, 69.4, 85.6 s, 0.1 s after CLOSE starts). The cause of that separation after the lift was not analysed.

## 4. Replay of seed 3's filter decisions with a lower required distance

How the replay works (all in the scratch script, repo code only imported):
- It builds the filter exactly as `make_sim_plugin` does: `Resolver(RobotShapes(shared_robot_only_model()), dt = 1/150, make_solver(), joint_speed_rad_s = 0.5)` (the command-bridge limit) and calls `Resolver.step(raw, last, state, world_objects, held)` once per logged tick.
- Inputs held fixed from the log, every tick: `raw` = logged raw command, `last` = the logged command sent at the previous tick, `state` = logged measured joints, base, pedestal, fingers; held = empty (nothing is held before the close; seed 3 never grasps).
- World rebuilt (not logged): fixtures from `data/safety_filter/lab_map.json`, loose furniture and hotplate from the world model on a freshly loaded scene with the task poses applied (`apply_task_poses`), the beaker at the logged perception estimate of that tick (or the truth, for the "truth" row), with the left arm exempt from the beaker (`exempt_arms = {left}`) during the pick, as the pick skill sets it. The check of the world is the 0 mm test below (the set of object names equals the one in the run's `.looks.json` apart from the robot's own `battery` and `pedestal` shapes).
- Open loop: each tick is judged on the logged inputs. The real arm would have moved differently after the first tick where the replayed filter differs from the logged one, so the numbers say "would the filter object to the commands and poses that were actually produced", not "what the closed-loop run would do". The braking layer (which turns a HOLD into a smooth stop) is not replayed.
- Two readings of "required distance reduced by X mm", both for pairs between the beaker and any arm part only:
  - A (slack): the shortfall of every beaker pair is reduced by X at every tick (`tick._Tick.shortfall` wrapped), which is the literal reading: the filter asks X mm less than the rule requires.
  - B (margin): `margin` of beaker-arm pairs is lowered by X (activation and release rebuilt from it as `touch._rule` does). Because the rule is gap_last - 0.2 x (gap_last - margin), a margin cut of X lowers the requirement by only 0.2 X when the gap is large, as here.
- Window: first filter call after the 59 s gap in the recording (t 70.92 s, the hand-off) to the end of the pick (84.7 s).

Check that 0 mm reproduces the logs: for each of the four runs, every tick of the pick window was replayed from a fresh filter and compared with the logged status, hold reason, rounds, worst pair, worst gap (1e-9 m) and the full sweep log (the text with the per-round pair and shortfall). Result: seed 3 2065 of 2065 ticks identical (370 HOLD both), healthy 3125 of 3125 (3 HOLD both, first at 81.32 s), seed 1 2730 of 2730 (0 HOLD), seed 2 2211 of 2211 (0 HOLD). The first HOLD in seed 3 is at 81.16 s, matching the verifier's correction. Output tick commands were not compared (the logged `filtered` is after the braking layer, the replay's is the filter's own).

Seed 3 replay table (estimate world; HOLD ticks counted in the pick window of 2065 ticks; "freeze" = unbroken HOLD of about 2.4 s, the logged 2.447 s, which is what stopped the hand 2.0 s and made the DOWN stall):

| reduction | reading | first HOLD (s) | HOLD ticks | longest unbroken HOLD | freeze gone? |
|---|---|---|---|---|---|
| 0 mm | both | 81.160 | 370 | 2.447 s | no (logged case) |
| 1 mm | A | 81.140 | 375 | 2.500 s | no |
| 2 mm | A | 81.127 | 14 | 0.093 s | yes |
| 3 mm | A | 81.120 | 9 | 0.060 s | yes |
| 5 mm | A | 81.093 | 4 | 0.027 s | yes |
| 7 mm | A | none | 0 | 0 | yes, no HOLD at all |
| 10 mm | A | none | 0 | 0 | yes, no HOLD at all |
| 3 mm | B | 81.147 | 373 | 2.453 s | no |
| 5 mm | B | 81.140 | 375 | 2.500 s | no |
| 6 mm | B | 81.140 | 24 | 0.160 s | yes |
| 7 mm | B | 81.140 | 19 | 0.127 s | yes |
| 10 mm | B | 81.127 | 14 | 0.093 s | yes |

Smallest tested reduction that removes the freeze: reading A 2 mm (1 mm does not; finer than 1 mm not tested); reading B 6 mm (5 mm does not). Smallest that removes every HOLD in the window: reading A 7 mm (5 mm leaves 4 ticks); reading B none up to 10 mm (14 ticks remain at 10 mm). The healthy run itself has 3 isolated HOLD ticks at 0 mm. The first HOLD moves earlier by 0.02 to 0.07 s with a small reduction, because the rule changes which trial pose is accepted; this is not a sign of a worse case.

Test of the diagnosis: the same seed 3 inputs with the beaker at the TRUE pose instead of the estimate (0 mm): 0 HOLD ticks (900 KONG_PUSH, 653 STEP_SHORTENED, 512 PASS), the logged HOLD ticks (first 81.16 s) all become non-HOLD. With the estimate 8.78 mm off truth (and the healthy run's 3.9 mm error giving 3 HOLD ticks) the conflict appears; this supports the diagnosis that the beaker estimate error, not the arm geometry, tips the pair over. It is open loop on seed 3's logged commands.

## 5. Not done, limits

- No closed-loop test: the effect of any reduction on the real pick (does it complete, what the arm does after the first changed decision) is not measured; that needs a simulation run with the filter patched, not done.
- The beaker truth is assumed upright when the beaker is lifted; the "whole pick" distances and error counts after CLOSE are therefore approximate. Mesh distance (real link meshes) is not computed; all gaps are in the filter's capsule geometry, which can differ from the mesh.
- Seeds 1 and 2 were replayed only at 0 mm (to reproduce the logs and get the trial-pose gaps); the reduction table is seed 3 only.
- The world rebuilt for the replay (furniture, hotplate) comes from the scene and task config, not from the run; the exact reproduction of 10131 ticks supports it but does not prove each object.
- The 2.0 s stall rule and "freeze = 2.4 s" are read from the diagnosis report; the controller code was not read.

## 6. Decisions and numbers needed from David

1. What "required distance reduced by X" should mean: reading A (a flat slack on the beaker pair's shortfall) or B (the beaker pair's margin), or another rule (for example exempt the target beaker from the forearm as for link 7, M864, or widen by the beaker's sigma, 8.4 mm in seed 3, 11.3 mm in seed 1, 16.5 mm in seed 2).
2. Which size, if any: the open-loop replay says 2 mm (A) removes the 2.4 s freeze and 7 mm (A) removes all HOLDs; the reported sigma ranges 8.0-16.5 mm and the largest true error before the close was 11.9 mm (seed 2).
3. Whether the filter should treat the picked beaker differently from bench objects at all, given that the real forearm is 92 to 170 mm away and the conflict arises only in push trial poses driven by the bench contact (`bench_top|left_link5_2`).
4. Whether a closed-loop run with a patched filter should be run to confirm (about 10 minutes per seed).

Scratch files (not in the repo): scripts `/tmp/claude-1000/s/468606581609/scratchpad/pickclr.py`, `run_replay0.py`, `run_variants.py`, `run_variants2.py`; outputs `/tmp/claude-1000/s/468606581609/scratchpad/out/` (`geom_*.csv`, `var_*.csv` per replay variant with the logged and replayed fields per tick, `variants_summary.json`, `variants_summary2.json`).
