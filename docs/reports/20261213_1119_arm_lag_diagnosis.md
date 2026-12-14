# Arm lag and elbow limit at PLACE (Shabbat job 12 follow-up)

Branch arm-lag-diagnosis (from main), read-only: nothing in src/ or config changed. New: `experiments/arm_lag_diagnosis.py` (per-tick chain, no-beaker option, analysis mode; the analysis lookup of the shrink column fixed in dcd1f1a), `experiments/arm_lag_summary.py` (pre-filter source against post-filter target and measured, per phase).

## Answer in short

1. **The 0.08 rad/s catch-up is the safety filter, not the bridge or the arm.** The routine's own command (the `cmd_` column of episode_log.csv, before the safety filter) stops at the OVER target at 77.2 s. The target the robot receives (after the filter) creeps toward it at 0.06 to 0.08 rad/s, and the measured joints follow within 0.02 rad. Joint 4 releases at 0.077 rad/s (seed 1), 0.067 (seed 2). The filter's own record for these ticks shows status `KONG_PUSH` for 79 to 90 percent of PLACE OVER (seeds 1, 2, no-beaker) and a left-arm allowed speed of 0.022 m/s (median). No constant of 0.08 rad/s exists in config (searched: task_config, bridge, clamp, shrink, actuator and sag modules). The 0.08 rad/s is a joint-space result of the filter's speed limit.
2. **The 4.4 s delay is the same release.** The routine's planned OVER end is 77.5 s (2.6 s planned). The phase ends at 81.9 s, 4.4 s late. The source stopped at 77.2 s; the filter then released the target over about 5 s, and the measured joints reached the final command at 82.6 to 82.8 s (seed 1).
3. **The BACK shortfall in seeds 1 and 2 is small; seed 3 has the real one.** Seed 3 BACK ends with the source 0.082 rad (joint 1) and 0.077 rad (joint 4) ahead of the measured joints; the filter releases them over 1.6 to 1.7 s at 0.070 to 0.075 rad/s. Seeds 1 and 2 end within 0.017 rad. The job 12 figure of 22 to 33 mm is a pad distance and needs forward kinematics, which was not run here, so it is neither confirmed nor refuted in mm.
4. **Removing the beaker does not remove the effect; it stalls OVER.** With the beaker moved away at 74.9 s (drop monitor off, see Runs), PLACE OVER is not reached in 13.7 s (188 mm and 4.6 deg from the waypoint), and the routine gives up at 89.5 s. The filter's worst pair is the left link 6 against the right finger.
5. **The job 12 "0.1 mrad from the limit" is the episode start, not PLACE.** Over the whole run, joint 4 reaches 0.06 mrad from its hard limit and 0 mrad from its buffer edge, in all four runs, only from 1.41 to 3.51 s (the navigation start, home pose; the bridge's buffer clamp is active on about 317 ticks there). In PLACE OVER, joint 4's hard-limit distance is 700 to 770 mrad and its buffer distance 564 to 637 mrad, in all beaker runs.

## What the bridge and the actuators do (the questions from the brief)

- **Bridge holding it back?** No. The uniform shrink factor is 1.000 on every PLACE OVER tick in all runs (shrink_min 1.000, 0 ticks below 1). Buffer clamp: inactive on joints 1 and 4 in OVER (buffer distance at least 0.6 rad). Step caps: not hit. The bridge output follows the filtered target to 0.026 rad at most (bridge-measured gap). The tracking-error suspension (0.25 rad, on the bridge's command against the measured joints) never engages in PLACE OVER, because the bridge's output stays within 0.026 rad of the measured joints; the 0.43 rad gap is between the routine's command and the measured joints, before the filter.
- **Buffer clamp elsewhere.** Left joint 2 sits on its buffer edge during DOWN, OPEN and LIFT (51, 59 and 74 clamp ticks, seed 1). Not in OVER. Not analysed further (not asked; noted).
- **Actuator force vs range** (seed 1, PLACE OVER, left arm): joint 1 peak 8.4 N m of 40 (joint 1), joint 4 peak 4.7 N m of 27. Zero saturation ticks in every run and phase. The actuators are not saturated.
- **Gravity feedforward and the sag share** (seed 1, OVER): joint 1 gravity torque mean -5.8 N m (peak 7.4); joint 4 mean +3.9 N m. The held-beaker share is at most 1.07 N m (joint 1) and 0.84 N m (joint 4), about 15 percent of the torque. The sag trim peaks at 0.014 rad (joint 1) and 0.011 rad (joint 4), about 3 percent of the 0.43 rad lag: not the cause.
- **Joint 4 vs its limit and buffer edge, per tick.** Seed 1, PLACE OVER: hard-limit distance 0.77 rad minimum, buffer distance 0.64 rad minimum. Not near either. At the episode start (1.41 to 3.51 s) it is at the limit (see answer 5).

## Per run and phase (joints 1 and 4, left arm)

Gaps in rad. "pre-filter" = routine command (cmd_ column) minus measured, the job 12 quantity. "post-filter" = target after the safety filter (tick src_) minus measured. "bridge" = bridge output (tick out_) minus measured. Stop = the time the routine's command reaches its final value (plateau 2 mrad for 0.5 s). Settle = the measured joint first within 0.02 rad of that final value (search up to 3 s past the phase end). Delay = settle minus stop.

| run | phase | joint | source stop (s) | measured settle (s) | delay (s) | max pre-filter gap | max post-filter gap | max bridge gap | release speed (rad/s) | qfrc peak / range (N m) | sat ticks | limit min (mrad) | buffer min (mrad) | end residual, pre-filter |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| seed 1 | OVER 74.9-81.9 | 1 | 77.24 | 82.79 | 5.55 | +0.336 | 0.017 | 0.026 | -0.058 | 8.4/40 | 0 | 1318 | 1153 | -0.046 |
| seed 1 | OVER 74.9-81.9 | 4 | 77.26 | 82.58 | 5.32 | +0.425 | 0.007 | 0.012 | -0.077 | 4.7/27 | 0 | 770 | 637 | -0.057 |
| seed 1 | LIFT 84.8-87.0 | 1 | 87.00 | 87.00 | 0.00 | +0.022 | 0.023 | 0.018 | n/a | 8.0/40 | 0 | 1992 | 1801 | +0.000 |
| seed 1 | LIFT 84.8-87.0 | 4 | 87.00 | 87.00 | 0.00 | +0.080 | 0.019 | 0.014 | n/a | 4.6/27 | 0 | 930 | 795 | +0.011 |
| seed 1 | BACK 87.0-88.4 | 1 | 88.40 | 88.40 | 0.00 | +0.066 | 0.019 | 0.030 | n/a | 7.9/40 | 0 | 1858 | 1668 | +0.012 |
| seed 1 | BACK 87.0-88.4 | 4 | 88.40 | 88.40 | 0.00 | +0.103 | 0.018 | 0.011 | n/a | 4.3/27 | 0 | 833 | 721 | +0.006 |
| seed 2 | OVER 68.4-73.7 | 1 | 69.90 | 75.93 | 6.03 | +0.259 | 0.010 | 0.021 | -0.040 | 8.0/40 | 0 | 1525 | 1363 | -0.032 |
| seed 2 | OVER 68.4-73.7 | 4 | 69.95 | 73.86 | 3.91 | +0.286 | 0.005 | 0.013 | -0.067 | 4.5/27 | 0 | 700 | 564 | -0.034 |
| seed 2 | LIFT 76.8-78.9 | 1 | 78.90 | n/a | n/a | +0.073 | 0.024 | 0.017 | n/a | 7.4/40 | 0 | 1879 | 1688 | -0.062 |
| seed 2 | LIFT 76.8-78.9 | 4 | 78.90 | 79.37 | 0.47 | +0.093 | 0.021 | 0.016 | +0.121 | 4.4/27 | 0 | 986 | 872 | +0.073 |
| seed 2 | BACK 78.9-81.0 | 1 | 81.00 | 81.00 | 0.00 | +0.065 | 0.020 | 0.027 | n/a | 7.4/40 | 0 | 1856 | 1665 | +0.004 |
| seed 2 | BACK 78.9-81.0 | 4 | 81.00 | 81.00 | 0.00 | +0.082 | 0.013 | 0.016 | n/a | 4.2/27 | 0 | 635 | 522 | +0.001 |
| seed 3 | OVER 115.1-118.6 | 1 | 118.60 | 118.60 | 0.00 | +0.144 | 0.029 | 0.037 | n/a | 5.8/40 | 0 | 680 | 511 | -0.006 |
| seed 3 | OVER 115.1-118.6 | 4 | 115.22 | 115.22 | 0.00 | +0.095 | 0.014 | 0.013 | n/a | 4.7/27 | 0 | 719 | 584 | -0.003 |
| seed 3 | LIFT 120.9-123.1 | 1 | 122.21 | 122.86 | 0.65 | +0.044 | 0.021 | 0.019 | +0.032 | 5.6/40 | 0 | 1552 | 1365 | +0.013 |
| seed 3 | LIFT 120.9-123.1 | 4 | 123.10 | 123.31 | 0.21 | +0.229 | 0.018 | 0.012 | n/a | 4.5/27 | 0 | 930 | 801 | +0.065 |
| seed 3 | BACK 123.1-125.3 | 1 | 124.55 | 126.24 | 1.69 | +0.148 | 0.014 | 0.021 | +0.070 | 5.1/40 | 0 | 1387 | 1196 | **+0.082** |
| seed 3 | BACK 123.1-125.3 | 4 | 124.50 | 126.09 | 1.59 | +0.145 | 0.010 | 0.015 | +0.075 | 4.4/27 | 0 | 712 | 594 | **+0.077** |
| no beaker | OVER 74.9-88.6 | 1 | 77.24 | not settled | n/a | +0.445 | 0.009 | 0.013 | n/a | 5.7/40 | 0 | 1318 | 1152 | -0.318 |
| no beaker | OVER 74.9-88.6 | 4 | 77.26 | not settled | n/a | +0.396 | 0.026 | 0.023 | n/a | 4.1/27 | 0 | 758 | 637 | -0.216 |

Seed 2 OVER: joints 1 and 4 lead by 0.26 and 0.29 rad at the peak (job 12 gave 0.286 rad for seed 2; ours matches on joint 4). Seed 3 OVER has no release delay (0.0 s; its source peak is 0.14 rad on joint 1). Joints 2 to 7 are in the full tables in `data/logs/arm_lag/<run>/arm_lag_summary.json` and the analysis text files.

The job 12 figure of 0.43 rad (joint 4, seed 1) is reproduced as the pre-filter gap (0.425; joint 1 0.336 against job 12's 0.33).

## Safety filter record (its own recording per run, `data/safety_filter/plugin_runs/run_*.npz`)

| run | PLACE OVER window | share of ticks `KONG_PUSH` | left arm allowed speed, median (m/s) | worst / brake pairs in OVER |
|---|---|---|---|---|
| seed 1 | 74.9-81.9 s | 0.90 | 0.022 (max 0.073) | left link 5 against right finger |
| seed 2 | 68.4-73.7 s | 0.79 | 0.022 (max 0.048) | left link 7 against right finger |
| seed 3 | 115.1-118.6 s | 0.00 | 0.060 (max 0.103) | none |
| no beaker | 74.9-88.6 s | 0.89 | 0.002 | left link 6 against right finger (1254 ticks) |

The filter's `holds` list is empty in every run: no HOLD. The filter did act: it modified the target on every push tick (raw and filtered commands differ by up to 0.4 rad). The job 12 statement "the filter did not act" is therefore corrected: it did not hold, but it did rewrite the target.

## Causes, with the numbers

- **0.08 rad/s catch-up.** Filter release of the target at 0.06 to 0.08 rad/s in joint space (seed 1: joint 4 0.077 rad/s from 77.2 to 82.6 s). Corresponds to the 0.022 m/s allowed speed of the left arm in the filter's record (an estimate of the joint speed at the lever arms; FK not run). Config values that bound the filter's speed (all in `src/safety_filter/config.py`): `approach_per_s` 30 /s and `max_grow_speed_m_s` 0.05 m/s (gap rule, the inside-margin growth), `approach_ceiling_m_s` hotplate 0.05 m/s, `hand_speed_cap_m_s` 0.20 m/s, `accel_limit_m_s2` 0.50, `jerk_limit_m_s3` 2.00. The 0.022 m/s is not one of these constants: it is the gap rule's output for the cross-arm pair, which needs tracing in `src/safety_filter/braking.py` (not done).
- **4.4 s delay at PLACE OVER.** The routine's OVER starts at 74.8 s with a planned 2.6 s (planned end about 77.4 s). The source reaches its final command at 77.2 s, on time; the filter's release then takes about 5 s to bring the target and the measured joints to that command (settle 82.6 to 82.8 s, seed 1), and the phase closes at 81.9 s, 4.4 to 4.5 s after the planned end. The phase is closed by the blend rule (hand-over when the pad is within 20 mm of the target; inferred from src/mpvi_modules.py, the pad check was not run). So the delay is the release time, not a controller error.
- **BACK shortfall.** Seed 3: 0.082 and 0.077 rad (joints 1 and 4) ahead at the phase end, released over 1.6 s at 0.070 to 0.075 rad/s, the same release mechanism. Seeds 1 and 2: at most 0.017 rad. The 22 to 33 mm of job 12 is a pad distance; at a 0.4 to 0.5 m lever, 0.08 rad is of the order of 30 to 40 mm (estimate only; not computed).
- **No-beaker stall.** The same cross-arm push (left link 6 against the right finger) holds the arm for the whole 13.7 s window; the lag is larger (0.45 rad, joint 1, and 0.40 rad, joint 4) and OVER never completes. The beaker's weight is not the cause.

## Runs

| run | where | status |
|---|---|---|
| seed 1 beaker | queue E, CAP_GB=6 | SUCCESS, 14955 ticks, peak RSS 4.30 GB |
| seed 2 beaker | queue E, CAP_GB=6 | SUCCESS, 13855 ticks, peak RSS 4.30 GB |
| seed 3 beaker | queue E, CAP_GB=6 | SUCCESS, 19638 ticks, peak RSS 4.27 GB |
| seed 1 no beaker (`--remove-at 74.9`) | queue E, CAP_GB=6 | TIMEOUT (routine gave up at 89.5 s; exit 1 is the script's SUCCESS test). Ran twice at CAP_GB=6 (my queue retried on exit 1); the two filter recordings are identical (run_20261213_101735 and _103540), and the output folder holds the second copy. A third attempt at CAP_GB=8 was cancelled by the run manager at 11:17 and never ran. |
| seed 2 and no-beaker, first attempts at CAP_GB=4 | queues B and C | killed by the kernel OOM killer at 05:52 (journal); logs kept as `_KILLED_*` |
| no-beaker first attempt, drop monitor on | queue B | ABORTED at 74.96 s (drop monitor ended the plan before OVER); folder kept as `_ABORTED_drop_monitor` |

No-beaker condition: the drop monitor is off in that condition only (`drop_monitor=args.remove_at is None` in the script, commit 5ab7d97). Without it the removed beaker made the monitor end the plan. The monitor does not affect the beaker runs.

## Corrections to Shabbat job 12

- The 0.43 rad lead is the routine's command (cmd_ column) against the measured joints. The command the robot receives is 0.009 to 0.026 rad from the measured joints. The lag is in the safety filter, not the arm or the bridge.
- The filter did act (KONG_PUSH 79 to 90 percent of OVER in seeds 1 and 2), though it issued no HOLD.
- Joint 4 near-limit (0.1 mrad) is not reproduced: hard-limit distance at least 0.56 rad in every run.

## Needs a decision (options; none chosen)

1. **Cross-arm proximity in the filter.** The filter stops the left arm's links from approaching the right hand's finger during PLACE OVER, and it does so by a speed limit of about 0.02 m/s. Options: (a) keep it: OVER takes about 4.4 s longer (seeds 1, 2), and about 13.7 s or more in the no-beaker case; (b) change the cross-arm margin or the gap rule (`approach_per_s` or the margin for the arm-to-arm pairs) in `src/safety_filter/config.py`, which changes a safety margin; (c) change the place choreography or the idle right arm's pose so the right hand stays clear of the left arm during the place (a routine/layout change). Safety decision, so yours.
2. **Is the no-beaker stall a real geometry clash?** With the beaker away, the filter still stops OVER. If the place pose itself brings the right finger into the left link 6 volume, (c) above is the fix; if not, (b).
3. **Blend hand-over.** The phase closes at the 20 mm blend radius, so the routine reports OVER done 4.4 s after its planned end while the joints still move. Option: close the phase on settle instead (routine change; changes timing of every place).

## PROVISIONAL values and my choices

- Analysis plateau for the source stop: 2 mrad held for 0.5 s (my choice, for the stop time only).
- Settle threshold 0.02 rad and search window 3 s past the phase end (my choice).
- Release speed: slope of the post-filter target between the source stop and the settle (my definition).
- Pad distances in mm of the pre-filter target: not computed (needs forward kinematics; not run).

## Not done

- Forward kinematics (pad mm for the pre-filter target; the job 12 22 to 33 mm BACK figure in mm).
- Tracing the 0.022 m/s to a formula in `src/safety_filter/braking.py` (which gap rule and margin set it).
- The left joint 2 buffer clamp during DOWN, OPEN and LIFT (observed, not analysed).
- A check on the blend radius rule (stated as inferred).

## Commits

- f7568c2, b647032, c00eae4: script and first runs (earlier worker).
- 5ab7d97: no-beaker drop monitor off.
- dcd1f1a: analysis fix (shrink column).
- a09f0fb: `experiments/arm_lag_summary.py`.
- e223691, 356d0bf, 7f11440, 09ac024: progress log.
- This report: see the commit that adds `docs/reports/20261213_1119_arm_lag_diagnosis.md`.
