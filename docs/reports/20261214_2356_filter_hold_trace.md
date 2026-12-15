# Safety filter during PLACE OVER: per-step trace, the 0.022 m/s release, look-ahead what-if (item 4a)

Date: 2026-12-14 to 15 (UTC). Worktree /home/vboxuser/projects/ot-p4a, branch p4a-filter-hold (from main 5d0a329).
Read-only for src/ and config: nothing under src/ or the config was changed. All instrumentation is in
`experiments/filter_hold_trace.py` (wraps the filter classes at run time and returns each result unchanged).
Status: complete for seeds 1, 1b, 2 and 3, the determinism check and the look-ahead what-if (seed 1). Seed 3 did not produce a
comparable OVER release (its grasp failed before the place); see section 5.

## Summary

- Replay: the original code reproduces the original recording **bit for bit** (14955 ticks, all columns max diff 0). Main does not
  match it, because main changed navigation and base motion after the branch point (section 1).
- What acts in PLACE OVER: the gap-rule push (KONG_PUSH, 77 to 96 % of calls) on left_link5_1|right_finger_right, and the braking
  stop cap, which sets the sent speed on every commanded call. HOLD never fired. The hard overspeed clamp never fired.
- The 0.022 m/s release is the braking stop cap evaluated at the per-tick distance of the pushed command (about 2.6 mm):
  v = (sqrt(j) * d)^(2/3), j = 2.0 m/s^3 (PLACEHOLDER). It is not a constant.
- Look-ahead OFF (seed 1): OVER duration and release are unchanged (7.19 s, 0.022 m/s). Only DOWN and OPEN change.

## 1. Replay check

Original recording: `/home/vboxuser/projects/ot-arm-lag/data/logs/arm_lag/20261213_043047_seed1_beaker` (outcome SUCCESS, 14955 ticks,
handoff 55.63 s).

**(a) Original code, rerun on a copy of da775e9** (`data/logs/filter_hold/20261214_1810_oldcode_seed1`, scratch copy of the
original tree, same `experiments/arm_lag_diagnosis.py`): **YES, identical.** `filter_hold_trace.py --compare` gives 14955 rows
compared, max abs difference 0.0 in every column group (src, tgt, out, meas, sag, tau, tauh, qfrc, lim, buf, pad, shr, susp,
held, beaker), tick times equal, episode_log text identical. The code is deterministic, so the replay mismatch below is caused by
code changes, not by noise.

**(b) Main, seed 1** (`data/logs/filter_hold/20261214_1810_seed1`): **NO match** with the original recording.

| item | first difference | size |
|---|---|---|
| base position (episode_log, NAV START) | t = 15.2 s | row 138 of episode_log |
| arm measured joint angles | t = 21.81 s (tick 3060); > 0.01 rad from 21.86 s | DRIVE phase starts 22.45 s (main) vs 23.35 s (original) |
| arm commanded joint angles (src, L1) | t = 55.04 s | max 0.178 rad |
| held mass during lift-weigh | t = 83.17 s | 0.2178 vs 0.2169 kg |
| tick count | 14881 (main) vs 14955 (original) | |

Whole-run maxima: commanded joints 0.224 rad, measured joints 0.225 rad, torque 1.37, pad 32.6 mm, shr 1.0.

Cause: main changed navigation and base motion after the arm-lag branch point (Dec 13 04:30 to 04:38 UTC): b438a67, 25880d4,
c2d5661 (NAV-40 creep), ecf8cdf (NAV-50 odometry factor 2 to 1), 00a829d (stance no-peeking), 937db9b (heading planner); plus
control_loop.py (simulated drive velocity, NAV-13; localizer base-pose source) and task_config (planner "2d", REPLAY_TOL,
FULLCHECK_PART_CFG, PERCEPTION_CFG). `src/safety_filter/*` and `src/safety_filter_plugin.py` are unchanged between da775e9 and
main (empty diff). The arm trajectory depends on the base motion, so the filter sees different inputs.

**(c) Main code, seed 1 with the final script** (`20261214_1810_seed1b`) against seed 1 (`20261214_1810_seed1`): identical
(14881 rows, max diff 0.0). The instrumentation does not change the run.

## 2. What acts, per phase (seed 1, main code, look-ahead on)

Source: `data/logs/filter_hold/20261214_1810_seed1/filter_trace_analysis.md`. One row per filter call. Status: PASS (command
unchanged), STEP_SHORTENED (push with a shortened step), KONG_PUSH (gap-rule push changed the command), HOLD (never occurred).
Arm R had no commanded motion in any PLACE phase.

| phase | calls | t (s) | status shares | acting part on arm L (share of calls) | worst pair (calls) | median shortfall (mm) | median pushed-command distance d (mm) | median stop cap (m/s) | median sent speed L (m/s) |
|---|---|---|---|---|---|---|---|---|---|
| PICK: OVER | 974 | 55.1-61.6 | PASS 0.18, STEP_SHORT 0.82 | stop cap 1.00 | head_bracket_plate\|left_link2 (535) | 4.0 | 3.67 | 0.0295 | 0.0272 |
| PLACE: OVER | 1079 | 74.0-81.2 (7.19 s) | KONG_PUSH 0.89, PASS 0.10 | stop cap 1.00 | left_link5_1\|right_finger_right (853) | 30.8 | 2.67 | 0.0236 | 0.0222 |
| PLACE: DOWN | 294 | 81.2-83.2 | KONG_PUSH 0.79, PASS 0.16 | stop cap 0.66; look-ahead stop 0.34 | hotplate\|left_held (233) | 5.1 | 3.85 | 0.0270 | 0.0134 |
| PLACE: OPEN | 51 | 83.9-84.2 | PASS 1.00 | look-ahead stop 1.00 | head_bracket_plate\|left_link1_3 (51) | 0.3 | - | - | 0.0000 |
| PLACE: LIFT | 329 | 84.2-86.4 | PASS 0.59, STEP_SHORT 0.38 | stop cap 0.98; look-ahead stop 0.02 | head_bracket_plate\|left_link1_3 (254) | 0.5 | 9.51 | 0.0550 | 0.0460 |
| PLACE: BACK | 194 | 86.4-87.7 | PASS 0.99 | stop cap 1.00 | head_bracket_plate\|left_link1_2 (84) | 0.0 | 7.83 | 0.0446 | 0.0430 |
| PLACE: HOME | 1635 | 87.7-98.6 | PASS 0.19, KONG_PUSH 0.67 | stop cap 0.88; commanded speed 0.10; no command 0.02 | left_link6\|torso (978) | 22.5 | 1.51 | 0.0161 | 0.0143 |

"Worst pair" = the pair with the largest shortfall in the push round (most frequent one per phase). Shortfall = gap-rule push
size (section 3a). Margins: robot vs robot 30 mm, hand vs hand 10 mm, arm vs world 10 mm.

Look-ahead (braking stop flag): in OVER it never fires; it fires in DOWN (34 % of calls) and in OPEN (100 %). On the right arm it
saw right_finger_right|left_link5_2 (407 OVER calls) and right_finger_right|left_link5_1 (71) but never set a stop.

## 3. The 0.022 m/s release: what sets it

The release is the braking layer's stop cap. Chain, with every constant and its source:

**(a) Gap rule (`src/safety_filter/gap_rule.py`, `GAP_RULE` in `src/safety_filter/config.py`, mode "ours", PROVISIONAL M294).**
For a pair with gap g0 above its margin m, the allowed closing speed is `approach_per_s * (g0 - m)`, with `approach_per_s = 30 /s`.
The next required gap is `required_gap_next = g0 - 30 * (g0 - m) * dt`, dt = 1/150 s. The shortfall is
`max(0, required_gap_next - gap_now)`, where gap_now is the gap after the source (raw) command. A shortfall > 0 makes the
resolver push the pair (status KONG_PUSH). Margins (config MARGINS): robot_robot 0.03 m (PROVISIONAL M288), hand_hand 0.01 m,
arm_world 0.01 m. Stop target = margin + PUSH_STOP_BEYOND_M 0.02 m (0.005 m on a work surface, PUSH_STOP_BEYOND_M_WORK). Inside the
margin the gap must grow at `min(0.05 m/s, 30 * (m - g))` (`max_grow_speed_m_s = 0.05`). In seed 1 OVER the worst shortfall fell
linearly from 64 mm (75.95 s) to 4 mm (80.95 s). The per-tick g0 was not logged, so the link from this shortfall to the pushed
command's speed is inferred, not checked number by number.

**(b) Pushed command speed.** The pushed (KONG) command moves the left arm about 0.33 to 0.45 m/s at the tool (`vs_L`), i.e.
2.2 to 3.0 mm per tick (`dist_L = vs * dt`).

**(c) Braking stop cap (`src/safety_filter/braking.py`, `BrakingLayer._stoppable_speed`).** The largest speed v (at most the hand
cap) from which the ramp can stop within `dist` at the pushed command: `stopping_distance(v, a0, a_eff, j, 0) <= dist`, with
a0 = clamp(current arm acceleration, 0, a_eff), a_eff = 0.5 m/s^2, j = 2.0 m/s^3, cushion 0. Bisection over v (60 steps) when the cap
does not fit.

**(d) Closed form (`src/safety_filter/braking_math.py`, `stopping_distance`).** With a0 = 0 and v1 = v: if v < a^2/j, then
d = v^1.5 / sqrt(j), so **v = (sqrt(j) * d)^(2/3) = (sqrt(2) * d)^(2/3)**. Here a^2/j = 0.125 m/s, so this branch holds for every
release value in these runs. Above 0.125 m/s: d = v^2/(2a) + v*a/(2j).

**Check on the data.** Re-deriving the stop cap from the logged dist and a0 with the same function gives max abs error 0.00 m/s
over the OVER calls of seeds 1, 1b and 2 (1080, 1080, 810 calls) and the commanded calls of seed 3 (1530). Plugging the median
lag d = 2.6 mm into (d) gives 0.0238 m/s. The observed release is 0.020 to 0.026 m/s and rises with d (seed 1, 76.45 s: d = 2.18 mm,
cap 0.0212 m/s; 80.95 s: d = 3.00 mm, cap 0.0262 m/s). a0 is clamped to 0 when negative.

**Constants on this path (all from `src/safety_filter/config.py` BRAKING, unless noted):**

| name | value | status |
|---|---|---|
| accel_limit_m_s2 | 0.5 m/s^2 (effective a_eff = min(0.5, bridge tool speed / dt) = 0.5) | PLACEHOLDER |
| jerk_limit_m_s3 | 2.0 m/s^3 | PLACEHOLDER |
| hand_speed_cap_m_s | 0.20 m/s (not reached in seed 1 OVER) | PLACEHOLDER |
| tick_hz | 150 (dt = 1/150 s = 6.67 ms) | config |
| GAP_RULE approach_per_s | 30 /s | PROVISIONAL M294 |
| GAP_RULE max_grow_speed_m_s | 0.05 m/s | PROVISIONAL M294 |
| margins robot_robot / hand_hand / arm_world | 0.03 / 0.01 / 0.01 m | PROVISIONAL M288 |
| PUSH_STOP_BEYOND_M | 0.02 m | PROVISIONAL M288 |

So the 0.022 m/s is set by the pushed command's per-tick distance (about 2.6 mm, from the gap-rule push) fed through the stop cap
with a_eff 0.5 and j 2.0 (both PLACEHOLDER). The gap rule sets how far the pushed command moves each tick; the braking ramp caps
the sent speed so the arm can stop before the pushed command. No single constant gives 0.022.

**Previous report's question.** The arm-lag reports (20261213_1119, 20261213_2330) said the slow release comes from a 0.022 m/s
ramp and the formula was not found. The formula is (c) and (d) above. HOLD never fired in seed 1, so the gap rule is not the direct
limit, but it sets d through the push.

## 4. What-if: braking look-ahead OFF (seed 1; script only, `check` replaced by a zero-returning stub in the wrapper)

Run: `data/logs/filter_hold/20261214_1810_seed1_nolook`.

| metric (seed 1, PLACE) | look-ahead ON | look-ahead OFF |
|---|---|---|
| OVER span | 74.00-81.19 s (7.19 s) | 73.80-80.99 s (7.19 s) |
| OVER status KONG_PUSH / PASS | 0.89 / 0.10 | 0.89 / 0.10 |
| OVER HOLD, hard clamp, override | 0 | 0 |
| OVER look-ahead stop (arm L) | 0.00 | 0.00 (stub) |
| OVER sent speed L, median (10-90 %) | 0.0222 (0.0198-0.0534) | 0.0221 (0.0198-0.0534) |
| OVER release: median d | 2.60 mm | 2.60 mm |
| OVER stop-cap formula check | max error 0 | max error 0 |
| DOWN span / look-ahead stop share | 81.20-83.16 s (1.96 s) / 0.34 | 81.00-82.88 s (1.88 s) / 0.00 |
| OPEN look-ahead stop share / commanded L | 1.00 / 1.00 | 0.00 / 0.76 |
| total filter calls | 7870 | 7837 |

Result: switching the look-ahead off does not change the OVER hold or release speed, and does not change the OVER duration (7.19 s
either way). The release is the stop cap fed by the gap-rule push, which the look-ahead does not touch. The look-ahead changes DOWN
(stop on 34 % of calls, about 0.08 s longer) and OPEN (stop on every call). The two runs diverge after NAV (call counts differ), so
the comparison is of the PLACE phases only. Not repeated for seeds 2 and 3.

## 5. Seeds 1 to 3: OVER duration and release

| run | outcome | PLACE OVER span | OVER duration | release speed L, median (10-90 %) | median d (mm) | stop-cap formula error |
|---|---|---|---|---|---|---|
| seed 1 (`20261214_1810_seed1`) | SUCCESS | 74.00-81.19 s | 7.19 s | 0.0222 (0.0198-0.0534) | 2.60 | 0 (1080 calls) |
| seed 1b, final script (`20261214_1810_seed1b`) | SUCCESS | same as seed 1 | 7.19 s | 0.0222 (same) | 2.60 | 0 (1080 calls) |
| seed 2 (`20261214_1810_seed2`) | SUCCESS | 75.40-80.79 s | 5.39 s | 0.0213 (0.0193-0.0295) | 2.61 | 0 (810 calls) |
| seed 3 (`20261214_1810_seed3`) | TIMEOUT | 72.40-87.59 s | 15.19 s, not completed | 0.0052 (0.0000-0.0384), not a steady release | 0.79 | 0 (1530 commanded calls) |

Seed 1b is bit-identical to seed 1 (section 1c). Seed 2 shows the same mechanism with a shorter OVER: the release median is 0.0213 m/s
and the worst pair is again left_link5_1|right_finger_right (327 of 810 calls), with head_bracket_plate|left_link1_3 (148) and
left_finger_left|right_finger_right (148).

Seed 2 per-phase (same method as section 2): OVER 5.39 s, d 2.61 mm, stop cap 0.0231, sent 0.0213; DOWN 1.17 s, look-ahead/stop
on the held beaker pair hotplate|left_held (121 calls), sent 0.0156; LIFT 2.09 s, head_bracket_plate|left_link1_3 (310 calls);
HOME 10.99 s, left_link7_2|torso (596 calls), sent 0.0142.

Seed 3 is not a repeat of the same episode. The grasp was lost during the pause (72.39 s, finger opening 13.4 mm, held width
37.3 mm; drop monitor), the beaker was knocked over (tilt 34 deg), and the place routine then ran on the fallen beaker. The
place OVER was not reached within 15.1 s ("77.7 mm and 8.9 deg from the waypoint"), the routine recovered to zombie pose, and the
gripper OPEN did not stop within 4 s; the routine gave up at 91.5 s. The emergency override fired once (1 call at 87.59 s; the
look-ahead reported stopping distance 16 mm against room 11.4 mm for pair left_link7_2|bench_top). The OVER stretch in seed 3 is a
push-and-stop pattern on hotplate|left_link6 (1102 calls, gap 51.9 mm, shortfall 47 mm median) and beaker|left_link5_1, not a
release at 0.022 m/s. Its numbers are not a valid comparison with the seed 1 and 2 release. The script exits 1 because the outcome
is not SUCCESS.

## 6. Runs and status

| run | folder (data/logs/filter_hold, git-ignored) | status |
|---|---|---|
| seed 1, main, look-ahead on (trace) | 20261214_1810_seed1 | done |
| seed 1, main, look-ahead off (what-if) | 20261214_1810_seed1_nolook | done |
| original code, seed 1 (determinism) | 20261214_1810_oldcode_seed1 | done, bit-identical to the original |
| seed 1, final script (kongv column) | 20261214_1810_seed1b | done, identical to seed 1 |
| seed 2, final script | 20261214_1810_seed2 | done, SUCCESS |
| seed 3, final script | 20261214_1810_seed3 | done, TIMEOUT (grasp dropped, section 5) |

Run history: queues 1 to 3 were stopped at 21:44 UTC (CAP_GB=6 admission waited for other jobs). Queue 4 was killed at 23:55 UTC:
its original-code run failed at start because the scratch copy had no submodule files (deps/); fixed by linking deps/ from ot-p4a.
Queue 5 (tmux p4a_q5, `data/logs/filter_hold/queue5_20261214.sh`) ran the remaining four episodes one at a time under
`CAP_GB=6 SIM_MAX_JOBS=2 bash experiments/run_capped.sh`; logs in `data/logs/filter_hold/20261214_1810_*_cap6.log`. Status lines:
`data/logs/filter_hold/20261214_1810_status.txt`. Analyses: `filter_trace_analysis.md` in each run folder.

Not run: the look-ahead what-if for seeds 2 and 3 (only seed 1 was asked for the what-if). No change to src/ or config. No push,
no merge.

## Needs a decision (David)

The 0.022 m/s release and the 5 to 7 s OVER duration depend on the PLACEHOLDER values accel_limit 0.5 m/s^2, jerk 2.0 m/s^3 and
hand cap 0.20 m/s: v = (sqrt(2) d)^(2/3) with d set by the push. Changing the braking constants changes the release speed and the
OVER duration directly. Left unchanged here: these are design values.
