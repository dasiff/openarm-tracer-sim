# Safety-filter braking constants from a sim measurement (Dec 14 run, item 4; branch p4a2-braking)

Date: 2026-12-15 (UTC). Worktree /home/vboxuser/projects/ot-p4a2, branch p4a2-braking from main dbbc47e. Rows M810 to M814 (PROVISIONAL).
Status: step 1 (measurement) done, step 2 (constants) done and committed, step 3 (seed 1 rerun) done and it FAILS the place,
step 4 (filter tests) CANCELLED by the manager at 05:18 (section 5); split test done (section 6). No merge, no push.

## Summary

- The sim arm reaches a hand peak deceleration of 1.35 to 2.6 m/s^2 and a peak jerk of 58 to 445 m/s^3 in a stop command (150 Hz
  ticks). The stop response scales with the speed before the stop (decel about 9 to 14 times the speed, a stop time constant of about
  0.07 to 0.11 s), so a fixed "achievable" number is a floor, not a property of the arm.
- Constants set to 80 % of the smallest hand value: accel_limit 0.50 to **1.08 m/s^2**, jerk_limit 2.00 to **46.4 m/s^3** (both
  PROVISIONAL, M810 and M811). Hand cap 0.20 m/s kept (M813).
- **Seed 1 PLACE OVER fails with the new constants.** The rerun ends TIMEOUT: HOLD (post-push shape re-check) on the hotplate pair
  for 303 of 614 OVER calls, the place completion check fails at 85.07 s. The control run with the old constants on the SAME code
  is SUCCESS with OVER 7.19 s and release 0.0218 m/s, so the failure comes from the constants, not from main's changes.
- Recommendation: do not merge the constants as they are. David to choose (section "Needs a decision").

## 1. Measurement (experiments/arm_decel_measure.py)

Method (full text in the script header): bare robot model (no beaker, no scene objects, no contacts); base held still; arm targets
written to data.ctrl as the control loop does (bridge samples at 50 Hz, linear between samples, clipped to the joint range, plus
the gravity feedforward tau_ff / kp per 150 Hz tick). Each move runs for 0.5 s at constant joint speed, then a step stop at a bridge
sample. Tool point = left link 7 origin (the filter's tool point). Derivatives: finite differences at 150 Hz (primary, the filter's
rate), 750 Hz (reference) and the filter's 5-tick window. Peak values within 0.3 s after the stop command.

Poses: zombie (home_q_left, TASK_CFG) and PLACE OVER of seed 1 (left joints at t = 74.0 s, tick.csv of 20261214_1810_seed1).
Runs: each of the 7 joints alone at 0.3 rad/s; joints 1 to 4 together and all 7 together at 0.3 and 0.5 rad/s (0.5 = bridge cap).
Run folder: data/logs/arm_decel/20261215_0327_measure (git-ignored). Run through run_capped, CAP_GB=4.

Hand (tool point), 150 Hz unless marked (full table: section 1a):

| pose | move | cruise (m/s) | peak decel (m/s^2) | peak jerk (m/s^3) |
|---|---|---|---|---|
| zombie | joints 1-4, 0.3 rad/s | 0.123 | 1.35 | 58.0 |
| zombie | joints 1-4, 0.5 rad/s | 0.216 | 2.42 | 230 |
| zombie | all 7, 0.3 rad/s | 0.123 | 1.36 | 60.7 |
| zombie | all 7, 0.5 rad/s | 0.216 | 2.43 | 180 |
| PLACE OVER s1 | joints 1-4, 0.3 rad/s | 0.170 | 1.54 | 161 |
| PLACE OVER s1 | joints 1-4, 0.5 rad/s | 0.294 | 2.58 | 426 |
| PLACE OVER s1 | all 7, 0.3 rad/s | 0.171 | 1.51 | 140 |
| PLACE OVER s1 | all 7, 0.5 rad/s | 0.296 | 2.55 | 445 |

Over the 8 hand runs: peak decel min 1.35, median 1.98, max 2.58 m/s^2; peak jerk min 58.0, median 171, max 445 m/s^3.
At 750 Hz the minimum is 1.36 m/s^2 and 71 m/s^3 (the 150 Hz jerk is the smaller and is used).

Joints, single-joint moves at 0.3 rad/s (zombie / PLACE OVER): peak decel 2.2 to 4.3 / 2.2 to 3.9 rad/s^2; peak jerk 79 to 175 /
114 to 142 rad/s^3. Full per-joint table: section 1a. Joint values are NOT used by the filter (its ramp is at the tool point).

### 1a. Full table (150 Hz primary; 5-tick = the filter's window; 750 Hz = reference)

| pose | run | what | cruise | peak decel 150 Hz | peak jerk 150 Hz | decel 5-tick 150 Hz | peak decel 750 Hz | peak jerk 750 Hz |
|---|---|---|---|---|---|---|---|---|
| zombie | J1 | joint | 0.296 rad/s | 3.62 | 146.7 | 3.54 | 3.64 | 212.3 |
| zombie | J2 | joint | 0.300 rad/s | 4.31 | 174.9 | 4.14 | 4.34 | 251.7 |
| zombie | J3 | joint | 0.276 rad/s | 3.57 | 112.1 | 3.52 | 3.57 | 288.0 |
| zombie | J4 | joint | 0.288 rad/s | 2.81 | 78.6 | 2.78 | 2.82 | 240.5 |
| zombie | J5 | joint | 0.291 rad/s | 2.23 | 134.9 | 2.16 | 2.24 | 216.9 |
| zombie | J6 | joint | 0.295 rad/s | 2.34 | 121.2 | 2.29 | 2.37 | 190.4 |
| zombie | J7 | joint | 0.298 rad/s | 2.55 | 124.9 | 2.48 | 2.56 | 180.9 |
| zombie | hand_prox_0.3 | hand (tool point) | 0.123 m/s | 1.35 | 58.0 | 1.33 | 1.36 | 74.1 |
| zombie | hand_prox_0.5 | hand (tool point) | 0.216 m/s | 2.42 | 230.4 | 2.39 | 2.43 | 296.7 |
| zombie | hand_all_0.3 | hand (tool point) | 0.123 m/s | 1.36 | 60.7 | 1.34 | 1.37 | 71.4 |
| zombie | hand_all_0.5 | hand (tool point) | 0.216 m/s | 2.43 | 179.9 | 2.39 | 2.44 | 235.2 |
| place_over_seed1 | J1 | joint | 0.292 rad/s | 3.37 | 113.4 | 3.30 | 3.39 | 206.7 |
| place_over_seed1 | J2 | joint | 0.296 rad/s | 3.88 | 142.4 | 3.77 | 3.91 | 215.7 |
| place_over_seed1 | J3 | joint | 0.278 rad/s | 3.26 | 117.2 | 3.22 | 3.27 | 254.9 |
| place_over_seed1 | J4 | joint | 0.292 rad/s | 2.78 | 82.4 | 2.74 | 2.78 | 228.9 |
| place_over_seed1 | J5 | joint | 0.289 rad/s | 2.24 | 142.1 | 2.17 | 2.25 | 230.5 |
| place_over_seed1 | J6 | joint | 0.293 rad/s | 2.34 | 118.6 | 2.28 | 2.37 | 196.0 |
| place_over_seed1 | J7 | joint | 0.297 rad/s | 2.54 | 125.0 | 2.47 | 2.55 | 182.7 |
| place_over_seed1 | hand_prox_0.3 | hand (tool point) | 0.170 m/s | 1.54 | 161.3 | 1.53 | 1.55 | 213.6 |
| place_over_seed1 | hand_prox_0.5 | hand (tool point) | 0.294 m/s | 2.58 | 425.7 | 2.56 | 2.59 | 1055.5 |
| place_over_seed1 | hand_all_0.3 | hand (tool point) | 0.171 m/s | 1.51 | 139.5 | 1.50 | 1.52 | 200.1 |
| place_over_seed1 | hand_all_0.5 | hand (tool point) | 0.296 m/s | 2.55 | 445.4 | 2.53 | 2.56 | 1004.1 |

Limits of the measurement: one stop command per move (a step stop, the hardest the bridge can send; a smooth ramp needs less).
Gripper ctrl held at 0, no held beaker (0.2 kg not in the model), no base reaction (base held), 50 Hz bridge only, one direction per
joint. Sim numbers, not hardware. The minimum is taken as "achievable" because the peak decel grows with speed: the minimum is the
value the arm reaches at every speed measured (0.12 to 0.30 m/s).

## 2. Constants (step 2)

| constant (src/safety_filter/config.py BRAKING) | was | now | feeds | rule |
|---|---|---|---|---|
| accel_limit_m_s2 | 0.50 (PLACEHOLDER) | 1.08 (PROVISIONAL, M810) | a_eff = min(accel, bridge tool speed / dt); the bridge allows 45 m/s^2, so a_eff = 1.08 | 80 % of 1.352 (smallest hand peak decel, 150 Hz) |
| jerk_limit_m_s3 | 2.00 (PLACEHOLDER) | 46.4 (PROVISIONAL, M811) | JerkRamp, the stop distance formula, the stop cap | 80 % of 58.0 (smallest hand peak jerk, 150 Hz) |
| hand_speed_cap_m_s | 0.20 | 0.20 (kept, M813) | hand cap, approach ceiling | unchanged |

Rule (M812): the constants are 80 % of the smallest hand value over the measured poses and move patterns. Joint values are not used.
Changing them changes the stopping distance and the stop cap (v = (sqrt(j) d)^(2/3) for small d, the same closed form as in
docs/reports/20261214_2356_filter_hold_trace.md section 3), so the release speed at the gap-rule push rises with j.

## 3. Seed 1 PLACE OVER rerun (step 3)

Command: `CAP_GB=6 SIM_MAX_JOBS=2 bash experiments/run_capped.sh data/logs/filter_hold/20261215_0333_seed1_braking_cap6.log python experiments/filter_hold_trace.py --seed 1 --out data/logs/filter_hold/20261215_0333_seed1_braking`
(alone at 6 GB; waited about 40 min for the slot). Control: the same command with `--set-braking accel_limit_m_s2=0.5 --set-braking jerk_limit_m_s3=2.0`
(new option, a control-run switch only; default unchanged), run 20261215_0414_seed1_oldconst.

| run | NAV DRIVE start | PLACE OVER span | OVER duration | OVER release (sent speed L, median, calls with motion) | HOLD calls in OVER | outcome |
|---|---|---|---|---|---|---|
| 4a reference (older main, report 20261214_2356) | 22.5 s | 74.00 to 81.19 s | 7.19 s | 0.0222 m/s | 0 | SUCCESS |
| control: old constants, this code | 24.4 s | 74.90 to 82.09 s | 7.19 s | 0.0218 m/s (10-90 %: 0.020 to 0.053) | 0 | SUCCESS |
| new constants, 1.08 / 46.4 | 35.9 s | 80.00 to HOLD at 82.03 s; place fails at 85.07 s | not completed (OVER ends in HOLD) | 0.031 m/s median of 134 moving calls; max 0.089 m/s; no steady release | 303 of 614 | TIMEOUT |

Reading of the new run (trace tables from `filter_hold_trace.py --analyze`, data/logs/filter_hold/20261215_0333_seed1_braking/filter_trace_analysis.md):
- HOLD reason SHAPE_RECHECK (the post-push shape re-check), pair hotplate|left_link7_2 (314 OVER calls), then left_link7_1 and
  left_palm_2. HOLD gap at the held pose 39 mm to 32 mm (worst_gap_m); the resolver shortfall was about 0.12 m at the HOLD calls.
  So the hand stops about 3 to 4 cm above the hotplate and never gets to PLACE DOWN.
- The sent speed is 0 during HOLD, so the "release speed" is not a steady value in this run.
- The divergence starts earlier: NAV DRIVE begins at 35.9 s in the new run, 24.4 s in the control (both on this code). The
  filter trace begins at PICK, so what changes the NAV timing is NOT traced. Not diagnosed.
- Why the pushes grew with the faster ramp is NOT diagnosed here (the trace logs shortfalls, not the per-tick push sizes).

Not measured separately: whether accel or jerk alone causes the failure (two more 6 GB runs would be needed).

## 4. Hold distance, release speed and OVER duration: answer for the manager's question

- Hold distance: the new constants make the filter HOLD the hand 32 to 39 mm from the hotplate pair during OVER (no hold in the
  control). The place does not complete.
- Release speed: no steady release (median of the moving calls 0.031 m/s, max 0.089 m/s, against 0.0218 m/s in the control).
- OVER duration: not comparable (the run ends in HOLD; the control is 7.19 s, the same as the 4a reference).

## 5. Filter tests (step 4): NOT DONE at the time of writing (05:20 UTC)

Queue: tmux session p4a2_tests (script in the worker's scratch folder), summary data/logs/filter_braking_tests/20261215_0333_summary.txt,
one log per test in the same folder. Set: the 30 safety_filter_*_test scripts and four_doors_guard_test, `python experiments/<name>.py`
through run_capped (CAP_GB=4; safety_filter_spec_test and safety_filter_sequential_push_test at CAP_GB=6, alone), 150 s between runs.
The queue has been waiting since 04:16 UTC for a 4 GB slot: other workers hold the 8 GB budget (two or more jobs at a time), so the
first test (four_doors_guard_test) was not admitted in an hour. It keeps running on its own; the summary lists the exit code of each.
The change per test is therefore NOT known yet. No expectation was edited.

Because the seed 1 place already fails with the new constants, the tests are for the record only until David decides on the constants.


## 6. Split test (manager request, 05:19 UTC): which constant causes the seed 1 failure

Step 4 (filter tests) was CANCELLED by the manager (constants will not merge); its queue (tmux p4a2_tests) was stopped at 05:18.
Split runs, one after the other, alone at CAP_GB=6, 150 s apart, through the new `--set-braking` control path (no src change):

- (a) accel 1.08, jerk 2.00: `data/logs/filter_hold/20261215_0518_split_a` (log `_split_a_cap6.log`)
- (b) accel 0.50, jerk 46.4: `data/logs/filter_hold/20261215_0518_split_b` (log `_split_b_cap6.log`)
Status file: `data/logs/filter_hold/20261215_0518_split_status.txt`. Meta of each run confirms the constants used (filter_trace_meta.json).

| run | outcome | NAV DRIVE | PLACE OVER span | OVER duration | OVER release (sent speed L, OVER calls) | HOLD calls in OVER | hold distance (gap, worst pair) |
|---|---|---|---|---|---|---|---|
| (a) accel 1.08, jerk 2.00 | TIMEOUT (place completion check failed at 98.7 s) | 35.9 s | 83.6 to 97.8 s, ends in OVER (no PLACE DOWN) | 14.2 s, not completed | median 0.003 m/s (p10 0.001, p90 0.029, max 0.11); arm nearly stalled | 21 of 2129 (1 %), all SHAPE_RECHECK at 84.07 to 84.21 s | 23 to 15 mm to bench_top|left_link6 and beaker|left_link7_1; NOT the hotplate pair |
| (b) accel 0.50, jerk 46.4 | SUCCESS | 22.7 s | 71.1 to 75.0 s | 3.9 s (old constants: 7.19 s) | median 0.046 m/s (p10 0.041, p90 0.088, max 0.11) on all 585 calls | 0 | none |
| reference: both old (0.50 / 2.00), control on this code | SUCCESS | 24.4 s | 74.9 to 82.1 s | 7.19 s | median 0.022 m/s | 0 | none |

Reading:
- The jerk limit alone is the source of the faster OVER and the higher release (0.046 against 0.022 m/s, the expected effect of the
  stop cap at a 46.4 jerk limit). With that change alone the place succeeds (run b).
- The accel limit alone (1.08, with jerk 2.00) is the source of the failure: the arm creeps in OVER (median 3 mm/s) for 14 s, the
  place never reaches PLACE DOWN and the run times out. Only 21 HOLD calls, so the failure is a stall, not a hold.
- The hotplate hold distance was not logged in (a): the HOLD pairs there are bench and beaker pairs. Per-tick hand-to-hotplate
  distance is not in the trace; not measured.
- NAV DRIVE shifts with accel 1.08 (35.9 s against 24.4 s): the accel limit moves the staging (NAV START to DRIVE, not traced).
- Both runs stay on this code (main dbbc47e plus the constants branch); only BRAKING values differ.

Needs a decision (update): the accel limit is the one to change. Options: keep accel 0.50 with jerk 46.4 (run b succeeds; the
release and OVER change), or find an accel value between 0.50 and 1.08 that does not stall (not tested; a sweep would cost one
6 GB run each). The worker's recommendation: take accel 0.50 with jerk 46.4 if David accepts the faster OVER, and test a middle
accel value separately before any change.

## Needs a decision (David)

1. The two constants: keep 1.08 / 46.4 (seed 1 place fails, a HOLD to fix separately), lower one of them (a test of accel alone or
   jerk alone is needed first), or revert to 0.50 / 2.00 and keep the measurement as a note. The worker recommends not merging the
   current values.
2. The 80 % rule and the choice of the smallest value over speeds (M812).
3. The seed 1 NAV timing change (DRIVE 24 s to 36 s with the new constants): the filter trace does not cover NAV; the cause is open.

## Files

- experiments/arm_decel_measure.py (new, measurement); experiments/filter_hold_trace.py (new option --set-braking, control runs only)
- src/safety_filter/config.py (BRAKING accel_limit_m_s2, jerk_limit_m_s3); docs/mpvi_decisions.md (M810 to M814); docs/design_plan.md (section 16, item 15); docs/progress.md
- Data (git-ignored): data/logs/arm_decel/20261215_0327_measure; data/logs/filter_hold/20261215_0333_seed1_braking (+ _cap6.log);
  data/logs/filter_hold/20261215_0414_seed1_oldconst (+ _cap6.log); data/logs/filter_braking_tests/ (step 4 logs)
