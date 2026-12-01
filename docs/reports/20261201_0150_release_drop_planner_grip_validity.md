# Read-only checks 4d5f: release drop, planner stopping short, grip shift; validity flag (part D); timing (part E)

Date 2026-12-01. Decisions needed are marked DECISION. Nothing pushed. Changes in the repo: part D only (M362 flag, see below).

## Summary, plain language

- **A, the release drop.** When the gripper opens, the hand falls 5 to 9 mm (forced failing stance 9 mm, default 5 mm), measured from landing to the lowest point, about 0.7 s after the gripper is fully open. Just before the fingers open, the arm's command sits 6 to 9 mm *below* where the hand actually is. The arm is pushing down toward a target it cannot reach while the beaker is on the plate. When the fingers let go, the hand drops to the command. The sag correction is not the cause (under 2.5 mrad at shoulder and elbow). The held-mass feedforward is already gone by the release. The cause of the stall (command 9 mm short of the measured hand) is only partly explained: the production solver's posture term explains about 2 mm of it offline, not 9 mm.
- **B, the planner stopping short.** Offline, starting from the run's own landing command, the production solver leaves a 1.9 mm pad error at the forced stance and 3.1 mm at the contrast stance. Removing the posture cost (0.01 to 0) removes all of it. Lowering the joint margin from 10 to 5 degrees changes nothing. The old 6.6 mm figure was not reproduced offline.
- **C, grip shift.** The beaker slides about 10 mm down in the fingers during the carry (tilt up to 2.5 degrees), and creeps back about 2 mm at touchdown. Nothing else slides. The large apparent change after the release is the hand falling, not the beaker moving.
- **D, validity flag.** Implemented as a recording-only change (commit d730d83): joint speed and acceleration are now averaged over 0.1 s from the measured joint angles. Thresholds 0.25 rad/s and 1.5 rad/s^2 are PROPOSALS. The place creep cannot be made valid without making fast moves valid too (its joints chatter at the same speed as a slow transit); this is David's call.
- **E, timing.** The forced run took 219 s in total, the default run 969 s, almost all of it in the default run's stance search (829 s).

## Runs

| Run | Stance and layout | Seeds | Outcome | Log / trace |
|---|---|---|---|---|
| forced failing | moved layout, base (0.97383, 1.07854), heading -2.31524, pedestal 0.07754 m | full check 1, sampler forced | SUCCESS, landed at t = 73.43 s | `scratch/4d5f/runs/forced_20261201_010501/` |
| default | default layout, stance chosen by the search | full check 1, sampler clock | SUCCESS, landed at t = 67.75 s, stance (0.89948, 1.20095), heading -1.82410, pedestal 0.09221 m | `scratch/4d5f/runs/default_20261201_010501/` |
| verification (after the D change) | as forced | as forced | SUCCESS, same 12 733 ticks | `scratch/4d5f/runs/forced_d_20261201_013000/` |

Scratch files are outside the repo, as the brief asked: the wrapper `scratch/4d5f/trace_ext.py`, the solver checks `scratch/4d5f/b_ik.py` and `b_ik2.py`, and the outputs in `scratch/4d5f/`.

The wrapper is `experiments/drop_trace.py` (unchanged) plus extra columns: sag estimate and trim per joint, the frozen flag, arm-only and held-object feedforward per joint, commanded hand height from forward kinematics of the commanded joints, vertical contact forces on each finger and on the beaker from the hotplate, finger and beaker heights, and wall-clock timing.

## E. Timing

Measured inside the process by the wrapper (seconds).

| Run | Scene load | Stance search and plan | Episode | Trace logging inside episode | Whole process |
|---|---|---|---|---|---|
| forced failing | 5.7 | 58.0 | 158.9 | 17.8 | 219.4 |
| default | 5.3 | 828.5 | 137.4 | 16.1 | 968.5 |
| verification (forced, new flag) | 6.1 | 58.5 | 155.8 | 17.1 | 217.0 |

Settings on for all three: cameras on (the scene is loaded with cameras), per-tick trace logging (86 columns), run record on (`--keep-recording`, chunks written), checker `oracle` (the simulator's ground truth, no VLM call), the fixed plan PLAN4 (no planner call). Video: off. Rendering time is inside the episode figure and is not separated; I did not measure it. The trace logging is about 11% of the episode time.

## A. Release drop

Landed = the live-load rule fired (forced: load cue at 73.43 s, blocked cue did not fire; default: load cue at 67.75 s). Gripper fully open (at least 43 mm) at +0.34 s (forced) and +0.34 s (default). Fingers stop touching the beaker between +0.25 and +0.35 s. "Excess" below = applied servo torque minus the feedforward (arm-only gravity plus held-object term) at that joint.

**Around the open (forced failing run; time after landing):**

| t (s) | measured hand (mm) | commanded hand (mm) | command minus measured (mm) | elbow excess torque (N m) | finger grip, normal force, both fingers (N) | plate pushes beaker up (N) | gripper (mm) |
|---|---|---|---|---|---|---|---|
| 0.0 (landing) | 1092.6 | 1079.6 | -13.0 | -0.87 | 16.0 | 1.92 | 37.6 |
| +0.3 | 1092.2 | 1082.9 | -9.3 | -0.45 | 0 (fingers leaving) | 2.00 | 37.7 |
| +0.4 | 1089.2 | 1082.9 | -6.3 | (not shown) | 0 | 1.96 | 43.9 |
| +0.5 | 1085.1 | 1082.9 | -2.2 | +0.05 | 0 | 1.96 | 43.9 |
| +0.6 | 1084.0 | 1082.9 | -1.1 | +0.05 | 0 | 1.96 | 43.9 |
| +1.0 | 1083.8 | 1082.5 | -1.3 | +0.05 | 0 | 1.96 | 43.9 |

**Default run, same columns:** landing 1089.1 mm, command 1079.3 (-9.8); +0.3 s: 1088.9, 1083.1 (-5.8), elbow excess -0.25 N m, fingers still gripping (16.0 N); +0.5 s: 1085.2, 1083.1 (-2.1), excess -0.03, fingers released; +1.0 s: 1084.4, 1082.0 (-2.4), excess -0.04.

**Size of the drop.** From landing to the lowest point: forced 8.9 mm (lowest 1083.7 mm, 1.06 s after landing); default 4.9 mm (lowest 1084.2 mm at 1.12 s). The brief's 6 to 11 mm: the forced run is inside it, the default run is below it.

**Upward motion after touchdown.** No upward motion before the open (forced: 0.4 mm down; default: 0.2 mm down). After the drop both runs rebound: forced +3.6 mm at the end of the window (1.34 s after landing), default +4.5 mm at the same point.

**Sag correction.** Frozen from landing to about +0.65 s (the held-mass ramp and then the open hold), so it holds the beaker-era value for that time. Largest estimate over the window, shoulder (joint 2) and elbow (joint 4): forced 0.8 and 0.4 mrad, default 1.1 and 2.4 mrad; joint 1 reaches 4.5 mrad in the default run; wrist joints 5 to 7 reach up to 13 mrad (about 1 mm at the hand). It is not the cause of the 9 mm.

**Held-mass term.** The held-object feedforward is 0.62 N m at the elbow before landing, and zero by +0.3 s (the 0.3 s ramp-out, M363). So at the release the feedforward carries only the arm's own weight.

**Live load.** 1.3 N before landing, about 0 from landing on (forced: 0.01 N at landing, -0.94 N at +0.3 s, 0.07 N by +0.5 s). It is not used for the release.

**Is the arm leaning on the beaker just before the open? Answer.** Yes in the command and in the torque: the command sits 6 to 9 mm below the measured hand and the elbow servo is pushing down with 0.25 to 0.45 N m at +0.3 s. The cause is the "hold here" command: the landing hold asks the solver for the measured pad pose, but the command stops about 9 mm short of it (forced) and about 6 mm short (default). Breakdown:
- Not the sag correction (small, frozen).
- Not the held-mass term (gone by +0.3 s).
- Posture term: offline, the same production solver with posture cost 0.01 stops 1.9 mm short of the measured pad (the run's stall is 9.3 mm at the hand's tool point, a different point, so the comparison is approximate), and converges exactly with posture cost 0. Its steady command also differs from the run's by about 35 mrad at the elbow. So the posture pull explains part of the stall, not all of it. **The rest (about 7 mm at the hand) is not explained.** Candidates I did not test: the safety filter or another command layer between the solver and the motors, or joint friction in the wrist joints (their tracking error is 10 to 13 mrad at landing). That needs a targeted run (DECISION: whether to chase it next).
- The load path into the beaker is not visible in the logs. The fingers' vertical force (sum of the normal and friction components along world up) is under 0.5 N throughout, and no other body touches the beaker. So the lean reaches the beaker by a route the trace does not capture. I did not verify the finger force sign independently; the plate reading is correct (it equals the beaker's weight, 1.96 N).

**Proposal: "unload before open" (PROPOSAL; algorithm choice for David).**
1. After the ramp-out ends, set the hold command to the measured joints (the solver's `reset`), so the command equals the measured position. This changes the hold: the command is no longer allowed to sit at the creep-end offset. Expected effect: the commanded-minus-measured gap goes to about 0, the elbow excess goes to about 0, and the drop at release disappears (at most a few mm, the same as the posture offset).
2. Open only when, for 0.2 s: the shoulder and elbow excess torque (applied minus arm-only gravity, from measured joints via the existing `torques_arm_only`) is within ±0.1 N m, and the commanded hand is within 2 mm of the measured hand. Signals are real-arm signals: measured torque and measured joints.
3. The sag correction: no reset is needed for the release (its shoulder and elbow estimates are under 2.5 mrad). A reset at open would be cleaner. DECISION.

**Posture cost (DECISION).** The place's hold uses the same posture term as the transit. Setting it to 0 at the hold would remove the posture offset seen in B. It is a change to the solver's cost, so it needs David's decision (it affects the home-pose pull everywhere the solver runs; a hold-only change is the smaller option).

## B. Why the planner stopped short

Offline solves with the production solver (`MinkArm.step`, daqp, the 10 degree joint margin, posture cost 0.01, the 8 mm furniture clearance as mink's collision limit). Start: the run's command at landing (measured joints plus the logged per-joint tracking error). Target: HOLD = measured pad pose at landing; DOWN = that pad xy at the planned set-down height 1.0883 m (the planned xy is not logged, so the landing xy stands in for it).

**Forced failing stance (pedestal 0.0775):**

| Variant | Target | Pad error (mm) | Active constraint at the solution | Closest furniture contact (mm) |
|---|---|---|---|---|
| production (margin 10, posture 0.01) | HOLD | 1.86 | none at a limit; posture pull | 33 |
| joint margin 5 deg | HOLD | 1.86 | same | 33 |
| posture cost 0 | HOLD | 0.00 | none | 32 |
| margin 5 + posture 0 | HOLD | 0.00 | none | 32 |
| production | DOWN | 1.91 | posture pull | 28 |
| joint margin 5 deg | DOWN | 1.91 | same | 28 |
| posture cost 0 | DOWN | 0.00 | none | 27 |
| margin 5 + posture 0 | DOWN | 0.00 | none | 27 |

Joint distances from the hard limit at the production DOWN solution (degrees, joints 1 to 7): 120.4, 11.7, 72.1, 55.7, 76.6, 39.6, 87.7. Joint 2 (shoulder) is nearest; it is 1.7 degrees from the 10 degree margin boundary, so the margin is not active. Furniture: the closest pair is the right finger against the hotplate, 28 mm, far outside the 8 mm limit, so collision clearance is not active.

**Contrast stance (pedestal 0.1334), same world targets (DOWN only; the first pass, from the landing joints):**

| Variant | Pad error (mm) | Joint margin at the solution |
|---|---|---|
| production | 3.12 | joint 2 at the 10 degree margin (slack 0.0): margin active |
| joint margin 5 deg | 3.10 | not active (posture still pulls) |
| posture cost 0 | 0.00 | joint 2 at the margin (slack 0.0) |
| margin 5 + posture 0 | 0.00 | not active (joint 2 2.3 degrees inside) |

Reading. The posture cost is what leaves the residual in both stances; the joint margin is not, except that at the contrast stance the 10 degree margin becomes a second limit once the posture cost is 0. The 6.6 mm of the old failing case is not reproduced: the offline residual is 1.9 mm at the failing stance and 3.1 mm at the contrast. The contrast stance's residual is larger because its pad sits 56 mm higher at the start (the higher pedestal) while the DOWN target is fixed in the world, so the arm must travel further. The earlier stall figure is therefore only partly explained by the posture term. The furniture distance in the first pass printed 1000 mm, which is not a measurement (the first script only looked for penetrating contacts); the contrast case has no furniture distance.

Limits of this check. The offline start is the run's command, the target is the measured pad (not the true planned waypoint), and the scene is rebuilt from the trace (the base height is the settled 0.1527 m; the forward kinematics at landing agree with the trace to 0.6 mm in height and about 3 mm in xy).

## C. Grip shift at touchdown

Beaker bottom relative to the finger bodies (the finger body origin, not the fingertip; the bottom is the bounding-box corner of the beaker, so approximate under tilt). Negative = bottom below the finger body. A change in this value is the beaker sliding in the grip.

**Forced failing run:**

| t (s) | event | bottom minus finger body (mm) | beaker tilt (deg) |
|---|---|---|---|
| 62.3 | grip closes (16 N total normal) | -53.9 | 0.56 |
| 66.3 | lift begins | -53.8 | 0.70 |
| 67.3 | | -55.4 | 2.09 |
| 71.3 | peak tilt in the carry | -66.6 | 2.50 |
| 73.1 | 0.3 s before landing | -64.2 | 0.74 |
| 73.43 | landing | -62.0 | 0.65 |
| 74.07 | 0.3 s after the open | -54.1 | 0.02 |

**Default run:** 58.3 s grip closes at -53.4 (tilt 1.00); 62.3 s lift starts -53.2 (1.25); 64.3 s -57.1 (0.41); 66.3 s -62.3 (1.21); 67.3 s -61.8 (0.66) at landing; 68.3 s -53.3 (0.02) after the open.

**Reading.** During the carry the beaker slides down about 10 mm (forced) and 9 mm (default) relative to the fingers, while the tilt peaks at 2.5 degrees (forced) and 1.3 (default). At touchdown the forced run's beaker creeps back up about 2 mm relative to the fingers; for the default run I have no sample at touchdown itself (the nearest, 0.45 s before, is -61.8 mm). Nothing slides up or tilts at touchdown beyond that. After the open the change of about 8 mm is the fingers moving down, not the beaker: the beaker's height is constant to 0.5 mm (1.0279 m) from landing to the end of the window.

Caveat. The grip is not a fixed point: the 10 mm slide happens during the carry, not at touchdown. Whether that slide is a grip-geometry effect or a real slip is not separated by these columns.

## D. Validity flag (recording only, M362)

**Change (commit d730d83).** `src/held_load_valid.py` (new): per arm, each joint's net change over the last 0.1 s divided by 0.1 s (signed, so joint chatter cancels), and the change of that speed over 0.1 s as the acceleration; the flag is valid while the largest joint speed is at most 0.25 rad/s and the largest joint acceleration at most 1.5 rad/s^2. It uses only measured joint angles. `src/control_loop.py` uses it in the recorder call (the old flag used the simulator's raw joint speed and acceleration). `src/task_config.py`: window 0.1 s (decided by David's request), thresholds PROPOSALS. `experiments/held_load_valid_test.py` (8 checks, all pass). `experiments/run_tests.sh` lists the test (commit 3b19225). M362 has a dated note.

**Why these thresholds.** The creep is not still: during the place creep the hand is blocked and nearly stationary, but the joints chatter at 0.13 to 0.26 rad/s (the arm re-adjusts against the beaker). That is the same order as a slow transit, so no speed threshold separates the creep from fast moves cleanly. Fraction valid, forced run, left arm (from the trace, using the same definition):

| Speed threshold (rad/s) | Acceleration threshold (rad/s^2) | Held still (63 to 66 s) | Carry (70 to 72.5 s) | Creep (73.1 to 73.4 s) | Hold after landing (73.5 to 74.2 s) | Pick approach (52.5 to 58 s) |
|---|---|---|---|---|---|---|
| 0.10 | 1.0 | 100% | 17.6% | 17.4% | 77.4% | 8.6% |
| 0.20 | 1.5 | 100% | 27.4% | 73.9% | 85.8% | 20.3% |
| **0.25** | **1.5** | 100% | 34.0% | 91.3% | 88.7% | 29.8% |
| 0.30 | 1.5 | 100% | 41.2% | 100% | 88.7% | 47.2% |
| 0.30 | 2.0 | 100% | 41.2% | 100% | 100% | 49.6% |

Chosen PROPOSAL: 0.25 rad/s and 1.5 rad/s^2. The trade-off: at 0.30 the creep is fully valid but fast moves are 40 to 50% valid; at 0.25 the creep is 91% valid and the fast moves 30 to 34% valid. DECISION for David.

**Verification in the recorded run (both arms, the recorded flag, `held_load_valid`).**

| Phase | Left arm valid | Right arm valid |
|---|---|---|
| held still, after grasp (63 to 66 s) | 100.0% | 100.0% |
| carry / place OVER (70 to 72.5 s) | 34.3% | 100.0% |
| place DOWN creep (73.1 to 73.4 s) | 91.3% | 100.0% |
| hold after landing (73.5 to 74.2 s) | 88.7% | 100.0% |
| pick approach / lift (52.5 to 58 s) | 29.8% | 100.0% |
| whole run | 79.5% | 93.9% |

The left-arm numbers agree with the offline grid. The right arm is idle in this run (it stays at home), so its figures say little about its own held runs. I have not run a held run with the right arm active.

**Unchanged control.** The verification run's trace matches the earlier forced run in all 86 non-timing columns: the flag changes the recording only.

## Not changed, and what I did not check

- No change to the release logic, the sag layer, the solver, the grip or the place. Only the recorded flag (part D), its config values, the new module and test, and the suite list.
- Pipeline outputs: the baselines (`experiments/baselines/`, `data/cc_baseline/`) and the full suite were not run. The control trace is byte-identical in the 86 non-timing columns for the forced run; the default run was not repeated.
- Nothing pushed. Local commits: d730d83 (part D code, config, test, M362 note), 3b19225 (suite list), and the commit that adds this report and the progress entry.
- Commit rule note: the brief said no commits in parts A to C. CLAUDE.md asks for the report to be written and committed before it is sent; I committed the report only (documentation), after parts A to C were finished.

## Decisions for David (summary)

1. Hold command at the place's landing: keep the posture offset or set the command to the measured joints (PROPOSAL: measured joints).
2. Open condition ("unload before open"): excess torque within ±0.1 N m and command within 2 mm for 0.2 s (PROPOSAL).
3. Posture cost at the hold: 0.01 (keep) or 0 for the hold only (PROPOSAL: hold only).
4. Validity thresholds: 0.25 rad/s and 1.5 rad/s^2 (PROPOSAL), or 0.30 and 2.0 to make the creep fully valid.
5. Whether to chase the unexplained ~7 mm of the hold stall (candidates: the safety filter or another command layer, wrist friction).
6. Sag correction reset at the release (optional; the estimate is small).

## Technical block

- Forced stance command: `drop_trace.py --layout moved --force-stance 0.9738250442598457 1.078537389040925 -2.3152417899411613 0.07753746406062677 --fullcheck-seed 1 --keep-recording` (via `scratch/4d5f/trace_ext.py`).
- Default: `--layout default --fullcheck-seed 1 --keep-recording`, sampler clock.
- Trace: 150 Hz control ticks, 12 733 (forced) and 11 911 (default). Segment changes at 50.8 s (pick), 69.4 s (place) for the forced run.
- Sign convention checked: `plate_up_N` is +1.96 N after landing (the beaker's weight, 0.2 kg).
- Feedforward: `ArmGravityFeedforward.torques` (arm-only plus held object, `src/gravity_ff.py`); held term = total minus `torques_arm_only`.
- Sag layer: `SagLayer` (`src/sag_layer.py`); its `est`, `dq`, `open_hold`, and the held-mass ramp freeze were logged through the instance registered at construction.
- Solver: `MinkArm` (`src/mink_arm.py`), `step()` integrates the command by the solver's velocity times dt; posture task on the arm's 7 joints at cost 0.01; collision limit on the links 3 to 7, hand and fingers against the bench and the hotplate at 8 mm.
- Offline solve: `scratch/4d5f/b_ik.py` (first pass) and `b_ik2.py` (second pass, start from the run's landing command); results in `scratch/4d5f/b_ik2_results.json`.
- Timing: per-run `timing.json` in `scratch/4d5f/runs/*/`.
- Flag code: `src/held_load_valid.py`; M362 dated note in `docs/mpvi_decisions.md`.
- Terms: feedforward (the torque predicted to hold the arm against gravity before any error builds up); sag correction (a learned offset that cancels the droop under load); posture cost (weight of a term that pulls the solver toward the home pose); joint margin (the distance kept from each joint's limit); daqp (the quadratic-programming solver mink uses); mink (the differential-kinematics library used by `MinkArm`); AABB (axis-aligned bounding box); mrad (milliradian, 0.001 rad).
