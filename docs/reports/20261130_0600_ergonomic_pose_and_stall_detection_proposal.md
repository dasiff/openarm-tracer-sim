# Proposal: an ergonomic pose score from the robot model, and runtime stall detection (2026-11-30)

Branch `main`, local. Nothing pushed. Calculation and proposal only: no change to the stance search, the controller, or any config value. Every threshold, weight and cap below is a **decision for David**.

Written for: David (whether to add a pose score to the stance checks, and a stall detector as the backstop).

## Plain-language summary

- **The idea.** Today the stance checks treat the arm as geometry: a stance is accepted when the arm can reach and clear the objects. The real controller is a position servo with a gain and a torque limit, so a pose that is reachable on paper can stall under load. The proposal adds three numbers, computed from the robot model alone, for each arm pose: how hard gravity works each joint (against its torque limit), how far each joint is from its limits, and how well the arm can move its hand (manipulability).
- **Does it separate the failing stance?** **Not by itself.** The failing stance and its contrast (same base position, same heading, pedestal 0.078 against 0.133 m) have nearly identical static numbers at the place pose: worst-joint load 0.239 against 0.236, and manipulability 0.0217 against 0.0193. The contrast succeeded. So the static measures cannot tell those two apart. What they separate is the base position: the family at base x 0.974 (failing and contrast) scores worse on load than the default and passing-moved stances (0.236–0.239 against 0.205). A load filter at 0.22 would reject the successful contrast along with the failing stance.
- **So the stall needs the backstop.** A runtime detector that watches for a joint that holds a large error without moving would have fired on this trace at 76.8 s, about 4.6 s before the 81.4 s timeout, and did not fire on the successful contrast. Its inputs (joint error, joint speed) exist on a real arm. Motor load would **not** have caught this case: the shoulder ran at 23% of its torque range.
- **The sag cap.** The static droop the model predicts (torque divided by the position gain, mapped to the hand) is 85–125 mm and 236–305 mrad at every pose in the table, and up to 151 mm and 344 mrad across random poses. So a 40 mm, 100 mrad cap sits below the predicted static droop at every pose we looked at. Yet the logged sag correction in the stall never went above 20 mm. The model's droop and the sag layer's correction do not agree, and that must be understood before any cap is changed.

## a. The three measures, and the sag comparison

Computed from the model (`mj_forward`, `mj_jacBody` at `openarm_left_hand_tcp`) for the left arm's seven joints. The beaker's load is 0.2 kg (glass 0.1 kg + liquid 0.1 kg, from `BEAKER_CFG`), applied at the hand point, so holding torque is `tau = qfrc_bias − Jᵀ·(0, 0, −m·g)`.

- **Gravity load ratio.** For each joint, `|tau_i| / limit_i`, where `limit_i` is the actuator force range (N·m): 40, 40, 27, 27, 7, 7, 7. Reported per joint and as the worst joint. The sim's forcerange is taken as the torque limit; **to check on hardware** (the real motors' peak torque).
- **Joint-limit distance.** For each joint, `min(q − lo, hi − q) / (hi − lo)`; the smallest across joints is reported with its joint.
- **Manipulability (Yoshikawa).** `w = sqrt(det(J Jᵀ))` for the 6-D Jacobian (position in metres, orientation in radians, so the 6-D value mixes units: a scale of 1 rad per metre is implicit), and separately for position (`J_p`) and orientation (`J_r`). **Decision for David:** the length scale that makes rotation and position comparable (I used 1 m; a 0.2 m hand-to-wrist scale would change the 6-D ordering).
- **Expected static sag.** Per joint `tau_i / kp_i` (the servo's position gain: 70, 70, 70, 60, 10, 10, 10), mapped to the hand as `J · (tau / kp)`: a position norm (mm) and a rotation norm (mrad), compared with the sag cap (40 mm, 100 mrad).

## b. The stance table

Poses are the arm's joint angles from the traces: **grasp** = the tick the gripper closes; **place** = the first tick the beaker touches the hotplate. The arm's pick and place poses for each stance come from forced-stance episodes run on the current code (the recovery change does not alter these poses; no recovery was triggered before the place contact).

| stance | pedestal (m) | episode | pose | worst load (joint) | min limit fraction (joint) | manip 6-D | manip position | manip rotation | static sag (mm / mrad) |
|---|---|---|---|---|---|---|---|---|---|
| failing (0.974, 1.079) | 0.0775 | PLAN_FAILED (place drop) | grasp | 0.146 (j4) | 0.144 (j6) | 0.0152 | 0.0468 | 3.42 | 85.5 / 235 |
| | | | place | **0.239 (j1)** | 0.062 (j2) | 0.0217 | 0.0457 | 3.46 | 123.0 / 305 |
| contrast (0.974, 1.079) | 0.1334 | SUCCESS | grasp | 0.140 (j4) | 0.132 (j6) | 0.0156 | 0.0528 | 3.37 | 87.0 / 238 |
| | | | place | **0.236 (j1)** | 0.054 (j2) | 0.0193 | 0.0455 | 3.46 | 124.5 / 304 |
| default (0.869, 1.148) | 0.1334 | SUCCESS | grasp | 0.161 (j4) | 0.151 (j2) | 0.0199 | 0.0516 | 3.45 | 95.2 / 258 |
| | | | place | 0.205 (j1) | 0.081 (j2) | 0.0220 | 0.0507 | 3.46 | 109.9 / 286 |
| passing moved (0.719, 1.148) | 0.1334 | SUCCESS | grasp | 0.161 (j4) | 0.151 (j2) | 0.0199 | 0.0516 | 3.45 | 95.2 / 258 |
| | | | place | 0.205 (j1) | 0.081 (j2) | 0.0220 | 0.0507 | 3.46 | 109.9 / 285 |
| bounded probe, 2 full-check passes: (0.765, 1.110) and (0.750, 1.148) | 0.190, 0.103 | unknown | — | not computed (needs the waypoint IK of each stance) | | | | | |

The default and passing-moved rows are identical because the two stances have the same base-to-object geometry (the moved layout shifts the objects by the same 0.15 m as the base).

**Checking the static torque against the stall.** At the failing place pose, the model gives a shoulder torque of 9.6 N·m, and the servo's output in the stall balanced 9.1–9.2 N·m (`kp × error`). So the model reproduces the stall's load; the model is not off.

**Answers to the questions in 3b.**

1. **Do the measures separate the failing stance from the passing ones?** Partly. Across base families, yes: the failing stance and its contrast (base x 0.974) have a worst load of 0.236–0.239, against 0.205 for the default and passing-moved stances (a margin of about 0.03, or 15%); the joint-limit margin is 0.05–0.06 against 0.08; the 6-D manipulability is 0.019–0.022 (the passing stances are not lower). **Within the failing family, no**: the failing stance and its contrast differ by 0.003 in load, 0.008 in the limit margin, and 0.002 in manipulability. The contrast succeeds.
2. **Which measure separates best?** The worst-joint gravity load ratio, at the place pose, with a margin of about 0.03 across families (about 15%). It is the only measure that moves by more than 10% between families. It does not separate the pedestal effect at all.
3. **How big is the margin?** Load: 0.236 (contrast) against 0.205 (passing): 0.031. Limit distance: 0.054 against 0.081: 0.027. The failing stance itself is at 0.239, so the load measure would reject both the failing stance and the successful contrast at any threshold between 0.205 and 0.236. The sweep does not give a threshold that rejects the failing stance and keeps its contrast.

**Interpretation.** The stall is not a static-load effect that the model can see at these poses. The static torques are the same at the failing and the contrast place (9.6 and 9.5 N·m on the shoulder). What differs is the hand's contact with the plate (the failing hand sits 6.7 mm short of its waypoint with the beaker on the hotplate) and the elbow configuration (0.25 rad more bent in the failing run). The static measures do not see contact, and the model's joint configuration is the same kind of pose in both runs. So the ergonomic score would reduce the chance of a bad stance, but it is not a reliable filter for this failure.

## c. How to use the measures

**Where they sit in the search.** The stance search runs: draw candidates (sampler), reject candidates whose body touches the scene (the body check, cheap), then the full check (20–30 s each), then the trajectory dry run (about 20 s). The ergonomic score is computed from the model alone and costs a few milliseconds per pose (not timed in this script; estimated from its run time; **to measure**). So:

- **Filter (proposal):** after the body check, before the full check: reject a candidate whose worst gravity load ratio at grasp or place is above a threshold, or whose joint-limit margin is below a threshold. Cost: two poses per candidate (grasp and place), a few ms each; it saves full-check time on rejected candidates.
- **Ranking preference (proposal):** among candidates that pass the full check and the dry run, prefer the lowest worst-load ratio at place. This does not change which stances are accepted; it changes which one is chosen when several pass. Cost: none beyond the filter's.

**Thresholds (decisions for David):**
- Load filter: reject above **0.22** (between the passing 0.205 and the failing 0.236; this also rejects the successful contrast, so it is a conservative choice that costs stances).
- Limit filter: reject below **0.05** of the range. At these poses this rejects neither the failing stance (0.062) nor its contrast (0.054), so it does nothing useful here; the limit margin does not separate the two. The value needs David's choice on other stances, and it is not a fix for this failure.
- Ranking weight: none proposed until the 30-layout run gives data.

**Carrying over to the real arm.** These numbers depend on:
- link masses and centres of mass (from the URDF; **check against the robot's weighed parts**);
- joint torque limits (the sim's forcerange; **check the motor datasheet and the peak torque setting**);
- position gains kp (the firmware's gains; **check**);
- joint limits (the real soft and hard limits; **check**);
- the beaker's mass (0.2 kg assumed; **weigh it**), and the held object's centre.

The joint-limit distance and the manipulability are kinematic and carry over with the same joint limits and link geometry.

## d. The sag cap

**What the gravity model says.** Across 4,000 random joint configurations within the joint limits (with the beaker):
- largest predicted static sag: **151 mm** (position) and **344 mrad** (rotation); 99th percentile 129 mm and 300 mrad;
- within the bench band (hand height 0.9–1.3 m): largest **115 mm** and **275 mrad**;
- without the beaker: largest 129 mm and 273 mrad (the beaker adds little; the arm's own weight dominates).

Random configurations include poses the arm cannot take in the scene (collisions, the reach of the bench), so the largest values are an upper bound, not a workspace limit. The bench band is the relevant range.

**The problem.** At every pose in the stance table, the predicted static sag (85–125 mm) is above the 40 mm cap. The logged sag correction in the stall never exceeded 20 mm, and in the contrast about 2 mm. So the sag layer is not correcting the predicted static droop, and the cap is not what stopped it in the stall. Before a cap is set, the question is why the correction stays small: the learned correction (integral gain 3 per second, `sag_gain_per_s`) might be slow, or the gravity feedforward might cover part of the droop. **This needs to be answered first; I have not.**

**Proposed cap (decision for David).** A cap should only stop runaway correction, so set it above the largest static droop in the bench band with a margin: **150 mm and 350 mrad** (115 mm and 275 mrad plus about 30%). The current 40 mm and 100 mrad would limit a correction the model says is needed at every stance in the table. Raising the cap would not, by itself, fix the stall (the correction was not at 40 mm); it would only remove a limit that the model says is legitimate.

## e. Runtime stall detection

**The rule (proposal; thresholds are decisions for David).** During a manipulation move (any of OVER, DOWN, BACK, HOME, and the recovery moves), declare a stall when, for **2.0 s** in a row:
- the largest joint tracking error (commanded minus measured) is above **0.10 rad**, and
- the largest joint speed is below **0.01 rad/s**.

**What it does on a stall.** It ends the move early and runs the same recovery as a timeout does (the place recovery of 2026-11-30 for a place DOWN; the pick recovery otherwise), then asks the stance search for a new stance if the retries are used up. It does not wait for the segment timeout (9 s for the place DOWN).

**Signals a real arm has.** Commanded and measured joint positions (every arm has them), joint velocity (from the encoders or the measured position), and motor load (current or torque, on the motors that report it). The rule above uses the first two. Motor load is **not** used, because it did not separate this case: the shoulder ran at 23% of its torque range.

**Where it hooks in.** In the manipulation module's step check, next to the existing "not reached after N s" timeout (`src/mpvi_modules.py`, the move's settle test). It reads the same joint error and velocity the step already uses.

**Check against this case's trace.** Using the failing run's joint errors (the stall trace) and joint speeds (the pose columns in the drop trace), in the window from 72.5 s:
- **Failing (pedestal 0.0775):** the rule fires at **76.8 s** (with a 2.0 s hold). It would have fired 4.6 s before the 81.4 s timeout. (With a 1.0 s hold, at 75.8 s; with 3.0 s, at 77.8 s.)
- **Contrast (pedestal 0.1334):** the rule does **not** fire (its shoulder error falls below 0.10 rad by 79 s, and its joints are moving). No false alarm in this run.

**Caveats.** The joint speeds during the failing stall are 0.0–0.08 rad/s (not zero: the servo jitters), so a 0.01 rad/s speed threshold is tight for real encoders; **a real arm would need the threshold measured against its noise.** Only one stall and one non-stall were checked.

## f. Measuring the gap: the 30-layout run

For each layout, the run record should hold, for the chosen stance:
1. the three measures at grasp and place (worst load and its joint, limit margin, manipulability, static sag);
2. whether the stance passed the body check, the full check and the dry run;
3. the episode's outcome (SUCCESS or not) and whether a stall was declared (with the stall rule's time, if any).

Then the **false-pass rate** is one number: the stances that passed all the checks but failed the episode (or stalled), divided by the stances that passed all the checks. The run record already holds the stance-search seed (M354), so each layout is reproducible.

Recording this needs no change to the search's behaviour: the measures are computed after the stance is chosen, from the model.

## Decisions for David (summary)

1. Whether to add the ergonomic measures to the stance search, and as a filter, a ranking preference, or both.
2. The load threshold (proposed 0.22), the limit threshold (proposed 0.05), and the manipulability length scale (proposed 1 m as used here; 0.2 m suggested).
3. The sag cap (proposed 150 mm and 350 mrad), **after** the question of why the sag correction stays small is answered.
4. The stall rule: the error threshold (0.10 rad), the speed threshold (0.01 rad/s), the hold time (2.0 s), and whether it runs the recovery on the first stall or after a retry.
5. Whether a place whose beaker is already upright on the hotplate counts as complete after a release recovery (from the 2026-11-30 stall report).
6. The recovery margin (10 mm; M356).

## What was NOT done

- The bounded probe's two stances were not measured: the measures need the waypoint IK for each stance, which the calculation does not do.
- The failing stance's contrast at the place is not separated by any static measure, so the load filter cannot be tuned to keep the contrast and reject the failure. That is a finding, not a tuning gap.
- The sag layer's small correction (against the large predicted droop) is not explained.
- The filter's cost per candidate has not been timed.
- No change was made to the stance search, the controller, the sag layer, or any config value.
- Nothing was pushed.

## Technical block

- Measure script: `scratchpad/ergo/ergo_measures.py` (outside the repo); output `scratchpad/ergo/ergo.json`.
- Pose traces: `scratchpad/fix/cmp3/forced_fail/trace.csv`, `scratchpad/fix/cmp3/contrast/trace.csv`, `scratchpad/recovery/base_default/trace.csv`, `scratchpad/ergo/passing_moved/trace.csv` (all with pose columns; the passing-moved run is new: SUCCESS, 11,840 ticks).
- Force ranges (N·m): 40, 40, 27, 27, 7, 7, 7; kp: 70, 70, 70, 60, 10, 10, 10; beaker mass 0.2 kg.
- Stall rule check: stall traces `scratchpad/stall/fail2/stall.csv` and `contrast2/stall.csv`; drop traces above.
- Sag sweep: 4,000 random joint configurations within the joint limits, seed 1.


## Dated correction, 2026-11-30 (later the same day)

- **The 85–125 mm "static droop" was computed without the gravity feedforward.** The feedforward supplies the arm's own gravity torque (it matches the model's gravity term to 0.01 N·m), so the uncompensated number is not what the sag layer has to correct. With the feedforward, the arm's own gravity is cancelled, and the remaining offset is the held-mass term alone, about 0.012 rad at the shoulder (a few millimetres at the hand). That is well below the 40 mm sag cap.
- **The cap decision stands.** The sag cap stays at 40 mm and 100 mrad (David, 2026-11-30). The corrected analysis supports it.
- **The stall-detection rule proposed here is superseded.** It measured commanded-minus-measured error, which includes the feedforward offset. The adopted rule is the hand-to-waypoint one (M358), and the per-move stop tolerances (M360).
