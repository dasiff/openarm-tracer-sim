# Stall check of the forced failing stance, and the recovery fix (2026-11-30)

Branch `main`, local. Nothing pushed. Commits: item 2 recovery fix `5e0c10c` (decision row M356); this report is item 1's commit. Item 3 is a separate proposal report.

Written for: David (where the stall came from, and the recovery change you approved).

## Plain-language summary

- **Item 1, stall check (read-only).** The arm's shoulder, elbow and wrist hold a steady error of about 0.13, 0.08 and 0.08 rad from 74 s to 81 s. The sag correction did not reach its cap (largest 20 mm against 40 mm, and 69 mrad against 100 mrad). No motor was near its torque limit (the highest use was 23% of its range, on the shoulder). The bridge made no clamps and no shrink in the stall window, and the safety filter is off by default. So the stall was none of the sag cap, motor saturation, or the bridge or filter. What is left is a steady position error under load, while the hand sits 6.7 mm short of its place waypoint with the beaker resting on the hotplate.
- **Item 2, recovery fix (approved).** When a place DOWN fails and the beaker rests on the hotplate, the gripper now opens first, then the arm retracts. A beaker held in the air keeps its grip, as before. In the forced failing stance, the beaker is left on the hotplate, upright (tilt 0.02°), 1.1 mm from the hotplate centre. The plan then stops at the next step, because the hand holds nothing and a grounding failure is not retried. The default-layout run and the contrast run are byte-identical to before, so the recovery did not trigger there. The four recovery and pick-place tests exit 0.

## Item 1: the stall window, both runs

Both runs use the same forced stance family (base at (0.974, 1.079), heading −2.315 rad). The failing run has pedestal 0.0775 m; the contrast has 0.1334 m. Samples every 0.5 s, from the stall-check trace (read-only throwaway script outside the repo):

- **Sag** = the sag layer's hand-space correction: `|Cp|` in mm (cap 40 mm), `|Cr|` in mrad (cap 100 mrad).
- **Util** = each arm joint's actuator force divided by its force range (`j1`–`j7`: 40, 40, 27, 27, 7, 7, 7 N·m); 1.0 would be saturated.
- **Err** = the commanded position minus the measured position, per joint, in rad (`j1`, `j4`, `j7` shown; the worst joint is `j1` at each sample in both runs).
- **Bridge** = the command bridge's clamp and shrink counters, read from the module's own counters.

**Failing (pedestal 0.0775):**

| t (s) | sag Cp / Cr | util j1 / j4 / j7 | err j1 / j4 / j7 (rad) | bridge clamp / shrink count |
|---|---|---|---|---|
| 74.0 | 1.9 mm / 9.8 mrad | 0.23 / 0.17 / 0.11 | −0.132 / +0.075 / −0.080 | 738 / 71 |
| 75.0 | 1.1 / 7.6 | 0.23 / 0.16 / 0.10 | −0.129 / +0.074 / −0.069 | 738 / 71 |
| 76.0 | 4.1 / 15.1 | 0.22 / 0.16 / 0.09 | −0.127 / +0.072 / −0.062 | 738 / 71 |
| 77.0 | 7.1 / 24.8 | 0.22 / 0.16 / 0.08 | −0.125 / +0.070 / −0.055 | 738 / 71 |
| 78.0 | 10.1 / 34.8 | 0.22 / 0.15 / 0.07 | −0.123 / +0.069 / −0.049 | 738 / 71 |
| 79.0 | 13.1 / 44.9 | 0.21 / 0.15 / 0.06 | −0.121 / +0.068 / −0.042 | 738 / 71 |
| 80.0 | 16.1 / 55.0 | 0.21 / 0.15 / 0.05 | −0.120 / +0.066 / −0.035 | 738 / 71 |
| 81.0 | 19.0 / 65.0 | 0.21 / 0.14 / 0.04 | −0.118 / +0.064 / −0.030 | 738 / 71 |
| 81.5 | 20.5 / 69.9 | 0.21 / 0.15 / 0.06 | −0.121 / +0.067 / −0.040 | 738 / 72 |

**Contrast (pedestal 0.1334):**

| t (s) | sag Cp / Cr | util j1 / j4 / j7 | err j1 / j4 / j7 (rad) | bridge clamp / shrink count |
|---|---|---|---|---|
| 74.0 | 2.0 mm / 9.6 mrad | 0.22 / 0.16 / 0.11 | −0.128 / +0.072 / −0.076 | 738 / 104 |
| 75.0 | 1.9 / 9.4 | 0.21 / 0.15 / 0.08 | −0.121 / +0.066 / −0.057 | 738 / 104 |
| 76.0 | 1.4 / 6.5 | 0.21 / 0.16 / 0.04 | −0.124 / +0.081 / −0.017 | 738 / 104 |
| 77.0 | 1.6 / 7.5 | 0.22 / 0.15 / 0.05 | −0.125 / +0.068 / −0.033 | 738 / 104 |
| 78.0 | 1.6 / 10.0 | 0.20 / 0.15 / 0.05 | −0.107 / +0.081 / −0.032 | 738 / 105 |
| 79.0 | 1.8 / 12.5 | 0.18 / 0.14 / 0.06 | −0.098 / +0.068 / −0.044 | 738 / 105 |
| 80.0 | 2.1 / 13.7 | 0.14 / 0.14 / 0.06 | −0.069 / +0.075 / −0.041 | 738 / 105 |
| 81.0 | 2.4 / 12.2 | 0.08 / 0.15 / 0.09 | −0.035 / +0.073 / −0.064 | 738 / 105 |
| 81.5 | 2.2 / 10.6 | 0.06 / 0.15 / 0.10 | −0.022 / +0.072 / −0.074 | 738 / 105 |

**Window summary (74.0–81.4 s, 1,111 ticks):**

| measure | failing | contrast |
|---|---|---|
| largest sag Cp / Cr | 20.2 mm / 68.9 mrad | 2.5 mm / 13.9 mrad |
| ticks at the sag cap (40 mm or 100 mrad) | 0 | 0 |
| largest util per joint j1…j7 | 0.23, 0.02, 0.04, 0.17, 0.01, 0.01, 0.11 | 0.22, 0.02, 0.05, 0.17, 0.06, 0.02, 0.11 |
| ticks with util at or above 0.98 | 0 | 0 |
| largest error per joint j1…j7 (rad) | 0.132, 0.010, 0.013, 0.075, 0.008, 0.005, 0.080 | 0.128, 0.011, 0.020, 0.088, 0.051, 0.031, 0.076 |
| bridge clamps in the window | 0 | 0 |
| bridge shrink updates in the window | 0 | 1 |

The bridge's smallest shrink factor (0.082) occurred before the window and is the same in both runs. The safety filter's mode is "off" by default, and the logs show no filter events. The end-of-run log line for the bridge reads "0 events" in the failing run.

## Item 1 conclusion

- **(a) Sag cap:** not the cause. The correction is far from its cap in the whole window (no tick at the cap; largest 20 mm of 40 mm, and 69 mrad of 100 mrad). It does grow steadily during the stall (about 2.5 mm per second in hand space), but it does not close the error. The contrast's correction stays near 2 mm.
- **(b) Motor torque:** not the cause. The largest use in the window is 23% of the force range, on the shoulder. No joint reaches 98%. The servo output equals kp × error (70 × 0.13 rad = 9.1 N·m on the shoulder, against 0.23 × 40 = 9.2 N·m measured): the arm is at a static equilibrium with the servo, not saturated.
- **(c) Bridge and safety filter:** not the cause. No clamp and no shrink in the window in the failing run; one shrink update in the contrast run. The safety filter is off and has no events.
- **(d) Which joints carry the 0.13 rad:** the shoulder (joint 1) at −0.12 to −0.13 rad, the elbow (joint 4) at +0.07 rad, and the wrist (joint 7) at −0.03 to −0.08 rad. The error is steady across the window (it is not growing), and the hand is stationary.
- **(e) Contrast:** its shoulder error is the same at 74 s (−0.13 rad) and falls to −0.02 rad by 81.5 s, when the arm moves on to release and retract. Its sag stays near 2 mm. Its tracking recovers; the failing stance's does not.

**Conclusion.** The stall is a steady position error under gravity load, not a saturation, a cap, or a bridge or filter effect. The hand sits 6.7 mm short of the place DOWN waypoint with the beaker resting on the hotplate: the beaker's weight (1.96 N) is supported by the plate (the hotplate force reads 1.9–2.1 N from 74 s on). The arm pushes toward the waypoint, and the servo error persists. The sag correction grows but too slowly to matter within the 9 s timeout.

**Caveat.** The static gravity torque at this pose (item 3) is 9.6 N·m on the shoulder, which matches the 9.1–9.2 N·m balance above. So the model's static load explains the error's size. What it does not explain is why the contrast, at the same base and heading, does not stall: the static load at its place is also about 9.5 N·m. The difference is in the contact with the plate and the hand's position (see the item 3 report), not in the static torque.

## Item 2: the recovery fix

**What changed** (`5e0c10c`, `src/mpvi_modules.py` and `src/task_config.py`, decision row M356):

- A helper `beaker_on_place_surface()` tests whether the beaker's bottom (its body origin) is within `recovery_contact_margin_m` (10 mm, my proposal, not decided) of the hotplate's top face (`plate_top_z`).
- `recover()` now puts an OPEN step first when the failed primitive is a place, the hand holds the beaker, and the beaker is on the place surface. The OPEN step waits until the fingers reach the open position (the existing `stall_done` test), then the arm retracts. A beaker held in the air keeps its grip, as before.
- **Sim-only information:** the contact test uses the beaker's pose from the world model (the simulation's ground truth) and the plate height from the scene model. Real-robot equivalent: the beaker's height from perception against the plate's height from the scene model, or the hand's measured load dropping as the beaker lands.

**Checks:**

| run | outcome | byte-identical to before | recovery triggered |
|---|---|---|---|
| default layout held run (sampler seed 4071112586) | SUCCESS, 11,861 ticks | yes (`trace.csv`) | no |
| contrast (pedestal 0.1334, forced) | SUCCESS, 12,708 ticks | yes (`trace.csv`, against `cmp3/contrast`) | no |
| forced failing stance (pedestal 0.0775) | PLAN_FAILED, 13,413 ticks | no (expected: the recovery changed) | yes: OPEN at 90.8 s |

**Forced failing stance, the outcome:**
- **On the hotplate:** yes, resting on it, supported by the plate (contact force 1.96 N against the beaker's weight 1.96 N; no finger contact after the release).
- **Upright:** yes, tilt 0.02°.
- **Position against the target:** the beaker's centre is at (0.6508, 0.6603) m; the hotplate's centre is at (0.650, 0.660) m (the moved layout), so 1.1 mm from the target.
- **Plan:** PLAN_FAILED at segment 4 (place): "the object to place (beaker) is not the one in the left hand (the hand holds nothing)". The orchestrator does not retry a grounding failure. So the plan does not finish, although the beaker is where it should be. This is a separate gap: after a release recovery, a place with the beaker already upright on the hotplate should count as complete. That is a proposal for David (below).

**Tests (all exit 0):** `orchestrator_retry_test`, `mpvi_retry_sim_test`, `place_back_lift_test`, `place_theta_logic_test`.

## Decisions for David

1. **Recovery margin:** 10 mm for "resting on the plate" (my proposal). Confirm or change.
2. **After a release recovery:** should a place whose beaker is already upright on the hotplate count as done, instead of failing at the grounding step? This changes the plan's outcome for these cases.
3. **Sag layer and ramps** (from the 2026-11-30 ramp work): unchanged; still a decision.

## What was NOT changed

- The stance search, the sag layer, the bridge, the safety filter, and all configuration values (except the new recovery margin, which is a proposal).
- Nothing was pushed.
- The item 1 checks were read-only: the stall traces were made by a throwaway script outside the repo.

## Technical block

- Commit: `5e0c10c` (item 2: `src/mpvi_modules.py`, `src/task_config.py`, `docs/mpvi_decisions.md` M356).
- This report: item 1's commit (`docs/reports/20261130_0500_stall_check_and_recovery_fix.md`).
- Scratchpad (outside the repo): stall traces `scratchpad/stall/fail2/stall.csv`, `scratchpad/stall/contrast2/stall.csv`; byte-check traces `scratchpad/recovery/base_default/trace.csv` (before), `scratchpad/recovery/after_default/trace.csv` (after), `scratchpad/fix/cmp3/contrast/trace.csv` (contrast before), `scratchpad/recovery/after_contrast/trace.csv` (after), forced after-fix trace `scratchpad/recovery/after_forced_fail/trace.csv`.
- Force ranges (N·m), `j1`–`j7`: 40, 40, 27, 27, 7, 7, 7. Position gains kp: 70, 70, 70, 60, 10, 10, 10.
- Bridge counters: `control_loop.BRIDGE_CLAMP` and `BRIDGE_SHRINK` (module-level).


## Dated correction, 2026-11-30 (later the same day)

The item 1 numbers above stand (the sag correction, the motor use, the bridge and the filter). Two conclusions are wrong:

- **The "0.13 rad steady error under load" is the gravity feedforward offset, not a tracking error.** The logged `ctrl − q` includes the feedforward term `tau_ff / kp` (about −9.4 N·m / 70 ≈ −0.13 rad on the shoulder). The true tracking error, commanded position minus measured position after removing the feedforward, is at most 0.017 rad on every joint in both runs (see the torque breakdown, 2026-11-30).
- **The stall was a commanded-pose stop, not a servo droop.** The commanded pose stopped about 6.6 mm above the DOWN waypoint, and the servo followed it. The waypoint itself was reachable (about 2 mm above the lowest pad height possible with the beaker on the plate).

The "stall-window" numbers in the tables are correct as logged; only their interpretation above is corrected.
