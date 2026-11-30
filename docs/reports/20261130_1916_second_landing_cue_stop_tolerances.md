# Second landing cue, per-move stop tolerances, and follow-ups (2026-11-30)

Branch `main`, local. Nothing pushed. Commits: item 1 `963e14e` (M360), item 2 `4d7fc90` (M361), item 5 `505b193`; this report and the item 6 corrections are the last commit.

Written for: David (the second landing cue, the stop tolerances, and the six runs).

## Plain-language summary

- **Second landing cue (item 1).** The place can now also end when the hand is blocked. During the creep below the target, if the measured hand has stopped (under 2 mm/s) while the commanded hand is more than 3 mm below it, for 0.2 s, the beaker counts as landed. Either cue ends the place; the first to fire is logged. In the six runs the load cue fired first in every run, and the blocked cue never fired.
- **Per-move stop tolerances (item 2).** A hand that has stopped (under 2 mm/s for 0.5 s) short of its waypoint is now accepted if it is within the move's stop tolerance: 15 mm for transit moves, 5 mm for the pick approach. Outside the tolerance, a hand still stopped after 2 s is a stall, and the existing recovery runs. Place DOWN has no distance rule: landing cues only, and before landing a stopped hand is a stall at any distance. This replaces the flat 10 mm of M358.
- **The six runs (item 3).** All six succeed. No stall fired. Four "stopped short, accepted" events occurred, all about 3 mm short. The landing times moved by up to 0.7 s in three runs, because the accepted stops changed the timing of the moves before the place.
- **Recording check (item 4).** A short recorded run saved `arm_torque` (84 × 14) and `held_load` (84 × 2), and both read back. The held-load values are not sane during fast motion (about −35 N while a joint is driven hard, against 0 at rest with nothing held). The estimate is only trustworthy when the arm is still or moving slowly. The landing rule runs in the slow creep, where it is reliable.
- **Target-mode test (item 5).** 16 of 16. The ramp-shape checks run with the sag layer off; the recording and replay checks keep its default.
- **Records (item 6).** The sag cap stays at 40 mm and 100 mrad. Dated corrections are added to reports `20261130_0500` and `20261130_0600`. Open items are recorded below.
- **Why the gripper opens about 1 s after landing (item 7, read-only).** See the last section.

## Item 1: the second landing cue (M360)

- **Blocked cue.** Active only during the creep (after the target is reached). It holds when the measured hand's vertical speed is below 2 mm/s and the measured hand is more than 3 mm above the commanded hand, both for 0.2 s.
- **Logging.** At landing the log says `first cue: load` or `first cue: blocked`, with both cue times. The blocked cue time is `None` if it never fired.
- **Result in the six runs.** The load cue fired first in all six. The blocked cue never fired. Per run, the load-cue time (the other cue's time is "not fired" in every run):

| run | landed (s) | first cue | blocked cue |
|---|---|---|---|
| default | 68.77 | load | not fired |
| contrast | 73.10 | load | not fired |
| forced failing | 73.43 | load | not fired |
| moved, seed 650575485 | 73.43 | load | not fired |
| moved, seed 4071112586 | 68.62 | load | not fired |
| moved, seed 3450283791 | 71.77 | load | not fired |

The blocked cue did not fire in any run. I have not checked why in detail; the likely reason is that the load falls to 30% before the creep has moved the commanded hand 3 mm below the measured hand.

## Item 2: per-move stop tolerances (M361)

**Rule.** When the hand (from the measured joints) has stopped (speed under 2 mm/s, from `hand_stall_speed_m_s`) for `stop_dwell_s` (0.5 s), short of its waypoint:
- within the class tolerance, and the move's time has run out, and the orientation is within the existing tolerance: the segment is accepted and continues. The distance is logged.
- outside the class tolerance, still stopped after `hand_stall_dwell_s` (2 s): STALL, and the existing recovery runs.

Arrival is unchanged: the existing test (within 3 mm, settled) is still the first check.

**Segment list and classes.** Every move segment in the manipulation module, with its class:

| segment | where in the code | class | tolerance |
|---|---|---|---|
| pick OVER (approach over the bench, the pick's first move) | `plan_pick`, first move | pick approach (flagged, see below) | 5 mm |
| pick DOWN (approach down to the grasp) | `plan_pick` | pick approach | 5 mm |
| pick IN (final approach to the grasp height) | `plan_pick` | pick approach (flagged) | 5 mm |
| pick UP (lift after the grasp) | `plan_pick` | transit | 15 mm |
| pick BACK (retreat from the pick) | `plan_pick` (end of the plan) | transit | 15 mm |
| pick HOME (to home) | `plan_pick` (end of the plan) | transit | 15 mm |
| place OVER (over the hotplate) | `plan_place` | transit | 15 mm |
| place DOWN (set down onto the hotplate) | `plan_place` | place DOWN: landing cues only | none |
| place LIFT (straight up after the release) | `plan_place` | transit | 15 mm |
| place BACK (retreat after the release) | `plan_place` | transit | 15 mm |
| place HOME | `plan_place` | transit | 15 mm |
| recovery BACK (back out after a failure) | `recover()` | transit | 15 mm |
| recovery HOME | `recover()` | transit | 15 mm |

The joint-only home step (kind `joints`) and the gripper steps (`close`, `open`) have no waypoint, so they are not checked.

**Flagged, not guessed.**
- **Pick OVER** is classed as pick approach (5 mm). It is the first move over the bench before the grasp, so it may be a transit move. Please confirm.
- **Pick IN** (the last 5 cm or so, down to the grasp height) is classed as pick approach. It may need its own class.
- **Orientation** is still checked within the existing tolerance for accepted stops. Only the distance was relaxed, as the brief asked.

**Stop events (item 3 runs).** Four, all about 3 mm short, all accepted:

| run | segment | class | distance (mm) | tolerance (mm) |
|---|---|---|---|---|
| contrast | pick IN | pick | 3.0 | 5 |
| forced failing | pick UP | transit | 3.1 | 15 |
| moved, seed 650575485 | pick UP | transit | 3.1 | 15 |
| moved, seed 3450283791 | pick IN | pick | 3.1 | 5 |
| moved, seed 3450283791 | pick UP | transit | 3.1 | 15 |

(M361 says three events; the correct count is five, in four runs. The table above is the record.)

These events are a real change from before: the old arrival test needed 3 mm exactly, and a hand stopping at 3.0 to 3.1 mm waited for the move timeout. Now it continues at once. Whether that is the intended behaviour is for David to confirm.

## Item 3: the six runs

Same six runs as before: same seeds, full-check seed 1, each run in its own folder (`scratchpad/landing/runs4/`), drop_trace logging on.

| run | outcome | landed (s) | first cue (other cue's time) | hand z at landing vs target (m) | stop events | STALL | beaker final x, y (m); tilt | how it differs from the last report |
|---|---|---|---|---|---|---|---|---|
| default | SUCCESS | 68.77 | load (blocked: not fired) | 1.0811 vs 1.0825 | none | no | 0.802, 0.660; 0.02° | none (same landing time) |
| contrast | SUCCESS | 73.10 | load (blocked: not fired) | 1.0929 vs 1.0888 | pick IN, 3.0 mm | no | 0.653, 0.660; 0.02° | landing 0.49 s earlier (73.59 → 73.10): the pick IN stop was accepted |
| forced failing | SUCCESS | 73.43 | load (blocked: not fired) | 1.0929 vs 1.0883 | transit UP, 3.1 mm | no | 0.651, 0.659; 0.01° | landing 0.30 s earlier (73.73 → 73.43): the UP stop was accepted |
| moved, seed 650575485 | SUCCESS | 73.43 | load (blocked: not fired) | 1.0929 vs 1.0883 | transit UP, 3.1 mm | no | 0.651, 0.659; 0.01° | the same as the forced failing run (same stance) |
| moved, seed 4071112586 | SUCCESS | 68.62 | load (blocked: not fired) | 1.0811 vs 1.0824 | none | no | 0.651, 0.659; 0.02° | none (same landing time) |
| moved, seed 3450283791 | SUCCESS | 71.77 | load (blocked: not fired) | 1.0826 vs 1.0843 | pick IN, 3.1 mm; transit UP, 3.1 mm | no | 0.652, 0.658; 0.02° | landing 0.68 s earlier (72.45 → 71.77): two stops accepted before the place |

Every run succeeded and ended with the beaker upright on the hotplate. The default and seed 4071112586 runs have the same landing time and no accepted stops (I compared landing times and events, not the full traces). The three runs with an accepted stop before the place landed earlier.

## Item 4: recording check

A short recorded run (84 ticks, scripted joint 3 move, sag layer on) saved and read back:
- `arm_torque`: shape (84, 14), every row finite. Row 0 (no motion): left joints 0.09, −0.05, 0.00, −0.03, 0.00, 0.06, −0.01; right joints 0.07, 0.00, −0.03, 0.00, −0.06, 0.01 (N·m).
- `held_load`: shape (84, 2). At tick 0 (nothing held): (0.00, 0.00) N. During the joint 3 move: about −35 N (left) against −0.005 N (right).
- **Sanity.** The arm torques are sane at rest. The held-load estimate is not sane during the fast joint 3 move: the arm's own acceleration (joint 3 servo torque about −12 N·m) dominates it. The landing rule uses the estimate only during the slow creep, where it gave the same landing as the forced runs before. Any use of the estimate outside that slow phase needs a motion guard. This is for David to decide.

## Item 5: target-mode test

`experiments/target_mode_test.py` now switches the sag layer off only for the ramp-shape runs (cases 1 to 5, including the hold step). The recording and shape checks and the replay use a separate default-sag run. Result: **16 of 16** (`scratchpad/landing/tests2/target_mode_test.log`).

## Item 6: records

- **Sag cap.** Unchanged: 40 mm and 100 mrad (David, 2026-11-30). The corrected analysis supports it.
- **Dated corrections.** Added to `20261130_0500_stall_check_and_recovery_fix.md` (the 0.13 rad was the feedforward offset; the stall was a commanded-pose stop 6.6 mm above the waypoint) and `20261130_0600_ergonomic_pose_and_stall_detection_proposal.md` (the 85–125 mm droop ignored the feedforward; its stall rule is superseded).
- **Open items recorded.**
  - Camera-based check after release: to be built with the pipeline work (David, 2026-11-30). Not added.
  - Under VLA control there are no waypoints, so stuck detection needs a no-progress rule. To design later.

## Item 7 (read-only): why the gripper opens about 1 s after landing

- **What waits.** The open is a command that the open-catch helper (`src/open_catch.py`) holds. When the hold is caught (the hand is holding the beaker), it starts the held-mass ramp-out: the held-mass value ramps from the weighed load to zero over `held_mass_ramp_s` (1.0 s, PICK_PLACE_CFG). The gripper is commanded open only when the ramp has finished (`hmr.finished`).
- **Why.** The feedforward still assumes the beaker's weight in the hand. A ramp takes the assumed weight out gradually, so the arm's gravity command does not step when the weight leaves the hand.
- **Is it needed?** Possibly not after landing. The beaker's weight has already moved to the plate, so the feedforward's assumed weight is already wrong and a shorter ramp would be closer to reality. The step would be small (about 0.2 kg, or 1.6–2.1 N, on the shoulder joint), but I have not measured the effect on the arm. Changing the ramp length is a decision for David, and I have not changed it.

## Test results (all exit 0)

`target_mode_test` (16 of 16), `orchestrator_retry_test`, `mpvi_retry_sim_test`, `place_back_lift_test`, `place_theta_logic_test`, `open_catch_test`, `held_mass_ramp_test`, `weigh_helper_test`, `weight_reading_timing_test`, `grasp_lift_test`, `command_bridge_test`.

## Decisions for David

1. **Stop tolerances (PROPOSALS):** transit 15 mm, pick approach 5 mm, stopped for 0.5 s.
2. **Second cue (PROPOSALS):** blocked speed 2 mm/s, gap 3 mm, dwell 0.2 s.
3. **Pick OVER and pick IN** classes (flagged above).
4. **Accepted stops at 3 mm** change the timing before the place: confirm this is wanted.
5. **Held-load estimate** outside the slow creep (the motion guard).
6. **Held-mass ramp-out length** (item 7).
7. **Camera check after release** (open item; with the pipeline work).

## Proposal values (all)

| name | value | status |
|---|---|---|
| `place_floor_m` | 0.015 m | PROPOSAL (M357) |
| `landing_drop_frac` | 0.70 | PROPOSAL (M357) |
| `landing_dwell_s` | 0.2 s | PROPOSAL (M357) |
| `place_creep_m_s` | 0.04 m/s | PROPOSAL (M357) |
| `landing_block_speed_m_s` | 0.002 m/s | PROPOSAL (M360) |
| `landing_block_gap_m` | 0.003 m | PROPOSAL (M360) |
| `landing_block_dwell_s` | 0.2 s | PROPOSAL (M360) |
| `stop_tol_transit_m` | 0.015 m | PROPOSAL (M361) |
| `stop_tol_pick_m` | 0.005 m | PROPOSAL (M361) |
| `stop_dwell_s` | 0.5 s | PROPOSAL (M361) |
| `hand_stall_speed_m_s` | 0.002 m/s | PROPOSAL (M358) |
| `hand_stall_dwell_s` | 2.0 s | PROPOSAL (M358) |
| `recovery_contact_margin_m` | 0.010 m | PROPOSAL (M356) |

Removed: `hand_stall_err_m` (0.010 m, M358), replaced by the per-class tolerances.

## What was NOT changed

- The sag cap, the sag layer, the bridge, the gravity feedforward, the held-mass ramp length, the stance search, the recovery, and every existing configuration value (including the gripper-stop keys `stall_speed_m_s` and `stall_dwell_s`).
- Nothing was pushed.

## Technical block

- Commits: `963e14e` (item 1, M360), `4d7fc90` (item 2, M361), `505b193` (item 5), and the report and item 6 corrections (the last commit).
- Files: `src/mpvi_modules.py` (landing_update with the blocked cue; move_class; the stop check), `src/task_config.py` (PICK_PLACE_CFG: landing_block_*, stop_tol_*, stop_dwell_s; hand_stall_err_m removed), `experiments/target_mode_test.py` (sag switch), `docs/mpvi_decisions.md` (M360, M361), the two earlier reports (dated corrections).
- Runs: `scratchpad/landing/runs4/{default,contrast,forced_fail,moved_seed650575485,moved_seed4071112586,moved_seed3450283791}/trace.csv`, logs alongside.
- Recording check: `scratchpad/landing/recording_check/short/` (recording with `arm_torque` (84, 14) and `held_load` (84, 2)).
