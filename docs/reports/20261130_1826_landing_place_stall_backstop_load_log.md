# Landing-based place, stall backstop, load signal in the run records (2026-11-30)

Branch `main`, local. Nothing pushed. Commits: `0f63572` and `da2a93b` (item 1), `a5baffe` (item 2), `23c84e7` (item 3); decision rows M357, M358, M359.

Written for: David (how a place now ends, the item 4 runs, and every PROPOSAL value).

## Plain-language summary

- **How a place ends now.** The place's DOWN move ends when the beaker has landed, not when the hand reaches a height. Landed means the live held load (the hanging weight estimated from the motors' torques, minus the arm's own gravity) has dropped to 30% of the weighed load and stayed there for 0.2 s (its mean over that window). Until then the hand creeps below its target at 4 cm/s, at most 15 mm below it. When landing is seen, the hand holds where it is, the gripper opens about 1 s later, and the held-mass ramp-out starts at that open. Before this change the ramp-out started when the hand reached the target within 5 mm.
- **The forced failing stance now succeeds.** It lands at 73.7 s with the hand 4.6 mm above its target, and the beaker finishes upright (0.02° tilt), 1 mm from the hotplate centre.
- **All six item 4 runs succeed.** Default, contrast, forced failing, and three moved-layout seeds. In every run the beaker lands, the gripper opens, and the beaker finishes upright and on the hotplate. The runs differ from before in one way: landing ends the place, so the hand may now stop slightly above or below its old target (within about 5 mm).
- **The stall backstop never fired in any run.** On the old forced failing trace (before landing), the stuck hand was 6.6 to 6.7 mm from its waypoint, below the 10 mm bound. So the rule would not have fired there either. It is a backstop for other stalls.
- **The load signal is in the records.** Arm torques and the live held load are now stored per tick in the run record. Nothing reads them yet. Whether a saved recording actually contains them has not been checked yet (see "Not yet verified").
- **The camera-based success check.** After release there is no camera-based check of upright and on-target in these runs. The completion check is the simulator's ground-truth check, which I have not changed. The camera checker (`checker="vlm"`) exists for the pipeline, but it is not used here. I have not added a sim-only check.

## What each run did (item 4)

All runs: `drop_trace` logging on, full-check seed pinned to 1 (so forced stances reproduce), and each run in its own folder under `scratchpad/landing/runs3/`.

| run | outcome | landed (s) | hand z at landing (m) | target z (m) | hand minus target (mm) | live load before landing (N, weighed) | live load after landing, 0.1–0.5 s (N) | gripper open (s) | beaker final x, y (m); tilt |
|---|---|---|---|---|---|---|---|---|---|
| default (sampler seed 4071112586) | SUCCESS | 68.77 | 1.0811 | 1.0825 | −1.4 | 1.06 (2.09) | 0.52 | 69.78 | 0.802, 0.660; 0.02° |
| contrast (pedestal 0.1334) | SUCCESS | 73.59 | 1.0932 | 1.0890 | +4.2 | 1.00 (1.67) | 0.31 | 74.60 | 0.653, 0.660; 0.02° |
| forced failing (pedestal 0.0775) | SUCCESS | 73.73 | 1.0934 | 1.0888 | +4.6 | 0.92 (1.59) | 0.28 | 74.74 | 0.651, 0.659; 0.02° |
| moved, sampler seed 650575485 (the failing stance) | SUCCESS | 73.73 | 1.0934 | 1.0888 | +4.6 | 0.92 (1.59) | 0.28 | 74.74 | 0.651, 0.659; 0.02° |
| moved, sampler seed 4071112586 | SUCCESS | 68.62 | 1.0811 | 1.0824 | −1.3 | 1.12 (2.08) | 0.50 | 69.63 | 0.651, 0.659; 0.02° |
| moved, sampler seed 3450283791 | SUCCESS | 72.45 | 1.0825 | 1.0841 | −1.6 | 0.90 (1.55) | 0.47 | 73.46 | 0.652, 0.658; 0.02° |

- **Hand height against the old target.** The target is the DOWN waypoint (the same as before). The hand lands within ±5 mm of it in every run. The two runs that land below target (−1.3 and −1.4 mm) creep past it before the load drops.
- **Load estimate before and after.** The estimate drops from roughly the weighed load to about 0.3 N once the beaker is on the plate. The after-landing value is at the 30% threshold, not well below it. The decay takes about 0.5 s, so landing is seen at the edge of the rule.
- **Held-mass ramp-out.** It starts with the caught open, which is the same tick as landing. The gripper opens command 1.01 s after landing in all six runs, and the ramp-out finishes within that second.
- **Stall backstop.** No `STALL` line in any run.

## What changed in the code (and what I found while testing)

- **First version (commit `0f63572`).** The landing test required every live-load sample in the last 0.2 s to be below the threshold. The live load is noisy (about ±1 N), so default, contrast and the moved seed 4071112586 failed at the floor without landing, even though the load was falling.
- **Fixes (commit `da2a93b`).**
  1. The landing test is now the mean of the live load over the last 0.2 s.
  2. The floor counts as reached only when the measured hand is there. Before this, the creep command reached the floor while the beaker was still settling, and the hand was physically stopped by the beaker above it.
  3. Landing holds the measured hand position, not the creeping command.
  4. The DOWN timeout now also applies while waiting for a landing (it had been unreachable there).
- **Item 2 (commit `a5baffe`).** The hand-to-waypoint stall rule (below). The commanded-minus-measured error is not used, because it holds the feedforward offset.
- **Item 3 (commit `23c84e7`).** Logging only; no control output changes.

## Decisions for David (every PROPOSAL value)

| name | value | where | meaning |
|---|---|---|---|
| `place_floor_m` | 0.015 m | PICK_PLACE_CFG | the place DOWN may go this far below its target before it fails |
| `landing_drop_frac` | 0.70 | PICK_PLACE_CFG | landed when the live load is 70% below the weighed load (so ≤ 30% of it) |
| `landing_dwell_s` | 0.2 s | PICK_PLACE_CFG | the window over which the mean must hold |
| `place_creep_m_s` | 0.04 m/s | PICK_PLACE_CFG | the descent speed below the target |
| `hand_stall_err_m` | 0.010 m | PICK_PLACE_CFG | the hand is more than this from its waypoint (from the measured joints) |
| `hand_stall_speed_m_s` | 0.002 m/s | PICK_PLACE_CFG | the hand moves slower than this |
| `hand_stall_dwell_s` | 2.0 s | PICK_PLACE_CFG | both conditions hold this long |

Earlier proposal values still stand: `recovery_contact_margin_m` 0.010 m (M356). The existing gripper-stop keys `stall_speed_m_s` (0.002) and `stall_dwell_s` (0.3) are unchanged; they are a different test.

Decisions still open (for David, not implemented):
- **The camera check after release.** The place's completion check is the simulator's ground-truth check. The brief asked for a camera-based check of upright and on target; it does not exist in these runs. A camera check would be a new component (the VLM checker, `src/mpvi_vlm.py`, exists but is not used for the place). I propose adding it, not a sim-only check.
- **The landing threshold margin.** The live load settles at the 30% threshold, so a noisier real arm would land late or not at all. A threshold of 40% or a longer dwell is possible. This is a decision for David.

## Stall backstop (M358)

- **Rule.** A move segment fails with `STALL` when the pad centre (from the measured joints) is more than `hand_stall_err_m` from its waypoint, and the pad moves more slowly than `hand_stall_speed_m_s`, both for `hand_stall_dwell_s`. The existing recovery then runs (it opens the gripper if the beaker rests on a surface).
- **Scope.** Move segments only. Gripper, held and home steps have no waypoint and are not checked. A landed place is not checked (its DOWN ends at landing).
- **Old failing trace.** The pre-landing forced failing run stopped 6.6 to 6.7 mm from its DOWN waypoint. Below the 10 mm bound, so the rule would not have fired.
- **Item 4 runs.** No `STALL` line in any of the six runs.

## Load signal in the records (M359)

- **Recording (`src/run_record.py`, the episode and demonstration recordings).** Per tick, two new chunk arrays:
  - `arm_torque`, shape (T, 14): the applied joint torques, N·m. Left arm's 7 joints, then the right arm's 7. These are the motors' torques (the measured torques on the real arm).
  - `held_load`, shape (T, 2): the live hanging load at the left and right hand, N. It is `live_held_weight` (the applied joint torques minus the arm's own gravity; no held-object term; no simulation contact force).
- **Loader.** `load_run` returns both arrays (None for older recordings).
- **Trace tool (`experiments/drop_trace.py`).** Adds `live_load_N` and `applied_tau_j1` to `applied_tau_j7`.
- **Not verified yet.** I have not confirmed that a saved recording contains the two new arrays. The drop trace keeps only the recording's metadata, and no recording was kept from these runs. The next step is a short recorded run and a read of its chunk files.

## Test results (all exit 0)

`orchestrator_retry_test`, `mpvi_retry_sim_test`, `place_back_lift_test`, `place_theta_logic_test`, `open_catch_test`, `held_mass_ramp_test`, `weigh_helper_test`, `weight_reading_timing_test`, `grasp_lift_test`, `command_bridge_test`.

Earlier results for the same control path still hold: `target_mode_test` (16 of 16 with the sag layer off, 9 of 16 with it on).

## What was NOT changed

- No behaviour outside the place's DOWN, the stall check on move segments, and the recorder's logging.
- The sag layer, the bridge, the gravity feedforward, the held-mass ramp (apart from when it starts at a place), the stance search, the recovery, and every existing configuration value.
- The camera check (not added; proposed above).
- Nothing was pushed.

## Not yet verified

- That a saved recording contains `arm_torque` and `held_load` (the code path is in place; the check is pending).

## Technical block

- Commits: `0f63572` (item 1, first version; amended, unpushed), `da2a93b` (item 1, final), `a5baffe` (item 2), `23c84e7` (item 3). Earlier this session: `0b7a6cc` (proposal report).
- Files: `src/mpvi_modules.py` (landing_update, the DOWN branch of the move step, the stall check); `src/weight_estimate.py` (`live_held_weight`); `src/gravity_ff.py` (`torques_arm_only`); `src/task_config.py` (PICK_PLACE_CFG: place_floor_m, landing_drop_frac, landing_dwell_s, place_creep_m_s, hand_stall_err_m, hand_stall_speed_m_s, hand_stall_dwell_s); `src/run_record.py` (arm_torque, held_load); `src/control_loop.py` (recorder call); `experiments/drop_trace.py` (live load and applied torques columns); `docs/mpvi_decisions.md` (M357 amended, M358, M359).
- Runs: `scratchpad/landing/runs3/{default,contrast,forced_fail,moved_seed650575485,moved_seed4071112586,moved_seed3450283791}/trace.csv` (full-check seed 1, sampler seeds as listed).
- Naming: `PICK_PLACE_CFG["stall_speed_m_s"]` and `stall_dwell_s` are the existing gripper-stop keys; the new backstop keys are `hand_stall_*`.
