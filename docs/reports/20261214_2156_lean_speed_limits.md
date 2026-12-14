# Item 3f: base speed and turn limits with the arms out, against the lean limit (2026-12-14, UTC 21:56)

Branch p3f-lean (from main). Read-only for src/ and config. Script: `experiments/lean_speed_limits.py` (commit in git log). Data: `data/lean_speed_limits/` (git-ignored): `zombie_full_20261214_2116.json`, `out_empty_full_20261214_2156.json`, `out_beaker_smoke_20261214_2135.json` (the traced run of the beaker case; same 34 profiles).

## Answer

- **No lean limit was reached at any speed the sweep could test.** In all three arm poses the largest true lean was **0.023 deg**, about 2 % of the 1.0 deg limit (STAGING_CFG `drive_max_lean_deg`). No tilt-sensor reading or true lean crossed 1.0 deg in any run (0 ticks).
- **Largest tested, with margin (peak under 0.8 deg):** straight 1.0 m/s with a hard stop (decel 1.0 m/s^2); spin 1.2 rad/s with a hard stop; arc at 1.0 m/s and 1.0 rad/s (lateral acceleration 1.0 m/s^2). These are the top of the sweep, not a limit: the sweep was kept short by the free space in front of the spawn (see Findings), so the true limit is higher and is not found here.
- **Current follower settings (NAV_CFG, M149):** desired speed 0.3 m/s, accel 0.1 m/s^2, decel 0.15 m/s^2, turn-in-place 0.4 rad/s, angular accel 0.2 rad/s^2. These are 30 % of the top tested speed and 10 % of the tested lateral acceleration. On this evidence the lean does not limit the follower at its current settings, with arms out or with the beaker held.
- **Caveat that matters most:** the simulated base has no suspension and is supported on contact spheres (src/base_contacts.py). The sim lean is therefore a model result. It says nothing about the real Tracer's tip-over margin, which depends on its suspension and mass distribution (not in the repo). See Needs a decision.

## Setup (what was run)

- Staging run to DRIVE (ARMS, PEDESTAL) at the spawn, then a scripted twist player replaces the DRIVE controller. Each profile: 2 s rest, the profile, 1.5 s tail. Staging lean check raised to 5 deg for these runs only (as `experiments/nav_lean_sweep.py`); the 1.0 deg limit is applied per tick to the tilt sensor reading (`lean_trips`) and to the true lean.
- Three arm poses:
  - **zombie**: both arms at home_q_left / home_q_right, grippers empty (the DRIVE pose of today).
  - **out_empty**: both arms at `above_plate_q` (left) and its mirror (right), grippers empty. This is my choice of "arms out"; see Needs a decision.
  - **out_beaker**: as out_empty, plus the 0.2 kg beaker (glass and liquid) welded to the left hand TCP body, centred on the TCP. Weld, not a grip: the grip force is not modelled.
- Each straight, spin and arc profile is run forward and back (sign +1 and -1) so the robot returns near its start; the table shows the larger of the two. 17 profiles x 2 directions = 34 runs per pose.
- Settings (PROVISIONAL, my values for this sweep): hard stop = decel 1.0 m/s^2 (rad/s^2 for spins), about 7x the follower's 0.15; SAFE margin = 0.8 deg (80 % of the limit, as `nav_lean_sweep.py`); rest 2 s, tail 1.5 s, cruise 0.3 to 1.0 s.
- Sensor: `TiltSensor` with the TILT_SPECS values (sd 0.1 deg, bias 0), seed 20261214.

## Results: peak true lean (deg) per profile and arm pose

| profile | zombie | out, empty | out, beaker | stop segment (zombie / empty / beaker) | max tilt-sensor reading, all poses (deg) |
|---|---|---|---|---|---|
| straight 0.3 m/s, a 0.1, decel 0.15 (follower) | 0.005 | 0.004 | 0.004 | 0.004 / 0.004 / 0.004 | 0.34 |
| straight 0.3 m/s, a 0.1, hard stop | 0.005 | 0.004 | 0.004 | 0.002 / 0.004 / 0.004 | 0.34 |
| straight 0.5 m/s, a 0.4, decel 0.4 | 0.003 | 0.006 | 0.007 | 0.003 / 0.006 / 0.007 | 0.36 |
| straight 0.5 m/s, a 0.3, hard stop | 0.004 | 0.005 | 0.007 | 0.004 / 0.005 / 0.007 | 0.35 |
| straight 0.8 m/s, a 0.8, hard stop | 0.006 | 0.007 | 0.007 | 0.006 / 0.007 / 0.006 | 0.33 |
| straight 1.0 m/s, a 1.0, hard stop | 0.006 | 0.008 | 0.010 | 0.006 / 0.008 / 0.010 | 0.32 |
| spin 0.4 rad/s, alpha 0.2 (follower) | 0.003 | 0.003 | 0.003 | 0.002 / 0.003 / 0.003 | 0.31 |
| spin 0.4 rad/s, alpha 0.2, hard stop | 0.003 | 0.003 | 0.003 | 0.003 / 0.003 / 0.003 | 0.34 |
| spin 0.8 rad/s, alpha 0.4, hard stop | 0.004 | 0.004 | 0.005 | 0.004 / 0.004 / 0.005 | 0.33 |
| spin 0.8 rad/s, alpha 0.2, decel 0.2 | 0.006 | 0.007 | 0.007 | 0.006 / 0.007 / 0.007 | 0.39 |
| spin 1.2 rad/s, alpha 0.8, hard stop | 0.006 | 0.007 | 0.006 | 0.005 / 0.007 / 0.006 | 0.33 |
| arc v 0.3, w 0.4 (a_lat 0.12) | 0.013 | 0.012 | 0.014 | 0.012 / 0.012 / 0.014 | 0.34 |
| arc v 0.5, w 0.4 (a_lat 0.20) | 0.015 | 0.015 | 0.014 | 0.015 / 0.015 / 0.014 | 0.34 |
| arc v 0.5, w 0.8 (a_lat 0.40) | 0.017 | 0.020 | 0.018 | 0.016 / 0.018 / 0.018 | 0.36 |
| arc v 0.8, w 0.4 (a_lat 0.32) | 0.013 | 0.012 | 0.012 | 0.012 / 0.012 / 0.012 | 0.30 |
| arc v 0.8, w 0.8 (a_lat 0.64) | 0.022 | 0.023 | 0.023 | 0.022 / 0.023 / 0.023 | 0.31 |
| arc v 1.0, w 1.0 (a_lat 1.00) | 0.023 | 0.021 | 0.022 | 0.023 / 0.021 / 0.022 | 0.37 |

Largest peak true lean over all profiles: zombie 0.023, out_empty 0.023, out_beaker 0.023 deg. Trips against 1.0 deg: 0 ticks in all runs. The tilt-sensor readings (0.26 to 0.39 deg) are its own noise (sd 0.1 deg; the largest of several hundred reads per profile), not lean.

## Limits against the current settings

| quantity | current follower setting (NAV_CFG) | largest tested (top of sweep) | true lean at that point, worst pose | margin to 1.0 deg |
|---|---|---|---|---|
| straight speed | 0.3 m/s (desired_linear_vel) | 1.0 m/s (hard stop) | 0.010 deg (beaker) | about 100x |
| straight accel | 0.1 m/s^2 (max_linear_accel) | 1.0 m/s^2 (at 1.0 m/s) | 0.010 deg | about 100x |
| hard stop decel | 0.15 m/s^2 (max_linear_decel) | 1.0 m/s^2 from 0.3, 0.5, 0.8, 1.0 m/s | 0.010 deg | about 100x |
| turn in place | 0.4 rad/s (rotate_to_heading_angular_vel) | 1.2 rad/s (hard stop) | 0.007 deg | about 140x |
| angular accel | 0.2 rad/s^2 (max_angular_accel) | 0.8 rad/s^2 (at 1.2 rad/s) | 0.007 deg | about 140x |
| lateral accel v*w | 0.12 m/s^2 (0.3 m/s, 0.4 rad/s) | 1.0 m/s^2 (1.0 m/s, 1.0 rad/s) | 0.023 deg | about 40x |

"Margin" is the ratio of 1.0 deg to the worst peak in that row. Accelerations above the follower's values were tested only at the higher speeds, where the distance budget needs them (see Findings).

## Findings

1. **Arm poses.** The zombie pose lands within 0.005 rad of its target (`arm_diag`). The carry pose does not: in the out_empty and out_beaker runs the left arm stops about 0.24 rad short of its target (the error stops falling at about 21 s; joint 1 0.23, joint 3 -0.20, joint 4 -0.13, joint 5 0.16 rad), with no arm contact at the stop. The right arm reaches its target. The staging ARMS phase then times out at its 0.03 rad tolerance (30 s) and the stage fails before DRIVE. Controller ctrlrange and joint ranges are not the cause (the stop is well inside both). Cause not found. For these two poses only, the script sets `arms_tol` to 0.3 rad (measurement only; recorded in the JSON as `arms_tol_used_rad`). The left arm then stays at the stopped pose for the whole run, so "out" here means the pose the arm actually reached, about 0.24 rad from the carry pose.
2. **Oracle agreement.** The staging's own pinned lean check (world model, sim truth) reports a DRIVE maximum of 0.0226, 0.0224 and 0.0234 deg for the three poses. The physics peak from my profiles is 0.0232, 0.0234 and 0.0231 deg. They agree within 0.001 deg.
3. **Free space limits the sweep.** The first full zombie run stopped after 2 profiles: a forward straight of about 2.6 m at 0.5 m/s brought the base clearance to 48.5 mm (minimum 50 mm). A forward run of about 1.05 m passed. So each profile was limited to about 1 m of travel and paired with its reverse. This is why the top speed is 1.0 m/s and the 0.5 m/s straights use accelerations of 0.3 to 0.4 m/s^2 instead of 0.1.
4. **Earlier sweep.** `experiments/nav_lean_sweep.py` (zombie, top of its sweep 0.5 m/s, 0.8 rad/s, lateral 0.25) found 0.015 deg; this sweep finds 0.023 deg at a higher top. Same order; no conflict.
5. **Hard stop.** Decel 1.0 m/s^2 is a command ramp, not a step to zero. Peaks during the stop segment are the same size as elsewhere (column 4 above).

## Needs a decision

1. **Arms-out staging (blocking for arms-out driving).** The staging ARMS move does not reach the carry pose from the spawn: the left arm stops 0.24 rad short with no contact, and the stage times out. Options: (a) trace the stall further (bridge clamp or shrink, gravity compensation of the left arm, self-collision that the contact list does not show) before any arms-out drive is planned; (b) route the arms through a waypoint in ARMS (a staging change); (c) pick a reachable arms-out pose. Nothing chosen.
2. **Is the simulated lean the right basis for the limit?** The sim base has contact spheres and no suspension, and the lean it gives is about 0.02 deg. Options: (a) treat the sim as a lower bound on the real tilt and get the real Tracer's CoM and suspension before setting limits; (b) keep the 1.0 deg limit as is (STAGING_CFG drive_max_lean_deg, row M109, no decision recorded: the bound was borrowed from the pedestal lift test); (c) add a suspension to the model (a model change, not made here). Nothing chosen.
3. **Which poses count as "arms out"?** I used the zombie pose as the "arms-first" pose (the arms during DRIVE today) and both arms at the carry pose as "arms out". The config has no separate arms-first pose; David to say which poses matter.
4. **Extend the sweep to find the actual limit?** The top of this sweep is 1.0 m/s, 1.2 rad/s and 1.0 m/s^2 lateral, and nothing reached the limit. To find it, the sweep needs about 1.5 m/s, 2 rad/s and 3 m/s^2, which need 2 to 3 m of free straight run (not available from the spawn; clearance stops at about 1 m). Options: a different start spot in open floor, or accept "not reached below 1.0 m/s". Nothing chosen.
5. **Beaker held by a weld, not a grip.** The 0.2 kg beaker effect is measured as a rigid load on the hand. A grip-held beaker (with the gripper's force model) is not measured. David to say if this matters for the limit.

## Not done

- Pose choices beyond zombie and the carry pose, and an arm stall explanation (Needs a decision 1).
- Real-robot lean (no hardware).
- Accelerations above 3 m/s^2 and speeds above 1.0 m/s (clearance, Needs a decision 4).
- Tests: none changed; no src/ or config change.

## Run log

- Smoke run (zombie, 2 profiles): exit 0; admitted at 18:54 after a 47 min wait.
- Full runs: zombie (34 profiles, finished, 21:16); out_empty (34, finished, 21:56, arms_tol 0.3); out_beaker (34, finished, 21:35 as a traced run, arms_tol 0.3, beaker mass 0.2 kg).
- Earlier failed attempts: out_beaker and out_empty at 19:53 and 20:01 (ARMS timeout; no profile run); zombie at 20:04 (stopped at the 48.5 mm clearance after 2 profiles, before the out-and-back change).
- CAP_GB = 4 for every run (run_capped.sh). Peak memory not recorded by the script.
