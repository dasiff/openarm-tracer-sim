# True-base IN stall: the elbow target is pulled down by the sag trim (not the gravity feedforward)

Written for: David (the M863 review). Status: cause partly known; not fixed. M863 is still committed.

## Summary

- The IN stall is not seed-3 specific. Seed 2 with the true base also times out: the IN move stalls 6.7 mm short
  (6.4 mm when the routine gives up), and the place then stalls as well. Before M863, seed 2 was a SUCCESS
  (place 7.73 mm). Seed 1 with the true base is running now (tmux `seed1_truthbase`).
- The gravity feedforward is not the cause. The servo follows the control it is given with the expected gravity
  error (measured elbow = control minus feedforward, to within 0.5 mrad) on both seed-3 and during the stall.
- The elbow's target is about 0.042 rad lower than the target the sources commanded (joint 4), and joint 7 is
  about 0.050 rad lower. The difference between the sources' target and what the loop sends is the sag trim.
- The guard that clamps arm targets near the bench (elbow guard, M269/M278) is switched off, so it is not the clamp.
- Open: the joint-space difference moves the hand about 13.8 mm (arm Jacobian at the 85.5 s pose), but the sag
  layer logs only 1.9 mm of hand-space trim for the same instant. The two do not match, so the chain between the
  sources' target and the sent control has a step I have not measured yet.

## Numbers

Seed 3 with the true base (run `data/pick_end_20261215/s3_ctrl`, logs `data/logs/pick_end_20261215/seed3_ctrl_20261216_0345.log`).
"cmd" is the sources' target before the sag trim (control_loop.py docstring, line 33); "ctrl" is the actuator control.

| t (s) | cmd j4 (rad) | ctrl−ff j4 | measured j4 | ff j4 | (ctrl−ff)−cmd j4 |
|---|---|---|---|---|---|
| 84.0 | 1.00389 | 1.00019 | 1.00301 | 0.03726 | −0.0037 |
| 85.0 | 0.98130 | 0.95639 | 0.95794 | 0.03869 | −0.0249 |
| 85.5 | 0.98041 | 0.93820 | 0.93773 | 0.03845 | −0.0422 |
| 86.5 | 0.98041 | 0.93888 | 0.93773 | 0.03843 | −0.0415 |
| 87.4 | 0.98041 | 0.93975 | 0.93806 | 0.03844 | −0.0407 |

From 85.3 s, cmd is flat at 0.98041 while ctrl−ff drifts slowly to 0.940. So the difference is a slow process
(consistent with a low-pass estimate), not an instantaneous one.

Sag trim, joint space, from the same run's (ctrl−ff)−cmd (rad):

| t (s) | j1 | j3 | j4 | j7 | hand-space trim logged (mm) |
|---|---|---|---|---|---|
| 84.0 | +0.041 | −0.002 | +0.007 | −0.031 | 1.08 |
| 85.5 | +0.011 | +0.017 | −0.042 | −0.050 | 1.92 |

(The j1/j3/j4/j7 entries at 84.0 s are the per-joint differences; j4 at 84.0 is small because the arm was still moving.)

Jacobian check (scratchpad `nullspace_check.py`, not in repo): the joint difference at 85.5 s has |dq| = 0.069 rad and
moves the TCP by |J·dq| = 13.8 mm (the arm's singular values are 0.58, 0.48, 0.18 m/rad). The sag layer logs
|J·dq| = 1.9 mm for its trim. Hypotheses to test (the instrumented run answers them):
(a) the sag trim applied to the target is not the whole difference (another stage between the source's target and
the ramp, e.g. the bridge output differs from the source's target); (b) the logged hand-space trim is computed on a
clipped or earlier state; (c) the Jacobian point differs (the sag uses the pad point, I used the TCP body).

Seed 2 with the true base (`data/logs/pick_end_20261215/seed2_truthbase_20261216_0334.log`): TIMEOUT. Pick:
"STALL: IN (pick): the hand has stopped for 2.0 s, 6.7 mm from its waypoint" (at 91.39 s, after the routine
gave up at 6.4 mm). Place: "STALL: OVER (transit) 197.2 mm" then "STALL: BACK (transit) 54.9 mm". The process exit
code was 1 because the outcome was TIMEOUT; the EGL errors after "Done." come from renderer teardown at exit.

## Ruled out

- Gravity feedforward missing or lost: ctrl−ff equals the measured elbow (within 0.5 mrad) through the stall.
- Elbow guard clamp: ELBOW_GUARD_CFG enabled = False (task_config.py, M278).
- Joint limits: earlier check, minimum margin 31 degrees.
- Finger contact, bench clearance: earlier checks (no finger contact; nearest bench distance 16.8 mm).

## What is queued

- Instrumented run: seed 3, true base, `experiments/pick_contact_debug.py` with the new columns
  `sag_trim_left_joint1..7_rad` and `bridge_left_joint1..7_rad` (commit 94fcbf6d, logging only). It starts when the
  seed-1 run finishes (the 8 GB budget allows one job at a time at cap 5 GB). Log under `data/logs/pick_end_20261215/`.

## Decisions for David

- M863 stays as it is (the true base is what you asked for). The IN stall is a real harness problem: the
  arm cannot reach the IN waypoint with the true base under the current sag trim. The fix depends on what the
  instrumented run shows. If the trim is the cause, the choice is whether the joint-space trim should be limited
  too (today only its hand-space move is clipped). That is a sag-layer design choice, so I will not change it
  without your OK.

## Update: the sag trim is not the cause (instrumented run, seed 3, true base)

Run: tmux `seed3_sagtrim`, log `data/logs/pick_end_20261215/seed3_sagtrim_20261216_0421.log` (exit 1, TIMEOUT: IN stall 12.7 mm, place stalls).
Output: `data/pick_end_20261215/s3_sagtrim/pick_contacts.csv` (1200 rows, columns `sag_trim_left_joint*_rad`, `bridge_left_joint*_rad`).

- The sag trim is about 1 mrad (joint 4: −0.001 rad; joint 7: up to 0.007 rad). It is not the 0.042 rad gap.
- The bridge output (`bridge_left_joint*`) plus the trim equals the control minus feedforward to within 1 mrad, so the
  sent control is the bridge output.
- The gap is between the sources' target (`cmd_*`, flat at 0.98041 for joint 4 from 85.3 s) and the bridge output
  (0.93818 at 85.5 s, 0.93902 at 86.5 s). The bridge's own log has no events (no suspension, no clamp, no shrink
  event), so its tracking and step limits are not the explanation.
- Open: why the bridge's target differs from the source's target. The next step is to log `bridge["target"]` and
  `bridge["accepted"]` per update next to the source target.

The earlier conclusion in this report (sag trim pulls the elbow down) was wrong and is withdrawn.

## Update 2: the bridge passes the routine's IK output through unchanged (instrumented run, bridge trace)

Run: tmux `seed3_bridge`, log `data/logs/pick_end_20261215/seed3_bridge_20261216_1602.log` (exit 1, TIMEOUT: IN stall 12.7 mm;
place stalls). Output: `data/pick_end_20261215/s3_bridge/bridge_trace.csv` (commit b6d3b097, logging only).

- Source takes equal the buffered targets for every arm and joint (the buffer clamp is inactive; joint 4's buffer is
  [0.12, 2.32] rad, joint 7's is [−1.41, 1.41] rad).
- The source's target for joint 4 falls from 0.9564 (84.9 s) to 0.9382 (85.5 s) and then creeps up to 0.9384 (85.7 s).
  The bridge's target equals it, with shrink factor 1 and no rule binding in any update (800 updates, none shrunk).
- So the 0.98041 in `episode_log.csv` (`cmd_*`) is NOT the signal sent to the bridge; the bridge never sees 0.98041.
  The sag-trim and bridge explanations in the earlier sections are withdrawn. The "cmd" column does not carry the
  routine's target. Logged joints (measured) match the bridge's target to within 0.5 mrad, so the arm follows it.
- The routine's pad reference is (1.000, 0.660, 1.012) m; the measured pad is 12.6 mm away at 85.5 s
  (`routine_err_mm`). The IK's target is the reference with the pad offset removed (mink_arm.py:150), so the IK
  itself converges to joints that leave the pad 12.6 mm short.
- A rough FK check (scratchpad `pad_fk_check.py`, not in repo) is not calibrated: at the measured joints it places the
  pad 16 mm from the logged pad, so absolute positions from it are not reliable.

Leading hypothesis (not yet tested): the per-tick differential IK (mink_arm.py) trades off position cost 1.0, orientation
cost 0.5 and posture cost 0.01. Under the true-base kinematics it settles at a joint solution whose position residual is
12.6 mm (the IK's own residual decides this; it is not logged). Next check: log the IK's own position and orientation
residual per tick (`frame.compute_error`) for the left arm during 84–87 s, and compare with the offline solver
(which reached the IN target to 1.7 mm earlier).

## Update 3: the IK's pad and the routine's measured pad disagree by 13 mm at the same joints

Runs: `seed3_ikerr` (IK residual, log `seed3_ikerr_20261216_1912.log`, TIMEOUT) and `seed3_ikpad` (IK's own pad, log
`seed3_ikpad_20261216_1932.log`, TIMEOUT). Outputs under `data/pick_end_20261215/s3_ikerr/` and `s3_ikpad/`.

- The IK's own position residual is 1.8 mm from 85 s on, rotation residual 0.1°. Its own pad (tcp + R·pad_in_tcp, from
  its configuration) is (0.99978, 0.66071, 1.01398) at 85.5 s, 1.8 mm from the reference (1.000, 0.660, 1.012).
- The routine's measured pad, from the scratch state (pad_pose on sense()), is (1.01076, 0.66476, 1.00789) at the same
  tick: 13.2 mm from the IK's pad, 12.6 mm from the reference.
- Offline (scratchpad `ik_fk_check.py`, not in repo): a MinkArm built on the simulator state gives a TCP equal to the
  simulator's TCP to 0.00 mm at the same joints. So the IK's forward kinematics agree with the simulator's.
- Joints are not the cause: the bridge joints and the measured joints give pads 2–3 mm apart (`pad_delta_check.py`).
- Both pad positions use the same formula (tcp + R·pad_in_tcp, pad_in_tcp 2.5 mm). The 13 mm gap therefore comes from
  the state each computation reads, not from the formula. The routine's scratch state (sense()) is the suspect.

Open: log, at the same tick, the live simulator's TCP (`data.xpos` of the live state), the scratch state's TCP
(sense()), the IK configuration's TCP and the scratch base pose. The first two should be equal; if they are not, the
scratch state is wrong (a stale forward pass or a base mismatch).

## Update 4: the scratch state is correct; the IK works from joints that differ from the ones the bridge sends

Run: tmux `seed3_frames` (log `data/logs/pick_end_20261215/seed3_frames_20261216_2007.log`, TIMEOUT). Output
`data/pick_end_20261215/s3_frames/`.

- Live simulator TCP and scratch-state TCP agree to 0.00 mm at 85.5 s. Live and scratch base poses are equal (0.0 mm).
  So the scratch state is NOT the problem; the earlier suspicion is withdrawn.
- The live TCP (1.01311, 0.66563, 1.00771) is reproduced by the measured joints (FK 1.01362, 0.66542, 1.00772; 0.5 mm
  apart, using the logged base and pedestal).
- The IK's own TCP for its command (1.00213, 0.66158, 1.01382) is 12.7 mm from the TCP of the bridge's joints
  (`scratchpad/tcp_from_joints.py`: FK(takes) = 1.01411, 0.66361, 1.00640).
- The bridge's joints differ from the measured ones by at most 10 mrad (joints 5 and 7). The IK's TCP differs from the
  TCP of the bridge's joints by 12.7 mm. So the IK is working from a joint vector that is not the one the bridge sends.
- Likely candidate: the routine's command vector `arm.q_cmd` (the IK's integrated command), which is not logged. It is
  the vector the IK's TCP is computed from. Next check: log `arm.q_cmd` (7 values) per tick in the routine trace and
  compare it with the bridge takes and the measured joints.

## Update 5: the safety filter holds the elbow (root cause found in this path)

Runs since Update 4 (all seed 3, true base, TIMEOUT, logging only):
- `seed3_qcmd` (log `seed3_qcmd_20261216_2049.log`): the IK's command stays at 0.98041 (joint 4) and −0.88603 (joint 7)
  from 85.3 s, while the measured elbow is 0.93773. The re-seeds of the IK's command are not the cause: one re-seed
  in 84–87.5 s, after the stall began.
- `seed3_sagio` (log `seed3_sagio_20261216_2111.log`): the sag layer's input for the elbow at 85.5 s is 0.93946, not
  0.98041. Its own correction is about 1 mrad. So the change happens before the sag layer.
- `seed3_chain` (log `seed3_chain_20261216_2131.log`, `data/pick_end_20261215/s3_chain/chain.csv`): the command is
  0.98041 at the source and at the relax stage (relax inactive). At the safety-filter stage it is 0.93946, from
  85.49 s on. The change happens in the safety filter.
- The safety filter's own recording (`data/safety_filter/plugin_runs/run_20261216_213221.npz`, the run of the chain
  logging): in 84–87.5 s the status is KONG_PUSH on 512 of 524 calls. The worst pair is `beaker | left_link7_1` (the
  held beaker and the left wrist link), gap +0.0195 m (19.5 mm), and the braking layer's stop flag for the left arm
  is set from 84.86 s. The filter holds the left elbow at 0.9395.
- The margin is the gap rule of the safety filter (`src/safety_filter/config.py`, gap rule M294, provisional; the
  arm-to-world margin is 0.01 m, and the held-object margin is set in the same file).

Conclusion: in seed 3 with the true base, the held beaker comes within the filter's margin of the left wrist link during
the IN move. The filter then pushes the arm targets back and holds them, which is what the routine sees as the IN stall.
This also explains why the estimate-base runs before M863 did not stall: with the estimate, the beaker was not that
close to the wrist in the pose the routine reached.

Not yet tested: whether the beaker-to-wrist distance in this pose is real geometry (the grasp height and the wrist
angle) or a filter margin set too large for a held object. Seeds 1 and 2 with the true base should be checked against
the same pair before any change.

Decision needed (David): whether the held object's margin against the wrist link should apply during a grasp approach,
or the grasp approach should keep the wrist clear. Both are design choices; no change has been made.
