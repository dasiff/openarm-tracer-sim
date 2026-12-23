# Place drop: cause confirmed, start date, and the fix (2026-12-23)

Branch postplace-fix. Nothing pushed, nothing merged.

## 1. Verdict

**CONFIRMED.** (a) In the copies run from e0f4e3b3 on (e0f4e3b3 itself, in its carry; 6739fa73 and 26a3a023, all three seeds), the control loop's gravity feedforward reads the held-mass ramp at clock 0; the commit diffs show the same read in every commit between them (section 5). (b) With that, the beaker rises 8.6 / 22.1 / 16.7 mm at set-down (seeds 1 / 2 / 3, 6739fa73) and falls back by 9.3 / 22.5 / 17.0 mm when the fingers open. (c) The copy before the change (c4c48f90) reads the live clock, fades the ramp over 0.3 s, and shows no lift and no fall (at most 0.25 mm). (d) Giving the scratch state the live clock on that one read removes the lift and the fall again (counterfactual, harness side: 6739fa73 seeds 2 and 3 and head seed 2; the 6739fa73 seed 1 counterfactual was started and did not finish, and head seeds 1 and 3 were not run as counterfactuals), and the same one-line change in the real code does the same on the head, all three seeds (section 6). The lifts and falls in the buggy runs range from 4.8 mm (pipeline seed 1) to 24.6 mm.

**Start date.** The code change is commit e0f4e3b3 (2026-12-04 03:23): `gff.torques(data)` became `gff.torques(sense_kin())`. e0f4e3b3 cannot itself run the place step: nothing in it tells the world model that the hand holds the beaker (`world.set_held` is first called in 6739fa73), so the place fails at its start with "the hand holds nothing" (seeds 1 and 2; seed 3: the forced stance is rejected). Its direct child 6739fa73 (same minute, the rest of the same four-doors batch, P2 to P4) is the first commit that runs the place, and it shows the fall. So: the bug enters at e0f4e3b3 (its carry already shows it: in the e0f4e3b3 runs of seeds 1 and 2 the feedforward's clock is 0.0 and its ramp 0 N in 1,338 and 2,026 carry steps while the live ramp is 2.3 and 2.2 N); the fall is first observable at 6739fa73. No commit lies between them.

## 2. Where the ramp reads its time and where the scratch clock comes from (head 26a3a023; the same lines, shifted, in the other copies)

* src/gravity_ff.py:131 `m_held = held_mass_ramp.mass_at(m, s, data.time)`, inside `ArmGravityFeedforward.torques` (line 119). (old c4c48f90: line 118; e0f4e3b3: line 118.)
* src/held_mass_ramp.py:58-59 `u = (t - rec["t0"]) / rec["dur"]; m = rec["start"] + (rec["target"] - rec["start"]) * min_jerk(u)`; src/rate_limit.py:52 `u = min(max(u, 0.0), 1.0)`: a time before the ramp's start returns the ramp's start value. src/held_mass_ramp.py:82 `set_target(model, side, target_kg, t, tick, dur)` stores the live time as the ramp's start time (src/mpvi_modules.py:381 and :441, `rs.clock(data)` and `t`).
* src/control_loop.py:1103 `ff_off = gff.torques(sense_kin()) / gff.kp` (head). Before e0f4e3b3: line 1052 `gff.torques(data)` with the live state. e0f4e3b3: line 1076. The same state is passed to `gff.apply` at lines 482 and 507 (head).
* `sense_kin()` is src/control_loop.py:439-447 (head): it refreshes `kin.data` and returns it. `kin` is `SensedKinematics` (src/scratch_state.py:50); its state is created at src/scratch_state.py:73 `self.data = mujoco.MjData(model)`. A new MjData has time 0.0, `mj_forward` does not advance it, and nothing in src/ ever assigns `.time` on an MjData (the only `.time =` in src/ are the lidar's and the world model's own attributes: src/lidar.py:120, src/world_model.py:148, 190, 465).
* Nobody else reads a clock from that scratch: no `.time` read in sag_layer, holding, elbow_guard, command_channel, weight_estimate or lift_weigh. `live_held_weight` uses `torques_arm_only` (no held term). The weighing functions (`hand_load`, src/weight_estimate.py) use their own scratch whose clock is also 0, so they read the ramp's start value: 0 at a first pick, but possibly not 0 on a re-pick after a drop. That predates e0f4e3b3 in design and the fix leaves it (noticed, not changed).

## 3. Method

* Copies by `git archive` (nothing in the repo checkout touched): old = c4c48f90 (= e0f4e3b3~1), new = e0f4e3b3, m6739 = 6739fa73, head = 26a3a023, prefix = eef78c2f~1 (for test reruns). `.venv` and `deps` linked, as in the worktrees.
* `experiments/pipeline_pick_place_run.py` (the report's harness) does not exist before 2026-12-10, so all copies run `experiments/drop_trace.py` (exists in all), default layout, oracle checker, with the stance forced to the stance each report seed chose (`--force-stance`; run_s*/summary.json of the earlier report). Harness `bw_run.py` wraps it: every simulator step logged (ramp at the live clock, the clock and mass the feedforward really read on the loop's call, the feedforward offsets on joints 1, 4, 7 from SERVO_LOG["tau_ff"] (already divided by kp), true hand z, true beaker base z minus the hotplate top (1.028 m), finger and plate contact forces). Logging only. The kinematic columns are read after the step from the step's start state (one step, 1.3 ms, old; same for all columns).
* **Seed 3 caveat.** The report's seed-3 stance (1.130, 1.002, yaw -2.78) is rejected by the older code (stance selection finds nothing). Old and 6739fa73 therefore ran seed 3 with their own sampler seed 3 and pinned full-check seed; both chose the same stance (0.898, 1.172, yaw -1.870), different from the report's. The head ran seed 3 on both (identical results: the sampler picks the report's stance there). Seed 3 columns for old, 6739fa73 and their counterfactual are the sampler-seed-3 stance; head columns are the report's stance.
* Counterfactual (`BW_LIVE_CLOCK=1`, harness side, no file changed): the loop's call to `gff.torques` is handed the scratch with its clock set to the live clock first.
* One simulation at a time under /tmp/overnight_sim.lock, CAP_GB 6.
* The old, e0f4e3b3 and 6739fa73 copies log "[safety filter] ERROR in the filter ... shapes (1022,) (1024,)" at the pick (a known fault fixed by commit 8eed66b7 on the same branch later); head does not. It affects old and 6739fa73 alike, so it does not bear on the clock comparison, but those copies ran with the filter braking.
* Old seed 2 nuance: the landing rule fires there with the beaker bottom 3.2 mm above the plate; during the 0.3 s fade the hand sinks 3.0 mm with the fingers closed and sets the beaker down, so "no lift" holds but the set-down happens during the fade.

## 4. Results per copy (per simulator step data in ~/scratch/bisect_weight_clock/runs/<copy>_s<seed>/steps.npz and window.csv)

Landing = the tick the landing rule ends DOWN and sets the held-mass target to 0 over 0.3 s (set_target event). "ff ramp" = the ramp mass times g that the feedforward actually used on its last call; "live ramp" = the ramp read at the true clock. Fall = beaker bottom when the fingers lose it minus its rest height (-0.11 mm). Lift = highest bottom height after landing minus the bottom at landing (before release).

| copy | seed | ff clock in carry (s) | ff ramp in carry (N) | live ramp in carry (N) | ff ramp at +0.15 s (N) | at +0.30 s (N) | full weight (N) | bottom at landing (mm) | max lift (mm) | hand rise landing to release (mm) | fall after release (mm) | j7 offset before / +0.5 s (rad) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old (c4c48f90) | 1 | live (t) | 2.320 | 2.320 | 1.208 | 0.000 | 2.320 | 0.43 | 0.00 | -0.62 | -0.09 | -0.0969 / -0.0532 |
| old (c4c48f90) | 2 | live (t) | 2.192 | 2.192 | 1.142 | 0.000 | 2.192 | 3.20 | 0.01 | -3.02 | 0.25 | -0.0946 / -0.0533 |
| old (c4c48f90) | 3 | live (t) | 2.096 | 2.096 | 1.092 | 0.000 | 2.096 | 0.16 | 0.00 | -0.36 | -0.09 | -0.0928 / -0.0533 |
| 6739fa73 | 1 | 0.0 .. 0.0 | 0.000 | 2.321 | 2.321 | 2.321 | 2.321 | 0.59 | 8.65 | 9.14 | 9.30 | -0.0533 / -0.0963 |
| 6739fa73 | 2 | 0.0 .. 0.0 | 0.000 | 2.186 | 2.186 | 2.186 | 2.186 | 0.31 | 22.08 | 21.74 | 22.48 | -0.0533 / -0.0936 |
| 6739fa73 | 3 | 0.0 .. 0.0 | 0.000 | 2.103 | 2.103 | 2.103 | 2.103 | 0.23 | 16.67 | 16.42 | 17.02 | -0.0533 / -0.0922 |
| 6739fa73 + live clock (counterfactual) | 1 | not run | | | | | | | | | | |
| 6739fa73 + live clock (counterfactual) | 2 | live (t) | 2.186 | 2.186 | 1.138 | 0.000 | 2.186 | 0.56 | 0.01 | -0.40 | 0.26 | -0.0945 / -0.0533 |
| 6739fa73 + live clock (counterfactual) | 3 | live (t) | 2.103 | 2.103 | 1.095 | 0.000 | 2.103 | 0.40 | 0.05 | -0.12 | 0.19 | -0.0929 / -0.0533 |
| head 26a3a023 | 1 | 0.0 .. 0.0 | 0.000 | 2.179 | 2.179 | 2.179 | 2.179 | 0.49 | 5.02 | 5.40 | 5.61 | -0.0532 / -0.0936 |
| head 26a3a023 | 2 | 0.0 .. 0.0 | 0.000 | 2.207 | 2.207 | 2.207 | 2.207 | 0.65 | 24.58 | 24.21 | 25.31 | -0.0533 / -0.0939 |
| head 26a3a023 | 3 | 0.0 .. 0.0 | 0.000 | 2.136 | 2.136 | 2.136 | 2.136 | 0.02 | 21.32 | 21.08 | 21.44 | -0.0533 / -0.0928 |
| head + live clock (counterfactual) | 1 | not run | | | | | | | | | | |
| head + live clock (counterfactual) | 2 | live (t) | 2.207 | 2.207 | 1.149 | 0.000 | 2.207 | 0.57 | 0.04 | -0.34 | 0.30 | -0.0949 / -0.0533 |
| head + live clock (counterfactual) | 3 | not run | | | | | | | | | | |
| head + fix eef78c2f | 1 | live (t) | 2.179 | 2.179 | 1.135 | 0.000 | 2.179 | 0.32 | 0.15 | -0.39 | -0.04 | -0.0943 / -0.0532 |
| head + fix eef78c2f | 2 | live (t) | 2.207 | 2.207 | 1.149 | 0.000 | 2.207 | 0.57 | 0.04 | -0.34 | 0.30 | -0.0949 / -0.0533 |
| head + fix eef78c2f | 3 | live (t) | 2.136 | 2.136 | 1.113 | 0.000 | 2.136 | 0.33 | 0.02 | -0.20 | 0.18 | -0.0936 / -0.0533 |

Reading the table: in old, the feedforward's clock follows the live clock (max difference 0.007 s, one tick), the ramp is 2.19 N in the carry, 1.14 N at +0.15 s and 0 at +0.30 s: it fades over 0.3 s. In 6739fa73 and head the feedforward's clock is 0.0 all through, the ramp it uses is 0 in the carry (the live ramp is full), steps to full weight at the landing tick, and stays full: no fade. The offsets on joints 1/4/7 step by about -0.015/+0.014/-0.041 rad in one tick at the landing and stay; in old they follow the fade back to the carry-free values over 0.3 s.

### Per-step excerpt (seed 2, every 50 ms from landing -0.1 s to +0.45 s; the full per-step windows are in table_window_*.txt and runs/*/window.csv)
```

old copy c4c48f90, seed 2
   dt_s | live ramp N | ff clock s | ff ramp N | ff j1 | ff j4 | ff j7 | hand z m | bottom mm | grip ctrl | fingers touch
 -0.100 |  2.192 |   69.267 |  2.192 |  -0.1141 |  0.0811 |  -0.0946 |  1.0874 |    3.16 | 0.000 | 6
 -0.049 |  2.192 |   69.320 |  2.192 |  -0.1141 |  0.0811 |  -0.0946 |  1.0874 |    3.18 | 0.000 | 6
  0.001 |  2.192 |   69.373 |  2.192 |  -0.1141 |  0.0811 |  -0.0946 |  1.0874 |    3.20 | 0.000 | 6
  0.052 |  2.106 |   69.420 |  2.128 |  -0.1137 |  0.0806 |  -0.0934 |  1.0875 |    3.20 | 0.000 | 6
  0.103 |  1.703 |   69.473 |  1.732 |  -0.1110 |  0.0781 |  -0.0859 |  1.0873 |    3.09 | 0.000 | 6
  0.153 |  1.050 |   69.520 |  1.142 |  -0.1070 |  0.0743 |  -0.0748 |  1.0866 |    2.33 | 0.000 | 6
  0.204 |  0.418 |   69.573 |  0.460 |  -0.1022 |  0.0700 |  -0.0620 |  1.0846 |    0.28 | 0.000 | 6
  0.255 |  0.060 |   69.627 |  0.064 |  -0.0995 |  0.0674 |  -0.0545 |  1.0843 |    0.02 | 0.000 | 6
  0.305 |  0.000 |   69.673 |  0.000 |  -0.0991 |  0.0670 |  -0.0533 |  1.0844 |    0.14 | 0.035 | 6
  0.356 |  0.000 |   69.727 |  0.000 |  -0.0991 |  0.0670 |  -0.0533 |  1.0844 |   -0.15 | 0.044 | 0
  0.407 |  0.000 |   69.773 |  0.000 |  -0.0991 |  0.0670 |  -0.0533 |  1.0844 |   -0.12 | 0.044 | 0

6739fa73, seed 2
   dt_s | live ramp N | ff clock s | ff ramp N | ff j1 | ff j4 | ff j7 | hand z m | bottom mm | grip ctrl | fingers touch
 -0.100 |  2.186 |    0.000 |  0.000 |  -0.1003 |  0.0669 |  -0.0533 |  1.0880 |    0.29 | 0.000 | 6
 -0.049 |  2.186 |    0.000 |  0.000 |  -0.1003 |  0.0669 |  -0.0533 |  1.0880 |    0.29 | 0.000 | 6
  0.001 |  2.186 |    0.000 |  2.186 |  -0.1152 |  0.0810 |  -0.0945 |  1.0881 |    0.31 | 0.000 | 4
  0.052 |  2.099 |    0.000 |  2.186 |  -0.1153 |  0.0810 |  -0.0945 |  1.0907 |    2.98 | 0.000 | 6
  0.103 |  1.698 |    0.000 |  2.186 |  -0.1155 |  0.0809 |  -0.0944 |  1.0958 |    8.11 | 0.000 | 6
  0.153 |  1.047 |    0.000 |  2.186 |  -0.1158 |  0.0808 |  -0.0944 |  1.1013 |   13.71 | 0.000 | 6
  0.204 |  0.416 |    0.000 |  2.186 |  -0.1161 |  0.0807 |  -0.0943 |  1.1059 |   18.45 | 0.000 | 6
  0.255 |  0.059 |    0.000 |  2.186 |  -0.1163 |  0.0806 |  -0.0942 |  1.1089 |   21.44 | 0.000 | 6
  0.305 |  0.000 |    0.000 |  2.186 |  -0.1163 |  0.0806 |  -0.0942 |  1.1098 |   22.40 | 0.035 | 6
  0.356 |  0.000 |    0.000 |  2.186 |  -0.1165 |  0.0806 |  -0.0941 |  1.1129 |    9.80 | 0.044 | 0
  0.407 |  0.000 |    0.000 |  2.186 |  -0.1168 |  0.0804 |  -0.0940 |  1.1188 |   -2.30 | 0.044 | 0

head 26a3a023 + fix eef78c2f, seed 2
   dt_s | live ramp N | ff clock s | ff ramp N | ff j1 | ff j4 | ff j7 | hand z m | bottom mm | grip ctrl | fingers touch
 -0.100 |  2.207 |   72.600 |  2.207 |  -0.1142 |  0.0811 |  -0.0949 |  1.0880 |    0.53 | 0.000 | 6
 -0.049 |  2.207 |   72.653 |  2.207 |  -0.1142 |  0.0811 |  -0.0949 |  1.0881 |    0.56 | 0.000 | 6
  0.001 |  2.207 |   72.707 |  2.207 |  -0.1142 |  0.0811 |  -0.0949 |  1.0881 |    0.57 | 0.000 | 6
  0.052 |  2.120 |   72.753 |  2.142 |  -0.1138 |  0.0807 |  -0.0937 |  1.0882 |    0.60 | 0.000 | 6
  0.103 |  1.714 |   72.807 |  1.744 |  -0.1111 |  0.0781 |  -0.0861 |  1.0882 |    0.59 | 0.000 | 6
  0.153 |  1.057 |   72.853 |  1.149 |  -0.1071 |  0.0743 |  -0.0749 |  1.0881 |    0.51 | 0.000 | 6
  0.204 |  0.420 |   72.907 |  0.463 |  -0.1025 |  0.0699 |  -0.0620 |  1.0880 |    0.41 | 0.000 | 6
  0.255 |  0.060 |   72.960 |  0.065 |  -0.0998 |  0.0674 |  -0.0545 |  1.0879 |    0.29 | 0.000 | 6
  0.305 |  0.000 |   73.007 |  0.000 |  -0.0993 |  0.0669 |  -0.0533 |  1.0878 |    0.20 | 0.035 | 6
  0.356 |  0.000 |   73.060 |  0.000 |  -0.0993 |  0.0670 |  -0.0533 |  1.0877 |   -0.16 | 0.044 | 0
  0.407 |  0.000 |   73.107 |  0.000 |  -0.0993 |  0.0670 |  -0.0533 |  1.0877 |   -0.12 | 0.044 | 0
```
(grip ctrl 0.000 = closed, 0.044 = open command; "fingers touch" = number of beaker-finger contacts.)

### e0f4e3b3 itself
Seed 1: PLAN_FAILED at the place start (t = 67.21 s): "the object to place (beaker) is not the one in the left hand (the hand holds nothing)". Seed 2: the same (t = 64.63 s). Seed 3: stance selection stops (forced stance rejected). The ramp is read on every tick, so the carry of these runs shows the bug (steps with the live ramp above 0.5 N: feedforward clock 0.0 and ramp 0 N in all of them, 1,338 steps in seed 1 and 2,026 in seed 2); only the landing and the fall are never reached. The first commit that runs the place is 6739fa73 (it adds `world.set_held(...)` at src/mpvi_modules.py:654).

## 5. Commits in the range e0f4e3b3~1 .. 26a3a023 that changed the files asked about

Files checked: src/control_loop.py, src/mpvi_modules.py, src/gravity_ff.py, src/held_mass_ramp.py, src/scratch_state.py, src/weight_estimate.py, src/robot_sensors.py (git log; "pattern lines" = diff lines mentioning mass_at, held_mass_ramp, .time, gff.torques/apply, sense_kin, clock). src/held_mass_ramp.py and src/rate_limit.py have no commit in the range.

```
e0f4e3b3 | 2026-12-04 | control_loop.py robot_sensors.py scratch_state.py weight_estimate.py  | ramp/clock-pattern diff lines: 41 | P1 four doors: sensors and world-model reads. robot_sensors (SENSORS door), scratch_state 
6739fa73 | 2026-12-04 | mpvi_modules.py  | ramp/clock-pattern diff lines: 5 | P2 to P4: completion by the ORACLE door (src/oracle.py; labelled as standing in for the VL
6b79d8cc | 2026-12-04 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | WIP: ray occlusion test (row M419, numbers PROVISIONAL): ray module, occlusion inputs from
4deb8d02 | 2026-12-04 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | WIP: ray occlusion, mesh shapes as their local box (a bounding sphere covered the torso); 
b63d8b20 | 2026-12-04 | robot_sensors.py  | ramp/clock-pattern diff lines: 0 | Robot state through robot_sensors: link and geom poses, joints and fingers in mink_arm, sa
f5a339b6 | 2026-12-06 | control_loop.py gravity_ff.py  | ramp/clock-pattern diff lines: 8 | One command channel and the episode start writes (task aa62 Part 3)
edad1ba4 | 2026-12-06 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | Stance check's contact test behind the scratch door (task aa62 Part 5)
b5c0a755 | 2026-12-07 | control_loop.py scratch_state.py  | ramp/clock-pattern diff lines: 0 | WIP: torso camera on a bracket with a pan-tilt head (camera-head task, step 1-4): HEAD_CFG
cfd79fc1 | 2026-12-07 | gravity_ff.py weight_estimate.py  | ramp/clock-pattern diff lines: 0 | Gravity feedforward and weight estimate copy only the robot's joints and base pose (task a
d82b2999 | 2026-12-07 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | WIP: camera-head bracket route, head layout, sensors door, monitor phase fix (M450-M455)
1d9c320a | 2026-12-08 | gravity_ff.py robot_sensors.py  | ramp/clock-pattern diff lines: 0 | Part 2: gravity torques from the base tilt, not the base pose (M442; identity runs pending
8c2d3572 | 2026-12-08 | gravity_ff.py robot_sensors.py  | ramp/clock-pattern diff lines: 0 | Part 2: tilt path not adopted (breaks identity on all three runs); code reverted to 652b9b
004fb574 | 2026-12-08 | weight_estimate.py  | ramp/clock-pattern diff lines: 0 | Part 3: weight estimate reads the hand pose through the sensors door (identity runs pendin
84fdef29 | 2026-12-10 |  | ramp/clock-pattern diff lines: 0 | Merge camera-head into main
3deba82f | 2026-12-11 | control_loop.py  | ramp/clock-pattern diff lines: 0 | WIP: Nav no-peeking 2a: stale stand-in comments fixed (staging_source, control_loop, desig
c6cd3de4 | 2026-12-11 | control_loop.py  | ramp/clock-pattern diff lines: 0 | WIP: Nav no-peeking 2b (N1, NAV-13): the simulated base moves along its TRUE heading (base
b438a67d | 2026-12-13 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | Log the place hand turn at plan time (DEBUG, logging module)
00a829d9 | 2026-12-13 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | Stance no-peeking step 1: records and guard
76067f59 | 2026-12-14 |  | ramp/clock-pattern diff lines: 0 | Merge branch 'stance-nopeeking'; four-doors guard: both sides' tables kept, line pins re-s
1caf79a9 | 2026-12-14 |  | ramp/clock-pattern diff lines: 0 | Merge branch 'place-records'
b775c2c2 | 2026-12-15 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: success check at the end of every pick and place decides (row M860); done() waits for
147a58d3 | 2026-12-15 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: the scripted manipulation reads the true beaker for its grasp, place and recovery tar
c8b83672 | 2026-12-15 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: a drop during a pick goes to the routine's re-attempt (re-pick), not to the place (ro
9455aaec | 2026-12-15 | mpvi_modules.py scratch_state.py  | ramp/clock-pattern diff lines: 0 | WIP: the scripted manipulation's arm kinematics and heading use the sim's true base (row M
b6d3b097 | 2026-12-16 | control_loop.py  | ramp/clock-pattern diff lines: 2 | WIP: logging only: the bridge's takes and per-update targets, commands and shrink factors 
558ee87d | 2026-12-16 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: logging only: the left IK's frame error per tick (mink_arm.last_residual, TRACE ik_er
fcca7844 | 2026-12-16 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: logging only: the IK's own pad centre for the sent command (mink_arm.last_ik_pad, TRA
0fac122a | 2026-12-16 | mpvi_modules.py  | ramp/clock-pattern diff lines: 0 | WIP: logging only: the live and scratch TCP and pad and the base positions of both states 
4d85af80 | 2026-12-16 | mpvi_modules.py  | ramp/clock-pattern diff lines: 1 | WIP: logging only: the IK's command before and after each step, the measured joints and th
fd59733b | 2026-12-16 | control_loop.py  | ramp/clock-pattern diff lines: 1 | WIP: logging only: each arm target at the source, relax and safety-filter stages before th
3c747582 | 2026-12-20 | mpvi_modules.py  | ramp/clock-pattern diff lines: 1 | Pick gap log: estimate against the true beaker at each pick plan (row M930, logging only)
35c31174 | 2026-12-20 | control_loop.py  | ramp/clock-pattern diff lines: 0 | Step 1a: the safety filter checks the step the arm can take (M940)
a737a2e9 | 2026-12-20 | control_loop.py  | ramp/clock-pattern diff lines: 0 | Step 2b/2c-i: the camera waits for the spawn, ticks to the episode end, and the episode en
46821775 | 2026-12-21 | scratch_state.py  | ramp/clock-pattern diff lines: 0 | Step 1: camera housing and any shape containing the camera are not known occluders (M989 a
```
Commits that touched the ramp or the clock: **e0f4e3b3** (the bug: `gff.torques`/`gff.apply` and `kin` get the scratch; the clock reads move to `rs.clock`); 6739fa73 (one line: `hmr.set_target(..., data.time, ...)` became `rs.clock(data)`: same value); f5a339b6 (`gff.apply` writes into `command_channel.live_targets(data)`; it still passes `sense_kin()`, so it still reads clock 0). The Dec 16 and Dec 20 commits with pattern hits only log clock values (SAG/bridge/IK trace lists, pick gap row). cfd79fc1 (2026-12-07) changed gravity_ff.py so the scratch copies only the robot's joints and base pose; it did not touch the clock read. None of them fixed or changed the clock bug, so it is present at every commit from e0f4e3b3 to 26a3a023.


## 6. The fix (Part 2)

Commit eef78c2f on postplace-fix (parent e5d3ef90; src/ identical to 26a3a023, only docs commits in between): src/control_loop.py, one line in `sense_kin()`: `kin.data.time = rs.clock(data)`, with a comment naming the bug and commit e0f4e3b3. The line count of the file is unchanged (the assignment is appended to the existing `kin.data.qvel[...]` line, so the documented line numbers stay valid). Nothing else in src/, no test, no config value changed. Docs commit e418bf07: decisions row M1005 (no new number; PROVISIONAL until you confirm) and a status paragraph in design_plan.md (held-weight ramp section).

Same harness as section 4, run from the fixed worktree, forced stances of the report seeds (rows "head + fix" in the table above):
* the ramp fades over 0.3 s at landing: 2.18 / 2.21 / 2.14 N at landing, 1.14 / 1.15 / 1.11 N at +0.15 s, 0.0002 N at +0.30 s (seeds 1 / 2 / 3), the feedforward's clock follows the live clock (difference 0.007 s);
* the beaker does not rise at set-down: lift 0.15 / 0.04 / 0.02 mm (was 5.02 / 24.58 / 21.32 mm); the hand moves -0.39 / -0.34 / -0.20 mm landing to release (was +5.4 / +24.2 / +21.1 mm);
* fall after release: -0.04 / 0.30 / 0.18 mm (was 5.61 / 25.31 / 21.44 mm). The harness-side counterfactual on the head (seed 2) gave identical numbers to the real fix (0.04 and 0.30 mm).

The same on the report's own pipeline runs (with perception, chosen stance; a trace of every second simulator step (2.67 ms) around the place; the landing here is the first row where the live ramp is below 99% of full, about 0.05 s after the landing tick, so "max rise" reads 0.00 here against 0.15 / 0.04 / 0.02 mm in the table above; before = the report's traces trace2_s*.jsonl, after = after/trace_s*.jsonl, same metric code):

| seed | | landing (s) | beaker bottom at landing (mm) | max rise before release (mm) | hand rise landing to let-go (mm) | beaker bottom at let-go (mm) | fall after release (mm) | j7 offset before / +0.5 s (rad) |
|---|---|---|---|---|---|---|---|---|
| 1 | before (26a3a023) | 83.24 | 0.92 | 4.78 | 5.08 | 5.70 | 5.81 | not logged |
| 1 | after (eef78c2f) | 83.50 | 0.72 | 0.00 | -0.75 | -0.26 | -0.15 | -0.0939 / -0.0532 |
| 2 | before (26a3a023) | 82.54 | 1.86 | 21.34 | 21.13 | 23.20 | 23.30 | not logged |
| 2 | after (eef78c2f) | 83.68 | 0.52 | 0.00 | -0.37 | 0.13 | 0.24 | -0.0947 / -0.0533 |
| 3 | before (26a3a023) | 98.23 | 1.04 | 17.95 | 17.86 | 18.98 | 19.09 | not logged |
| 3 | after (eef78c2f) | 98.23 | 0.12 | 0.00 | -0.23 | -0.12 | -0.01 | -0.0952 / -0.0533 |

The final episode result stays SUCCESS on all three seeds. The result file's `place_offset_mm` (how far the finished beaker is from the intended spot) changed: seed 1 1.8 to 8.74 mm, seed 2 5.29 to 3.56 mm, seed 3 6.86 to 4.19 mm. Seed 1 got worse; I did not look into why (the place is now carried without the 5 mm lift that used to move the beaker as well as drop it, so the landing spot is no longer the lifted-and-dropped one, but I have not measured that). Episodes end 1.4 to 3.3 s earlier (101.9 / 101.9 / 112.1 s against 103.3 / 105.3 / 114.3 s).

## 7. Side effect to know about

The bug also made the carry unsupported (ramp 0) since 2026-12-04. The sag layer's learned values, the weighing outcomes and every baseline that holds an object, recorded since then, were produced that way (navigation-only runs are not affected). After the fix the carry has the weight support: the feedforward offset on joint 7 in the carry is -0.094 rad instead of -0.053 rad (as in the old copy). The sag layer's own learned trim was not measured here. Anything calibrated against the buggy carry (thresholds tuned from runs since Dec 4) may need to be looked at. I changed none of them.


## 8. Tests

**Targeted tests on the fixed code** (through run_capped.sh, CAP_GB 4): gravity_ff_test PASS (13 checks), held_mass_clear_test PASS, lift_weigh_test PASS, weight_reading_timing_test PASS, landing_cue_test PASS, sag_layer_test PASS (13), held_load_valid_test PASS, release_gripper_fixes_test PASS; held_mass_ramp_test exit 1: `FileNotFoundError` for data/closed_loop/on_20261029_1453/recording/meta.json (a data folder that is not in this worktree). The same test fails the same way on the pre-fix code.

**Full suite on the fixed code** (tag fixsuite_20261223, 05:24 to 08:49, run once under the shared lock; summary data/logs/suite_fixsuite_20261223_summary.txt): 133 tests, 108 pass, 25 fail. Every one of the 25 was rerun on the pre-fix code (a copy of eef78c2f~1 with the same data folder; same run_timed.py wrapper, same caps). **All 25 give the same result before and after the fix**, so no test changed its result because of the fix:

| cc_loop_tests | exit 1: OpenGL.raw.EGL._errors.EGLError: <exception str() failed> | exit 1: OpenGL.raw.EGL._errors.EGLError: <exception str() failed> | same |
| forced_drop_held_test | exit 1: TypeError: PerceptionSource._depth_sighting() missing 1 required positional argument: 'fr' | exit 1: TypeError: PerceptionSource._depth_sighting() missing 1 required positional argument: 'fr' | same |
| forced_finger_push_test | exit 1: TypeError: PerceptionSource._depth_sighting() missing 1 required positional argument: 'fr' | exit 1: TypeError: PerceptionSource._depth_sighting() missing 1 required positional argument: 'fr' | same |
| four_doors_guard_test | exit 1:   FAIL  the known-open counts match the code; src/control_loop.py:388: LABELS entry 'mj_name2id(...)' has no s | exit 1:   FAIL  the known-open counts match the code; src/control_loop.py:388: LABELS entry 'mj_name2id(...)' has no s | same |
| full_check_test | exit 1: 30/32 checks passed | exit 1: 30/32 checks passed | same |
| held_mass_ramp_test | exit 1: FileNotFoundError (data/closed_loop/on_20261029_1453/recording/meta.json missing) | exit 1: FileNotFoundError (same file) | same |
| mpvi_monitor_test | exit 1: 14/15 checks passed | exit 1: 14/15 checks passed | same |
| mpvi_pipeline_test | exit 1: 13/14 checks passed | exit 1: 13/14 checks passed | same |
| nav_pipeline_follow_localizer_test | exit 143:  | exit 143:  | same |
| nav_pipeline_follow_test | exit 124: TIMEOUT (stopped by TERM at 09:32; last line "gripper_opened: the check says PASS") | exit 124: TIMEOUT (stopped by TERM at 08:49; last line "gripper_opened: the check says PASS") | same |
| orchestrator_retry_test | exit 1: 5/13 checks passed | exit 1: 5/13 checks passed | same |
| perception_frame_gate_test | exit 1: KeyError: 'frame_pose_gate_m' | exit 1: KeyError: 'frame_pose_gate_m' | same |
| perception_fusion_test | exit 1: AttributeError: 'WorldObject' object has no attribute 'empty_count' | exit 1: AttributeError: 'WorldObject' object has no attribute 'empty_count' | same |
| perception_kinds_test | exit 1: AttributeError: 'WorldObject' object has no attribute 'empty_count' | exit 1: AttributeError: 'WorldObject' object has no attribute 'empty_count' | same |
| perception_locator_test | exit 1: KeyError: 'frame_pose_gate_m' | exit 1: KeyError: 'frame_pose_gate_m' | same |
| perception_robot_moves_test | exit 1: FAIL (5 failed): 4. the estimate is the pad plus the offset, every tick, sightings within slip_check_m do not  | exit 1: FAIL (5 failed): 4. the estimate is the pad plus the offset, every tick, sightings within slip_check_m do not  | same |
| perception_shared_source_test | exit 1: FAIL (3 failed) | exit 1: FAIL (3 failed) | same |
| perception_switch_test | exit 1: FAIL (2): c. the held beaker is at the pad (detections at the bench do not move it), c. on release the beaker  | exit 1: FAIL (2): c. the held beaker is at the pad (detections at the bench do not move it), c. on release the beaker  | same |
| perception_visible_features_test | exit 1: FAIL: ['4-edge fit at dist 0.9: sd 21.5 mm within 25 % of the box-centre sigma 21.5 mm', '4-edge fit at dist 1 | exit 1: FAIL: ['4-edge fit at dist 0.9: sd 21.5 mm within 25 % of the box-centre sigma 21.5 mm', '4-edge fit at dist 1 | same |
| safety_filter_braking_rest_latch_test | exit 1: PASS C the moving approach is unchanged by the switch (same gap series with switch False) | exit 1: PASS C the moving approach is unchanged by the switch (same gap series with switch False) | same |
| safety_filter_guard_landing_test | exit 1: PASS D before any contact (first 20 ticks) the statuses and joint values are the same with the switch on and o | exit 1: PASS D before any contact (first 20 ticks) the statuses and joint values are the same with the switch on and o | same |
| safety_filter_step_limit_test | exit 1: FAILED (1): the default switch is on | exit 1: FAILED (1): the default switch is on | same |
| search_display_isolation_test | exit 1: FileNotFoundError: [Errno 2] No such file or directory: '/home/vboxuser/scratch/bisect_weight_clock/prefix/dat | exit 1: FileNotFoundError: [Errno 2] No such file or directory: '/home/vboxuser/projects/ot-pp-fix/data/demo_record/re | same |
| search_timeline_test | exit 1: FileNotFoundError: [Errno 2] No such file or directory: '/home/vboxuser/scratch/bisect_weight_clock/prefix/dat | exit 1: FileNotFoundError: [Errno 2] No such file or directory: '/home/vboxuser/projects/ot-pp-fix/data/demo_record/re | same |
| vlm_checker_test | exit 1: 42/48 checks passed | exit 1: 42/48 checks passed | same |

Limits of this comparison: I did not run the full suite on the pre-fix code (3 more hours, and the project rule is one full suite per night). So a test that FAILED before and PASSES now would not show up here; and a test that passes both times could still have changed its numbers. The tests that run a held beaker through a place (mpvi_pipeline_test 13/14, mpvi_monitor_test 14/15, full_check_test 30/32, orchestrator_retry_test 5/13) give the same check counts on both sides. Most of the 25 are failures that were there before (perception tests that expect code from a later branch; missing data folders; safety-filter default switch; the stale four-doors line labels). The suite also says that reach_map_restamp now passes and should be removed from experiments/known_failing.txt (not touched).

## 9. Not done, noticed, decisions needed

Not done:
* No full suite on the pre-fix code (see section 8).
* Counterfactual (live clock at the harness) not run for 6739fa73 seed 1 (started, killed when I changed the queue), nor for head seeds 1 and 3. The real fix was run on all three head seeds in the harness and in the report's pipeline.
* e0f4e3b3 seed 3 and the old copy seed 3 on the report's stance: the older code rejects that stance; the seed-3 old/6739fa73 columns use a different stance (section 3).
* The sag layer's learned trim was not measured before and after.
* Memory use of the offline check and the unmeasured peak RSS for the tests: run_capped.sh logs hold them.
* No test was added for the fix (build only what was asked). Suggestion: a pure test that `sense_kin()`'s state carries the loop's clock while a held-mass ramp is running (the same state read by `gff.torques` must return the ramp's live value).

Noticed, not changed:
* src/weight_estimate.py `hand_load`/`hand_load_with_balance_point` use their own scratch with clock 0 and so read the ramp's start value; fine at a first pick (0), but not on a re-pick after a drop.
* place_offset_mm in the report runs changed after the fix (seed 1 1.8 to 8.74 mm); not investigated.
* The old, e0f4e3b3 and 6739fa73 copies carry the safety-filter ValueError (1022 versus 1024) that 8eed66b7 fixed later on the same branch.
* The four-doors guard test already fails on 26a3a023 (stale line labels); the fix did not shift any line (the edit is on an existing line), so it did not change that.

Decisions for you:
1. Confirm the fix (M1005 is PROVISIONAL until you do) and whether it goes to main with the rest of postplace-fix.
2. Everything since 2026-12-04 that holds an object was made with the bug: baselines, learned sag values, any threshold tuned from those runs. Which should be regenerated, and when.
3. Whether to investigate the seed-1 `place_offset_mm` change (1.8 to 8.74 mm) before the fix is merged.
4. Whether to add the pure regression test above.
5. Whether a full pre-fix suite should be run (overnight) to list tests that changed from fail to pass.

## 10. Files

Scratch (~/scratch/bisect_weight_clock/): bw_run.py (harness), analyze.py, trace2_metrics.py, tables.py, drivers driver*.sh and *_status.txt, logs/, runs/<copy>_s<seed>/ (steps.npz, window.csv, analysis.json, drop_trace/), after/ (pipeline traces), table_*.md, table_window_*.txt, windows_excerpt.txt, commits_touching.txt, commits.txt, testlist.txt, report.md. Repo: docs/reports/20261223_bisect_weight_clock.md (this file), docs/progress.md, docs/design_plan.md, docs/mpvi_decisions.md (M1005), src/control_loop.py (one line).
