# Neck vs shoulders and upper arms at the driving pose (item 3g, NAV-75 step 1)

Date: 2026-12-14, about 22:10 UTC. Branch p3g2-neck-wiring. Geometry only (forward kinematics, no stepping, no episode).
Script: experiments/neck_shoulder_sweep.py. Output: data/camera_head/neck_shoulder_sweep.json (git-ignored).

## Correction (2026-12-14, after the geometry checks)

- The pan body vs shoulder mount pair (head_pan_part vs left/right shoulder_mount, about 21 mm in the table above and under "Problem 2") is ON the filter's never-close list (src/safety_filter/config.py, M470, source "decided"). This sweep ran with `use_never_close=False`, so it counted that pair. Its gap depends on pan only (docs/reports/20261214_2233_neck_geometry_checks.md, section 1). Under David's rule (exclude the pair if this step clears it), the allowed-angle table in force leaves it out (NAV-81).
- The NOT CLEAR verdict stands for the other pairs: the camera box vs left_link1_2 (contact at pan +31 at 82 deg down) and camera box vs right_link2 (12.1 mm at pan -52), both filter-shape gaps (see the geometry report: real mesh gaps 58.7 mm left and 66.3 mm right, so the filter's shapes are conservative here).

## Verdict

**NOT CLEAR.** The neck does not keep 30 mm from the shoulders and upper arms at every pan, at 82 deg down (or at any other tilt tested).
Per David's NAV-75 rule (camera check on by default either way; neck moves while driving only if clear), **neck motion while driving is NOT enabled.** The neck may move only while the base is stopped, and that part is not wired yet (see "Not done").

Closest pairs at the verdict tilt (82 deg below level, the top of the tilt range):

| side | closest distance | pan | closest pair (filter shape ids) |
|---|---|---|---|
| left | **-1.36 mm (penetration)** | +31 deg | eagle_cam_body_box vs left_link1_2 |
| right | 12.11 mm | -52 deg | eagle_cam_body_box vs right_link2 |

Margin: 30 mm, src/safety_filter/config.py:34 (`MARGINS["robot_robot_m"] = 0.03`, PROVISIONAL, M288). A pair below it is checked by the filter as closing. "Clear" = closest gap at or above 30 mm at every pan, both sides: not met on either side.

## Setup (where each value comes from)

- Driving pose = zombie pose: the arms go to the home pose at the spawn (ARMS phase) and stay there through PEDESTAL, START and DRIVE. src/staging_source.py:35 (DRIVE "arms at home") and :458 (`home = home_targets(model, task_cfg)`). home_targets: src/task_beaker_hotplate.py:306. Values: TASK_CFG `home_q_left` / `home_q_right`, src/task_config.py:96-97; `home_variation_rad` is zero (src/task_config.py:98), so the pose is exactly the configured one.
- Pedestal: TASK_CFG `pedestal_q` = 0.155 m (src/task_config.py:88).
- Pan: HEAD_CFG `pan_range_deg` = (-90, 90), src/robot_specs.py:212 (row M457). Swept in 1 deg steps (181 pans).
- Tilt: HEAD_CFG `tilt_below_level_range_deg` = (0, 82), src/robot_specs.py:213. The verdict tilt is the top, 82 deg below level. Note: the config comment says 82 is David's "65 deg down" read as the tilt joint's angle (65 + 17 deg camera pitch, src/robot_specs.py:211 and src/head.py `tilt_joint_from_below_level`). So "82 deg below level" is a derived value (it is the camera's optical axis, below level). The working tilt 50 deg (src/robot_specs.py:215) and level 0 are also reported.
- Shapes and distance: the safety filter's own. RobotShapes (src/safety_filter/shapes.py, set_state :204, place_arrays :248) on the shape list of data/safety_filter/robot_shapes.json, and gap_between (src/safety_filter/touch.py:169) for each pair. The robot-only model is the filter's (src/safety_filter/robot_model.py shared_robot_only_model).
- Neck shapes checked: head_pan_part (pan body), head_tilt_bracket (tilt body), eagle_cam_body_box (camera head). head_pan_servo (the pan servo case, fixed to the plate, M467) and head_bracket_plate (fixed to the torso top, M464/M470) are reported as information only.
- Arm shapes in the verdict, per side: shoulder_mount, link1_1 to link1_3, link2, link3_1, link3_2. Forearm, wrist, hand and palm shapes are information only.
- Neck pose: the filter's RobotShapes sets its state with the neck at its zero joints, so the sweep sets the neck pan and tilt on the filter's own data and runs mj_kinematics (the filter itself does not pose the neck; see "Needs a decision").

## Results

Closest gap per pan (every 10 deg), top tilt 82 deg below level, mm, with the closest pair:

| pan (deg) | left | left pair | right | right pair |
|---|---|---|---|---|
| -90 | 24.2 | head_pan_part \| left_shoulder_mount | 24.1 | eagle_cam_body_box \| right_shoulder_mount |
| -80 | 25.7 | head_pan_part \| left_shoulder_mount | 22.9 | head_pan_part \| right_shoulder_mount |
| -70 | 25.9 | head_pan_part \| left_shoulder_mount | 21.8 | head_pan_part \| right_shoulder_mount |
| -60 | 24.6 | head_pan_part \| left_shoulder_mount | 14.6 | eagle_cam_body_box \| right_link2 |
| -50 | 23.0 | head_pan_part \| left_shoulder_mount | 12.2 | eagle_cam_body_box \| right_link2 |
| -40 | 21.9 | head_pan_part \| left_shoulder_mount | 16.5 | eagle_cam_body_box \| right_link2 |
| -30 | 21.1 | head_pan_part \| left_shoulder_mount | 18.9 | eagle_cam_body_box \| right_shoulder_mount |
| -20 | 20.8 | head_pan_part \| left_shoulder_mount | 20.7 | eagle_cam_body_box \| right_shoulder_mount |
| -10 | 21.0 | head_pan_part \| left_shoulder_mount | 22.8 | head_pan_part \| right_shoulder_mount |
| 0 | 20.7 | eagle_cam_body_box \| left_link1_2 | 21.8 | head_pan_part \| right_shoulder_mount |
| 10 | 9.9 | eagle_cam_body_box \| left_link1_2 | 21.1 | head_pan_part \| right_shoulder_mount |
| 20 | 2.0 | eagle_cam_body_box \| left_link1_2 | 20.8 | head_pan_part \| right_shoulder_mount |
| 30 | -1.3 | eagle_cam_body_box \| left_link1_2 | 21.0 | head_pan_part \| right_shoulder_mount |
| 40 | -0.9 | eagle_cam_body_box \| left_link1_2 | 21.7 | head_pan_part \| right_shoulder_mount |
| 50 | 0.2 | eagle_cam_body_box \| left_link1_2 | 22.8 | head_pan_part \| right_shoulder_mount |
| 60 | 3.2 | eagle_cam_body_box \| left_link1_2 | 24.3 | head_pan_part \| right_shoulder_mount |
| 70 | 8.1 | eagle_cam_body_box \| left_link1_2 | 25.8 | head_pan_part \| right_shoulder_mount |
| 80 | 13.1 | eagle_cam_body_box \| left_link1_2 | 25.8 | head_pan_part \| right_shoulder_mount |
| 90 | 16.9 | eagle_cam_body_box \| left_link1_2 | 24.4 | head_pan_part \| right_shoulder_mount |

Two separate problems:

1. **Camera head vs the left upper arm (link1_2), at 82 deg down.** Below 30 mm for pans +10 to +90 deg on the left side, and in contact (-1.36 mm) near +31 deg. This is the pair M547 already names (left_link1_2 vs eagle_cam_body_box). It is tilt-dependent: at the working tilt (50 deg) the left minimum is 12.7 mm (+33 deg), at level it is not this pair. The right side has the mirror problem: eagle_cam_body_box vs right_link2 at -60 to -40 deg, 12.2 to 16.5 mm.
2. **Pan body vs the shoulder mount, at every tilt.** head_pan_part vs left_shoulder_mount (about 21 to 26 mm) and vs right_shoulder_mount (about 21 to 26 mm) is below 30 mm at every pan, and does not depend on the tilt. It is the pan body on the plate, next to the shoulder mounts on the torso top. Not on the filter's never-close list (src/safety_filter/config.py:174-190 lists the plate, pan servo, pan body, tilt bracket and camera pairs, and the pan servo case vs the shoulder mounts). With this pair excluded, the closest gap at the verdict tilt is still -1.36 mm (left) and 12.11 mm (right); at level tilt, excluding it, the closest gap is 32.1 mm on both sides (so level is clear apart from this pair).

Other tilts, closest pair per side (all pans):

| tilt (deg below level) | left min | left pair | right min | right pair |
|---|---|---|---|---|
| 82 (top, verdict) | -1.36 mm (+31) | eagle_cam_body_box \| left_link1_2 | 12.11 mm (-52) | eagle_cam_body_box \| right_link2 |
| 50 (working) | 12.72 mm (+33) | eagle_cam_body_box \| left_link1_2 | 20.82 mm (+20) | head_pan_part \| right_shoulder_mount |
| 0 (level) | 20.82 mm (+51) | head_pan_part \| left_shoulder_mount | 20.82 mm (+20) | head_pan_part \| right_shoulder_mount |

Information only: the pan servo case (head_pan_servo) vs the shoulder mount at 11.2 mm at every pan (a fixed pair, see the never-close note above); forearm and up shapes at least 135 mm.

## Caveats

- The gaps are the filter's capsule and box approximations, not the mesh distances of the neck study (experiments/neck_fixed_sweep.py, M470). The filter's approximations are the ones its checks use, so they are the right numbers for the filter's margin.
- The verdict is about the 30 mm margin. Contact (distance at or below 0) occurs in one place: camera box vs left upper arm (link1_2), at 82 deg down, pans about +20 to +40 deg.
- Peak memory of the script: 2.24 GB (measured with /usr/bin/time -v on a direct run). A run at CAP_GB=1.5 was OOM-killed (journal: run-p923791 oom-kill), so the cap was raised to 3.3 GB.
- The run through experiments/run_capped.sh did not get a slot in time (queued behind 6 GB jobs; the queued attempts at 21:50, 21:58, 22:00 and 22:01 were stopped or OOM-killed at 1 to 1.5 GB). The numbers in this report come from a direct run of the same script (python experiments/neck_shoulder_sweep.py, MUJOCO_GL=egl), not from run_capped. Rerun through run_capped at CAP_GB=3.3 when a slot is free, to get the log.

## Needs a decision (David)

1. Whether a 30 mm check (or a tilt limit for the camera head near the left arm, roughly 50 deg or less at pans 0 to +60) is the rule for the neck while driving. The neck can still tilt to 82 deg in the normal run; the sweep says it cannot be moved freely while driving.
2. The pan body vs shoulder mount pair (about 21 mm at every pan and tilt): a geometry change or a per-pair margin. Not changed here.
3. Whether 82 deg below level is right: the config says it is 65 deg joint + 17 deg pitch, from David's "65 deg down" (src/robot_specs.py:213 comment). Confirm which number David means.
