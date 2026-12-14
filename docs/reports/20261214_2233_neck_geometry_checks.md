# Neck geometry checks: pan body vs shoulder mounts, filter shapes vs meshes, real tilt limits (item 3g2c)

Date: 2026-12-14, about 22:33 UTC. Branch p3g2-neck-geometry (worktree ot-p3g2c, from main). Geometry only: forward kinematics and distances, no stepping, no episode. No change to src/ or config.
Scripts: experiments/neck_geometry_checks.py (new) and experiments/neck_shoulder_sweep.py (copied from branch p3g2-neck-wiring, reused for `placed_from_arrays`, credit to its author).
Output: data/camera_head/neck_geometry_checks.json (git-ignored). Run log (final): data/logs/neck_geometry_checks_20261214_2231_run3.log (through run_capped, CAP_GB 3.3, exit 0, peak RSS about 2.2 GB in run 1).
Earlier logs: data/logs/neck_geometry_checks_20261214_2228_run2.log (same numbers, without the live-filter check).

## Summary

1. **Pan body vs shoulder mounts: the gap is a function of pan only, and the pair is already on the never-close list.** No new entry is proposed. The sweep report (branch p3g2-neck-wiring, docs/reports/20261214_neck_shoulder_sweep.md, "Not on the filter's never-close list") is wrong: the merged list holds the pair with source "decided" (src/safety_filter/config.py:197-198, M470; data/safety_filter/robot_shapes.json never_close_pairs). The filter's gap is 20.82 mm at its minimum, and the mesh gap is 32.41 mm.
2. **Mesh vs filter at the worst poses: the overlap is not real.** The camera hull and the left upper-arm mesh are 58.7 mm apart at pan +31, tilt 82 deg (the filter says -1.36 mm). On the right, 61.3 mm to link1 and 66.3 mm to link2 at pan -52, tilt 82 deg (the filter says 12.1 mm). The cause is the shape of the capsules (link1_2 radius 45.4 mm), not the box sizes, which are exact. The closest real approach is the shoulder mount at 41.7 mm, a pair already on the never-close list.
3. **Real tilt limits: none found.** The CAD has no stop, cable or limit geometry, the servo spec is not in the repo or deps/, and the 82 deg top is 65 + 17 (joint reading 65).
4. **New finding (not in the task):** the live safety filter never sees the neck's real angles. RobotState has no neck fields, so the filter places the neck at its home pose (pan 0, tilt 50 deg below level). The camera clearances it uses are therefore at the working pose only. This matters for the NAV-75 rule (neck moves while driving only if clear). See "Needs a decision" 2.

## Item 1: pan body vs shoulder mounts

### 1a. Kinematic chain (from src/head.py add_head and the model)

| Shape (filter id) | Frame body | Path to the common ancestor openarm_body_link0 (torso) | Joints on the path |
|---|---|---|---|
| head_pan_part | head_pan (geoms pan_horn, pan_side_frame, tilt_servo_case, cap, base, led_cap, lug_a, lug_b) | head_pan, then head_bracket (fixed, pos base_pos_m) | head_pan_joint (hinge, axis +z) |
| left_shoulder_mount | openarm_left_link0 (geom openarm_left_link0_collision) | openarm_left_link0 directly | none |
| right_shoulder_mount | openarm_right_link0 (geom openarm_right_link0_collision) | openarm_right_link0 directly | none |

- The neck chain is torso (openarm_body_link0) -> head_bracket -> head_pan (pan hinge) -> head_tilt (tilt hinge) -> eagle_cam_body. The tilt joint is a child of head_pan, so it is not on the path to the pan part. Sources: src/head.py:160-169; base_pos_m src/robot_specs.py:207.
- The shoulder mounts are link0 of each arm, with no joint between them and the torso. The arm joints start at link1 (list of the path above). Sources: the filter's shape specs (data/safety_filter/robot_shapes.json, shapes "left_shoulder_mount", "right_shoulder_mount": frame openarm_*_link0, "fixed to the torso").
- Everything above the common ancestor (pedestal slide, base float) moves both bodies together, so it cannot change the gap.
- Conclusion: the gap depends on the pan joint only.

### 1b. Numbers (filter gap, gap_between of src/safety_filter/touch.py, zombie arms, pedestal 0.155 m)

| Check | Left pair | Right pair |
|---|---|---|
| Pan -90..90 (1 deg), tilt 0..82 (5 deg, 17 values): min | 20.82 mm (pan +51) | 20.82 mm (pan +20) |
| same grid: max | 25.99 mm (pan -74) | 25.99 mm (pan +75) |
| spread over tilt at any pan | 0.00 mm | 0.00 mm |
| 200 random states (arm joints uniform in model limits; pedestal at min, at max, or random; random base pose; random fingers), 4000 (pan, tilt) pairs: largest deviation from the pan-only value | 0.00 mm | 0.00 mm |
| full turn 0..360 deg (0.5 deg step), tilt 0 and 82: min | 20.82 mm (at -129 deg, outside the pan range) | 20.82 mm (at +130.5 deg, outside the pan range) |
| full turn, pan range only | 20.82 mm | 20.82 mm |
| Lipschitz bound for the 1 deg grid (see below): min over all pan | 20.67 mm | 20.67 mm |

- Full turn: the closest approach over a whole turn is the same as over the pan range, so the joint limit does not set it.
- Lipschitz bound: the pan part's farthest point from the pan axis is R_P = 17.45 mm (corner of the box, src/head.py axis at the bracket origin). Moving the pan by d radians moves every pan-part point by at most R_P * d, and the set distance changes by at most that much. With a half step of 0.5 deg between grid points, the continuous minimum is at least 20.82 - 0.15 = 20.67 mm.
- Radial bound from the shoulder side: the shoulder capsule's nearest point to the axis is 54.2 mm away and its radius is 58.1 mm, so the bound is -21.3 mm. The analytic bound is useless here; the proof rests on the numbers above and the chain.

Mesh distance (mj_geomDistance between the pan part's convex hulls and each shoulder mount's collision mesh, pan 1 deg, tilt 5 deg):

| Check | Left | Right |
|---|---|---|
| min over pan and tilt | 32.41 mm (pan +37, tilt 0; the same at every tilt) | 32.41 mm (pan +37) |
| full turn min | 32.41 mm | 32.41 mm |
| Lipschitz bound (32.41 - 0.15) | 32.26 mm | 32.26 mm |

- M470 recorded 32.4 mm (its 5 deg grid put the minimum at pan -35); the value is the same.

### 1c. Verdict and proposal

- The gap for the pair is a function of pan only: proved by the chain (1a) and the numbers (1b).
- **The filter's gap is 20.8 mm (below the 30 mm margin) but the real mesh gap is 32.4 mm (above the margin, 2.4 mm to spare).** The pair is exempt from the filter because of M470 (decided, PROVISIONAL). That exemption is consistent with the mesh.
- Proposal: **no new never-close entry**. The entry is in the list already (src/safety_filter/config.py:197 `("head_pan_part", "left_shoulder_mount")` and :198 for the right side, M470; the merged list has them with source "decided"). Adding a duplicate would change nothing.
- Caveat for David: the M470 entry uses the 5 mm rule. The never-close soundness proof (docs/safety_filter_never_close_soundness.md) uses margin + 1 cm = 40 mm. The pair's mesh gap is 32.4 mm, so it meets the margin but not the 40 mm soundness threshold. See "Needs a decision" 1.

## Item 2: mesh vs filter shape at the worst poses

Worst poses from the sweep report: left pan +31 deg, right pan -52 deg, tilt 82 deg below level, arms at the zombie pose, pedestal 0.155 m. Mesh = MuJoCo mj_geomDistance between the convex collision hulls (as experiments/neck_fixed_sweep.py, M470), not the STL visual meshes.

| Pose | Mesh: camera hull vs arm group | Mesh distance | Filter gap (same pair) |
|---|---|---|---|
| Left, pan +31, tilt 82 | left_link1 (link1_2 capsule group) | 58.67 mm | left_link1_2: **-1.36 mm** |
| Left, same | left_link2 | 69.42 mm | left_link2: 21.24 mm |
| Left, same | left_shoulder mount (link0) | 41.65 mm (closest of all arm geoms) | left_shoulder_mount: 18.89 mm |
| Right, pan -52, tilt 82 | right_link2 | 66.31 mm | right_link2: **12.11 mm** |
| Right, same | right_link1 | 61.32 mm | right_link1_3: 29.91 mm |
| Right, same | right_shoulder mount (link0) | 41.65 mm (closest of all arm geoms) | right_shoulder_mount: 20.47 mm |

Verdict: **the filter's overlap is not real.** No camera-to-arm mesh pair touches; the closest real approach at the worst pose is the shoulder mount, at 41.7 mm (on the never-close list, M470: "41.7 mm (pan 70, tilt 82)"). The filter's -1.36 mm is 60 mm less than the mesh gap to link1.

### 2a. Why the filter gap is so much smaller

At the mesh closest point on link1 (left), the point is 10.2 mm from the segment of left_link1_2, but that capsule has radius 45.4 mm, so its surface is 35 mm beyond the point toward the camera. Its radius is set by the far side of the link (43.3 mm needed for the 23 vertices assigned to it), so the capsule bulges toward the camera by 35 mm. The right link2 capsule (radius 49.2 mm) shows the same effect (the closest mesh point is 24 mm from its segment, the capsule surface lies 25 mm beyond it). This is an approximation of the link's shape, not a padding error in the usual sense.

Values from the run (data/camera_head/neck_geometry_checks.json, item2_worst_pose.*.capsule_check_at_mesh_closest_point):

| Pose | Arm group | Mesh closest point in the link frame (mm) | Capsule | Distance to segment (mm) | Radius (mm) | Distance minus radius (mm) |
|---|---|---|---|---|---|---|
| Left | link1 | (-18.9, -41.0, 0.5) | left_link1_2 | 10.2 | 45.4 | **-35.3** |
| Left | link1 | same | left_link1_1 / left_link1_3 | 20.1 / 66.1 | 13.9 / 56.1 | 6.2 / 9.9 |
| Left | link2 | (-3.3, 20.4, -44.5) | left_link2 | 24.0 | 49.2 | -25.2 |
| Right | link1 | (-28.0, 37.6, 2.3) | right_link1_3 | 17.8 | 34.8 | -17.0 |
| Right | link2 | (-3.3, -20.4, -44.5) | right_link2 | 24.0 | 49.2 | -25.2 |

### 2b. Padding of each filter shape against its own mesh vertices

| Shape | Kind | Padding (mm) | Note |
|---|---|---|---|
| eagle_cam_body_box | box | 0.0 on all 3 axes | min-volume box of the camera's hulls, exact |
| head_pan_part | box | 0.0 on all 3 axes | exact |
| head_tilt_bracket | box | 0.0 on all 3 axes | exact |
| left_link1_1 | capsule | 13.9 (no vertex assigned to it) | unused on link1; its radius is large |
| left_link1_2 | capsule | 2.2 (radius 45.44 vs needed 43.27 for 23 vertices) | the bulge toward the camera is 35 mm (2a) |
| left_link1_3 | capsule | 0.0 (needed 56.11, 156 vertices) | |
| left_link2 | capsule | 0.0 (needed 49.16, 137 vertices) | bulge 25 mm at the closest point |
| left_shoulder_mount | capsule | 0.0 (needed 58.12, 404 vertices) | |
| right_link1_1 / 1_2 / 1_3 | capsule | 0.0 / 0.0 / 0.8 | |
| right_link2 | capsule | 0.0 (needed 49.16, 137 vertices) | bulge 25 mm at the closest point |
| right_shoulder_mount | capsule | 0.0 (needed 58.12, 404 vertices) | |

- All capsules are fitted so that the radius just covers their own vertices (padding 0 to 2 mm). The over-estimate is the capsule's round shape, which fills the space in every direction.
- No mesh vertex is outside the union of its capsules (uncovered depth 0.0 for every group).

### 2c. Right pose (pan -52, tilt 82)

Same result: the closest mesh approach is the right shoulder mount at 41.65 mm; the right link2 mesh is 66.3 mm away, while the filter's right_link2 capsule gives 12.1 mm (bulge 25 mm).

## Item 3: real tilt limits

Required values, and what was found:

| Quantity | Value | Source |
|---|---|---|
| HEAD_CFG tilt range | (0, 82) deg below level; joint reading (-17, 65) | src/robot_specs.py:213 (M463), src/head.py:58-61 |
| 82 deg below level | = joint 65 + 17 deg camera pitch | src/robot_specs.py:211, src/head.py:46-55 |
| Working tilt | 50 deg below level = joint 33 | src/robot_specs.py:215 |

Matching table (the joint reading is the camera-axis angle minus 17):

| Camera axis, deg below level | Tilt joint reading, deg | Meaning |
|---|---|---|
| 0 | -17 | level (David: "at least level") |
| 50 | 33 | working pose (M463) |
| 65 | 48 | if David's "65 deg down" is the camera's pitch (not the joint) |
| 82 | 65 | current top (David's "65 deg down" read as the joint, M463) |

What the sources show for real limits:

- **CAD (assets/neck/OstrichArm.STEP):** no stop, cable or limit geometry. Zero matches for cable, wire or harness; zero for stop, limit or range. The products are the plate and bracket, the camera, the DC15_A01 dummy cases, FPX330-H101 and FPX330-S102 (brackets or horns), and the Robotis servo models XC-330 and XL,XC-330.stp (assets/neck/OstrichArm.STEP lines 1231, 2954, 22151, 35171, 47801, 57429). No mechanical stop solid is in the 21 solids of assets/neck/neck_cad.json.
- **Hull contacts in the CAD model:** the tilt part and the pan part overlap at every tilt, because the tilt servo sits on the pan part's side frame (src/safety_filter/config.py:179; M465, docs/mpvi_decisions.md:831). A hull contact therefore carries no stop information. The camera box and the arms do not touch at any pose checked: the closest mesh approach at the worst poses is 41.7 mm (item 2).
- **Servo spec (Robotis XC-330):** not in the repo, not in deps/ (no file matches xc-330, dynamixel or robotis in deps/), and no download was made. Recollection, NOT checked here: the XC-330 family's default position range is a full turn (0 to 4095 counts), so any limit at 65 deg would be a firmware setting (Min/Max Position Limit in the control table), not a mechanical stop. The team must confirm this from the Robotis control table.
- **Earlier search:** docs/reports/20261214_1517_neck_limits.md (item 1g) searched the same sources and found no limits.

Result: **no real tilt limits found.** The current 0 to 82 range remains a placeholder (David's number, M463). What is missing: the XC-330 control table (Min and Max Position Limit values, and the default), the horn stop angles from the hardware drawing, and the bracket's real travel (the team's drawing, not the CAD solids).

## Needs a decision (David)

1. **Pan body vs shoulder mounts exemption (M470).** The pair is exempt. Its mesh gap is 32.4 mm (above the 30 mm margin, below the 40 mm soundness threshold). Options: (a) keep M470 as it is (the pair is in the list; no change); (b) keep it and state the exemption rule as "mesh gap at or above the margin at every pan" (the rule holds for this pair); (c) remove it and let the filter check it (it would report 20.8 mm and stop nothing, because the neck is not in the filter's state, see 2).
2. **The live filter does not see the neck's real angles.** RobotState has no neck pan or tilt (src/safety_filter/shapes.py:56-70). RobotShapes.set_state puts the neck at qpos0 (pan 0, tilt 50 below level). Measured: left camera vs link1_2 33.9 mm, right camera vs link2 55.3 mm, at that pose. So the neck-clearance check (NAV-75: neck moves while driving only if clear) does not test the real neck pose. Options: (a) add the neck pan and tilt to RobotState (an interface change, David's call); (b) allow neck motion only when the filter's neck pose is the working pose; (c) keep as it is and document that the neck is checked at the working pose only.
3. **Capsule shape of link1_2 (and link2).** The capsule bulge gives a phantom contact 60 mm from the mesh's real gap (left pose). The M547 test encodes this (experiments/safety_filter_neck_margin_test.py). Options: split the link capsule, use a convex decomposition of the link, or accept the conservative stop. A shape change is a geometry decision.
4. **Tilt reading 82 vs 65 below level** (already in 20261214_1517_neck_limits.md, item 5.2). Still open.
5. **Correction on branch p3g2-neck-wiring (not touched here):** docs/reports/20261214_neck_shoulder_sweep.md says the pan body vs shoulder mount pair is not on the never-close list. It is (M470, source "decided"). The sweep's gaps were computed with the list switched off (use_never_close=False), which is why it counts the pair. The "NOT CLEAR" verdict itself stands, because its two real pairs (eagle vs left_link1_2 and eagle vs right_link2) are not on the list.

## Not done

- No MuJoCo stepping, no episode, no test run, no change to src/ or config (as asked).
- The mesh distances use MuJoCo's convex hulls of the collision meshes, not the raw CAD or STL surfaces. The STEP was checked by its strings and product names only, not by re-meshing.
- Servo values (XC-330 control table) were not checked against a datasheet (none on this machine; no downloads).
- data/logs and data/camera_head are git-ignored; the JSON and logs are not committed.
- docs/progress.md was not updated (the run rules allow only the scripts and this report to change).
