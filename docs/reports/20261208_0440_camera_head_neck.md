# Camera-head neck: the torso camera on David's pan-tilt neck (sim, PROVISIONAL)

Written for: David (decisions on the neck's clearances, the camera box, the tilt reading, and the 30-layout comparison). Branch camera-head. Sim only: nothing merged, nothing pushed.

## Status

Built and checked as far as it goes. Three things need David's decision before the neck can be called clear (section 4). The grid check is still running; its result is in section 5 when it finishes.

- Code: the neck replaces the placeholder bracket and head. Commits on camera-head: the WIP commit 88a475e (neck, shapes, decisions M456 to M462), 1daced1 (the batch's runs-folder override), and the commit that records this report.
- Decisions: M456 to M462 in docs/mpvi_decisions.md (PROVISIONAL). Design plan 14.5 rewritten for the neck.
- Not decided here: the plate's overhang on the shoulder mounts, the camera box's front face, the tilt bracket's overlap with the pan servo, the tilt reading, and the arm clearances (section 4).

## 1. The neck as built

Neck frame: origin at the bottom of the mounting plate, x forward, y left, z up (parallel to the torso frame openarm_body_link0). David's numbers, in mm, neck frame at tilt zero.

| part | forward (mm) | left (mm) | up (mm) | mass (kg) | note |
|---|---|---|---|---|---|
| mounting plate (fixed) | -27.0 to 12.0 | -36.6 to 36.6 | 0 to 26.0 | 0.040 | on the torso top |
| pan part | -10.2 to 10.2 | -14.4 to 14.4 | 23.4 to 66.0 | 0.025 | turns about the vertical axis |
| tilt bracket and camera mount | -12.0 to 23.2 | -34.1 to 34.0 | 48.5 to 82.3 | 0.014 | turns about the tilt axis at up 56.5 |
| camera box | -12.1 to 33.8 | -82.1 to 81.8 | 72.5 to 113.1 | 0.25 (placeholder) | on the camera body |

Placement [M457]: the plate's origin at (0.018, 0, 0.759) m in the torso frame. The plate's front edge is flush with the torso top's front edge (x 0.030 m), the furthest forward the plate allows. z 0.759 m is the top of the shoulder mounts (the torso top is 0.758 m).

Camera [M456]: lens front centre (28.5, 0, 88) mm; optical centre 3 mm behind it along the lens axis, (25.6, 0, 88.9) mm in the neck frame at tilt zero; 17 deg below level at tilt zero. Field of view 100 deg horizontal, 67.67 deg vertical, 640 x 360 [M460].

Joints [M457, M461]: pan -90 to +90 deg; tilt -17 (camera level) to +65 deg (positive = down); working pose pan 0, tilt 33 (camera 50 deg below level). Servos: 60 deg/s speed limit, kp 1000, kv 2, force 3 N m (kept from the placeholder, not checked against the neck). Encoders 4096 counts per turn, read through the sensors door.

Total neck mass 0.329 kg (placeholder camera mass).

### Lens against the old camera (working pose)

| | lens (torso frame, m) | world, default pedestal (m) |
|---|---|---|
| old camera (fixed mount) | (0.03996, 0, 0.89363) | (0.04, 0, 1.8364) |
| neck at the working pose | (0.0571, 0, 0.8287) | (0.0571, 0, 1.7715) |
| difference | +17.2 mm forward, -64.9 mm down | +17.2 mm forward, -64.9 mm down |

Torso origin in the world at the default pedestal: z 0.9428 m.

### Pose checks (head test, experiments/head_test.py: PASS, 12 checks)

- Ranges and refused commands: pass.
- Home pose held with no command: encoders read pan 0, tilt 32.96 deg (the working pose, rounded to a count).
- Camera pose from the readings against the simulator's true pose: worst 0.034 mm and 0.047 deg over five settings.
- Camera at tilt zero 17.00 deg below level; at tilt -17 level; at the working pose 49.96 deg below level; pan 20 / tilt 40 forward within 0.1 deg of the expected direction.
- Speed limit: setpoint peak within 60 deg/s; real joints within 5 %.
- Mass 0.329 kg (sum of the boxes).
- Camera position in the tilt part's frame fixed to within 1 mm while panning and tilting.
- Plate clear of the tilt parts at the tilt range's ends: 6.09 mm at the worst.

Other targeted checks: four doors guard PASS (both checks); home pose test PASS (34 of 34); the default-layout episode: see section 5.

## 2. Pictures

Images are in docs/reports/camera_head_images/ (rendered at the working pose on the default layout, with segmentation counts):

- neck_eagle_working.png: the eagle camera's image at the working pose. The neck is 32 px of 230,400 (0.01 %): the plate (10 px) and the pan part (22 px).
- neck_eagle_tilt0.png: at tilt zero, 104 px (the camera box's face 60 px, the pan part 36 px, the plate 8 px).
- neck_eagle_tilt_down65.png: at tilt 65 (82 deg below level): no neck pixels.
- neck_close_view.png: a close view of the neck at the working pose, from the front left.

## 3. The arms at home (sweep and filter)

Home sweep (data/logs/neck/neck_sweep_home.py, both arms in the HOME pose, the filter's own arm shapes, 10 deg steps for pan, tilts -17 to 65 at the listed values). Gap in mm from the closest moving neck part (camera box, pan part, tilt bracket) to any arm shape; negative = the shapes overlap:

```
tilt  -17: 24.2 22.7 21.6 20.9 20.7 21.0 20.9 20.7 20.9 21.6 20.9 20.7 20.9 21.0 20.7 20.9 21.6 22.7 24.2
tilt    0: 24.2 22.7 21.6 20.9 20.7 21.0 20.9 20.7 20.9 21.6 20.9 20.7 20.9 21.0 20.7 20.9 21.6 22.7 24.2
tilt   20: 24.2 22.7 21.6 20.9 20.7 21.0 20.9 20.7 20.9 21.6 20.9 20.7 16.5 15.3 18.4 20.9 21.6 22.7 24.2
tilt   33: 24.2 22.7 21.6 20.9 20.7 21.0 20.9 20.7 20.9 21.6 20.9 14.6  8.4  7.0 10.7 17.4 21.6 22.7 24.2
tilt   50: 24.2 22.7 21.5 19.6 18.2 17.4 19.1 19.6 20.9 21.6 14.6  4.4 -1.9 -2.5  2.9 11.1 18.1 22.7 24.2
tilt   65: 19.9 18.1 15.5 10.6 10.7  9.7 10.6 13.6 18.4 18.2  5.7 -4.4 -9.8 -8.2 -2.9  2.7  7.3 11.0 13.9
pan:      -90  -80  -70  -60  -50  -40  -30  -20  -10    0   10   20   30   40   50   60   70   80   90
```

- Closest moving neck part at the working pose (pan 0, tilt 33): 21.6 mm (rule: 30 mm).
- Closest moving part overall: -9.8 mm at pan 30, tilt 65 (the camera box against the left upper arm, link 1).
- Every setting has a moving part under 30 mm (209 of 209).
- Plate against the left shoulder mount, in the filter's shapes: -11.1 mm (the filter's shoulder capsule; the sim shows 0.00 mm contact).
- Neck's own parts: the tilt bracket sits 17.5 to 21.9 mm inside the pan servo's top at every tilt (the sim does not check a part against its parent, so only the filter sees it). Plate against the pan servo: the pan servo's bottom (23.4 mm) is 2.6 mm below the plate's top (26 mm).

Safety filter: the shapes file is re-stamped (fingerprint 8ee303843a9b). The 33 arm shapes and 11 common shapes are as committed; the 4 neck shapes are new. The 355 merged never-close pairs are unchanged and none names a neck shape. Camera-head filter test: a PASS, b PASS, c FAIL (the arm stopped at -11.1 mm from the plate against the right shoulder mount), d FAIL (the stopping pair is right_link5_1 against the torso; the neck is not the stopping pair).

Note for the record: the committed arm shapes were built with per-link capsule counts (links 1, 3, 5 with 2 or 3 capsules) that differ from config SHAPE_BUILD link_capsules (all 1). That drift predates this task. The arm shapes were kept as committed; a plain rebuild would change them.

## 4. Needs a decision (David)

1. The plate on the shoulder mounts. The plate's sides (half width 36.6 mm) overhang the torso top (half width 30 mm) and sit on the shoulder mounts: 0 mm in the sim, -11 mm in the filter's shoulder capsule. The 30 mm rule fails there. Options: narrower plate, a higher plate, or accept the shoulder contact.
2. The arms at home. The camera box comes within 21.6 mm of a left or right arm shape at the working pose (30 mm rule), and penetrates the left upper arm (-9.8 mm) at pan 20 to 50 with tilt 40 to 65. Options: restrict the tilt range or the pan range near the arms, a smaller camera box, or a different placement.
3. The camera box's front face (33.8 mm) is 5.3 mm ahead of the lens front (28.5 mm). The box is seen at small tilts (104 px at tilt zero, 60 of them the box) and not at the working pose.
4. The tilt bracket sits 17 to 22 mm inside the pan servo's top (66 mm against the bracket's 48.5 mm bottom). The pan servo's bottom is 2.6 mm below the plate's top.
5. The tilt reading: "at least level to 65 deg down" as joint angles -17 to +65 (built), or as camera pitch (tilt -17 to +48).
6. The camera mass (0.25 kg placeholder) and the servo gains (kept from the placeholder).

## 5. Checks (results, in the order run)

- Default-layout episode (experiments/camera_head_episode_test.py, code 1daced1, 5 GB, nice 19, run log data/logs/neck/episode_default_cap5.log; output ~/runs/neck_episode_default): outcome SUCCESS, success check True, plan finished True, 14 min 45 s, 5077 ticks. Final placement: offset -1.5 and -1.4 mm (limit 65 mm), height -0.1 mm, upright 0.0 deg, at rest. Lean peak 0.0036 deg (limit 1.0): OK. Wobble peak 0.40 mm. The monitor FAILS one rule: the home-pose clearance of the neck's plate to openarm_left_link0_collision (and the right one) is 0.0 mm, and the rule needs above 0. Across all phases the plate is at 0.0 mm from the shoulder base link, and the pan part is at 28.69 mm from it (the closest arm-to-neck approach recorded by the monitor, under the 30 mm rule). This is the plate-on-shoulder-mount contact in section 4, item 1. Not changed: it is David's call.
- Transit clearance (experiments/transit_clearance_test.py, exit 0): 15 of 15 checks. The run ends TIMEOUT, as it did before the neck. Closest approach of the arms and the held beaker: 30.43 mm (the pre-neck baseline, M433, was 29.83 mm). The change is a scene change from the neck, not a transit change; it is reported, not accepted as a baseline.
- Arm collision (experiments/arm_collision_test.py, exit 0): 17 of 17 checks.
- Stance group replay (experiments/stance_group_replay_test.py, 7.5 GB, alone, exit 0, 414 s): 8 of 8 rows OK, config in force MATCH.
- Full check (experiments/full_check_test.py, 7.5 GB, alone): the neck tree 29 of 31 (13:32, data/logs/neck/full_check_neck_M464_1329.log). The two failing cases are case 5 (the control: with the box's collision off, the same points pass; fails at IK) and case 6 (a pad point at the box's centre; fails at IK). The base tree (69fccf5 in ~/runs/camhead_base): 29 of 31 with the shared data folder (06:19 run), 31 of 31 with its own copy of data/bench_region_cache (13:17, data/logs/neck/full_check_base_privatecache_1307.log, exit 0). Shared data is symlinked to the main folder; the base's tracked files equal 69fccf5 (1052 files, none differ). Result: the base passes with its own cache copy and fails with the shared one, so the shared cache is the likely cause. Not proven: the base's 00:25 run passed with the shared folder too, and the shared silhouette files changed between that run and the 06:19 one. The test's box cases are not changed (section 4, decision on the box move).
- 30-layout rerun (~/runs/layouts30_neck/, code 1daced1, report docs/reports/20261208_0616_layouts30_batch.md): success_clean 2 (layouts 9 and 14), false_pass 7, no_stance candidate cap 15, no_stance gate cap 5, no stance clear path 1. Dec 3 run: 1 success, 6 false_pass. The pipeline does not record the closest arm-to-neck approach; that is not built.
- Grid check (b0ceb3a grid with the neck): DONE, 110 of 110 layouts; calc passes 18,644 (Dec 4: 10,219); see docs/reports/20261208_0850_neck_grid.md. Lens options (85.6 / 100 / 110 deg) and occlusion: NOT RUN, they need David's decision on the camera pose and the mounts (that report, section 3).

## 6. Not built

- Look-around (a later task). The control loop holds the head at the working pose.
- Real servos: the servo model is the placeholder.
- The neck's clearance while it moves: the filter places the neck at the working pose only.
- The full-check and episode results (section 5).

## Files

- Code: src/robot_specs.py (HEAD_CFG, EAGLE_*), src/head.py (add_head, camera_geometry), tools/build_filter_shapes.py, data/safety_filter/robot_shapes.json.
- Tests: experiments/head_test.py (PASS), experiments/camera_head_filter_test.py (FAIL c, d), experiments/four_doors_guard_test.py (PASS), experiments/home_pose_test.py (PASS 34/34).
- Diagnostics (read-only): data/logs/neck/ (neck_check.py, neck_render.py, neck_sweep_home.py, restamp_shapes.py) with logs.
- Decisions: docs/mpvi_decisions.md rows M456 to M462.
