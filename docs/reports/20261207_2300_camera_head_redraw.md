# Camera-head: bracket route, head layout, sensors door, episode (2026-12-07 23:00)

Written for: David (the open design decisions are in section 6). Sim only. Branch camera-head. Nothing merged, nothing pushed.
Supersedes the blocking list of 20261207_2135_camera_head.md, which is kept as the history of the first round.

## 1. Short answer

- The bracket is routed from the torso top rearward, and the head is laid out as you asked (pan servo below the tilt stage, tilt servo beside the camera, nothing in front of the lens). The optical centre and the tilt axis did not move.
- At the working pose no head or bracket part is in the camera image (0 pixels, exact projection). Across the grid the head and bracket cover at most 16.1 percent of the image (pan -90, tilt 65 deg down, the upright).
- **Not met:** the 30 mm clearance over the arms' full joint ranges. At home it is met (plate 41.5 mm, upright 63.6 mm). Over the full ranges the upright is 65 mm inside the margin, the pan servo 43 mm, the yoke 33 mm, the tilt servo 26 mm. The arms reach behind the torso at about 0.9 m height, and the pivot is inside that reach. This needs your decision (section 6).
- The default-layout episode runs to SUCCESS with the monitor passing (lean peak 0.0036 deg, base 0.003 deg; wobble up to 0.41 mm during the drive; minimum arm clearance 103.9 mm).

## 2. Geometry (torso frame openarm_body_link0, m; the pivot is unchanged)

| part | before (c4c7ebc) | now (M450, M451) |
|---|---|---|
| optical centre = pan and tilt axes | (-0.16004, 0, 0.99363) | unchanged |
| bracket plate (centre; half x, y, z) | (-0.05, 0, 0.768); (0.05, 0.035, 0.010) | (-0.19, 0, 0.768); (0.05, 0.02, 0.010): x -0.24 to -0.14 |
| bracket upright | (-0.15, 0, 0.861); (0.015, 0.02, 0.083) | (-0.20, 0, 0.854); (0.015, 0.02, 0.076): z 0.778 to 0.930 |
| pan servo (pan link, relative to the pivot) | (0, 0, -0.03) | (-0.05, 0, -0.05); (0.025, 0.02, 0.02) |
| pan yoke (pan link, relative to the pivot) | (0, +0.052, 0) | (0, -0.052, 0); (0.02, 0.004, 0.03) |
| tilt servo (tilt link, relative to the pivot) | (-0.047, 0, 0) | (0, +0.067, 0); (0.015, 0.02, 0.02) |

Joint ranges unchanged: pan -90 to +90 deg, tilt -10 to +65 deg (positive down); working pose pan 0, tilt 50 deg down. Mass unchanged: 0.80 kg (bracket 0.40, pan servo 0.12, pan yoke 0.063, tilt servo 0.12, camera 0.097). Config: src/robot_specs.py HEAD_CFG; decisions M450 (bracket), M451 (head layout).

## 3. Clearance from the arms (filter's own shapes; closest approach)

Method: the candidate boxes are placed in the torso frame; the arms' placed filter shapes come from the safety filter; the closest approach is the minimum over random joint configurations (uniform within each joint's limits, 1500 per run) and a hill climb from the closest 24 of them. This is an estimate of the worst case, not an exhaustive search; the true worst case may be closer.

| part | home pose | full joint ranges (min over search) | where (torso frame, m) and nearest arm shape |
|---|---|---|---|
| bracket plate | 41.5 mm | 46.0 mm (passes) | (-0.166, -0.010, 0.778), left_link5_1 |
| bracket upright | 63.6 mm | **-65.4 mm** | (-0.215, 0.005, 0.907), left_link4 (the left elbow) |
| pan servo | 142.8 mm | **-43.2 mm** | (-0.206, -0.020, 0.924), left_link5_2 |
| pan yoke | 157.8 mm | **-32.5 mm** | (-0.155, -0.052, 1.024), left_palm_2 |
| tilt servo | 202.6 mm | **26.2 mm** | (-0.166, 0.047, 0.969), left_link5_1 |

Worst configuration found (left, deg): [-49, -190, -74, 48, 75, 6, -85]; the left shoulder's second joint is at its limit (-190). The right arm was at [44, 94, -90, 68, 27, 40, 10] in the same run.

The first candidate in this round (upright at x -0.17, plate at x -0.13, pan servo at x -0.02) gave the same -65 mm worst case for the upright, at a different place (-0.155, 0.004, 0.894). The upright is inside the reach in both layouts, so moving it back does not clear the arms; that needs the pivot moved or the arms limited.

## 4. Camera image at the head's joint grid

Method (M454): each box's image silhouette is the convex hull of its eight projected corners, clipped to the 640 x 360 image; a box straddling the lens plane uses the projected points at least 5 mm in front of the lens. Renders were tried first and dropped: a renderer's first two frames after a state change differ from the rest, and changing a colour alpha changed the lighting.

- Working pose (pan 0, tilt 50 deg down): **0 pixels** of head or bracket; the camera body 0.
- Grid: pan -90 to +90 (10 deg steps) x tilt +10 to -65 (David's sign; ours -10 to +65, nine values): 171 settings. 42 of them show a head part.
- Largest: 16.1 percent of the image (37,057 px) at pan -90, tilt 65 deg down, the upright.
- Plate: visible at tilt 60 and 65 deg down only (max 10,032 px, 4.3 percent).
- Upright: visible at tilt 50 to 65 deg down (max 32,558 px, 14.1 percent).
- Pan servo, pan yoke, tilt servo: never in the image at any setting.
- Camera body: never in the image.

Picture of the working pose on the default layout: docs/reports/camera_head_images/head_camera_working_pose_default_layout.png (no head part visible; the upper half is the table and the hotplate). Side and close views: robot_side_view.png, head_close_view.png. Grid JSON: docs/reports/camera_head_images/occlusion_grid.json (per setting, per part).

## 5. Tests

| test | result | note |
|---|---|---|
| experiments/four_doors_guard_test.py | PASS | head.py reads go through robot_sensors (joint_angles); scratch copy and camera pose in scratch_state.py; the guard's ROBOT MODEL line numbers for bench_stance.py, control_loop.py, stance_checks.py remapped to the shifted lines (no read changed); 279 listed reads as before (M452) |
| experiments/head_test.py | PASS | a ranges, b home held, c readings vs truth 0.0000 mm, f fixed position, g1 to g4 pitch and direction, d speed, e mass |
| experiments/camera_head_filter_test.py | FAIL (d) | a, b, c PASS: the arm is held at the margin (closest approach was not below the margin minus 3 mm) and the filter acts. d fails: the first filter action is at tick 6, KONG_PUSH on the pair right_link5_2 / torso, not a head pair. This is the arm reaching the torso margin on the way, so the test's first-action check does not see a head pair. Not changed to pass |
| experiments/camera_head_episode_test.py (default layout) | PASS | SUCCESS, plan finished; see section 6 |
| experiments/camera_head_occlusion_grid.py | run | section 4 |
| experiments/search_display_isolation_test.py | FAIL (not a verdict on the display) | run alone: it stops at the first replay step with TypeError: state size should equal mj_stateSize (the recording data/demo_record/rerun_staging_20261113_000814 was made before the head's two joints existed; the base tree passes). Fix needs a new recording of the staging run on this model: a decision |
| experiments/arm_collision_test.py | PASS | |
| experiments/home_pose_test.py | PASS | (failed earlier this round by occlusion 100 percent; passes with the head moved and the grid's layout) |
| experiments/layouts30_test.py | PASS | |
| experiments/path_in_test.py | PASS | |
| experiments/stance_group_replay_test.py | not a verdict | killed by the 4 GB cap (exit 143, memory) after rows 0 to 4 passed; rows 5 to 7 fail on occlusion. Needs a larger cap or a smaller run: not rerun in this round |
| experiments/transit_clearance_test.py | PASS | |
| experiments/vlm_checker_test.py | PASS | |
| experiments/stance_failure_order_test.py | FAIL (pre-existing) | IndexError on both trees; not from this work; listed, not fixed (your instruction) |

## 6. Decisions needed (David)

1. **Full-range clearance of the upright, the pan servo, the yoke and the tilt servo (M450, M451).** The arms reach behind the torso at about 0.9 m height, and the pivot lies inside that reach. Options: (a) accept the safety filter as the guard for these configurations (it holds commanded arms at the margin; the filter test shows that for the plate and the upright); (b) limit the arms' joint ranges so the elbow cannot reach behind the torso at that height; (c) move the head or the pivot (the pivot is fixed by 14.5 and M436).
2. **Fixing of the bracket to the torso.** The plate stands 0.10 m behind the torso's rear face (x -0.042 m) to keep 30 mm from the shoulder mounts. A bridge or back plate is hardware.
3. **Head boxes and masses** are placeholders (M451).
4. The filter test's d (section 5): accept the test's definition (first action is a head pair), or change it to "the head pair is the worst pair at some tick".

## 7. Not done / pending in this round

- search_display_isolation_test: FAIL, stale recording (section 5). Needs your decision: re-record the staging run on this model (a staging dry run and its recording), or accept the test as blocked.
- stance_group_replay_test: killed by the 4 GB cap; no verdict (section 5).
- full_check_test (7.5 GB, alone, last): queued in a driver that waits for MemAvailable of at least 7.5 GB (another session's jobs hold memory). Camera-head tree first, then the base tree (the base was killed by the cap in the earlier round). Result to be added.
- 30-layout rerun in the background: not started at the time of writing (after full_check; see progress log).
- The default-layout episode: SUCCESS (section 9).

## 8. Files touched in this round

src/robot_specs.py (HEAD_CFG bracket_boxes, head_boxes); src/head.py (reads through robot_sensors; no simulator reads); src/scratch_state.py (head_scratch, head_camera_pose); experiments/four_doors_guard_test.py (ROBOT MODEL line numbers); experiments/camera_head_episode_test.py (phases from the episode log; drive check); experiments/camera_head_occlusion_grid.py (new); experiments/camera_head_pictures.py; data/safety_filter/robot_shapes.json (re-stamped; fingerprint a677ba2b); docs/mpvi_decisions.md (M450 to M455); docs/design_plan.md (14.5); docs/progress.md.

## 9. Default-layout episode (camera_head_episode_test.py, 2026-12-07 22:40 to 22:55)

- Outcome SUCCESS; success check true; plan finished. Exit 0 (monitor PASS: clearance above zero, lean under the limit).
- Lean (base_link tilt from vertical): peak 0.0036 deg, in the DRIVE phase 0.0036 deg (the base tree's lean-only run: 0.003 deg). Limit 1.0 deg.
- Wobble of the camera against its first pose (torso frame): largest 0.405 mm (0.031 deg), in NAV: DRIVE; 0.13 mm in NAV: PEDESTAL; 0 at the pick and place phases. Encoder readings never left the working pose (0.00 deg).
- Arm clearance during the episode: smallest 103.9 mm (openarm_left_link0_collision to head_bracket, and the right side the same), in NAV: ARMS; the head parts (pan link, camera body) 228.5 mm. These are mesh distances (mj_geomDistance), not the filter's capsules (41.5 mm at home).
- The monitor's drive-lean field in the saved summary reads 0.0 because of a phase-name check that was fixed after the run (the log names the phase "NAV: DRIVE"); the DRIVE value above is from the per-phase table.
- Output: data/camera_head/episode_default_v2/head_monitor.json and the episode log under episode/. Log: data/logs/camhead/episode_default_20261207_2240.log.
