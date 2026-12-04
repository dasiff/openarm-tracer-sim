# Reroute, ray occlusion test, SHAPE_RECHECK read-out (task aa62, Parts 0 to 3)

Written for: David. Branch `cheating-audit-build`, worktree `/home/vboxuser/projects/cheating-audit`. **Nothing pushed, nothing merged into main.** The stance code is changed in this branch, as this task asks; your earlier note said this branch should not touch stance, so please confirm (see Needs a decision).

## Summary

- **Part 0.** main at **413a752** merged into the branch as **d8e706b** (clean merge, no conflicts). CLAUDE.md now says "Up to two MuJoCo processes at a time, each within its memory cap (run_capped.sh)". The sleep-mask test reports real counts (18 steps; 9 of 12 filter-tick builds had a mask).
- **Part 1.** The full check and the stance path now build their state from the sensed joints and the world model (`scratch_state`, a door). The live MjData is no longer copied. Stance results are **identical to the baseline for both seeds** (candidate lists, full-check solutions, dry-run trajectories; timings ignored). KNOWN_OPEN went from **467 to 464** reads. `lab_map.json` was regenerated and its content is **identical**: it had no loose furniture already.
- **Part 2.** Ray occlusion test (row M419, numbers PROVISIONAL) is implemented and is the stance checks' default; the segmentation render stays as the oracle (`method "render"`). It is **more pessimistic** than the render (beaker visibility mean -0.14). Re-running the stance search with the ray method **did not change the chosen stance for either seed**, but the ray test rejected at least one candidate that the render would have passed (see the table in section 3).
- **Part 3.** The 10 SHAPE_RECHECK ticks are **one hold event**, 4145 to 4154, 67.647 to 67.707 s, during the place's LIFT. Read as a designed fail-safe firing because the push did not converge within 10 sweeps. Not fixed.

---

## 0. Housekeeping

- main head: **413a752**. Merge commit: **d8e706b**. Conflicts: none.
- CLAUDE.md line 41 replaced (commit 437b814).
- `experiments/safety_filter_sleep_mask_test.py`: the "all 18 ticks" text is now `all {steps} steps ran`; check d reports the filter-tick builds and the steps (commit 437b814).

## 1. Reroute (commit 1c8ec94)

What changed:
- `src/full_check.py`: `sync(source_data)` (live `qpos` copy) is now `sync(world, robot_q)`, which builds the check's state with `scratch_state` (the door in `src/scratch_state.py`). `check(...)` takes `world` and `robot_q` instead of `source_data`.
- `src/stance_select.py` (stance path): the full check is called with `world` and `robot_q` (sensed joints from `robot_sensors.joint_angles`). The loose-furniture map is built from a scratch state from the world model (`furn`, and `furn_path`), instead of a blank `MjData(model)` at the scene-file pose.
- `experiments/full_check_test.py`: the live-data calls use `world_and_q(run)` (world model and sensed joints of the running simulation). `source_data` arguments removed.
- `experiments/four_doors_guard_test.py`: `src/full_check.py` 38 to 37; `src/stance_select.py` 11 to 9. Total **467 to 464**. Guard: PASS, 464 listed = 464 found.

Identity check (render occlusion still on, as the task asks): seeds 811929025 and 3007079506, candidates list, full-check solutions and dry-run trajectories compared with the baseline run (timings ignored). **Identical for both seeds, all three files.**

Baseline (merged tree d8e706b, before the reroute): seed 811929025 chose candidate 1 at x 1.1017, y 1.0915, heading -131.3 deg, pedestal 0.0829 m, score 3.439; seed 3007079506 chose candidate 1 at x 1.0040, y 1.1304, heading -116.6 deg, pedestal 0.1299 m, score 3.482. Records: `data/logs/aa62/baseline_run_<seed>_20261204_1215/`, `data/logs/sampler_records/sampler_mpvi_pipeline_<seed>_20261204_1217*/1220*`.

### Lab map (`data/safety_filter/lab_map.json`)

Regenerated with `tools/survey_lab_map.py` (to a temp file, then compared). **Content identical.** No loose furniture was in it: the M411 removal was already applied on 3 December (18:28). Nothing removed; no file changed; the file is git-ignored.

### Safety filter object list (C5)

The filter's object list already comes from the world model (`src/safety_filter/world.py` `WorldModelAdapter`, fed by `world_model.refresh`); the guard finds no reads there. The gap is that **loose furniture is not in the filter's object list at all** (its kind "furniture" is skipped). Adding it would change filter decisions, so I did not add it (see Needs a decision).

### Open reads by module (464 reads, 51 modules) and the proposed door

Doors: 1 robot_sensors (joints, efforts), 2 world_model (base, objects, loose furniture), 3 oracle (success checks for logs), scratch_state (scratch states built from sensed joints and the world model), 4 localization_map (the lab map: fixed fixtures). "Simulator-only" means the module is test or viewer code that is not a runtime decision.

| reads | module | proposed door |
|---|---|---|
| 39 | src/stance_checks.py | scratch_state for the state; the render path is the oracle (keep, labelled) |
| 37 | src/full_check.py | scratch_state for the state; the check's own scene MjData (copy, labelled) |
| 34 | src/task_beaker_hotplate.py | oracle (check_success, labelled); load_task is the simulator |
| 21 | src/stance_finder.py | scratch_state (joints, base) |
| 19 | src/arm_collision.py | robot_sensors (state) + robot model metadata (geometry, read once) |
| 19 | src/staging_source.py | world_model + lab map |
| 16 | src/home_clearance_map.py | scratch_state + lab map |
| 15 | src/signal_trace.py | logging only (simulator-only or oracle) |
| 14 | src/safety_filter/shapes.py | robot_sensors + world_model |
| 13 | src/furniture_map.py | lab map + world_model (loose furniture) |
| 13 | src/world_collision.py | world_model + lab map |
| 12 | src/gravity_ff.py | robot_sensors (efforts, joints) |
| 11 | src/gripper_geometry.py | robot_sensors (finger positions) + model metadata |
| 11 | src/mink_arm.py | robot_sensors |
| 11 | src/nav_footprint.py | lab map (fixture obstacles) + world_model (loose furniture) |
| 10 | src/ghost_robot.py | simulator-only (visualisation) |
| 10 | src/pour_scene.py | simulator-only (scene building) |
| 9 | src/bench_stance.py | scratch_state + lab map |
| 9 | src/elbow_clearance_log.py | oracle / logging |
| 9 | src/robot_helpers.py | robot_sensors + model metadata |
| 9 | src/safety_filter/robot_model.py | model metadata (robot description, read once) |
| 9 | src/stance_select.py | scratch_state (remaining: the check's scene and the world's source) |
| 8 | src/cat_demo.py | simulator-only (demo) |
| 8 | src/control_loop.py | robot_sensors (state) |
| 8 | src/lidar.py | world_model (lidar simulated, not wired: C10) |
| 7 | src/face.py | robot_sensors (state) |
| 7 | src/sag_layer.py | robot_sensors (state) |
| 6 | src/mpvi_modules.py | scratch_state / world_model |
| 6 | src/teleop_source.py | operator input; simulator-only |
| 6 | src/weight_estimate.py | robot_sensors (efforts) |
| 5 | src/base_control.py | robot_sensors |
| 5 | src/glfw_viewer.py | simulator-only (viewer) |
| 5 | src/safety_filter/arm_conversion.py | robot_sensors + model metadata |
| 5 | src/safety_filter/config.py | model metadata; scratch_state |
| 5 | src/trajectory_dryrun.py | scratch_state |
| 4 | src/elbow_guard.py | robot_sensors |
| 4 | src/task_points.py | scratch_state + world_model |
| 4 | src/viewer_composite.py | simulator-only (viewer) |
| 3 | src/mock_policy.py | world_model (C7: perception stand-in) |
| 3 | src/mpvi_monitors.py | oracle (monitors log only) |
| 3 | src/usable_edges.py | world_model + lab map |
| 2 | src/pedestal.py | robot_sensors |
| 2 | src/run_record.py | logging only |
| 1 | src/cameras.py | simulator-only (camera setup) |
| 1 | src/episode_runner.py | oracle (per-tick success judge, labelled) |
| 1 | src/keyboard_source.py | operator input |
| 1 | src/safety_filter/arm_fk.py | robot_sensors + model metadata |
| 1 | src/safety_filter/tick.py | model metadata (geom lookup by name) |
| 1 | src/sag_nudge.py | robot_sensors |
| 1 | src/stance_passes.py | scratch_state |
| 1 | src/viewer_layout.py | simulator-only (viewer) |

These are **proposals from the module names and the audit table**, not checked line by line. The task also asks for C/U items routed through a door "if obvious"; I did not reroute the rest in this session (see Not done).

## 2. Ray occlusion (commits 6b79d8c, 4deb8d0, 229e5aa)

- `src/ray_occlusion.py` (pure numpy, row M419): 50 points spread over the camera-facing side of the target (box faces or cylinder side and top, facing test first), evenly chosen; a point counts when it projects inside the image (eagle camera, 640 x 360, vertical FOV 55 deg) and no occluder meets the ray before the point. Visible share = points passing / points sampled; the 60 % rule (M382) applies.
- `src/scratch_state.py` `occlusion_inputs(model, d, world)` (door): the camera from the scratch state, the targets and objects from the world model (beaker: cylinder; hotplate: box), the loose furniture from its outline and height range, the map's fixed fixtures from `data/safety_filter/lab_map.json`, the robot's collision shapes at the sensed joints (boxes and spheres; capsule and cylinder as five spheres; a **mesh as its own local bounding box**).
- `src/stance_checks.py`: `occlusion()` uses `occlusion_ray()` unless `OCCLUSION_RAY_CFG["method"] == "render"`; `occlusion_render()` is the old pixel test (oracle). Unknown objects on the table (the full check's `objects`) enter as boxes from their outlines (`FullCheck.set_objects`).
- `src/task_config.py` `OCCLUSION_RAY_CFG`: method "ray", points 50, inflate_mm 0.0 (all PROVISIONAL).

Bug found and fixed during the comparison: the first version gave a mesh a bounding **sphere** of its half-diagonal; for the torso this was a 0.38 m sphere that hid most of the beaker from the camera. The local box fixes it. This is the commit 4deb8d0 change.

### Oracle comparison (both seeds, 106 candidate stances; `data/logs/aa62/occlusion_compare_20261204_1228.json`)

Visible share = 1 - hidden share (render) and the ray's visible share with all occluders (the stance check's setting). The render's hidden share is measured against the scene without the robot, so fixture hiding is in neither figure.

Summary:
- beaker: ray minus render, mean **-0.138**, mean |diff| 0.138, max |diff| 0.660. Passes the 60 % rule: render 93 of 106, ray 76 of 106; **17 disagree**.
- hotplate: mean **-0.065**, mean |diff| 0.065, max |diff| 0.402. Passes: render 104, ray 101; **3 disagree**.
- Robot-only ray visibility gives the same numbers as the all-occluder ray for the beaker (the objects and fixtures add no hiding at these stances); the table has both columns in the JSON.
- **Time per check** (whole `occlusion()` call, including the placement): render mean **0.168 s**, max 4.74 s (the first call builds the renderers); ray mean **0.153 s**, max 0.207 s.

Likely cause of the pessimism (a hypothesis, not tested): the arm links are boxes around the whole mesh, which are larger than the real shapes. Not confirmed.

One stance checked alone (x 1.124, y 1.002, heading -135.5 deg, pedestal 0.209 m, the only occlusion failure in the ray stance run): render beaker hidden **40.4 %** (limit 40 %: it fails by 0.4 points), ray **88.0 %**. Hotplate: 0.0 % in both.

### Per-stance table (render versus ray)

Heading is in radians (the stance tuple's units). "diff" = ray minus render.

| seed | cand | x | y | heading | pedestal | beaker render | beaker ray | diff | hotplate render | hotplate ray | diff |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 811929025 | 0 | 0.655 | 1.013 | -1.055 | 0.166 | 1.000 | 0.920 | -0.080 | 0.906 | 0.620 | -0.286 |
| 811929025 | 1 | 0.938 | 1.022 | -1.956 | 0.175 | 0.527 | 0.200 | -0.327 | 0.982 | 0.980 | -0.002 |
| 811929025 | 2 | 0.884 | 1.250 | -1.628 | 0.056 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 3 | 1.143 | 1.046 | -2.475 | 0.126 | 0.908 | 0.520 | -0.388 | 1.000 | 0.980 | -0.020 |
| 811929025 | 4 | 1.304 | 0.844 | -2.605 | 0.132 | 1.000 | 1.000 | +0.000 | 0.998 | 0.920 | -0.078 |
| 811929025 | 5 | 0.613 | 0.847 | -0.787 | 0.058 | 0.987 | 0.920 | -0.067 | 0.886 | 0.740 | -0.146 |
| 811929025 | 6 | 1.295 | 0.927 | -2.495 | 0.136 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 7 | 1.314 | 0.983 | -2.753 | 0.058 | 1.000 | 1.000 | +0.000 | 1.000 | 0.960 | -0.040 |
| 811929025 | 8 | 1.206 | 0.836 | -2.666 | 0.131 | 0.889 | 0.880 | -0.009 | 1.000 | 1.000 | -0.000 |
| 811929025 | 9 | 0.460 | 0.853 | -0.390 | 0.073 | 1.000 | 1.000 | +0.000 | 0.954 | 0.880 | -0.074 |
| 811929025 | 10 | 1.351 | 0.954 | -2.604 | 0.119 | 1.000 | 1.000 | +0.000 | 1.000 | 0.960 | -0.040 |
| 811929025 | 11 | 1.159 | 0.880 | -2.658 | 0.237 | 1.000 | 0.840 | -0.160 | 0.934 | 0.860 | -0.074 |
| 811929025 | 12 | 1.211 | 0.848 | -2.576 | 0.129 | 0.967 | 0.840 | -0.127 | 0.976 | 0.760 | -0.216 |
| 811929025 | 13 | 1.064 | 1.196 | -2.410 | 0.177 | 0.878 | 0.700 | -0.178 | 1.000 | 0.960 | -0.040 |
| 811929025 | 14 | 0.986 | 1.171 | -1.952 | 0.148 | 1.000 | 0.940 | -0.060 | 1.000 | 1.000 | +0.000 |
| 811929025 | 15 | 1.326 | 0.837 | -2.775 | 0.127 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 16 | 1.302 | 0.867 | -2.713 | 0.203 | 0.988 | 0.960 | -0.028 | 1.000 | 1.000 | -0.000 |
| 811929025 | 17 | 1.258 | 0.857 | -2.847 | 0.067 | 0.634 | 0.440 | -0.194 | 1.000 | 1.000 | +0.000 |
| 811929025 | 18 | 0.521 | 0.867 | -0.720 | 0.090 | 1.000 | 1.000 | +0.000 | 0.931 | 0.760 | -0.171 |
| 811929025 | 19 | 0.538 | 0.871 | -0.632 | 0.071 | 1.000 | 1.000 | +0.000 | 0.931 | 0.840 | -0.091 |
| 811929025 | 20 | 0.770 | 1.045 | -1.471 | 0.209 | 0.932 | 0.580 | -0.352 | 0.997 | 0.980 | -0.017 |
| 811929025 | 21 | 0.751 | 1.137 | -1.421 | 0.159 | 1.000 | 0.980 | -0.020 | 1.000 | 1.000 | +0.000 |
| 811929025 | 22 | 1.035 | 1.188 | -2.014 | 0.099 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 23 | 0.823 | 1.194 | -1.556 | 0.080 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 24 | 0.571 | 0.909 | -0.734 | 0.148 | 1.000 | 1.000 | +0.000 | 0.902 | 0.800 | -0.102 |
| 811929025 | 25 | 0.707 | 1.108 | -1.179 | 0.102 | 1.000 | 1.000 | +0.000 | 0.951 | 0.920 | -0.031 |
| 811929025 | 26 | 1.125 | 0.915 | -2.504 | 0.103 | 0.588 | 0.220 | -0.368 | 0.996 | 0.960 | -0.036 |
| 811929025 | 27 | 1.000 | 1.175 | -1.819 | 0.130 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 28 | 0.778 | 1.015 | -1.492 | 0.220 | 0.743 | 0.440 | -0.303 | 0.997 | 0.940 | -0.057 |
| 811929025 | 29 | 0.951 | 1.216 | -1.942 | 0.179 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 30 | 0.916 | 0.995 | -2.242 | 0.082 | 0.997 | 0.640 | -0.357 | 0.834 | 0.460 | -0.373 |
| 811929025 | 31 | 0.608 | 1.113 | -1.228 | 0.116 | 1.000 | 1.000 | +0.000 | 1.000 | 0.980 | -0.020 |
| 811929025 | 32 | 0.960 | 1.232 | -1.769 | 0.094 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 33 | 1.224 | 0.872 | -2.783 | 0.175 | 0.663 | 0.400 | -0.263 | 0.969 | 0.880 | -0.089 |
| 811929025 | 34 | 1.066 | 1.046 | -2.499 | 0.071 | 0.677 | 0.440 | -0.237 | 0.973 | 0.900 | -0.073 |
| 811929025 | 35 | 1.345 | 0.845 | -2.714 | 0.212 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 36 | 1.077 | 1.017 | -2.187 | 0.151 | 0.550 | 0.220 | -0.330 | 1.000 | 0.980 | -0.020 |
| 811929025 | 37 | 0.726 | 0.965 | -1.887 | 0.137 | 1.000 | 1.000 | +0.000 | 0.484 | 0.220 | -0.264 |
| 811929025 | 38 | 1.159 | 0.960 | -2.458 | 0.074 | 0.696 | 0.380 | -0.316 | 1.000 | 1.000 | +0.000 |
| 811929025 | 39 | 0.993 | 1.117 | -1.930 | 0.110 | 0.970 | 0.840 | -0.130 | 1.000 | 1.000 | +0.000 |
| 811929025 | 40 | 0.883 | 1.213 | -2.002 | 0.124 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 811929025 | 41 | 1.095 | 1.098 | -2.268 | 0.233 | 0.891 | 0.680 | -0.211 | 1.000 | 0.980 | -0.020 |
| 811929025 | 42 | 0.802 | 1.093 | -1.576 | 0.119 | 1.000 | 0.940 | -0.060 | 1.000 | 1.000 | +0.000 |
| 811929025 | 43 | 1.102 | 1.091 | -2.292 | 0.083 | 1.000 | 0.900 | -0.100 | 1.000 | 1.000 | +0.000 |
| 811929025 | 44 | 0.845 | 1.080 | -1.602 | 0.200 | 0.729 | 0.400 | -0.329 | 0.948 | 0.900 | -0.048 |
| 811929025 | 45 | 0.888 | 1.197 | -1.955 | 0.178 | 0.905 | 0.700 | -0.205 | 0.971 | 0.740 | -0.231 |
| 811929025 | 46 | 1.007 | 0.989 | -1.988 | 0.097 | 0.571 | 0.160 | -0.411 | 0.922 | 0.860 | -0.062 |
| 811929025 | 47 | 0.536 | 0.946 | -0.752 | 0.125 | 1.000 | 1.000 | +0.000 | 0.954 | 0.840 | -0.114 |
| 811929025 | 48 | 1.208 | 0.916 | -2.691 | 0.124 | 0.643 | 0.160 | -0.483 | 0.997 | 0.940 | -0.057 |
| 811929025 | 49 | 1.003 | 0.930 | -2.175 | 0.199 | 0.629 | 0.420 | -0.209 | 0.949 | 0.780 | -0.169 |
| 811929025 | 50 | 0.854 | 1.059 | -1.763 | 0.060 | 0.944 | 0.740 | -0.204 | 0.988 | 0.920 | -0.068 |
| 811929025 | 51 | 1.244 | 0.870 | -3.352 | 0.065 | 0.993 | 0.520 | -0.473 | 0.935 | 0.840 | -0.095 |
| 811929025 | 52 | 0.805 | 1.080 | -1.695 | 0.081 | 0.950 | 0.780 | -0.170 | 0.952 | 0.820 | -0.132 |
| 811929025 | 53 | 0.778 | 0.899 | -1.593 | 0.150 | 0.360 | 0.000 | -0.360 | 0.968 | 0.600 | -0.368 |
| 3007079506 | 0 | 1.292 | 1.018 | -2.466 | 0.116 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 1 | 1.302 | 0.854 | -2.803 | 0.117 | 0.850 | 0.700 | -0.150 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 2 | 0.635 | 1.098 | -1.456 | 0.102 | 1.000 | 1.000 | +0.000 | 0.976 | 0.900 | -0.076 |
| 3007079506 | 3 | 1.064 | 1.057 | -2.578 | 0.105 | 0.868 | 0.620 | -0.248 | 0.964 | 0.760 | -0.204 |
| 3007079506 | 4 | 0.883 | 1.201 | -1.960 | 0.096 | 1.000 | 1.000 | +0.000 | 1.000 | 0.980 | -0.020 |
| 3007079506 | 5 | 1.319 | 0.853 | -2.809 | 0.122 | 0.973 | 0.820 | -0.153 | 1.000 | 0.980 | -0.020 |
| 3007079506 | 6 | 1.128 | 1.131 | -2.347 | 0.088 | 1.000 | 0.960 | -0.040 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 7 | 0.928 | 1.047 | -1.768 | 0.060 | 0.947 | 0.780 | -0.166 | 0.972 | 0.900 | -0.072 |
| 3007079506 | 8 | 0.926 | 0.938 | -1.912 | 0.174 | 0.373 | 0.160 | -0.213 | 0.969 | 0.940 | -0.029 |
| 3007079506 | 9 | 1.334 | 0.841 | -2.934 | 0.202 | 0.554 | 0.440 | -0.114 | 0.999 | 0.980 | -0.019 |
| 3007079506 | 10 | 0.796 | 1.073 | -1.462 | 0.224 | 0.658 | 0.400 | -0.258 | 0.949 | 0.900 | -0.049 |
| 3007079506 | 11 | 0.485 | 1.000 | -0.668 | 0.070 | 1.000 | 1.000 | +0.000 | 1.000 | 0.960 | -0.040 |
| 3007079506 | 12 | 1.313 | 1.011 | -2.631 | 0.144 | 0.936 | 0.720 | -0.216 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 13 | 1.157 | 0.998 | -2.285 | 0.192 | 0.601 | 0.480 | -0.121 | 0.996 | 0.940 | -0.056 |
| 3007079506 | 14 | 0.463 | 0.855 | -0.708 | 0.096 | 1.000 | 1.000 | +0.000 | 0.904 | 0.800 | -0.104 |
| 3007079506 | 15 | 0.774 | 1.168 | -1.361 | 0.138 | 1.000 | 1.000 | +0.000 | 0.976 | 0.960 | -0.016 |
| 3007079506 | 16 | 0.854 | 1.152 | -1.546 | 0.101 | 1.000 | 1.000 | +0.000 | 0.992 | 0.960 | -0.032 |
| 3007079506 | 17 | 0.574 | 0.890 | -0.992 | 0.129 | 1.000 | 0.940 | -0.060 | 0.861 | 0.760 | -0.101 |
| 3007079506 | 18 | 1.035 | 1.047 | -2.089 | 0.086 | 0.962 | 0.760 | -0.202 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 19 | 1.131 | 1.050 | -2.105 | 0.118 | 1.000 | 0.960 | -0.040 | 1.000 | 0.980 | -0.020 |
| 3007079506 | 20 | 0.776 | 1.106 | -1.506 | 0.054 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 21 | 0.637 | 1.032 | -1.375 | 0.115 | 0.983 | 0.860 | -0.123 | 0.898 | 0.840 | -0.058 |
| 3007079506 | 22 | 0.736 | 0.954 | -1.311 | 0.198 | 0.691 | 0.300 | -0.391 | 0.973 | 0.960 | -0.013 |
| 3007079506 | 23 | 0.581 | 0.944 | -0.916 | 0.214 | 0.882 | 0.640 | -0.242 | 0.946 | 0.780 | -0.166 |
| 3007079506 | 24 | 1.213 | 0.962 | -3.001 | 0.215 | 0.534 | 0.040 | -0.494 | 0.802 | 0.400 | -0.402 |
| 3007079506 | 25 | 1.142 | 1.183 | -2.225 | 0.078 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 26 | 0.952 | 1.124 | -2.164 | 0.079 | 0.938 | 0.820 | -0.118 | 0.985 | 0.920 | -0.065 |
| 3007079506 | 27 | 0.970 | 1.170 | -1.999 | 0.066 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 28 | 0.929 | 1.083 | -1.873 | 0.239 | 0.713 | 0.300 | -0.413 | 0.995 | 1.000 | +0.005 |
| 3007079506 | 29 | 0.962 | 0.876 | -2.061 | 0.113 | 0.396 | 0.300 | -0.096 | 0.901 | 0.820 | -0.082 |
| 3007079506 | 30 | 1.243 | 0.838 | -2.728 | 0.212 | 0.961 | 0.920 | -0.041 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 31 | 0.718 | 0.996 | -1.297 | 0.128 | 0.985 | 0.780 | -0.205 | 0.968 | 0.740 | -0.228 |
| 3007079506 | 32 | 1.263 | 0.890 | -2.635 | 0.242 | 0.917 | 0.800 | -0.117 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 33 | 0.803 | 0.930 | -2.118 | 0.095 | 1.000 | 0.340 | -0.660 | 0.554 | 0.400 | -0.154 |
| 3007079506 | 34 | 1.149 | 0.873 | -2.661 | 0.107 | 0.623 | 0.400 | -0.223 | 0.970 | 0.860 | -0.110 |
| 3007079506 | 35 | 1.196 | 0.845 | -2.516 | 0.192 | 1.000 | 1.000 | +0.000 | 0.880 | 0.700 | -0.180 |
| 3007079506 | 36 | 1.177 | 1.082 | -2.719 | 0.147 | 0.597 | 0.360 | -0.237 | 0.999 | 0.940 | -0.059 |
| 3007079506 | 37 | 1.167 | 0.879 | -3.025 | 0.227 | 0.074 | 0.000 | -0.074 | 0.662 | 0.500 | -0.162 |
| 3007079506 | 38 | 1.004 | 1.130 | -2.035 | 0.130 | 1.000 | 0.940 | -0.060 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 39 | 1.308 | 0.839 | -2.937 | 0.074 | 0.773 | 0.620 | -0.153 | 1.000 | 0.980 | -0.020 |
| 3007079506 | 40 | 0.943 | 1.201 | -1.772 | 0.178 | 1.000 | 0.980 | -0.020 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 41 | 0.986 | 0.906 | -2.183 | 0.078 | 0.191 | 0.040 | -0.151 | 0.897 | 0.680 | -0.217 |
| 3007079506 | 42 | 0.495 | 0.873 | -0.435 | 0.095 | 1.000 | 1.000 | +0.000 | 0.900 | 0.840 | -0.060 |
| 3007079506 | 43 | 1.024 | 1.058 | -2.202 | 0.067 | 0.880 | 0.700 | -0.180 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 44 | 1.340 | 0.890 | -3.052 | 0.172 | 0.899 | 0.600 | -0.299 | 0.998 | 0.960 | -0.038 |
| 3007079506 | 45 | 0.852 | 1.037 | -1.781 | 0.206 | 0.588 | 0.200 | -0.388 | 0.974 | 0.960 | -0.014 |
| 3007079506 | 46 | 1.116 | 1.080 | -2.350 | 0.061 | 0.995 | 0.900 | -0.095 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 47 | 0.459 | 0.870 | -0.619 | 0.138 | 1.000 | 1.000 | +0.000 | 0.978 | 0.820 | -0.158 |
| 3007079506 | 48 | 0.670 | 1.008 | -1.408 | 0.109 | 0.881 | 0.700 | -0.181 | 0.865 | 0.760 | -0.105 |
| 3007079506 | 49 | 1.038 | 1.162 | -2.340 | 0.087 | 1.000 | 0.980 | -0.020 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 50 | 0.769 | 1.090 | -1.485 | 0.177 | 0.964 | 0.800 | -0.164 | 1.000 | 1.000 | +0.000 |
| 3007079506 | 51 | 1.054 | 1.158 | -1.944 | 0.107 | 1.000 | 1.000 | +0.000 | 1.000 | 1.000 | +0.000 |

### Stance search with the ray method (seeds 811929025 and 3007079506)

Runs: `data/logs/aa62/ray_run_<seed>_20261204_1229/`. The queue script wrote both seeds' logs to one file name (a shell variable bug in my queue script), so the seed-811929025 log was overwritten; its run folder is complete.

- Candidate lists, full-check solutions and dry-run trajectories are **identical to the baseline for both seeds** (timings ignored).
- So the chosen stance is **unchanged** for both seeds: 811929025 candidate 1 (x 1.1017, y 1.0915, pedestal 0.0829, score 3.439), 3007079506 candidate 1 (x 1.0040, y 1.1304, pedestal 0.1299, score 3.482).
- Why: the candidates that reach the occlusion group were not decided differently for the chosen stances (candidate 1 passes occlusion with both methods). One ray-only rejection appears in the failure log (the stance in the table above, 12:32:53); the baseline failure window has no occlusion failure. I could not confirm that the search reached the same candidates in both runs, because the failure log does not record the rejected candidates' measured values.

## 3. SHAPE_RECHECK (read-only; FIX NOTHING)

Source: an analysis agent (read-only, at commit d8e706b), checked by me against the recording.

- **Trigger:** `src/safety_filter/resolver.py:170-171` in `_checks`: after the push sweeps, if the worst closing pair is still at least `RESOLVER["stop_m"]` (0.5 mm) short of its gap rule, the tick is held (`kong_style.py:314-316`). It fires after the sweep cap (`RESOLVER["rounds"]` = 10) is reached without clearing the pair.
- **Run:** `data/safety_filter/plugin_runs/run_20261204_040931.npz` (the mpvi run):

| hold | time (s) | move active | duration (s) | ticks |
|---|---|---|---|---|
| 1 of 1 event | 67.647 to 67.707 | place: LIFT (started 67.39 s, 2.2 s planned) | 0.067 | 4145 to 4154, all HOLD, 10 consecutive |

  The 10 ticks are one event, not 10 holds. The pair is `beaker|left_palm_2`; raw shortfall rose 0.86 to 3.05 mm over the event; every hold tick used all 10 sweeps.
- **Base behaviour:** the check logic is the same at base 3118d62 and at d8e706b (no diff in `resolver.py:170-171`, `kong_style.py:314-316`, `config.py:86-87`). The only filter change since the base is `tick.py` (sleep mask, 8eed66b), which changes which pairs are examined, not the check.
- **Older recordings:** SHAPE_RECHECK also occurs in `run_20261203_192314` (9 ticks) and `run_20261203_201758` (11 ticks). Every file with SHAPE_RECHECK has holds exactly where the sweep count reached 10. Files without: 191055, 191731, 193123, 200239, 202754, 210607, 031312, 041903.
- **Verdict:** the designed fail-safe firing when the push does not converge within the sweep cap, not a broken check. A symptom worth looking at: every KONG_PUSH tick in that run used 1 or 2 sweeps and only the holds hit the cap, so the resolver fails to converge on this motion (a released beaker next to the left palm). The files cannot say whether the 0.5 mm line caught a real contact risk or a false alarm.

## 4. Tests (this task)

| test | result | FILTER_ERROR | SHAPE_RECHECK | changed from before this task? |
|---|---|---|---|---|
| four_doors_guard_test | PASS; 464 listed = 464 found | n/a | n/a | yes: 467 to 464 (reroute) |
| safety_filter_sleep_mask_test | 5/5 PASS | n/a | n/a | no (only the detail text changed) |
| safety_filter_plugin_test | ALL PASS, **19 checks** (the last report said 20: a miscount, corrected) | n/a | n/a | no |
| full_check_test | 31/31 PASS (run 13:15) | n/a | n/a | yes: the test now gives the full check a world model; two checks needed fixes (see below) |
| path_in_test | ALL PASS, 5 checks | n/a | n/a | no |
| stance seed 811929025 (baseline / reroute / ray) | same chosen candidate; identical lists | n/a | n/a | no |
| stance seed 3007079506 (baseline / reroute / ray) | same chosen candidate; identical lists | n/a | n/a | no |
| mpvi_pipeline_test | 14/14 PASS; run 12:40 | **0** | **0** (earlier run: 10) | FILTER_ERROR: no (0 both times). SHAPE_RECHECK: changed, but the mpvi test draws its stance from the clock, so runs differ and the count is not attributable to the code |
| forced_failed_pick_test | 6/6 PASS; outcome TIMEOUT, steps done/failed/failed, both "gave up", place with empty hand | **0** | n/a (its holds: ACCURACY 169, BRANCH_GUARD 66 in 70.8 to 73.0 s) | no (0 as in the last task) |
| transit_clearance_test | 15/15 PASS; outcome TIMEOUT, closest approach 41.8 mm (margin 10 mm) | **364**, all "cylinder against cylinder is not a checked pair" at the test's post obstacle | 0 | count: no (364 also in `run_20261203_200239`, 3 Dec 20:02). 1051/1053 variant: **not present** in this run (the broadcast error is gone), so the sleep-mask fix holds here |

Two test fixes were needed during this task (commit 229e5aa): the full-check test still passed `source_data` in three calls (a crash, fixed), and the moved-beaker check needed `mj_forward` before the world model reads the sites (fixed; the world model reads site positions). The unknown-object occlusion check needed the table's objects as ray occluders (fixed, in the same commit).

The stance tests and the mpvi/forced/transit runs used the code as of the ray commits; the last fix (unknown objects as occluders) changes nothing when the table is empty, which is the case in the stance search and in these tests.

## 5. Commits

- d8e706b merge main 413a752 (no conflicts)
- 437b814 housekeeping: CLAUDE.md rule, sleep-mask test text
- 1c8ec94 reroute: full check and stance path from the world model; test and guard counts
- 6b79d8c WIP ray occlusion: module, adapter, switch, M419 row, config
- 4deb8d0 WIP ray occlusion: mesh shapes as local boxes
- 229e5aa ray occlusion: unknown objects as occluders; full-check test fixes
- the report commit (this file, and the progress log entry)

The 6b79d8c and 4deb8d0 messages still say WIP. I did not rewrite history.

## 6. Not done

1. **Most open reads (464 - the ones removed) are not rerouted.** Section 1 lists them with proposed doors. The reroute covered only the full check's live copy and the stance path's furniture.
2. **C5:** loose furniture is not in the filter's object list. Not added (changes filter decisions).
3. **The KNOWN OBJECT MODEL label** for the beaker's shape and contents (task_config BEAKER_CFG and world_model BEAKER_SHAPE) was not added.
4. **Ray pessimism not resolved:** the cause (box shapes of the arm links, a hypothesis) is untested. The inflate hook (0 mm) is in place; no perception noise.
5. **The occlusion comparison was not repeated** after the unknown-object change (the table is empty there, so the numbers should not change).
6. **The cylinder pair error** in the transit test (364 ticks) is pre-existing and not fixed.
7. **Duplicate decision IDs:** M410 to M414 each appear twice in `docs/mpvi_decisions.md` (branch rows and main rows, from the earlier merge). Not renumbered.
8. The stance rerun with the ray test was run before the unknown-object fix; that fix does not change the stance search (its table is empty).

## Needs a decision

1. **Stance in this branch:** your earlier note said this branch should not touch stance. This task asks for the reroute and the ray test in the stance code. I followed the task. Confirm, or I can move the stance changes elsewhere.
2. **Ray test as the default:** it is more pessimistic (beaker mean -0.14; 17 of 106 disagree on the 60 % rule). Keep it, tune the shapes, or keep the render as default until tuned?
3. **Loose furniture in the safety filter (C5):** add it to the filter's object list? It changes filter decisions.
4. **Cylinder vs cylinder pair** (364 ticks in the transit test): a design question for the pair rule.
5. **Duplicate M410 to M414** in the decisions log: which numbers to keep?
6. **SHAPE_RECHECK:** expected behaviour, or should the resolver converge better on this motion?

## Progress

See the entry in `docs/progress.md` (this commit).
