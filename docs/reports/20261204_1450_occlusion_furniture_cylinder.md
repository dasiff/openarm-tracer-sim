# Occlusion render default, ray diagnosis, loose furniture in the filter, cylinder pair, renumbering, shape-recheck note

Date: 2026-12-04, 14:50. Task aa62 (second part). Branch cheating-audit-build, worktree /home/vboxuser/projects/cheating-audit. Nothing pushed, nothing merged into main. Decision rows M425 to M428 are new; the branch's old M410 to M414 are now M420 to M424.

## Summary

| Part | Result | Commit |
|---|---|---|
| 1. Occlusion default back to the render, on the scratch state from the world model | Done. 106 stance rows identical to the ray default (max diff 0.0). Stance seeds identical to baseline. | c9256ca, 1c239a3 |
| 2. Read-only ray diagnosis | Done. The ray test is more pessimistic than the render (beaker −0.14, hotplate −0.065 mean visible fraction). No code changed. | none (data in data/logs/aa62, git-ignored) |
| 3. Loose furniture in the safety filter's object list | Done. No decision changed because of furniture. | 1a81ade (code, message starts "WIP:" although the part is complete), e67d81b (row M426) |
| 4. Cylinder against cylinder through the enclosing capsules | Done. No error for cylinder pairs; 364 transit holds that were filter errors became KONG_PUSH; outcome and closest approach unchanged. | f3b8a3d |
| 5. Renumber the branch's duplicate rows M410 to M414 | Done. Old M410 to M414 are now M420 to M424. | b74db7c |
| 6. Shape-recheck pause as a known event | Done (design plan §16 and row M428). | 5f01120 |

## Part 1: occlusion default back to the render (M425)

- `OCCLUSION_RAY_CFG["method"]` is `"render"` again (src/task_config.py). The ray method stays available.
- The stance checks take their state from the world model: `FullCheck._scene_world()` reads the scene through the world model and the robot's joints through `robot_sensors.joint_angles`. This keeps the scratch state on the four doors.
- Identity check (data/logs/aa62/verify_render_default.json): 106 rows, `identical: true`, `max_diff: 0.0`, `max_q_diff_scene_vs_scratch: 0.0`.
- Render default identical: **yes**.
- Stance seeds 811929025 and 3007079506 (candidates, full-check solutions, trial paths) identical to baseline (data/logs/aa62/compare_stance.py; the ignored keys are timing and run-folder labels only).

## Part 2: read-only ray diagnosis

Script: data/logs/aa62/diag_ray.py; output data/logs/aa62/diag_ray.json and diag_ray_20261204_1340.log. Read-only: no edits to src/. 106 stance rows (seed 811929025: 54 rows; seed 3007079506: 52 rows), 50 sample points per target. Visibility fraction per target: the fraction of the 50 points that are visible.

### Mean visibility and pessimism (ray minus render; negative = the ray hides more)

Mean visible fraction: render beaker 0.872, hotplate 0.961; ray (all occluders) beaker 0.734, hotplate 0.896.

| Variant | Beaker mean diff | Beaker rows where the 60% decision differs (of 106) | Hotplate mean diff | Hotplate rows where the 60% decision differs (of 106) |
|---|---:|---:|---:|---:|
| ray, all occluders (current) | −0.138 | 17 | −0.065 | 3 |
| ray, weighted by surface weight w = max(0, n·v̂)/d² | −0.123 | 15 | −0.051 | 2 |
| counterfactual: robot shapes removed | +0.118 | 14 | +0.031 | 2 |
| counterfactual: robot shapes shrunk 10 mm | +0.034 | 9 | +0.002 | 0 |
| counterfactual: robot shapes shrunk 20 mm | +0.095 | 11 | +0.026 | 2 |
| counterfactual: mesh boxes shrunk by their measured depth | +0.076 | 10 | +0.019 | 2 |

The weighted ray gives the same ranking as the unweighted one; weighting changes the means by about 0.01 to 0.015.

### Which robot shapes block the rays

The first blocker of each blocked sample point (per point, the first robot shape hit on its ray), counted over all rows:

| Link (first blocker) | Blocked points |
|---|---:|
| openarm_left_left_finger | 223 |
| openarm_left_hand | 131 |
| openarm_left_link7 | 123 |
| openarm_left_right_finger | 61 |
| openarm_left_link6 | 17 |
| **total (robot)** | **555** |

Out-of-image points: 31 across the pairs (counted as hidden in the module's fraction).

### Oversize per arm link (mesh AABB boxes, measured from the mesh vertices)

The ray test uses a box for each mesh: its depth beyond the mesh vertices (mean, mm) and the convex hull's volume as a share of the box (fill). Chains of spheres and exact spheres add no oversize.

| Link | Shape used by the ray | Oversize mean (mm) | Hull fill |
|---|---|---:|---:|
| openarm_left_link0 | mesh AABB box | 17.3 | 0.58 |
| openarm_left_link1 | mesh AABB box | 17.2 | 0.58 |
| openarm_left_link2 | mesh AABB box | 22.0 | 0.39 |
| openarm_left_link3 | mesh AABB box | 12.4 | 0.81 |
| openarm_left_link4 | mesh AABB box | 10.8 | 0.78 |
| openarm_left_link5 | mesh AABB box | 12.2 | 0.65 |
| openarm_left_link6 | mesh AABB box | 14.8 | 0.45 |
| openarm_left_link7 | mesh AABB box | 18.6 | 0.41 |
| openarm_left_hand | mesh AABB box | 15.1 | 0.39 |
| openarm_left_right_finger | mesh AABB box | 13.2 | 0.39 |
| openarm_left_left_finger | mesh AABB box | 13.2 | 0.39 |

The base (base_link) is one mesh box with oversize 39.3 mm and fill 0.86.

### Speed (one call per stance row and target; 20 timed calls)

The parts are timed separately, so they do not add up exactly to the totals.

| Step | Mean (ms) | Max (ms) |
|---|---:|---:|
| Ray, total | 89.1 | 150.3 |
| Ray, visible tests including sampling | 90.1 | 191.4 |
| Ray, occlusion inputs, total | 1.6 | 2.5 |
| Ray, world refresh | 3.6 | 6.4 |
| Ray, arm shapes | 0.8 | 2.4 |
| Ray, lab-map JSON | 0.3 | 0.7 |
| Ray, place FK | 0.5 | 1.4 |
| Ray, sampling | 1.3 | 2.9 |
| Render, total | 102.6 | 199.4 |
| Render, scene count | 67.1 | 92.9 |
| Render, free count | 30.6 | 51.0 |
| Render, place FK and camera light | 0.5 | 1.0 |

The ray method is not faster on this VM: about 89 ms against about 103 ms for the render.

### Verdict

The ray test hides more of the target than the render does, on average. The robot shapes are the whole source: removing them moves the mean from −0.138 to +0.118. Shrinking every robot shape by 0 mm (today) gives −0.138; by 10 mm, +0.034. Linear interpolation between those two puts the render's mean at about 8 mm of robot-shape oversize. The measured mesh-box depths (10 to 40 mm) over-correct to +0.076, so the box form of the arm links is only part of the explanation. The render stays the default (Part 1). The ray method is kept as an option and its numbers are PROVISIONAL (M419).

Render versus compare file: the max absolute difference between the render recomputed in the diagnosis and the stored compare file is 4.9e-5.

## Part 3: loose furniture in the safety filter's object list (M426, code 1a81ade)

`WorldModelAdapter.objects()` (src/safety_filter/world.py) turns each furniture entry into a box: its outline gives x and y, its height range gives z, with no exemption.

Furniture pairs seen by the filter (data/logs/aa62/furniture_pairs_*.json; furniture ids: balance_scale, bunsen_burner, erlenmeyer_flask, fire_extinguisher, graduated_cylinder, lab_stool, microscope, rolling_cart, test_tube_rack, waste_bin):

| Recording | Pairs in the first table (total) | Furniture pairs in the first table | Ticks that differ from baseline | Ticks where a furniture pair is the worst or brake pair with a non-PASS status |
|---|---:|---:|---:|---:|
| transit, P3 only (run_20261204_134644) vs baseline (run_20261204_125322) | 1343 | 290 | 0 of 4646 | 0 |
| transit, P3 + P4 (run_20261204_140009) vs baseline | 1343 | 290 | 364 (68.83 to 71.25 s): HOLD FILTER_ERROR to KONG_PUSH; all 364 are the cylinder pair (Part 4) | 0 |
| mpvi final (run_20261204_141314) | 1314 | 290 | not compared (no baseline with the same code) | 0 |
| forced failed pick final (run_20261204_142126) | 1314 | 290 | not attributable: see the determinism note under the tests | 0 |

Changed decisions caused by furniture: **0**.

## Part 4: cylinder against cylinder through the enclosing capsules (M427, f3b8a3d)

Each cylinder's gap is the gap of its enclosing capsule (radius = the cylinder's radius, segment = its axis, half-length = its half height). The gap is conservative: it can be as much as 2 r smaller than the true gap (flat ends). Box against box still raises. Capsule against cylinder is unchanged.

| Pair | Before | After (capsule gap) | True gap | Note |
|---|---|---|---|---|
| side by side, axes 0.10 m apart, r 0.03, half height 0.10 | raises "cylinder against cylinder is not a checked pair" | 0.040 | 0.040 | exact; same both orders |
| stacked, 5 cm apart along the axis | raises | −0.010 | 0.050 | conservative by 0.060 (2 r); the capsules overlap, so the filter reads contact and pushes away |
| crossed, axes perpendicular | raises | 0.040 | at most 0.070 (sampled upper bound) | not above the bound |
| 40 random pairs (seeded) | raises | not shown per pair | | 0 above the sampled upper bound; largest excess −8.0e-5 m |

Unit test: experiments/safety_filter_cylinder_test.py, PASS (9 checks, exit 0; data/logs/aa62/t_cyl_final.log). Checks: no error in either order; the gap is the same in both orders; box against box still raises; capsule against cylinder unchanged; exact side-by-side gap; the stacked bound; the crossed bound; the capsule contains every sampled solid point; 40 random pairs against a dense sample.

Transit: 364 FILTER_ERROR holds (the "not a checked pair" error) became KONG_PUSH; FILTER_ERROR count 364 to 0; closest approach 41.76 mm (margin 10 mm) and outcome TIMEOUT, both unchanged.

## Part 5: renumbering the branch's duplicate rows (b74db7c)

Main keeps M410 to M414 (grouping, choosing from afar, commit gate, data check, open items). The branch's rows are renumbered:

| Old | New |
|---|---|
| M410 | M420 (routine re-attempts) |
| M411 | M421 (loose furniture out of the maps) |
| M412 | M422 (completion check) |
| M413 | M423 (manipulation time limit) |
| M414 | M424 (failure handling) |

Citations updated: src/orchestrator.py:94, src/mpvi_pipeline.py:97, src/task_config.py:539 to 545, docs/design_plan.md lines 249, 250 and 519. A note line in docs/mpvi_decisions.md (after the branch rows) records old to new.

## Part 6: shape-recheck pause as a known event (M428, 5f01120)

Recorded in docs/design_plan.md §16 (Known limitations): one 10-tick hold at the place's LIFT in the mpvi run (67.6 s), accepted as the fail-safe. The count in the final mpvi run is 9 (the earlier run of this branch had 10); the cause of the difference is not known.

## Tests

Changed = different from the last recorded result on this branch, or from the baseline.

| Test | Result | Changed? | Why |
|---|---|---|---|
| experiments/four_doors_guard_test.py | PASS. 51 modules, 465 reads, all listed | yes: 464 to 465 | stance_checks.py lists its caller-supplied state copy (39 to 40); full_check.py stays at 37 |
| experiments/safety_filter_sleep_mask_test.py | 5/5 PASS | no | no code path changed |
| experiments/safety_filter_cylinder_test.py | PASS, exit 0 | new | Part 4 |
| experiments/safety_filter_plugin_test.py | ALL PASS | no | no change to the plugin's results |
| experiments/safety_filter_plugin_smoke.py | exit 0; 474 calls; PASS 17, KONG_PUSH 457, no reasons | not compared (no stored count) | the pass criterion is exit 0 |
| experiments/full_check_test.py | 31/31 PASS | no | |
| experiments/path_in_test.py | ALL PASS | no | |
| stance, seed 811929025 | identical to baseline | no | Part 1 render identity; see stance comparison |
| stance, seed 3007079506 | identical to baseline | no | same |
| experiments/mpvi_pipeline_test.py (FILTER_ERROR, SHAPE_RECHECK) | 14/14 PASS; FILTER_ERROR 0; SHAPE_RECHECK 9 | yes: SHAPE_RECHECK 10 to 9 | cause not known; the pause is the known event M428 |
| experiments/forced_failed_pick_test.py (FILTER_ERROR) | 6/6 PASS; FILTER_ERROR 0; HOLD 492 (baseline 235) | yes | not attributable to code: the same code rerun gave 8362 ticks and 0 holds (first run 6572 ticks, 492 holds; baseline 8609 ticks, 235 holds). Divergence starts at 50 to 57 s. |
| experiments/transit_clearance_test.py (FILTER_ERROR, unchecked-pair count, closest approach) | 15/15 PASS; FILTER_ERROR 364 to 0; unchecked-pair errors 364 to 0; closest approach 41.76 mm unchanged; outcome TIMEOUT unchanged | yes | Part 4 (cylinder pair) |

Determinism: the forced failed pick test is not reproducible run to run (same code: 8362 vs 6572 ticks; holds 0 vs 492). Its hold change is therefore not attributed to any code change here. Needs a decision (below).

## Per-module open reads (guard: KNOWN_OPEN, 51 modules, 465 reads)

Source: data/logs/aa62/known_open_final.json (the guard's counts). The "proposed door" is my proposal from each module's role in the code, not from reading each read. Rows marked NEEDS LOOK need that check first. SIM means the module owns or displays the simulator and is not a door consumer; SCRATCH means it works on a scratch copy. The four doors: SENSORS (robot_sensors), WORLD (world_model), ORACLE (oracle), MAP (localization_map).

| Module | Open reads | Proposed door | Basis |
|---|---:|---|---|
| src/arm_collision.py | 19 | SENSORS | arm joint state for the collision check |
| src/base_control.py | 5 | SENSORS | base pose |
| src/bench_stance.py | 9 | WORLD | bench geometry; stance choice is the other conversation's scope |
| src/cameras.py | 1 | SENSORS | camera pose from sensed joints |
| src/cat_demo.py | 8 | NEEDS LOOK | demo launcher; may own the sim |
| src/control_loop.py | 8 | SENSORS | joint and gripper state for the loop |
| src/elbow_clearance_log.py | 9 | SENSORS | elbow state, logged |
| src/elbow_guard.py | 4 | SENSORS | elbow state |
| src/episode_runner.py | 1 | SIM | owns the run |
| src/face.py | 7 | NEEDS LOOK | role not read |
| src/full_check.py | 37 | WORLD + SENSORS | P1 routed the scene read through the sensors; the rest is the test sync |
| src/furniture_map.py | 13 | WORLD | loose furniture |
| src/ghost_robot.py | 10 | SCRATCH | a copy of the robot's state |
| src/glfw_viewer.py | 5 | SIM | display only |
| src/gravity_ff.py | 12 | SENSORS | joint state for gravity feed-forward |
| src/gripper_geometry.py | 11 | SENSORS | finger state |
| src/home_clearance_map.py | 16 | MAP | fixed geometry map; check for loose objects |
| src/keyboard_source.py | 1 | NEEDS LOOK | input device; no sim read expected |
| src/lidar.py | 8 | SENSORS | robot-mounted sensor |
| src/mink_arm.py | 11 | SENSORS | IK seeded from joint state |
| src/mock_policy.py | 3 | NEEDS LOOK | test fake? |
| src/mpvi_modules.py | 6 | ORACLE | completion and checks |
| src/mpvi_monitors.py | 3 | ORACLE | monitors |
| src/nav_footprint.py | 11 | SENSORS | base pose for the footprint |
| src/pedestal.py | 2 | WORLD | pedestal geometry |
| src/pour_scene.py | 10 | WORLD | scene objects |
| src/robot_helpers.py | 9 | SENSORS | robot state helpers |
| src/run_record.py | 2 | SIM | recording of the run |
| src/safety_filter/arm_conversion.py | 5 | SENSORS | arm joint conversion |
| src/safety_filter/arm_fk.py | 1 | SENSORS | arm forward kinematics |
| src/safety_filter/config.py | 5 | NEEDS LOOK | config should not read sim state |
| src/safety_filter/robot_model.py | 9 | SENSORS | robot model state |
| src/safety_filter/shapes.py | 14 | WORLD | world shapes |
| src/safety_filter/tick.py | 1 | SENSORS | tick state |
| src/sag_layer.py | 7 | SENSORS | joint sag |
| src/sag_nudge.py | 1 | SENSORS | joint sag |
| src/signal_trace.py | 15 | SIM | logger of simulator signals |
| src/staging_source.py | 19 | WORLD | staging objects |
| src/stance_checks.py | 40 | SENSORS + WORLD | P1 routed the world-model scratch; the caller-supplied state copy is the remaining read |
| src/stance_finder.py | 21 | WORLD | stance choice is the other conversation's scope |
| src/stance_passes.py | 1 | WORLD | stance choice is the other conversation's scope |
| src/stance_select.py | 9 | WORLD | stance choice is the other conversation's scope |
| src/task_beaker_hotplate.py | 34 | ORACLE | task success; check whether the beaker pose is ground truth |
| src/task_points.py | 4 | WORLD | task targets |
| src/teleop_source.py | 6 | SENSORS | teleop reads the arms |
| src/trajectory_dryrun.py | 5 | SCRATCH | dry run on a scratch state |
| src/usable_edges.py | 3 | WORLD | usable edges of objects |
| src/viewer_composite.py | 4 | SIM | display only |
| src/viewer_layout.py | 1 | SIM | display only |
| src/weight_estimate.py | 6 | SENSORS | load from the gripper |
| src/world_collision.py | 13 | WORLD | collision with world objects |
| **total (51 modules)** | **465** | | |

## Not done

1. The ray method is not faster (89 ms vs 103 ms) and was not changed; the render is the default.
2. The cylinder rule is conservative by up to 2 r. A stacked pair 5 cm apart reads as overlap (Part 4).
3. The array form of the cylinder pair (the table path) still uses a box enclosure. It does not raise, but it differs from the object form.
4. The forced failed pick test is not reproducible run to run, so its hold count cannot be tied to code (see Tests).
5. The SHAPE_RECHECK count changed from 10 to 9 between runs, cause unknown.
6. The per-module door proposals are not checked read by read; the NEEDS LOOK rows were not read.
7. Stance choice (scoring, grouping, 30-layout tuning) is not touched, per David's instruction; the stance-in-branch question from earlier remains open.
8. The P3 code commit (1a81ade) begins with "WIP:" although the part is complete; the decision row is e67d81b. Not rewritten.
9. Not built: a tighter cylinder bound; the ray method as default; the array form of the cylinder pair.

## Decisions needed

1. Cylinder pairs (M427): keep the conservative capsule rule (stacked pairs 5 cm apart read as contact), or spend the effort on a tighter bound?
2. Array form of the cylinder pair: match the object form (capsule) or keep the box enclosure?
3. Forced failed pick test: seed it, or accept run-to-run variation and drop the hold count as a pass criterion?
4. Per-module doors (table above): confirm the proposals and decide the NEEDS LOOK rows.
5. Ray method: keep as an option only, or retire it? The 10 mm robot-shape shrink is the closest match to the render; decide whether it is worth a row.
6. Stance in the branch (carried over from earlier): may the branch's stance code change, or does it stay with the other conversation?

## Commits (this task)

| Hash | Subject |
|---|---|
| 485551b | Progress: task start |
| c9256ca | Occlusion default back to the render on the scratch scene (M425), Part 1 |
| 1c239a3 | Render default follow-up (M425): joints read through the sensors door; guard lists stance_checks (40) |
| 1a81ade | WIP: loose furniture in the safety filter's object list (Part 3 code; message begins WIP, part complete) |
| e67d81b | Loose furniture in the safety filter's object list: decision row M426 (Part 3) |
| fbbd570 | Progress: transit run with the furniture change started |
| 9db854f | Progress: furniture change, transit with P3 only: no decision changed |
| f3b8a3d | Cylinder against cylinder in the safety filter: the enclosing capsules, never an error (M427, Part 4) |
| b74db7c | Renumber the branch's duplicate decision rows: old M410 to M414 to new M420 to M424 (Part 5) |
| 5f01120 | Shape-recheck pause recorded as a known event (M428, Part 6) |
| 68a08fd | Progress: final transit run |
| 65353d6 | Progress: final stance, mpvi and forced-pick runs |

Part 2 has no commit (read-only).
