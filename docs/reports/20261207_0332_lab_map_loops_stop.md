Written for: David (decisions on the lab map and the world model shapes).

# Lab map check, loop reroutes, and the stop for decisions (task aa62 follow-up, step 1 and 2)

Branch cheating-audit-build. Nothing merged into main. HEAD before this report: 6a42646. No code changed in this step.

## Step 1: complete the lab map

Checked on the LIVE model (`load_task`, which deletes the bench rails when bench_open is on), not on the XML.

Static, collidable, non-robot geoms that the map does not include: **none**. The unmapped contact geoms are:
- robot parts (base_link, pedestal, openarm_*, battery, eagle_cam_body): the robot, not furniture;
- task_hotplate (2 geoms): excluded by the survey by design (tools/survey_lab_map.py docstring);
- loose objects (jnt > 0): balance_scale, bunsen_burner, erlenmeyer_flask, fire_extinguisher, graduated_cylinder, lab_stool, microscope, rolling_cart, task_beaker, test_tube_rack, waste_bin. These are loose furniture or task objects, kept out of the map (M411).

**Bench frame rails (bench_frame_front/back/left/right):** these are NOT missing from the live model. `remove_bench_rails` (src/task_beaker_hotplate.py:149) deletes them when bench_open is on, and the survey excludes them for the same reason. Adding them would give the filter geometry the simulator does not have. **Not added.** This differs from the instruction ("e.g. the bench frame geoms that staging's bench set includes"); the premise does not hold on the live model. Decision for David: confirm they stay out.

**Sink basin hole (sink_basin_hole, contype 0):** in the body "bench" but excluded by the survey (visual only). staging_source's `bench_geoms` includes it, and `mj_geomDistance` ignores contype, so it can matter for the drive-clearance metric (logging only). **Not added.** Decision for David.

So the map file is unchanged (sha256 prefix 4adbe9a4fb0ce027). No identity re-run was needed for this step.

## Map accuracy (measured on the live model)

- Centres: max difference 2.2e-16 m (faucet_spout).
- Sizes (box half sizes; cylinder and capsule rebuilt from the enclosing half): max 2.8e-17 m.
- Rotations: max 5.3e-10 (the quaternion is written with 9 decimals).

So the map reproduces the simulator's fixed geoms to float noise, except the rotation at the 1e-10 level. A byte-identical reproduction of geometry that uses the rotation would need full-precision quaternions. Decision for David: keep the 9-decimal quaternion (the change is 5e-10 rad-scale), or regenerate the map at full precision (that changes lab_map.json, so new baselines would follow, as with the tilt fix).

## Step 2: the five loop-based modules

Findings, per module:

- **home_clearance_map.furniture_primitives** (src/home_clearance_map.py:31): builds an SDF from (type, centre, rotation, size) primitives. The SDF is a minimum, so loop order does not matter. The fixed part CAN come from the map: all 23 fixtures rebuild to the model's sizes and centres to float noise (above). Feasible as a fixed-part reroute.
- **furniture_map.from_model** (src/furniture_map.py:142): uses geom ids (`geom_points_world(model, data, g)`) and mesh/cylinder point sampling. A map reroute needs a primitive-based point function. Feasible for the fixed part, but needs new code parallel to `geom_points_world`.
- **nav_footprint.obstacles_from_model** (src/nav_footprint.py:55): uses geom ids and `surface_samples`. Same as furniture_map.
- **staging_source** (src/staging_source.py:521-526, 547, 946): computes `mj_geomDistance` between robot geoms and world geoms. A distance between a robot geom and a map box needs either a scratch model or a new distance function. Not a simple reroute; it changes the logged clearances if the distance code differs. Needs a decision on the distance method.
- **elbow_clearance_log** (src/elbow_clearance_log.py:33, 41): uses bench-body geom ids for contact checks (contacts come from `data.contact` by geom id). A map cannot serve contact queries without the oracle door. Needs a decision.

**The loose part of all five modules cannot be rerouted to the world model yet.** The world model's loose furniture is a box from the outline and height range (src/safety_filter/world.py WorldModelAdapter.objects, "furniture" branch). The loops use the true geoms (cylinders, meshes, rolling-cart legs). Rerouting them would change the geometry the checks use, so the identity runs would fail. This needs a decision on how the world model stores loose shapes.

## Decisions needed (David)

1. **Bench rails**: keep out of the map (recommended: the live simulator deletes them). Confirm, or name the reason to add them.
2. **sink_basin_hole (contype 0)**: keep out (recommended), or include it for staging's logging metric.
3. **Map precision**: keep the 9-decimal quaternion (5e-10 rotation error), or regenerate the map at full precision (new baselines).
4. **Loose objects in the world model**: the world model holds outline boxes for loose furniture, but the checks use real geoms. Choose one: (a) store exact shapes (cylinder, capsule, mesh) in the world model, which changes the world model; (b) keep the loose reads in the loops and list them until perception supplies shapes; (c) another option.
5. **staging_source and elbow_clearance_log**: a distance and contact method that needs no geom ids (a scratch model, or the oracle door for contacts).

Parts 3, 4 and 5 all read loose shapes or whole states that depend on decision 4. They are paused until decision 4 is made. The fixed-part reroute of home_clearance_map and furniture_map does not depend on it, and can go ahead once David confirms decisions 1 to 3.

## Open reads (four-doors guard)

Unchanged since Part 2: 279 open reads in 30 modules (report 20261206_2305_filter_gap_world_reroute.md).

## Commits in this step

None (no code changed). Report: this file.

## Addendum (2026-12-07 04:25): world model step, identity result, stop

- Decision M434 (unknown things as an enclosing box, known as exact primitives): implemented in commit e1ff3b3 for the loose furniture. The stored box is written explicitly (properties "geometry") and read by the filter; the numbers equal the old outline-derived box bit for bit (10 of 10 entries).
- Identity runs after e1ff3b3 (data/logs/aa62/wm_20261207): stance 811929025 (43 of 54), stance 3007079506 (38 of 52): candidate lists unchanged. mpvi 14/14, forced 6/6, transit 15/15; recordings identical to the M433 baselines on all 37 common fields. No change, so no new baselines were taken.
- Stopped early. Not done: the step 2 loop reroutes (home_clearance_map, furniture_map, nav_footprint, staging_source, elbow_clearance_log, including decision 5: elbow_clearance_log behind the oracle door, staging's clearance measure in a scratch practice copy from the map and the world model, sink hole metric behind the oracle door), and Parts 3, 4 and 5. None of these was blocked by a decision; they were not finished in this session.
- Next: the full suite on this committed state (run_tests.sh through run_capped.sh), then the backup push.
