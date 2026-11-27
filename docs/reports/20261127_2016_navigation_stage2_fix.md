# Navigation stage 2 fix: endpoint check, self-orientation start mask, loose furniture at its scene-file pose

Date: 2026-11-27, about 20:16. Written for David (decider) and for the builder of stage 4 (the particle filter) and stage 5 (self-orientation).
Design: docs/design_plan.md section 13.1. Decisions: M347 (endpoint check), M348 (start mask), M349 (loose furniture). M345 updated by M348 and M349.
Commits (branch main, not pushed): 3d13eee (change 2, start mask), bff95de (change 3, loose furniture), 2f9481b (change 1, endpoint check), ead37d0 (picture; cache layout), this records commit. Config LOCALIZATION_MAP_SPECS unchanged: 2 cm cells.

## Result in one paragraph

Seven of the eight checks pass (1, 2, 4, and the four cache checks under 5). The endpoint check (3) fails at 2 cm, and it is the only failure: 7172 of 7176 usable endpoints read at most 0.02 m, and the four that do not all read 0.0283 m, the diagonal of a 2 cm cell, on the edge of a thin object (a cart leg or the stool post). On a 0.01 m test copy of the config, every endpoint reads within 0.02 m. The config stays at 2 cm; the choice between 1 cm and a stated tolerance is David's (see Not done). The self-orientation start mask now ignores the bench top, so the staging stance and the approach spot are in it. The loose furniture is built from its scene-file starting pose, settled once by physics, and the running simulation no longer touches the map.

## Test results (experiments/localization_map_test.py; final run log data/logs/localization_map_test_final_20261127_201456.log)

| Check | Result |
|---|---|
| PASS | 1 known geometry: leg cells occupied, cells outside the legs free, walls occupied, bench top footprint free: all as expected |
| PASS | 2 distance grid: five known points within one cell (0.02 m): worst difference 0.0200 m; 1.0 m from the east wall: stored 1.0000 m, geometry 1.0000 m | between the front legs, 0.7 m out: stored 0.8800 m, geometry 0.8700 m | 0.5 m from the front-left leg: stored 0.3847 m, geometry 0.3836 m | 0.3 m from the south wall: stored 0.3200 m, geometry 0.3000 m | in front of the back counter: stored 1.2600 m |
| FAIL | 3 endpoint check (2 cm map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose: 7172 of 7176 usable endpoints within 0.02 m over 23 poses; poses failing: 3; worst endpoint 0.0283 m at staging approach spot, beam 107 deg, hit cart_leg_2 |
| PASS | 4 start mask: the three stage 1 poses are inside; a bench leg, a point outside the room and a point closer to a wall than the half-width are not: base half-width 0.3104 m; as expected |
| PASS | 5 cache: a second load comes from the cache and returns the same grids: source cache, load 0.087 s (build took 1.85 s); file 0.21 MB |
| PASS | 5 cache: moving a loose object in the running simulation does not change the loaded map: the lab stool moved 0.60 m in the running simulation; source cache; map identical True |
| PASS | 5 cache: a changed cell size (test copy of the config) rebuilds the maps: source built with cell 0.03 m, built in 1.81 s |
| PASS | 5 cache: changing one loose object's starting position in a test copy of the scene rebuilds the map: lab stool start x 0.0 -> 0.9 m in a test copy; source built in 1.71 s; key changed True |
| FAILED | : 3 endpoint check (2 cm map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose |

Full check lines (as printed):

    PASS  1 known geometry: leg cells occupied, cells outside the legs free, walls occupied, bench top footprint free: all as expected
    PASS  2 distance grid: five known points within one cell (0.02 m): worst difference 0.0200 m; 1.0 m from the east wall: stored 1.0000 m, geometry 1.0000 m | between the front legs, 0.7 m out: stored 0.8800 m, geometry 0.8700 m | 0.5 m from the front-left leg: stored 0.3847 m, geometry 0.3836 m | 0.3 m from the south wall: stored 0.3200 m, geometry 0.3000 m | in front of the back counter: stored 1.2600 m, geometry 1.2500 m
    FAIL  3 endpoint check (2 cm map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose: 7172 of 7176 usable endpoints within 0.02 m over 23 poses; poses failing: 3; worst endpoint 0.0283 m at staging approach spot, beam 107 deg, hit cart_leg_2
    PASS  4 start mask: the three stage 1 poses are inside; a bench leg, a point outside the room and a point closer to a wall than the half-width are not: base half-width 0.3104 m; as expected
    PASS  5 cache: a second load comes from the cache and returns the same grids: source cache, load 0.087 s (build took 1.85 s); file 0.21 MB
    PASS  5 cache: moving a loose object in the running simulation does not change the loaded map: the lab stool moved 0.60 m in the running simulation; source cache; map identical True
    PASS  5 cache: a changed cell size (test copy of the config) rebuilds the maps: source built with cell 0.03 m, built in 1.81 s
    PASS  5 cache: changing one loose object's starting position in a test copy of the scene rebuilds the map: lab stool start x 0.0 -> 0.9 m in a test copy; source built in 1.71 s; key changed True
    FAILED: 3 endpoint check (2 cm map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose

Manual baseline (test 6, run by hand after the suite had ended; no other MuJoCo job running): SHA-256 038ef494cd8f2a1a71a289fbbcc7a804268a6b001f5ed00302693f8fef5e024a, equal to experiments/baselines/manual_reference_20261126_4d80d52.csv (CURRENT); the comparison reports 0.000000 on all 22 columns (log data/logs/manual_compare_b3_20261127_201536.txt). Stage 1 lidar regression (test 7): 16 of 16 pass (data/logs/lidar_test_regress3_20261127_201531.log).

## Change 1: the endpoint check (pass test), per pose, noise-free

Poses: the three stage 1 poses (staging stance, staging approach spot, middle of the room), then 20 random poses drawn from the self-orientation start mask with seed 20261126 and random headings.

| Pose | Usable beams | Within 0.02 m | Share | Worst endpoint (m) | Beam (deg) | What it hit |
|---|---|---|---|---|---|---|
| staging stance | 312 | 312 | 100.00 % | 0.0200 | 25 | wall_s |
| staging approach spot | 312 | 311 | 99.68 % | 0.0283 | 107 | cart_leg_2 |
| middle of the room | 312 | 312 | 100.00 % | 0.0200 | 95 | stool_post |
| random 01 | 312 | 312 | 100.00 % | 0.0200 | 69 | wall_w |
| random 02 | 312 | 312 | 100.00 % | 0.0200 | 17 | cart_leg_2 |
| random 03 | 312 | 312 | 100.00 % | 0.0200 | 0 | wall_w |
| random 04 | 312 | 312 | 100.00 % | 0.0200 | 29 | stool_post |
| random 05 | 312 | 312 | 100.00 % | 0.0200 | 0 | wall_s |
| random 06 | 312 | 312 | 100.00 % | 0.0200 | 64 | wall_w |
| random 07 | 312 | 312 | 100.00 % | 0.0200 | 62 | wall_s |
| random 08 | 312 | 312 | 100.00 % | 0.0200 | 0 | hood_base |
| random 09 | 312 | 312 | 100.00 % | 0.0200 | 147 | wall_w |
| random 10 | 312 | 312 | 100.00 % | 0.0200 | 0 | back_counter_base |
| random 11 | 312 | 312 | 100.00 % | 0.0200 | 11 | ext_body |
| random 12 | 312 | 312 | 100.00 % | 0.0200 | 136 | cart_leg_3 |
| random 13 | 312 | 310 | 99.36 % | 0.0283 | 69 | stool_post |
| random 14 | 312 | 312 | 100.00 % | 0.0200 | 0 | hood_base |
| random 15 | 312 | 312 | 100.00 % | 0.0200 | 0 | wall_w |
| random 16 | 312 | 311 | 99.68 % | 0.0283 | 93 | cart_leg_2 |
| random 17 | 312 | 312 | 100.00 % | 0.0200 | 15 | hood_base |
| random 18 | 312 | 312 | 100.00 % | 0.0200 | 22 | wall_s |
| random 19 | 312 | 312 | 100.00 % | 0.0200 | 0 | hood_base |
| random 20 | 312 | 312 | 100.00 % | 0.0200 | 74 | wall_w |

Totals: 7172 of 7176 usable endpoints within 0.02 m (failing: 4, all in three poses: staging approach spot, random 13 and random 16).

Noise on, information only (no pass or fail; lidar seed 7, sd 0.02 m): 6339 of 7176 usable endpoints within 0.02 m. Expected: the 2 cm range noise alone moves an endpoint about one cell, so a tolerance of one cell is tight for noisy scans; the filter's 80 percent fit threshold is designed for this.

Diagnostic only (no pass or fail): the old beam-tracing check on the three stage 1 poses agrees on 915 of 936 usable beams (97.76 %). It fails at the grazing beams the filter does not use.

Why four endpoints fail: an endpoint on the edge of a 4 cm cart leg or the 6 cm stool post lies in a cell whose nearest occupied cell centre is one cell away along each axis, so the distance is the diagonal, 0.0283 m. The map marks a cell occupied when its centre is inside an object, so a thin object is a few cells across and its corner cells are the ones that read the diagonal.

1 cm fallback (run because the 2 cm check failed; a test copy of the config with cell 0.01 m, cache under data/logs; the config stays at 0.02 m): 7176 of 7176 usable endpoints within 0.02 m; poses failing 0; built in 2.28 s. Its worst endpoint is the diagonal of a 1 cm cell, 0.0141 m.

## Change 2: the self-orientation start mask

- Renamed from the floor mask. Rule: free in the localization slice AND distance-grid value at least the base's half-width.
- Half-width: 0.3104 m, read from the compiled model. Source: the chassis mesh (geom base_link_geom) bounding box in the base frame; its x side 0.7156 m and y side 0.6208 m; the smaller horizontal side is the y side, halved (0.3104 m). Not typed in.
- It ignores the bench top and everything above the scan plane. The A* planner grid (NavGrid) is no longer used for it; NavGrid is unchanged.
- Why deliberately generous: the robot may be switched on while parked with the front of its base under the bench top, so the true start spot must be in the mask; and including impossible spots is harmless (their scan matches are bad and the guesses die within a few scans).
- Check 4: the three stage 1 poses are in the mask (the staging stance and the approach spot now too, which the planner rule had excluded); a bench leg, a point outside the room, and a point 0.155 m from the east wall (closer than the 0.3104 m half-width) are not.
- The 20 random poses: drawn from the mask, assertion passed (each cell checked).

## Change 3: loose furniture at its scene-file starting position

- The map is built from the scene file (the model's qpos0), never from the running simulation. Loose objects start at their scene-file poses and are settled once by physics in a copy of the model with the robot's collisions off (1 s; they are at rest after about 0.4 s). Reason: the scene file's poses float; the lab stool's origin is at 0.25 m, so without the settle it misses the 0.2217 m slice and the lidar sees it but the map does not (check 2 and the lidar beams showed a 7 m error before the settle).
- Plane height: from the model alone: base rest height (the lowest base contact sphere, 0.1527 m, the rest height of the wheels and casters) plus the lidar mount (0.0690 m) = 0.2217 m. Not from the running simulation.
- Cache key: model hash, loose objects' scene-file poses, fixed geoms' poses, slice height, room, half-width. A changed starting position rebuilds; a moved object in a running simulation does not (checked: the lab stool moved 0.60 m in the running simulation and the cache was used, map identical).
- Loose furniture, starting positions in the scene file (metres): fire_extinguisher at (-4.200, -1.600, 0.150) m; lab_stool at (0.000, 1.600, 0.250) m; microscope at (0.600, 0.200, 0.980) m; balance_scale at (-0.400, 0.250, 0.980) m; test_tube_rack at (-0.200, -0.200, 0.980) m; erlenmeyer_flask at (0.350, -0.050, 0.980) m; graduated_cylinder at (0.050, 0.050, 0.980) m; bunsen_burner at (1.400, 0.150, 0.980) m; waste_bin at (-1.700, 1.200, 0.200) m; rolling_cart at (2.500, 2.000, 0.000) m
- Loose furniture, as used in the map (settled by physics from those poses): fire_extinguisher at rest (-4.200, -1.600, -0.000) m; lab_stool at rest (0.000, 1.600, -0.000) m; microscope at rest (0.600, 0.200, 0.960) m; balance_scale at rest (-0.400, 0.250, 0.960) m; test_tube_rack at rest (-0.200, -0.200, 0.960) m; erlenmeyer_flask at rest (0.350, -0.050, 0.960) m; graduated_cylinder at rest (0.050, 0.050, 0.960) m; bunsen_burner at rest (1.400, 0.150, 0.960) m; waste_bin at rest (-1.700, 1.200, -0.000) m; rolling_cart at rest (2.500, 2.000, -0.000) m
- Task objects (bodies named task_* and pour_ball_*) and the object slots (fc_slot) stay excluded.
- LATER (not built): the stale-map experiment, moving furniture before a run to test a stale map.

## Map, build and cache

- 628 x 628 cells of 0.02 m (12.56 m square), x and y from -6.280 to 6.280 m; slice 0.2217 m above the floor; 107 fixed geoms.
- Build (with the settle step): about 1.8 to 2.0 s. Cached load: 0.087 s. Cache file: 0.21 MB.

## Picture

docs/reports/20261127_localization_map.png: three panels, metre axes: the map (outside, free, occupied, the room's interior dashed), the distance-lookup grid (colour, up to 3 m shown, stored uncapped), and the self-orientation start mask (green), with the three stage 1 poses marked.

## Observation slots (M152): to read in full at stage 7

Added to docs/design_plan.md section 13.1: the observation-slots decision ("DEFERRED ... not built until a sensor exists") will be read in full and brought to David in the stage 7 task (the hotplate tracker). Nothing is built for it now.

## Decisions

- M347: the stage 2 pass test is the endpoint check; beam tracing is a diagnostic; the 1 cm copy as the fallback (change 1).
- M348: the self-orientation start mask rule, its half-width source and why it is generous (change 2).
- M349: loose furniture at its scene-file starting position, settled once; the cache key; LATER stale-map experiment (change 3).
- M345 is marked updated by M348 and M349 (its first build text kept).

## Not done / needs David

1. Check 3 fails at 2 cm: 4 of 7176 endpoints read 0.0283 m (the diagonal of a 2 cm cell on a thin object). The 1 cm copy passes everything. The config stays at 2 cm (the instruction). Options: (a) move to 1 cm cells (cache about 4 times larger, build a few seconds); (b) keep 2 cm and accept a tolerance of two cells (0.0283 m) for endpoints, stated as a decision; (c) keep 2 cm and leave the check failing until the stage 4 particle filter shows whether the failures matter. Decision needed.
2. The start mask is generous by design; the planner grid's stance exclusion is gone, so a stance under the bench is in the mask. Stage 5 must still cope with guesses that are impossible; no change made here.
3. The robot's base height is the model's rest height (0.1527 m from the contact spheres), not the height the base settles to in a run; these agree for this robot (checked) but the model's contact geometry is the source, so a change to the wheels would change the map.
4. The settle step (1 s of physics on a copy of the model, robot collisions off) is our choice. The scene file's poses float; if David prefers the scene file to be corrected instead (the stool dropped to the floor in the file), the settle is no longer needed.
5. The observation-slots decision (M152): read in full at stage 7, as the design plan now says. Not built.
6. The loose furniture list includes the bench items (microscope, balance scale, test tube rack, flask, graduated cylinder, bunsen burner) that rest on the bench top and do not cross the scan plane; they are in the map's settings but do not change the slice.
7. The stale-map experiment (moving furniture before a run) is LATER and not built.
8. Manual baseline and lidar regression ran after the suite had ended; no other job was running.
