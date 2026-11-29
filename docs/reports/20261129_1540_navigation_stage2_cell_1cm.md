# Navigation stage 2, final step: localization map at 1 cm cells

Date: 2026-11-29. Written for David and for the builders of stages 4 and 5.
Decision: M350 (1 cm cells; fixed 0.02 m tolerance; settle step kept). M345 marked updated by M350.

## Result

All 8 checks of experiments/localization_map_test.py pass at 1 cm. The endpoint check (the pass test) reads 7176 of 7176 usable endpoints within 0.02 m over 23 poses; the worst endpoint is 0.0100 m at staging stance, beam 0 deg, hitting back_counter_base. The 2 cm grid had failed 4 endpoints at the cell diagonal (0.0283 m).

## Checks (log data/logs/localization_map_test_cell1_20261129_153414.log)

- PASS  1 known geometry: leg cells occupied, cells outside the legs free, walls occupied, bench top footprint free: all as expected
- PASS  2 distance grid: five known points within 0.02 m of the geometry: worst difference 0.0100 m; 1.0 m from the east wall: stored 1.0000 m, geometry 1.0000 m | between the front legs, 0.7 m out: stored 0.8700 m, geometry 0.8700 m | 0.5 m from the front-left leg: stored 0.3847 m, geometry 0.3836 m | 0.3 m from the south wall: stored 0.3100 m, geometry 0.3000 m | in front of the back counter: stored 1.2600 m, geometry 1.2500 m
- PASS  3 endpoint check (1 cm map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose: 7176 of 7176 usable endpoints within 0.02 m over 23 poses; poses failing: 0; worst endpoint 0.0100 m at staging stance, beam 0 deg, hit back_counter_base
- PASS  4 start mask: the three stage 1 poses are inside; a bench leg, a point outside the room and a point closer to a wall than the half-width are not: base half-width 0.3104 m; as expected
- PASS  5 cache: a second load comes from the cache and returns the same grids: source cache, load 0.162 s (build took 2.82 s); file 1.02 MB
- PASS  5 cache: moving a loose object in the running simulation does not change the loaded map: the lab stool moved 0.60 m in the running simulation; source cache; map identical True
- PASS  5 cache: a changed cell size (test copy of the config) rebuilds the maps: source built with cell 0.03 m, built in 3.30 s
- PASS  5 cache: changing one loose object's starting position in a test copy of the scene rebuilds the map: lab stool start x 0.0 -> 0.9 m in a test copy; source built in 3.48 s; key changed True

## Endpoint check per pose (1 cm, noise-free)

| Pose | Usable beams | Within 0.02 m | Share | Worst endpoint (m) | Beam (deg) | What it hit |
|---|---|---|---|---|---|---|
| staging stance | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| staging approach spot | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| middle of the room | 312 | 312 | 100.00 % | 0.0100 | 121 | bin_body |
| random 01 | 312 | 312 | 100.00 % | 0.0100 | 76 | wall_w |
| random 02 | 312 | 312 | 100.00 % | 0.0100 | 205 | wall_s |
| random 03 | 312 | 312 | 100.00 % | 0.0100 | 0 | hood_base |
| random 04 | 312 | 312 | 100.00 % | 0.0100 | 4 | bin_body |
| random 05 | 312 | 312 | 100.00 % | 0.0100 | 0 | wall_s |
| random 06 | 312 | 312 | 100.00 % | 0.0100 | 102 | cab_body |
| random 07 | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| random 08 | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| random 09 | 312 | 312 | 100.00 % | 0.0100 | 206 | wall_w |
| random 10 | 312 | 312 | 100.00 % | 0.0100 | 60 | wall_w |
| random 11 | 312 | 312 | 100.00 % | 0.0100 | 21 | wall_w |
| random 12 | 312 | 312 | 100.00 % | 0.0100 | 0 | hood_base |
| random 13 | 312 | 312 | 100.00 % | 0.0100 | 46 | wall_w |
| random 14 | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| random 15 | 312 | 312 | 100.00 % | 0.0100 | 0 | wall_w |
| random 16 | 312 | 312 | 100.00 % | 0.0100 | 0 | safety_post |
| random 17 | 312 | 312 | 100.00 % | 0.0100 | 17 | hood_base |
| random 18 | 312 | 312 | 100.00 % | 0.0100 | 0 | back_counter_base |
| random 19 | 312 | 312 | 100.00 % | 0.0100 | 0 | hood_base |
| random 20 | 312 | 312 | 100.00 % | 0.0100 | 101 | wall_w |

Noise on, information only: 6302 of 7176 usable endpoints within 0.02 m. Diagnostic beam tracing, information only: 925 of 936 (98.82 %).

Random poses: 20 poses drawn from the 1 cm start mask with seed 20261126. The mask has more cells at 1 cm, so these poses differ from the 2 cm run's; the seed is the same.

## Map at 1 cm

- 1256 x 1256 cells of 0.01 m (12.56 m square); slice 0.2217 m above the floor; 107 fixed geoms.
- Build: 2.8 s in the test (2.4 to 3.2 s across runs, including the settle step). Cache file: 1.02 MB. Cached load: 0.16 s in the test (0.09 to 0.21 s across runs).

## Other changes

- Config: LOCALIZATION_MAP_SPECS cell_m 0.02 -> 0.01, explanation updated, PROVISIONAL, rows M345 and M350.
- Tolerances: the endpoint check and the distance-grid check use a fixed 0.02 m (not a cell size).
- The settle step stays. The scene file is not edited, so the manual baseline does not move (checked: byte-identical).
- The test's 1 cm fallback is removed; the config is 1 cm.
- Picture: docs/reports/20261129_localization_map.png (regenerated; its title now reads the cell size).

## Other checks

- Stage 1 lidar regression: 16 of 16 pass.
- Manual baseline (no other suite running): SHA-256 038ef494cd8f2a1a71a289fbbcc7a804268a6b001f5ed00302693f8fef5e024a, equal to experiments/baselines/manual_reference_20261126_4d80d52.csv; 0.000000 on all 22 columns.
