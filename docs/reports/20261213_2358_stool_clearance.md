# Stool-foot clearance at the closest moment (F8)

Date: 2026-12-13, report written 23:58 UTC. Branch f8-stool-clearance (from base-clearance-diagnosis, 92d1814). Read-only item: no change in src/ or config.

Inputs: the base clearance diagnosis records (data/base_clearance in the ot-base-clearance worktree, git-ignored; report docs/reports/20261213_0612_base_clearance_diagnosis.md) and the recordings of the Shabbat 30-layout rerun (~/runs/layouts30_shabbat/layout_NN). No layout was replayed or rerun; the true poses were all present.

Script: experiments/stool_clearance_check.py. Outputs (git-ignored): data/stool_clearance/stool_clearance_est.json (true and estimated clearance, final), data/stool_clearance/stool_clearance.json (planner map and route; its estimate column is superseded, see Method 2). Logs: data/logs/f8/stool_clearance_20261213_230500.log (planner run), data/logs/f8/stool_clearance_est_20261213_233015.log (estimate run).

## Result in short

- At the closest moment (the replayed true minimum, the last tick of each DRIVE) the true base-to-foot clearance is 29.8 to 60.6 mm. The localizer's estimate at the same moment reads 39.1 to 49.1 mm.
- The localizer error moves the clearance by -15 to +10 mm. For five layouts the estimate reads roomier than the truth (+4 to +10 mm). For layouts 4 and 11 it reads tighter (-12 and -15 mm). The position error at the moment is 4 to 15 mm.
- So the localizer accounts for 4 to 15 mm of the reading. It does not explain the stops: the true clearance is 30 to 61 mm, and the estimate is 39 to 49 mm.
- Base speed at the moment: 0.298 to 0.300 m/s in all seven.
- The route planner's map holds the stool (seat, post and all four feet, with the seat at 0.41 to 0.49 m height). Under the planner's own footprint and margins the straight DRIVE route overlaps the seat and foot 3, and the origin comes within the inscribed radius of them. The planner was not in the loop (follow = False), so it did not act on this.

## Table: the seven stool-foot failures

Clearance is from the base geoms (base_link and the six wheel and side links) to the foot stool_base_3. "True" is the replayed true pose; "estimated" is the same geometry at the localizer's estimated pose. Difference = estimated minus true (positive: the estimate reads roomier than the truth).

| layout | true (mm) | estimated (mm) | difference (mm) | localizer position error (mm) | base speed (m/s) |
|---|---|---|---|---|---|
| 1 | 43.4 | 48.2 | +5.2 | 9.1 | 0.299 |
| 3 | 44.5 | 49.1 | +4.9 | 5.0 | 0.298 |
| 4 | 55.2 | 42.9 | -11.8 | 12.4 | 0.300 |
| 5 | 37.2 | 41.0 | +4.1 | 4.4 | 0.299 |
| 7 | 29.8 | 39.1 | +9.7 | 9.6 | 0.298 |
| 11 | 60.6 | 45.2 | -14.9 | 14.9 | 0.299 |
| 19 | 37.3 | 41.4 | +4.4 | 9.8 | 0.298 |

The run's own watch minimum (estimated pose, sampled every 5 ticks, from the layout records) was 49.4, 49.5, 43.5, 43.7, 39.5, 46.5 and 41.9 mm. The closest-moment estimate above is at the moment of the true minimum, so it does not have to equal the watch value.

Where the moment is: the replayed true minimum is at the last recorded tick in all seven. The base was still closing at about 0.30 m/s (see the base clearance report for what happens after the stop, which the records do not show).

## Planner map and route

What the map holds (src/nav_footprint.py:55, obstacles_from_model): one entry per static collidable geom, each the convex hull seen from above of its surface points sampled every 0.05 m, with its height range. The stool geoms (models/scenes/chemistry_lab.xml:158 to 170; the stool's body is at (0.0, 1.6) m in the scene file, and the seven layouts agree with it):

| geom | shape (scene file) | height range (m) | outline in the layout 1 map (m) |
|---|---|---|---|
| stool_seat | cylinder, radius 0.22 | 0.41 to 0.49 | x -0.219 to 0.22, y 1.38 to 1.82 |
| stool_post | cylinder, radius 0.03 | 0.00 to 0.46 | x and y about +/-0.03 around the centre |
| stool_base_1 to 4 | capsules, radius 0.02, 0.25 m long | 0.03 to 0.07 | foot 3: x -0.02 to 0.02, y 1.583 to 1.867 |

- Every entry is marked found = "map" (sim truth, not sensed), so the planner knows the stool exactly.
- Blocking (src/nav_grid.py:116, blocks_floor): an entry blocks the floor when its height range overlaps the robot's band (0 to h_top) and its top is at least min_block_height = 0.01 m (task_config.py:595). The seat, at 0.41 m, therefore blocks the floor in the planner's view, although the true base passes under it.
- Margins and inflation (all NAV_CFG, src/task_config.py): grid cell 0.05 m (594); the inflation reaches 0.30 m beyond the inscribed radius, with cost factor 3.0 per metre (596, 597); the cells within the inscribed radius are blocked (src/nav_grid.py:167 and 191); the route check grows the footprint by track_tol = 0.05 m (599; src/nav_smooth.py:84 and 186). The obstacle entries themselves have no margin.
- The planner's footprint (src/nav_footprint.py:23, robot_footprint, at TASK_CFG pedestal_q = 0.155, task_config.py:88): the hull seen from above of all robot collision geoms (base, torso, pedestal, camera, arms at the zombie pose). Its inscribed radius is 0.300 m, circumscribed 0.414 m, top 1.48 m. This is not the same shape as the base geoms that the true clearance uses.

Route clearance, planner's view. The run drove the scripted straight leg from the start to the approach spot (NAV_CFG follow = False, task_config.py:613). No A* route was computed. Measured over the whole leg with the planner footprint:

| layout | footprint to stool_base_3 (mm) | footprint to stool_seat (mm) | origin to foot 3 along the leg (m) | origin to seat (m) |
|---|---|---|---|---|
| 1 | 0 | 0 | 0.203 | 0.135 |
| 3 | 0 | 0 | 0.110 | 0.000 |
| 4 | 0 | 0 | 0.002 | 0.000 |
| 5 | 0 | 0 | 0.000 | 0.000 |
| 7 | 0 | 0 | 0.092 | 0.011 |
| 11 | 0 | 0 | 0.079 | 0.000 |
| 19 | 0 | 0 | 0.206 | 0.138 |

The overlap starts about 4 to 7 cm past the stop (the minimum lies at 1.35 to 1.375 m along, the stop at 1.28 to 1.31 m). The origin is inside the inscribed radius (0.30 m) of foot 3 in all seven, so under the planner's rules those cells are blocked and the straight route would not be accepted. These are measured over the whole leg, so they do not show where the first contact along the leg is.

Why the planner and the true clearance differ: the true number uses the base geoms only and the base passes under the seat, so the seat is never the closest object. The planner uses the whole robot hull and treats the seat as a floor obstacle. The 0-mm result therefore mixes two effects (footprint size and the seat) and is not a like-for-like 50 mm check.

## Method

1. The true clearance is recomputed on the scene rebuilt from each recording's initial state (the frozen code's model), with the base set to the true pose at the closest tick. It agrees with the recorded value to 0.40 mm at most over 41 to 43 DRIVE ticks per layout (sanity check in the output). The closest geom pair matches at the closest tick in all seven; across the sampled ticks 13 of about 42 matched, which points to near-ties rather than a different geometry (not chased).
2. The estimate is the base pose in data/logs episode_log.csv (base_x, base_y, base_yaw_deg). That this is the localizer's estimate is confirmed at the handover: the log at 21.5 s is (0.7057, 3.4002) m, the handover's estimate (0.7057, 3.4002). The log stops 20 to 87 ms before the closest tick (its last row is 32.6 s in layout 1; the tick is 32.647 s). A first pass that used the last logged row without moving it forward gave estimates up to 26 mm too high (layout 4: 68.8 mm against 42.9 mm; layout 1: 60.6 mm against 48.2 mm). That pass is superseded; its planner numbers are kept. The final estimate is the last logged estimate plus the true base displacement over the gap. This assumes the localizer error is unchanged over 20 to 87 ms (PROVISIONAL, not checked against any record).
3. The planner's map and footprint are built from the same scene; the route is the straight leg from drive_start_xy to approach_xy at the run's heading (layout JSON).

## Needs a decision (options, nothing chosen)

1. Planner footprint for the stool question: (a) keep the whole-robot hull; (b) use the base geoms only, as the true clearance does; (c) keep the hull but drop arm and torso geoms above a height. This changes the 0-mm result above.
2. The stool seat as a floor obstacle: (a) keep (the planner cannot drive under a seat); (b) block only below the base's top height, which is not measured in these records.
3. Whether the DRIVE leg uses the planner (follow True). Today it does not, so none of the map's answers reached a stop.

## Not run

- Base-only planar footprint clearance (to separate the base from the arms and torso). The planner footprint was not split.
- An A* route on the planner grid (would show whether a detour exists).
- The base's top height (not in the records), which would say how far under the seat the base passes.
- Motion after the stop (not in the records; see the base clearance report).
- No replay and no layout rerun were needed. Two MuJoCo jobs ran through run_capped at CAP_GB=4: the planner run (admitted after 6 min of waiting, ran 18 min) and the estimate run (admitted after 27 min of waiting for another 6 GB job, ran 17 s).
