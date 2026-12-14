# Stance no-peeking, step 5 (N5): fixtures through the map door (2026-12-13, 08:38 UTC)

Branch stance-nopeeking (worktree ot-stance-nopeeking, from step 4 at 5d49a8b). Plan: `docs/reports/20261211_1558_stance_nopeeking_plan.md` (branch shabbat-reports), section 4 N5 and section 1 (S4, S8, S13, S14). Decisions M586 and M587 (docs/mpvi_decisions.md). Status: PARTIAL.
No push. Behaviour meant to stay byte-identical. The manager's byte check (manual bench CSV, stance_select_pipeline_test, edge_sampling_test) was NOT run here.

## Result at a glance

| Item | Result |
|---|---|
| Readers switched to the map door | **0 of 7** (none switched; M587 explains) |
| Map door carries exact fixture geoms | Yes: schema 3 lab map, `FixtureMap.exact()` (M586) |
| Compare (`experiments/stance_nopeeking_compare.py`, `==`) | **65 of 65 required rows EQUAL**, exit 0 (log `data/logs/stance_nopeeking_compare_s5_20261213_075848.log`) |
| Information rows (S5 view points, from step 2) | unchanged: 23 of 56 equal, the same DIFF* rows as step 2 |
| `four_doors_guard_test` | PASS (exit 0). Open reads 91 (unchanged: no reader switched, so no list changed) |
| Commits | 4385a31 (WIP, compare rows), part 1 e819134 (survey, accessor, M586, M587), final commit (below) |

## What was done

1. **Survey tool and map door (M586).** `tools/survey_lab_map.py` writes schema 3: each fixture entry gets an `exact` record with the simulator's geom type, `geom_size`, world position and world rotation matrix, at full precision. The old fields (`center`, `half`, `quat`, rounded) are unchanged; the filter reads only those (`LabMapSource`). Checked: every old field of all 23 fixtures is identical to the schema 2 file, and the filter's 23 objects are identical before and after.
   - Why not the rounded fields: `center` is rounded to 1 µm and `quat` to 1e-9, so they are not exact. The records above are the exact values.
   - `src/fixture_map.py`: `exact(name)` (type, size, pos, rot) and `exact_names()`. KeyError on a schema 2 map.
2. **The map is not exact for every fixture.** 6 of the 23 fixtures are not boxes in the scene (gas knobs x3, faucet post, faucet spout, safety post, eyewash bowl). The filter's map stores their enclosing boxes. The exact records keep the true type, so the checks can use them, but the map's boxes cannot replace them.
3. **Compare rows (step 4 of the approach).** `compare_fixtures` in `experiments/stance_nopeeking_compare.py` runs on each layout (task, moved 15 cm in x, moved 10 cm in x and y, and the task layout with a test post). For each of the 23 fixture geoms it checks `==` of the exact record against the check's private model (type, size, world pos, world rot, the model after forward kinematics). It also checks the bench top surface (`bench_top_z`, read through the map) against the model geom's centre plus half height. Result: EQUAL in all layouts (0.96 m both sides).

## Reader inventory (step 5 part 1): where the fixtures are read from the model

| Reader | What it reads | Status |
|---|---|---|
| `src/full_check.py:104` PathClearance.world | every collidable non-robot geom (bench, legs, walls, counter, hood, cabinet, hotplate, loose furniture) from a whole-model scan; body check and IK clearance (S4) | Not switched: whole-scene scan, `mj_geomDistance` on model geoms |
| `src/stance_checks.py:205` world_geoms (and :254 `geom_rbound` pruning) | same scan for the home clearance (S8) | Not switched: same reason |
| `src/staging_source.py:533-534` world_geoms | same scan for the staging watch (S14, nav side) | Not switched: same reason |
| `src/staging_source.py:541` bench_geoms (body "bench"), used at :1021 | bench geoms by body id; base-to-bench distance with `mj_geomDistance` | Not switched: model geoms in a distance call |
| `src/arm_collision.py:24` bench_geoms (prefix "bench_"); used by ArmCollisionChecker and experiments/reach_map_build.py:78, :100 | bench geoms by name; contact check | Not switched: switched off in the stance path (M273); the reach-map build uses it |
| `src/task_beaker_hotplate.py:60` bench_top_z | bench top height | Already through the map (fixtures().top_z). Compared (N5 rows) |
| `src/stance_select.py:100, :464, :566`, `src/stance_finder.py:129` | bench top centre and half sizes | Already through the map (Part 2, earlier task) |

Walls, back counter and fume hood have no by-name reads in the stance or staging path: they are read only through the whole-scene scans above.

## Why no reader was switched (M587)

Every reader that reaches a fixture from the model does so either in a whole-scene geom scan or in `mujoco.mj_geomDistance` on model geoms. The map has no MuJoCo geoms, so a switch needs one of:

- the map's boxes in place of the model's geoms: changes the distances (the 6 non-box fixtures become boxes; the plan records this as "boxes change clearances");
- the exact geoms rebuilt as a small MuJoCo model for the distance calls: exact, but a model-structure change in the checks.

Either way the geometry engine changes, not only the door. The task rule is to leave a reader that cannot switch with exactly equal values, and to stop at a model-structure change. So the step stops here with the map door and the compare in place.

## Guard

`experiments/four_doors_guard_test.py`: PASS both checks, exit 0. Open reads 91 (step 4 count), stand-in calls 13 in 11 modules, KNOWN_UNSCANNED 1. No list changed, because no reader changed. The new map code (`src/fixture_map.py`) reads no model.

## Runs and environment notes

- The compare waited 2334 s for memory (another job held 6 GB; MemAvailable 4.2 to 4.4 GB, cap 4 GB needs 5 GB). It was admitted at 08:37:42 and exited 0 at 08:37:51 (peak RSS not logged by run_capped in this run).
- The lab map survey run through run_capped with CAP_GB=1 exited 143 at admission, twice (the wrapper ended the python process at once; cause not found). The survey was then run directly, `python tools/survey_lab_map.py --out ...` (a scene parse, about 1 s, exit 0). This is the one MuJoCo process outside run_capped in this step; it loads the scene only, no simulation step.
- I killed my own waiting survey job (PID 533561, 533563) before the 1 GB retry.
- The byte check (manual bench CSV, stance_select_pipeline_test, edge_sampling_test) was NOT run. The changes touch no path the stance search executes: the survey tool, a new accessor no reader calls, and a lab map whose old fields are identical. The manager should still run it.
- Correction to the part 1 commit messages: they said lab_map.json is git-ignored. It is tracked (data/safety_filter/). The schema 3 file is committed in the final commit of this step.

## Not done

- Switching any reader (the 7 above). Each needs David's choice (below).
- The S5 view points (step 2, unchanged): the hotplate box is 8 mm off; a decision for David (step 2 report).
- S7 (placed-beaker clearance, stance_checks.py:274-282), the StanceChecks copy of S2, and S14's hotplate: open.
- The byte check (manager).
- A test that runs the lab-map exact check when the map is schema 2 (the compare would fail with KeyError; no fallback added on purpose).

## Needs a decision (David)

Options for the fixtures in the checks (N5 as decided says "read them through the map door"; M587 lists them):

- (a) Build a small MuJoCo model from the exact records of the 23 fixture geoms and take their distances from it (the exact shapes, no enclosing boxes). Exact to the scene; the checks call a second model for fixtures. Needs a decision on the cost (one more compiled model per process) and on whether the compare must then show the distances are equal (they would be, the same geoms).
- (b) Keep the model's geoms for the distances; read only the fixture names and poses through the map (labels only). No behaviour change; two sources for the same fixtures; the guard must know which geoms are map fixtures.
- (c) Leave the list as it is until the world model carries the fixtures (the S4/S8 shared builder, plan step 7).
- (d) Use the enclosing boxes of the map for the 6 non-box fixtures (changes the clearances; not recommended in the plan).
