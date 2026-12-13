# Heading-aware route planner (NAV-20 to NAV-23), 2026-12-13

Branch nav-heading-planner (worktree ot-heading-planner), from nav-nopeeking. Overnight queue item (David's brief: A* over position and heading, turn cost, start = current heading, goal = stance heading, plain 2-D grid distance as the guiding estimate). Every value I picked is PROVISIONAL.

## Status

- Built: `astar_heading` (src/nav_planner.py), exact-heading footprint masks (src/nav_grid.py `blocked_for_heading`), NAV_CFG keys `planner` (default "heading"; "2d" is the old planner), `heading_count` 16, `turn_cost_m_per_rad` 0.2, wiring in src/nav_smooth.py (`_route`, `plan_route`). `astar()` is unchanged.
- Result: planning is fast enough (no coarse-to-fine needed). The route shape improves for the stance of the Dec 11 case, but that case still falls back to corners. The spawn tie is gone (the planner is deterministic there). The lead-in arrival is now aligned (arrival error 0 degrees), but the spline still does not verify.
- Not done: the coarse-to-fine planner (not needed by the timing rule); the turn-cost sweep (option added to the timing script, not run); the pipeline seed runs (queued, not run); the two pipeline-type tests (killed, rerun queued).

## Commits

| commit | what |
|---|---|
| 7c922b3 | progress: task plan |
| 937db9b | step 1: astar_heading, grid masks, NAV_CFG keys, wiring, rows NAV-20 to NAV-23 (nav_core_test 27/27 with the heading planner) |
| d42d2de | step 3: experiments/nav_heading_planner_test.py (11 checks), run_tests.sh entry |
| 360ef90 | step 2: experiments/heading_planner_timing.py; pipeline_pick_place_run.py gets `--follow` and `--planner` (defaults unchanged) |
| cfdd50f | progress: timing done |

## Planning time (30 layouts, 240 records)

Each record is one `plan_route` call (planning, smoothing, spline, verification), the scene loaded per layout (grid 300 x 300 cells of 5 cm, 33 obstacles). Log: data/logs/heading/timing_20261213_053036.log; records: data/logs/heading/timing.json. Peak RSS 2.4 GB.

- Overall: median 0.24 s, worst 0.56 s (both planners, all cases). The threshold for coarse-to-fine was median above about 1 s or worst above about 5 s, so it was not built.
- Each row is over 30 layouts (the grid differs per layout only through the world model's loose furniture; the beaker and hotplate sit on the bench).

## Route shapes, before (2d) and after (heading)

Goals: "staging" = approach spot of TASK_CFG (the reference stance); "sampled" = approach spot (1.144, 1.289, -123 deg) of the Dec 11 spawn case (the one that fell back to corners). Spawn "spawn_tie" is the spawn moved by 10 micrometres in x (the 2-D tie). Medians over the 30 layouts.

| case | planner | median time (s) | worst time (s) | start error (deg) | arrival error (deg) | total turn (deg) | turns | lead-in (m) | route | A* expanded |
|---|---|---|---|---|---|---|---|---|---|---|
| staging / spawn | 2d | 0.106 | 0.316 | 173 | 0.4 | 181 | 1 | 0.8 | spline + lead-in | 221 |
| staging / spawn | heading | 0.223 | 0.457 | 173 | 0.3 | 181 | 1 | 0.8 | spline + lead-in | 1933 |
| staging / spawn_tie | 2d | 0.091 | 0.199 | 173 | 0.2 | 181 | 1 | 0.8 | spline + lead-in | 200 |
| staging / spawn_tie | heading | 0.201 | 0.313 | 173 | 0.3 | 181 | 1 | 0.8 | spline + lead-in | 1796 |
| sampled / spawn | 2d | 0.270 | 0.391 | 147 | 0.0 | 545 | 16 | 0.5 | corner fallback | 572 |
| sampled / spawn | heading | 0.353 | 0.564 | 162 | 0.0 | 282 | 4 | 0.5 | corner fallback | 12393 |
| sampled / spawn_tie | 2d | 0.227 | 0.342 | 108 | 0.0 | 549 | 16 | 0.5 | corner fallback | 563 |
| sampled / spawn_tie | heading | 0.391 | 0.528 | 135 | 0.0 | 266 | 5 | 0.5 | corner fallback | 12308 |

Reading:
- The staging goal: both planners give a spline with the 0.8 m lead-in; the robot turns about 180 degrees in place at the spawn first. The 2-D planner's tie at the spawn shows up as a different path (expansions) but the same route shape here.
- The sampled goal (the Dec 11 case): before, the 2-D route has 16 stop-and-turn corners and turns 545 degrees in total, and the spline is rejected at every lead-in length. After, the heading planner has 4 to 5 turns and turns 266 to 282 degrees, with arrival error 0; but it still falls back to the corner route. The spline failure is probably the in-place turns along the path (each one becomes a cusp that the spline cannot bend), not the arrival heading any more. Not verified by a per-candidate diagnosis (needs a layout run; not done).
- Start error: the route starts with a turn in place (lead-out 0) in every case, so the start error is the turn at the spawn, not an error.

## Tests

| test | result |
|---|---|
| experiments/nav_core_test.py (pure, default NAV_CFG = heading) | 27 of 27 (first run failed 2 checks: fixed by the lead-in fallback, NAV-23 (c)) |
| experiments/nav_core_test.py --sim | exit 0 (run_capped, data/logs/heading/tests_20261213_053048/) |
| experiments/nav_heading_planner_test.py (new, pure) | 11 of 11 |
| experiments/nav_follow_test.py | exit 0 |
| experiments/nav_planner_map_test.py | exit 0 |
| experiments/nav_n7_forward_gate_test.py | exit 0 |
| experiments/nav_follower_corner_test.py | exit 0 |
| experiments/nav_follow_sim_test.py --only on | exit 0 |
| experiments/nav_follow_localizer_test.py --only on | exit 0 |
| experiments/nav_pipeline_follow_test.py | killed with TERM at 05:38 (exit 143 after 27 s, no traceback); rerun queued (data/logs/heading/tests2_20261213_055303/) |
| experiments/nav_pipeline_follow_localizer_test.py | killed with TERM at 05:52 (exit 143); rerun queued (same folder) |

The two exit-143 results came from outside the test (the run_capped wrapper's TERM trap); no traceback was printed. Both reruns were stopped with TERM within 50 s of admission (the first pair at 05:38 and 05:52, the rerun of the pipeline test at 06:22). The test code has no signal handling, and the kill came from outside the test; the cause is not known. My one pattern kill (pkill -f) matched only my own shell and stopped nothing else. These two tests are NOT counted as passed. The rerun of nav_pipeline_follow_localizer_test is queued behind the budget (data/logs/heading/tests2_20261213_055303/).

## Pipeline seeds 1-3 (before and after)

Runner: pipeline_pick_place_run.py --seed N --follow --planner {2d,heading} (follow on, the route planner drives the DRIVE; without `--follow` the DRIVE is the scripted one and the planner is not used). Order 2d seeds 1-3, then heading seeds 1-3, one at a time through run_capped CAP_GB=4. Folder data/logs/heading/pipeline_20261213_054938/, summary.txt there.

Status at 06:55 UTC: NOT RUN. Each run is queued in tmux session heading_pipeline behind the shared 8 GB budget (other workers held 4 to 8 GB; MemAvailable stayed under the 5 GB that run_capped needs for a 4 GB cap). The first job (2d, seed 1) had not started. The runner continues on its own; its summary will be in data/logs/heading/pipeline_20261213_054938/summary.txt (lines "<planner> seed <N> exit <code>"), per-run folders in data/logs/heading/pipeline_runs/<planner>_seed<N>/ (summary.json there holds the outcome, parking and place offset, and the nav block: follow, planner).

| planner | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| 2d (before) | not run | not run | not run |
| heading (after) | not run | not run | not run |

Nothing is reported about pipeline outcomes until those rows are filled from the summary files. The normal pipeline (no --follow) is unchanged in code: its default NAV_CFG follow is False, so the planner is not used there.

## PROVISIONAL values

- `heading_count` 16 (NAV-21); `turn_cost_m_per_rad` 0.2 (NAV-22): not tested against other values yet (the sweep is in the timing script with `--turn-costs`; not run).
- The timing workload: every layout uses the same two approach spots; the stance search was not run per layout.

## Needs a decision

1. Turn cost (NAV-22): the sampled case's route has 4 to 5 in-place turns. A higher turn cost may cut them (fewer cusps for the spline) or may cost the spawn turn. Options: keep 0.2; run the sweep (0.05, 0.5, 1.0, 2.0) and pick; or forbid turns away from the lead-out and lead-in.
2. Spline failure at the sampled stance: accept the corner fallback there, or change the smoother to take in-place turns (a design change in the route smoother, not built).
3. Default planner (NAV-20): "heading" is the default now. Before a push, confirm the pipeline results below; "2d" is one line in NAV_CFG.
4. Grid conservatism at lead-in starts (NAV-23 (c)): the grid's footprint is conservative, so a lead-in start can read "goal blocked" when the exact check would pass. Options: accept (shorter lead-ins), or add an exact-heading check at the start of the lead-in.

Rows NAV-20 to NAV-23 are in docs/mpvi_decisions.md. Commit 937db9b.
