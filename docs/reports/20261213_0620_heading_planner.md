# Heading-aware route planner (NAV-20 to NAV-23), 2026-12-13

Branch nav-heading-planner (worktree ot-heading-planner), from nav-nopeeking. Overnight queue item (David's brief: A* over position and heading, turn cost, start = current heading, goal = stance heading, plain 2-D grid distance as the guiding estimate). Every value I picked is PROVISIONAL.

## Status

- Built: `astar_heading` (src/nav_planner.py), exact-heading footprint masks (src/nav_grid.py `blocked_for_heading`), NAV_CFG keys `planner` (default "heading"; "2d" is the old planner), `heading_count` 16, `turn_cost_m_per_rad` 0.2, wiring in src/nav_smooth.py (`_route`, `plan_route`). `astar()` is unchanged.
- Result: planning is fast enough (no coarse-to-fine needed). The route shape improves for the stance of the Dec 11 case, but that case still falls back to corners. The spawn tie is gone (the planner is deterministic there). The lead-in arrival is now aligned (arrival error 0 degrees), but the spline still does not verify.
- Pipeline: 1 of 3 seeds succeeds with each planner (same seeds 1 and 3 fail on both). The pipeline-type follow test passes 14 of 14 with the 2-D planner but only 5 of 14 with the heading planner (same stance, CREEP_IN offset 11.1 mm). So the heading default is a regression on that test. Not diagnosed yet.
- Not done: the coarse-to-fine planner (not needed by the timing rule); the turn-cost sweep (option added to the timing script, not run); the localizer variant of the follow test with the 2-D planner (not run; see the tests table for why the heading result is not a planner result).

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
| experiments/nav_pipeline_follow_test.py, heading (default) | exit 1: 5 of 14 checks. PLAN_FAILED at t = 66 s, segment 1 (CREEP_IN): "after the creep correction the base is still 11.1 mm / 0.18 deg off". Run at CAP_GB=6 (data/logs/heading/queue2_20261213_065614/). Failing checks include the episode outcome, the plan finish, the beaker on the hotplate, grounding and the world-model beaker entry. |
| experiments/nav_pipeline_follow_test.py, 2d (wrapper data/logs/heading/tests2_planner2d/run_2d.py, same test file, NAV_CFG planner "2d") | exit 0: 14 of 14 checks. Episode SUCCESS. Same stance (Dec 11 sampled stance, x 1.0314, y 1.1156, -123 deg). Matches the Dec 11 report. |
| experiments/nav_pipeline_follow_localizer_test.py, heading (default) | exit 1 at the replay check: ReplayMismatch at settle ("state after the settle differs from the live run's: qpos max diff 2.703e-06"). Same failure as recorded in docs/reports/20261212_0700_nav_nopeeking_job11_final.md, which calls it pre-existing and not caused by Job 11. Not run with the 2d planner, so I cannot say whether the planner matters here. |

Earlier tries of the first two tests (05:38, 05:52, 06:22) were killed by the kernel OOM killer (journal: "The kernel OOM killer killed some processes in this unit"), not by a test failure. Those exit-143 results are superseded by the CAP_GB=6 runs above. My one pattern kill (pkill -f) matched only my own shell and stopped nothing else.

## Pipeline seeds 1-3 (before and after)

Runner: `experiments/pipeline_pick_place_run.py --seed N --follow --planner {2d,heading} --out data/logs/heading/pipeline_runs/<planner>_seed<N>`, one at a time, `CAP_GB=6` (the manager's OOM rule: the episodes peak above 4 GB; the first attempts at 4 GB were OOM-killed). Queue: tmux `heading_queue2`, folder data/logs/heading/queue2_20261213_065614/ (summary.txt). Each run's summary.json and episode_summary.json are under data/logs/heading/pipeline_runs/. Without `--follow` the DRIVE is the scripted one and the planner is not used; the default run is unchanged.

| planner | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| 2d (before) | PLAN_FAILED: DRIVE "no route from (0.71, 3.41): can't line up" | SUCCESS: handoff 101.9 s, parking 0.40 cm, place offset 6.53 mm | PLAN_FAILED: same message as seed 1 |
| heading (after) | PLAN_FAILED: same message | SUCCESS: handoff 98.8 s, parking 0.62 cm, place offset 6.10 mm | PLAN_FAILED: same message as seed 1 |

Reading:
- Both planners fail seeds 1 and 3 at the same place, the first DRIVE, with "can't line up". That message comes from `plan_route` before any A* search runs (no lead-in fits and the in-place turn at the goal is not clear), so it is a geometry check the planner choice does not touch. Both succeed on seed 2. Net: 1 of 3 for each planner.
- The fallback with follow on is therefore not better than the scripted DRIVE for these seeds (Job 11 reported SUCCESS for seeds 1-3 with the scripted DRIVE; follow on is a different drive).

## PROVISIONAL values

- `heading_count` 16 (NAV-21); `turn_cost_m_per_rad` 0.2 (NAV-22): not tested against other values yet (the sweep is in the timing script with `--turn-costs`; not run).
- The timing workload: every layout uses the same two approach spots; the stance search was not run per layout.

## Needs a decision

1. Turn cost (NAV-22): the sampled case's route has 4 to 5 in-place turns. A higher turn cost may cut them (fewer cusps for the spline) or may cost the spawn turn. Options: keep 0.2; run the sweep (0.05, 0.5, 1.0, 2.0) and pick; or forbid turns away from the lead-out and lead-in.
2. Spline failure at the sampled stance: accept the corner fallback there, or change the smoother to take in-place turns (a design change in the route smoother, not built).
3. Default planner (NAV-20): "heading" is the default now, but the pipeline-type follow test fails with it (5 of 14) and passes with "2d" (14 of 14), and the pipeline seeds are 1 of 3 for each. Recommendation: keep "2d" as the default until the CREEP_IN offset with the heading route is diagnosed. Changing the default is one line in NAV_CFG (`planner`). Not changed here; your call.
4. Grid conservatism at lead-in starts (NAV-23 (c)): the grid's footprint is conservative, so a lead-in start can read "goal blocked" when the exact check would pass. Options: accept (shorter lead-ins), or add an exact-heading check at the start of the lead-in.

Rows NAV-20 to NAV-23 are in docs/mpvi_decisions.md. Commit 937db9b.
