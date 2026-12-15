# Neck path inside the table while driving (NAV-111, manager review)

Branch p3g3-neck-drive (worktree /home/vboxuser/projects/ot-p3g3), from main b8e2b44. Not pushed, not merged. Follows docs/reports/20261215_0506_neck_while_driving.md.

## Headline

The neck's path, not only its target, now stays inside the allowed-angle table while driving. The neck moves in whole-degree cells, one joint at a time, along a shortest path through the allowed cells to the bench aim. If no inside path exists, the neck holds. One exception needs David's decision: the working pose (pan 0, tilt 50 below level) is outside the table, so the first 16 cells leave it through excluded cells. They are sent in PEDESTAL, while the base and arms are still, so DRIVE starts inside the table.

## What changed

| Piece | Where | What |
|---|---|---|
| Path helpers | src/neck_drive.py | `plan_next` (shortest path through the allowed cells to the goal, from inside; from outside, an exit step that reduces the distance to the table), `step_ok` (the loop's check), `inside_with_tolerance` (0.1 deg settling tolerance on actual angles), `cell_of`, `is_inside`. The table is read through the existing loader; src/neck_allowed_angles.json is not edited. |
| Staging | src/staging_source.py `neck_command` | Rate-limited budget (see below); one cell per send; holds when there is no path; gated on the previous move finishing. Called in PEDESTAL (exit) and DRIVE. |
| Loop | src/control_loop.py apply_cmd, mode neck | A neck command is applied as sent only if `step_ok` holds (one-cell step with the target inside, or the exit from outside); any other neck command is clamped (NAV-107). |
| Parameters | src/robot_specs.py NECK_DRIVE_SPECS | `path_cell_deg` 1.0, `path_rate_from` (HEAD_CFG speed_limit_deg_s x tick dt). PROVISIONAL, NAV-111. |
| Guard | experiments/four_doors_guard_test.py | Line pins re-pinned only (control_loop 422, 455, 442, 729). No check changed. |
| Decisions log | docs/mpvi_decisions.md | NAV-111 row; NAV-106, NAV-107, NAV-109, NAV-110 text updated. M580 and docs/TODO.md taken from main (the branch edits were dropped). |
| Test | experiments/neck_drive_route_test.py Part B | Extended (see the checks below). Part A unchanged. |

## Rate limit (PROVISIONAL, NAV-111)

The budget grows by HEAD_CFG speed_limit_deg_s x tick dt each tick (60 deg/s x 1/150 s = 0.4 deg at source_hz 150), capped at one cell (1.0 deg). A cell is sent only when the budget holds one cell and the previous 1-degree move has finished (1.875 cells over the speed, about 31 ms). The net rate along the path is about 30 deg/s, under the 60 deg/s servo limit.

## Test results

Run: tmux p3g3_route_path, `CAP_GB=4 SIM_MAX_JOBS=2 bash experiments/run_capped.sh data/logs/p3g3_route_path_20261215_0510.log python experiments/neck_drive_route_test.py`. Log: data/logs/p3g3_route_path_20261215_0510.log (EXIT_CODE=0, 21/21 PASS). The run waited about 45 minutes for memory behind other jobs before it started.

| Check | Result |
|---|---|
| Part A (8 checks, unchanged) | PASS |
| Staging sends neck commands | PASS, 373 commands |
| Commands only in PEDESTAL and DRIVE | PASS |
| Every command is a one-cell step from the previous cell | PASS |
| Rate limit: consecutive moves at least one move apart | PASS, smallest gap 33.3 ms (limit 31.2 ms) |
| Commanded cells inside the table, except the exit | PASS, 16 cells outside, all in PEDESTAL |
| No neck command or motion while the arms move (ARMS, START) | PASS, none; largest change 0.0000 deg over 1547 ticks |
| ACTUAL joint angles on every DRIVE tick inside the table (0.1 deg) | PASS, 3039 DRIVE ticks, 0 outside (includes the first turn) |
| Actual neck inside the table from before DRIVE to the end | PASS, inside from 12.27 s (DRIVE starts 14.81 s), 0 outside afterwards |
| Neck reaches the last cell | PASS, end (-31, 4) |
| Last cell is the bench aim from the last DRIVE pose (within 2 deg) | PASS, aim (-31.1, 4.1) |
| Filter gets the neck pose exactly once, with the last cell | PASS, 1 call, (-31, -13.000 tilt joint) deg; set_neck at 46.53 s, last neck command 34.49 s |

Other checks:
- `experiments/neck_drive_clamp_test.py` (run directly, pure): RESULT PASS (0 bad of 1190 clamped outputs; the table in force has 75 allowed tilts in check 4, which is skipped).
- `experiments/four_doors_guard_test.py` (run directly): exit 0, both checks PASS after the line re-pin.

## Not done, and what it means

- Bench share (data/logs/neck_bench_aim_view.json, 24 poses, 0.586 min / 0.867 median / 1.000 max): computed with the earlier target-only clamp. Not rerun. The path rule can only delay the neck, not change the aim, so the shares are an upper bound on the path case. The path case is measured by the route test above (the neck reaches the aim at the end of DRIVE).
- Exit cells are not checked against the 30 mm margin. The claim that tilt-first lowers the risk is NOT measured.
- The table is assumed unchanged by the pedestal lift (argued, not measured).
- The byte check is the manager's; it was not run here.

## Needs a decision (David)

1. Accept the exit from the working pose through excluded cells, sent in PEDESTAL while the arms and base are still? Or another start (for example, the neck is not used until the table is rebuilt)?
2. Rate limit value: 1 deg cell at about 30 deg/s net (PROVISIONAL, NAV-111).
