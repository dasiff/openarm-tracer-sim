# Task E (read-only): what protects the arms and upper body during a normal start's turn, and what a sweep check would cost

Written for: David, who decides afterwards. No code was changed. Sources: `src/self_orientation.py`, `src/depth_check.py`, `src/robot_specs.py` (SELF_ORIENTATION and DEPTH_CHECK specs), and the Dec 24 turn-kind demo (`docs/reports/20261224_2310_p3g4_lost_only_merge.md`, logs `data/logs/dec24h/p4after_demo.*`). The times for a normal start with the sweep are ESTIMATES from those numbers; nothing was run.

## Plain-language summary

A normal start (a remembered parking pose) turns in place in one continuous move, about 114 degrees in the demo (7.5 s), and stops as soon as the camera and lidar agree on the pose. Before that turn it checks two things: the lidar sees nothing near the floor inside the circle the arms sweep, and the neck camera sees no point above the lidar's slice inside the same circle. During the turn nothing is checked. The "arm sweep" check (do the arm points, turned through the step, land on space the camera saw empty?) exists only in the stepped turn, which since Dec 24 (row M1048) runs only when the robot is lost.

The sweep check cannot be run once for the whole turn from a single stop: the neck reaches only pan -90 to +90, and a point nobody saw counts as blocked. It has to run at stops, one short step of turn at a time. A normal start would need about 23 stops for its 114 degrees. At 0.5 s each that adds about 11 s of sim time (7.5 s becomes about 18.5 s), plus about 160 camera renders (roughly 40 to 60 more seconds of wall-clock on this VM with no GPU; the lost demo took 151 s of wall-clock for 494 renders). David decides.

## 1. What protects the arms and upper body in a normal start's turn today (remembered pose, camera present)

| # | Protection | Where | When | What it covers | What it does not cover |
|---|---|---|---|---|---|
| 1 | Lidar clear circle: no raw return inside the circle the arms sweep at home (home sweep radius from the model + `clear_circle_margin_m`) | `clear_circle`, `_circle_clear` (`self_orientation.py` ~393, ~930) | before the first turn (state "idle"), before a later try's turn (`_turn_clear_or_stop`), before the face turn | the floor-level slice all round | anything above the lidar plane (about 0.22 m) |
| 2 | Camera band check: no depth point above the scan plane inside the same circle (`DepthChecker.circle_blocked`, neck pans -90, 0, +90, level tilt) | `_circle_clear` -> `depth.circle_blocked` (`depth_check.py` 302) | same moments as 1 | bench tops and other upper-body-height things in the circle, in the sectors the neck reaches | the sector behind the neck's reach; anything above the camera |
| 3 | Creep strip check (camera pan 0) and retry-corridor check | `_creep_tests`, `_enter_drive` | before creep and retry drive moves | forward strip / corridor for upper-body points | not the turn |
| 4 | Camera confirmation against the lab map before confidence | `_scan_tests` (not-lost branch) | when the lidar tests say confident | pose plausibility, not safety | - |
| 5 | Nothing during the turn | `after_tick` state "turn" runs `_scan_tests` only (fit and cluster tests); no clear-circle or camera check is repeated while turning | the continuous turn (15 deg/s, `turn_rate_deg_s`) | - | an object that enters the circle during the turn; and the arms' own swept points: the arms are at home and turn with the base, the circle test uses the home sweep radius as an envelope |

The arms-at-home envelope test (1 and 2) is what protects the arms in the turn. The point-by-point arm sweep ("unseen counts as blocked", rows NAV-115 to NAV-117, `DepthChecker.sweep_check`, `turn_sweep`, `drive_sweep`) is called only from `_look_checks`, which is reached only through the stepped turn's stops (`_finish_look`), and the stepped turn runs only when `_stepped()` is true (`depth is not None and remembered_pose is None`, row M1048). So on a normal start the sweep check never runs. (Also unchanged: a normal start that fails its first turn falls back to the whole-map start, which is then stepped.)

## 2. Can the sweep check run on a normal start without the stepped turn?

Not as one check. Reasons, from the code:
- `sweep_unseen_counts_as_blocked` is True: a swept arm point that no view sees as empty space blocks the move. The neck's views cover pans -90 to +90 only, so for a 360 degree (or 114 degree) sweep from one stop, points behind the neck's reach are unseen and would block it.
- The review of the branch found that at 10 and 20 degree steps the far-side arm points fall outside every sweep view; the stepped turn uses `look_turn_step_deg` = 5 degrees (PROVISIONAL, row NAV-116) for that reason.
- The checks run only at a stop (`begin_look`): the views are rendered once per stop. So running the sweep check means stopping, in steps of at most 5 degrees. That is the stepped turn.

A cheaper variant that needs no new number is not available: "check only the first 5 degrees" would leave the rest of the turn unprotected, and "check the whole planned turn at once" blocks on unseen points. A middle design (check the next N degrees at a stop, N larger than 5) needs a new N and a new view layout (the neck pans, tilt) so that the far-side points fall inside a view. That is a design choice for David.

## 3. Time cost (estimate)

From the Dec 24 demo (start 0, camera on, remembered pose = true pose + 0.05 m, 3 degrees):
| run | turn | stops | time stopped | handover | camera renders |
|---|---|---|---|---|---|
| normal start, no stepped turn (measured) | 113.8 deg | 0 | 0 s | 7.5 s | 4 |
| lost start, stepped (measured) | 360.2 deg | 71 | 35.5 s | 59.78 s | 494 |
| normal start with the stepped turn (ESTIMATE, not run) | about 114 deg | about 22 to 23 | about 11 s | about 18.5 s | about 160 |

Arithmetic: the lost start made 71 stops for 360 degrees (one per 5 degree step, 0.5 s each, `look_dwell_s`) and about 7 renders per stop (494 / 71). A normal start that turns 114 degrees makes 114 / 5 = about 23 steps, so about 22 stops: 22 x 0.5 = 11 s added to the 7.5 s, and about 22 x 7 = 154 renders. The lost demo took 2 min 31 s of wall-clock for 59.8 s of sim time; the extra renders of a normal start would add roughly 40 to 60 s of wall-clock. The turn length depends on how soon the filter is confident, so a normal start that needs 180 degrees would cost about 18 s extra. This is a prediction from one start; a real number needs a run (not done: read-only task).

## Decision for David
Whether a normal start should pay about 11 s (one start measured: 7.5 s to about 18.5 s) to get the arm sweep check, or keep the arms-at-home circle checks only (1 and 2) as today; and, if a cheaper check is wanted, a decision on a larger step with a different view layout (new numbers).
