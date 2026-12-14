# F1: why nav_pipeline_follow_test fails with the heading planner (5 of 14) and passes with 2-D (14 of 14), 2026-12-13

Branch f1-heading-follow (worktree ot-f1, from nav-heading-planner 8bd3335). Read-only: no change to src/ or config. New script: experiments/heading_follow_failures_run.py (wraps nav_pipeline_follow_test.py; sets only NAV_CFG["planner"] for the process; the test file is unchanged).

## Runs

| run | planner | result | log | episode and recording |
|---|---|---|---|---|
| 1 | heading (default) | exit 1, 5 of 14. PLAN_FAILED at t = 66.0 s, segment 1/3 (CREEP_IN): "after the creep correction the base is still 11.1 mm / 0.18 deg off" | data/logs/f1/heading_follow_20261213_230119.log | data/logs/f1/keep_heading_20261213_230119/ |
| 2 | 2d | exit 0, 14 of 14. SUCCESS | data/logs/f1/2d_follow_20261213_231206.log | data/logs/f1/keep_2d_20261213_231206/ |

Both at CAP_GB=6, run_capped, one at a time (run 2 waited about 23 min for admission behind other workers' jobs). Same stance (x 1.0314, y 1.1156, -123 deg), same seed, same test file. Run 1 matches the earlier result in docs/reports/20261213_0620_heading_planner.md.

## Where it goes wrong

The failure is one check, CREEP_IN. The other 8 failing checks come after it: the plan stops at segment 1, so the pick and place never run. Those checks are the episode outcome, the plan finished, the pick close and place open events, the beaker on the hotplate (200 mm from the centre), the status text (5 phase texts), grounding at dispatch, the VLA instruction, the grounding log, and the world model's beaker entry. The 5 checks that pass in run 1 are the arm home, the gripper open, the tagged plan, the arm-to-arm clearance and the bit-identical replay.

The CREEP_IN rule (src/staging_source.py, `_creep_controller`, SETTLE stage): at rest, the total pose error to the staging pose must be below drive_pos_tol = 10 mm. The creep has no sideways correction (its docstring says so), and it fails in CHECK if the sideways error is above 10 mm.

### Numbers at the hand-over (DRIVE end, then CREEP_IN)

| | heading | 2d |
|---|---|---|
| route length (m) | 2.36 | 2.46 |
| smoothed (spline) | no, corner polyline, 3 repairs | no, corner polyline, 3 repairs |
| lead-in (m; 0.8 requested, shorter one used) | 0.5 | 0.5 |
| stop-and-turn corners (heading change over 20 deg, plus the start) | 3 + start | 11 + start |
| cross-track peak during DRIVE (track_tol 50 mm) | 44.8 mm (replans 0) | 31.3 mm (replans 0) |
| cross-track at the last in-place turn (1.41, 1.70) | about 22 to 23 mm | about 11 to 12 mm |
| DRIVE arrival: total error / yaw | 8.7 mm / 0.19 deg | 6.4 mm / 0.19 deg |
| DRIVE arrival: sideways (lateral) error | 7.8 mm | 5.2 mm |
| CREEP_IN end: total / along / sideways | 11.1 / 3.8 / 10.4 mm (fail) | 8.7 / 3.8 / 7.9 mm (pass) |
| sideways growth during the creep | +2.6 mm | +2.7 mm |
| DRIVE / CREEP_IN duration (s) | 39.3 / 11.0 | 65.6 / 11.3 |

Route turns (degrees, from to):
- heading: start 90 to -149 (turn in place at the spawn, 0.7, 3.4); (1.275, 2.26) -71.6 to -90 (18 deg, under the 20 deg stop limit, so no stop); (1.28, 2.02) -84.0 to -63.4 (20.6 deg, a stop-and-turn corner); (1.41, 1.70) -78.6 to -123 (45 deg, a stop-and-turn corner, the last one, 0.5 m before the goal).
- 2d: start turn, then 11 corners between (0.77, 3.33) and (1.41, 1.70), most of them 20 to 45 deg, all stop-and-turn. This route is more corner-heavy, but it leaves the robot closer to the line at the last turn.

### Per-check cause and fault

Every failing check comes from the CREEP_IN failure above. The fault line is the follower's handling of the route plus the hand-over tolerance. The planner's route shape sets the trigger.

1. CREEP_IN (the failing segment): sideways error 7.8 mm at hand-over + 2.6 mm creep drift = 10.4 mm, over the 10 mm sideways and total limits. Cause: the follower's final stretch did not converge the lateral error before the hand-over, and the DRIVE arrival accepts 8.7 mm (under drive_pos_tol 10 mm), which leaves 1.3 mm for the creep. Fault: follower (and the 10 mm hand-over tolerance, a David decision). The planner contributes the last-turn offset of 23 mm.
2. Episode outcome, plan finished, pick/place events, beaker on hotplate, status text, grounding, VLA instruction, grounding log, world model beaker: all follow from check 1. Not separate faults.

Where the heading follower drifts (run 1 trace, every 0.5 s; the per-tick trace is not logged, so the sequence between samples is inferred):
- Corner (1.28, 2.02), 20.6 deg, stop-and-turn: the brake brought the base to 0.026 m/s, but the rest test needs under 0.02 m/s within 2 cm of the corner. It went through without stopping and cut the corner. Lateral peak 43 mm at t = 33 s. Fault: follower (the stop test is too strict for a slow-braked corner).
- After that corner, the base is at 0.04 to 0.09 m/s. The yaw command is speed times curvature, so the heading correction is slow, and the lateral error grows from 3 mm to 25 mm over about 3 s (t 35 to 38 s). Fault: follower (speed-scaled pure pursuit at creep speed), with the corner placed by the planner.
- Stop at the last corner (1.41, 1.70), 45 deg, then 0.5 m lead-in: lateral error about 22 mm on arrival, decaying to 8 mm over about 15 s at 0.02 m/s (the approach speed floor). The base reaches the end with 8 mm and the final controller accepts it. Fault: follower (no convergence target before hand-over).
- Curvature limit: not the cause. The corner polyline has zero curvature in the route; the follower's peak curvature was 3.76 1/m (run 1) and 5.89 1/m (run 2), and the yaw-rate clamp (max_ang 0.4 rad/s) only binds in the in-place turns.
- Deviation limit (track_tol 50 mm): not reached in either run (44.8 mm and 31.3 mm), so no BRAKE and no replan happened. Replan: none in either run. Lead-in: both 0.5 m, the same, not the difference.

Planner or follower? Both routes are corner polylines (the spline check failed on both), so the planner's route is not a smooth path in either run. The planner's route in run 1 is shorter in turns (3 stop corners against 11) but places a 20.6 deg corner at a point the follower cannot stop at, and it puts the last turn 0.5 m before the goal with 23 mm of offset already. The 2d route passes for the reason of a smaller entering offset at the last turn (11 mm, from a different set of corners), not a better route shape: it also drifted to 31 mm mid-route. So the failure is the follower's (corner stop, speed-scaled correction, hand-over margin), and the heading planner's corner placement makes it show up here.

## Fix options (none chosen)

1. Follower, corners: start the in-place turn when the brake reaches a low speed (not only under 0.02 m/s within 2 cm), so the base stops at a 20 deg corner.
2. Follower, convergence: hold DRIVE until the lateral error is under a set value (e.g. 3 mm) before the hand-over, or keep a higher speed floor on the last 0.5 m.
3. Hand-over tolerance: aim the DRIVE arrival tighter than 10 mm (the creep takes 2.6 mm, so the margin is only 1.3 mm at 8.7 mm). A value is David's.
4. Creep: add a sideways correction (a design change; the creep is written to have none, because a differential base would have to turn about 90 degrees with the arm out). Not built.
5. Planner: sweep turn_cost_m_per_rad (NAV-22) or forbid corners within the last metre; the planner is not wrong by itself, it sets the corner spots.
6. Logging only: put the lateral error per tick in the CREEP_IN record (the record keeps along and clearance only), to confirm the 2.6 mm creep drift.
7. Until one of these is decided: keep planner "2d" as the default (NAV-20), as the earlier report recommends.

## Needs a decision

- Planner default (NAV-20): keep "2d" until the heading route is fixed (option 7). Not changed here.
- Hand-over tolerance (option 3): David's value.
- Creep sideways correction (option 4): an architecture choice; not proposed as built.
- Turn cost (NAV-22, option 5): the sweep is still undone.

## Not run and why

- The localizer follow test with the 2-D planner: not asked for.
- A per-tick trace of the creep and corner stops: needs a src change (option 6), which is read-only here.
- The turn-cost sweep: not asked for in this item.
