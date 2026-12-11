# Stance commit rule: measurements for criteria 2 and 3 (Job 3)

Date: 2026-12-11 19:55 UTC. Branch commit-rule-measure (worktree ../openarm-tracer-sim-commit-rule); script `experiments/commit_rule_measure.py`
(2984e28, timing fix 1b76ab8). Measurement only: no number is chosen here. It may use the true object positions of each layout.

David's rule: the robot locks in its stance at whichever comes first: (1) beaker and hotplate known within 2 cm; (2) the number of distinct good
stances still reachable without a big maneuver drops to a minimum; (3) a last-call distance that leaves time for the exact checks. This measures (2) and (3).

## Summary

- **Criterion 2 is reached almost at once.** On the normal approach (the scripted drive), the number of distinct good stances still reachable without a
  big maneuver is small from the first point measured. At 2.5 m from the stance it is a median of 1.5 (10th percentile 1); from 2.0 m to 1.0 m the
  median is 1 and the 10th percentile 0; from 0.75 m in it is 0 (the robot is on its final leg). In 16 of 29 layouts only one option is open at
  the farthest point that exists. So in practice criterion 2 says "commit at the start of the approach".
- **Criterion 3 (last call) by the formula in the brief is longer than the whole approach.** The exact checks (full check plus dry run) take a median
  of 42.6 s and at most 47.4 s over the 7 stances that ran both (3 stances failed the full check in about 4 s). At the cruise speed 0.3 m/s,
  last call = v x t + stopping distance = 13.1 m (median), 14.5 m (max), 19.6 m and 21.8 m with the x1.5 margin. (The script's summary.json
  gives a 40.4 s median because it includes the three fast full-check failures; the numbers here exclude them.) The approach paths are 2.4 to
  2.8 m long. So the checks cannot run during the drive at cruise speed: they must finish before the robot leaves the spawn, or the robot must slow
  or stop while they run.
- **The route planner reaches 6 of 29 approach spots.** 23 fail with "can't line up" (the approach spots are close to the bench). The 6 routes are
  2.2 to 2.5 m long, with final in-place turns under 1 degree.
- **Three of the ten timed chosen stances fail the full check** on the eagle view: the arm hides 56 to 62 % of the beaker (layouts 000, 002, 022).
  Two more pass the full check but fail the dry run (008, 026). The chosen stances come from the stance optimizer's search (data of Dec 10), whose
  score does not include the eagle-view occlusion rule the full check now applies with the neck.

## 1. Definitions used (from the brief; CONFIG in the script)

- Good stance: passes the score's hard rules and its total is within 10 % of the best (optimizer best or grid best); the optimizer's chosen
  stance always counts.
- Distinct: greedy clusters, best first; main 5 cm and 10 degrees; also 3 cm / 5 degrees ("tight") and 10 cm / 15 degrees ("loose").
- Normal approach: spawn (0.70, 3.40, +90 degrees), turn in place, straight leg to the approach spot (0.2063 m back from the stance along its
  heading), final in-place turn, straight creep in. Distance is measured along this path from the stance backwards.
- Reachable without a big maneuver: a forward-only Dubins path (minimum radius R) to the alternative's approach spot with a final in-place
  correction of at most THETA, a total heading change of at most 90 degrees, 5 cm clearance to every obstacle except the bench top, and never closer
  to the bench front line than the approach spot. Main R = 0.9 m, THETA = 45 degrees; sensitivity R 0.5 and 1.5 m, THETA 15 and 30 degrees.

## 2. Distinct good stances reachable, by distance from the stance (29 layouts)

Median / 10th percentile / worst. At 3.0 m no layout has a point (all paths are shorter); at 2.5 m, 24 layouts.

| variant | 2.5 m | 2.0 m | 1.5 m | 1.25 m | 1.0 m | 0.75 m | 0.5 m |
|---|---|---|---|---|---|---|---|
| main (R 0.9, THETA 45, 5 cm / 10 deg) | 1.5 / 1 / 1 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| main, tight clusters (3 cm / 5 deg) | 2.5 / 1 / 1 | 2 / 0 / 0 | 2 / 0 / 0 | 2 / 0 / 0 | 2 / 0 / 0 | 0 | 0 |
| main, loose clusters (10 cm / 15 deg) | 1 / 1 / 1 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0 | 0 |
| R 0.5 m | 2 / 1 / 1 | 1 / 1 / 1 | 1 / 1 / 0 | 1 / 0.8 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0 |
| R 1.5 m | 1.5 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0 | 0 | 0 |
| THETA 15 deg | 1 / 0 / 0 | 1 / 0 / 0 | 0 | 0 | 0 | 0 | 0 |
| THETA 30 deg | 1.5 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 1 / 0 / 0 | 0 | 0 | 0 |

A count of 0 means that, by this definition, not even the chosen stance's own approach spot can be reached by a forward Dubins path from that
point (inside about 0.75 m the robot is already on, or past, the straight leg's end). Chart: `docs/reports/figures/20261211_commit_rule_open_options.png`
(data `data/commit_rule/open_options_vs_distance.png`).

Per layout, the first distance (far to near) with at most 1 option: 2.5 m in 16 layouts (count 1 at the farthest point), 2.0 to 0.75 m in the rest.
Good stances per layout: 2 to 6 (median 3).

## 3. Last call (criterion 3)

| | value |
|---|---|
| cruise speed (STAGING_CFG drive_max_lin_vel) | 0.3 m/s |
| linear deceleration (STAGING_CFG drive_lin_decel) | 0.15 m/s2; stopping distance 0.30 m |
| exact checks, full check + dry run (7 stances that passed the full check) | median 42.6 s, max 47.4 s; full check 28 to 34 s, dry run 5.6 to 14.6 s |
| last call = v x t + stop | median 13.1 m, max 14.5 m |
| x 1.5 | median 19.6 m, max 21.8 m |
| approach path length | 2.4 to 2.8 m |

The formula's distance is about five times the path. Note (from the coder at build time): this was expected from the numbers in the brief. The
result means the checks are slower than the drive, not that the formula is wrong; the options (run the checks before leaving the spawn; slow down
or stop near the last call; faster checks) are David's.

## 4. Route planner on the 29 approach spots

6 found (layouts 000, 004, 006, 008, 010, 030; 2.22 to 2.53 m; final in-place turns -0.5 to 0.0 degrees); 23 "can't line up". This matches the
earlier fact that most approach spots are within 0.30 m of the bench. The normal approach in the pipeline is the scripted drive (follow off),
which is what section 2 measures.

## 5. Timing sample (10 chosen stances, one process each)

| layout | full check | s | dry run | s |
|---|---|---|---|---|
| 000 | FAIL (arm hides 60.4 % of the beaker) | 3.3 | not run | |
| 002 | FAIL (62.2 %) | 4.1 | not run | |
| 004 | pass | 31.2 | pass | 14.6 |
| 006 | pass | 34.3 | pass | 13.1 |
| 008 | pass | 31.8 | FAIL | 6.6 |
| 010 | pass | 28.2 | pass | 14.3 |
| 022 | FAIL (55.9 %) | 3.8 | not run | |
| 024 | pass | 30.0 | pass | 13.3 |
| 026 | pass | 32.6 | FAIL | 5.6 |
| 028 | pass | 29.5 | pass | 13.0 |

Peak memory 2.5 to 3.9 GB per stance (4 GB cap). The first timing run (all stances in one process) was killed by the OOM killer at the 4 GB cap
after 3 stances (memory grew about 1.3 GB per stance even with the scratch cache cleared) and raised KeyError on stances that failed the full check;
both fixed in 1b76ab8.

## Needs a decision (David)

1. Criterion 2 as measured binds at the start of the approach in most layouts (count 1 at the farthest point in 16 of 29). Is that the intended
   behaviour, or should "reachable" allow a bigger maneuver (a stop and turn) so criterion 2 means something along the path?
2. Criterion 3: the exact checks (43 s median) take longer than the whole drive. Options: run them before leaving the spawn; slow down or stop
   at the last call; make the checks faster (the full check is 28 to 34 s of the 43).
3. Three of ten optimizer-chosen stances fail the full check on eagle-view occlusion: the optimizer's score does not see the occlusion rule.

## Files

- Script: experiments/commit_rule_measure.py. Outputs (git-ignored): data/commit_rule/geometry.json, measure.jsonl, planner.json, timing.json,
  timing_partial.jsonl, summary.json, open_options_vs_distance.png.
- Logs: data/logs/commit_rule/{geometry,measure,planner,timing_0..9,timing_collect,report}.log.
