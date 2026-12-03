# Stance search: read-only questions before the speedup build (4d5f)

Date 2026-12-03. Read-only: records and code only. No simulation. Nothing changed in src/, experiments/ or config. Nothing pushed. Builds on report 20261203_1430 (timing breakdown, commit 88f997a).

Runs used: PLAN4 seed 811929025 (timing run 13:45: draws from data/logs/sampler_records/sampler_timing_run_811929025_20261203_134539_382810.json, timing data scratch/4d5f/timing/timing2_plan4_seed811929025_20261203_134541.json) and default-layout seed 3007079506 (data/logs/sampler_records/sampler_timing_run_3007079506_20261203_142250_335325.json, timing scratch/4d5f/timing/timing2_default_clock_20261203_142251.json). The 01:23 PLAN4 record has the same seed and the same first candidates but a different sample; the 13:45 run is used so draws and timings match. Scratch scripts: scratch/4d5f/q/ (q1_q2.py, match.py, pedfit.py).

## Q1. Real run time (stop at the first candidate that passes everything)

Production builds the 50-candidate list (weighted draw, body gate) before any full check, then checks in score order and stops at the first pass (src/edge_sampling.py iter_verified_stances; src/stance_select.py apply_stance_selection takes the first yield).

| | PLAN4 811929025 | Default 3007079506 |
|---|---|---|
| First candidate that passes both the full check and the trial | check position 1 (draw 1, score 3.439) | check position 1 (draw 1, score 3.482) |
| Gate (path-in + body, all 54 gated candidates) | 10.4 s | 9.4 s |
| Draw and record overhead (timing "other") | 9.7 s | 8.8 s |
| Full check of candidate 1 (no re-runs, it passed) | 41.6 s | 45.9 s |
| Trial of candidate 1 | 20.4 s | 20.6 s |
| **Real search, stopping at the first pass, re-runs on** | **≈ 82 s** | **≈ 85 s** |
| Same, re-runs off | ≈ 82 s (no failure before the first pass, so no re-runs) | ≈ 85 s |
| Full search (all 50, for comparison), re-runs on / off | 1968 s / 924 s | 2229 s / 1154 s |

Both runs pass at the first candidate, so the re-run question does not arise for this seed. Expected cost in general (estimate, not measured): with a pass rate of about 40 % in the top score band, the expected number of failures before the first pass is about 1.5, each costing a full check (about 30 s) plus its re-runs (about 27 to 29 s), so roughly 80 s more than the case here.

The Dec 1 default run (829 s stance search, report 20261201_0150) could not be matched to a record. The Dec 1 stance-search folders have no sampler record for it and do not say which run they belong to. Not established.

## Q2. Draw order and pass rate against score

The check order is already best-score-first within the 50: the draws are a score-squared weighted sample without replacement, then sorted by score (edge_sampling.py iter_verified_stances, the sort before the check loop). Both runs confirm the check order is score-descending (True for both). So "best-score-first" is what production does; the open alternative is the un-sorted weighted-draw order (not stored in the records).

Pass rate (full check and trial, 100 candidates, both runs pooled):

| Score band | n | Full-check pass | Trial pass |
|---|---|---|---|
| 1.0 to 2.0 | 18 | 1 (6 %) | 0 (0 %) |
| 2.0 to 2.5 | 25 | 2 (8 %) | 2 (8 %) |
| 2.5 to 3.0 | 27 | 8 (30 %) | 7 (26 %) |
| 3.0 to 4.0 | 30 | 14 (47 %) | 13 (43 %) |

Mean score: passes 2.99, fails 2.45; point-biserial r = 0.40. Pass rate rises with score.

Candidates needed to reach the first pass:
- Score-sorted order (production): 1 in both runs.
- Random order of the same 50 (expected first-pass position (N+1)/(P+1)): 4.6 for PLAN4 (10 trial passes), 3.9 for default (12 trial passes).

Ordering by score is already in place. It is not a speedup lever beyond that, because the first candidate passes in both runs. The sample is two runs, so this is weak evidence.

## Q3. Place window

Code: src/full_check.py FullCheck._place_window (line ~578), choose_place_window (line ~163), and the group block in FullCheck.check (line ~837). Config: FULLCHECK_CFG place_turn_step_deg = 5 and place_turn_min_window_deg = 10 (src/task_config.py ~561).

- **Angles:** 72 hand turns, 0 to 355 degrees, step 5 (counter-clockwise seen from above).
- **Per turn:** for each stance in turn (the nominal stance, then 8 error stances: x ±1 cm, y ±1 cm, heading ±1 degree, pedestal ±2 cm), _solve_stance is run on the place points with theta = the turn. The turn fails at the first stance that fails (early stop within the turn).
- **IK per place stop:** _solve_pose_point. Phase "warm": one start, the previous stop of the same path, or the zombie pose for the first stop of a path. Phase "random": 24 uniform starts (ik_seeds), but only as a logged diagnostic: a failed random phase returns no solution, so for skill and place stops random restarts never rescue a point. Their cost is paid anyway (see Q4).
- **Chaining between turns:** warm = the nominal solution of the last passing turn (warm = nominal_sol). Error stances use the nominal solution of the same turn as warm. So turns are order-dependent and must be evaluated in order.
- **Window:** a run of consecutive passing turns (circular). Widest run wins; the chosen turn is the middle one (choose_place_angle in src/approach_angle.py). The window must be at least 10 degrees wide (3 turns with a 5 degree step; the width is (turns - 1) * step).
- **Time:** 26 s per candidate that reaches it (mean; PLAN4 25.9, default 26.0). Per turn is not measured: the number of turns evaluated per candidate is not logged, so the per-turn time cannot be separated. Upper bound if all 72 turns were evaluated: 0.36 s per turn on average.
- **Records:** only the chosen window is saved (approach_angles_passing, kind "place"). The per-turn pass list (passing_deg) and failed_stop are computed in _place_window but not logged. For failures, the reason gives the two most common failing (stance, stop) pairs with a turn count.

Does the reach model predict place success? The A9 score is computed per candidate (src/edge_sampling.py a9_score takes xs, ys, qs, heads and has no turn argument), so it cannot predict which turn passes. The hand turn changes the hand's orientation, not the target's position, which is what the model reads. Across candidates the score does predict the window outcome:

| Score band | Candidates reaching the place window | Place window found |
|---|---|---|
| 1.0 to 2.0 | 7 | 1 (14 %) |
| 2.0 to 2.5 | 9 | 3 (33 %) |
| 2.5 to 3.0 | 12 | 9 (75 %) |
| 3.0 to 4.0 | 22 | 20 (91 %) |

This is at the candidate level, pooled over both runs (50 candidates reach the window, 33 find one; 16 of the 17 failures give the same reason: no hand turn reaches every place stop within tolerance and passes the collision tests).

Chosen turns (middle of the chosen window), 33 candidates with a window:
- 30-degree bins: 300 to 330 (that is -60 to -30 degrees): 30 of 33; 0 to 30: 3; the rest in the list.
- Windows span roughly -75 to +30 degrees; widths 10 to 65 degrees (median about 45).

Pass rate by angle: not computable from the records. Turns outside the chosen window have no saved status, so a per-angle table would only show the turns inside windows (a lower bound on passing turns). That table is in the report as coverage, not pass rate: most window turns fall in the -60 to -10 degree range.

## Q4. Grasp-path IK restarts

Code: FullCheck._solve_stance (line ~500). For each pick point and each approach bin tried (bins ordered by reach map, then by distance from the approach direction): warm phase (starts: the nominal stance's solution, and the previous point's solution if on the same path), then random phase with ik_seeds = 24 starts, drawn from the check's own generator. The random phase runs only if the warm phase fails. A bin is abandoned at the first failing stance (or point). Max 12 bins.

Counts from the timing run (first pass only, re-runs excluded):

| | PLAN4 | Default |
|---|---|---|
| Warm (first-attempt) batches | 12 974 | 16 588 |
| Random-restart batches | 2 151 | 2 665 |
| First attempt fails, share of warm batches | 16.6 % | 16.1 % |
| First attempt succeeds (share) | 83 % | 84 % |
| Time, warm batches | 280.2 s | 351.3 s |
| Time, random batches | 263.5 s (48.5 % of IK batch time) | 338.9 s (49.1 %) |
| Time per warm batch / per random batch | 0.0216 s / 0.1225 s | 0.0212 s / 0.1271 s |
| Admissibility (collision) calls, time | 11 877, 139.8 s (0.0118 s each) | 15 186, 184.5 s (0.0122 s each) |

Interpretation: about 83 % of first attempts succeed. The random batches cost about half of IK batch time because each one is 24 starts. The split between grasp points (where random restarts can succeed) and skill and place stops (where they cannot) is not in the timers; the place window is a large share of the random batches, so the diagnostic random restarts are likely a large part of the 264 to 339 s. That split is the first thing to measure.

## Q5. Chained screen

Proposed screen: solve each path point in order, seeded from the previous solution, starting from the home pose; reject on a joint change over ik_flip_rad, a joint inside the 10-degree margin, or a collision at sampled poses between points.

Cost estimate per candidate (from the timing JSONs): about 11 points (the pick path has 8 points, the place about 3). One warm solve per point (0.021 s) plus one admissibility call (0.012 s) = about 0.35 s. With five sampled poses between each pair of points and one admissibility call per sample: about 1 s per candidate. Compare: full check 26 to 46 s, trial 17 to 21 s. The screen is cheap.

Would it catch the three trial stalls? No. Reasons:
1. The full check already solves the first point from the zombie (home) pose with the same warm start, and each stall candidate passed the full check. So the screen's solved points for the stall candidates would succeed.
2. A margin check on solved points cannot fire: the IK already keeps every joint 10 degrees inside its limits (MINK_CFG joint_margin_rad).
3. A margin check along the path (the tracker's own path) fires on passing candidates as well as on the stalls. Table, trial traces at every tick (dryrun_trajectories.json, per subtask), minimum joint margin:

| Candidate | Trial | Min joint margin (deg) | Subtask |
|---|---|---|---|
| PLAN4 draw 7 (key 52) | FAIL | 10.00 | pick OVER |
| PLAN4 draw 48 (key 25) | FAIL | 10.00 | pick IN |
| Default draw 21 (key 48) | FAIL | 10.00 | pick OVER |
| PLAN4 passers (10): 6 at 10.00 to 10.01 deg, 4 at 11 to 14 deg | PASS | 10.00 to 13.88 | |
| Default passers (12): 9 at 10.00 deg, 3 at 11 to 14 deg | PASS | 10.00 to 13.65 | |

So a margin check along the path would reject 6 of 10 PLAN4 passers and 9 of 12 default passers (15 of 22 trial passers) and would not single out the three stalls. The trace is the tracker's path, not the screen's linear interpolation between solved points, so these counts are indicative, not exact.

Joint change: the largest tick-to-tick step on any trace is 0.003 rad, so the trial paths never jump. Joint change between solved points cannot be assessed from the records (the saved solutions do not map to the draws reliably, see the limits below).

Collision at sampled poses: not evaluated (needs the collision checker; not done here).

What would catch the stalls: the trial's own tracking (or an IK solve of each waypoint that is required to reach it through the path). That is the cost the screen was meant to avoid.

## Q6. Dependencies between full-check sub-checks

Order and what each group reads (src/full_check.py FullCheck.check):

1. **Clearance** (home and placed-beaker heights): reads the stance and heights q, q+0.02, q-0.02. Independent. No random draws.
2. **Body** (stances, nominal then error stances): independent of the heights and IK. No random draws.
3. **IK, pick tasks** (per task, per approach bin in order, nominal then error stances):
   - Within a bin, each error stance is warm-started from the nominal stance's solution (`nominal` is passed as warm). So nominal must come first within the bin.
   - Within a path, each point is warm-started from the previous point and must pass the flip check against it (`_solve_stance`: prev is used only for points on the same path).
   - Path points are in order. Across paths the start is the zombie pose.
   - Random restarts draw from the check's generator.
4. **Place window** (place points over 72 turns): reads the stance list (nominal and error stances). Does not read the IK results, but chains warm starts across turns (the last passing turn's nominal solution), so turns must run in order 0 to 355, and within a turn the nominal stance is first. Random restarts draw from the generator.
5. **View and occlusion** (heights q, q+0.02, q-0.02): independent of IK and place. No random draws.

Order constraints for a cheapest-first reordering:
- Nominal before error stances in each IK bin and each place turn (warm start).
- Points in path order within each pick task and each place stop path.
- Place turns in order 0 to 355 (warm chain across passing turns).
- The IK group and the place group both draw from the check's generator: keep ik before place, or the random starts change and the answers can change. Each computed check gets its own generator seeded per check (M283), so reordering within one check does not affect other checks.
- Clearance, body, view and occlusion can move in front of IK and place without changing any answer, provided they draw no random numbers. The code read here shows random draws only in _solve_stance and _solve_pose_point (self.rng.uniform); the clearance, body, view and occlusion calls were not traced line by line for rendering or sampling, so confirm that before relying on it. Only the reported reason (first failing group) changes.

Savings from moving view and occlusion ahead of IK and place: candidates that fail there skip IK (about 4 s) and place (about 26 s). Records: PLAN4 3 candidates (1 view, 2 occlusion), default 5 (3 view, 2 occlusion): about 90 s and 150 s.

## Q7. Pedestal: best height against the drawn height

Not done. The reach score for a candidate depends on the sampler's task providers (objects built in src/stance_select.py _sampler_objects from the plan), including heading-dependent place providers. The records keep only each candidate's score at its drawn height. A fit from the fixed grasp points stored in the check records does not reproduce the recorded scores (off by about 2 at some draws), so the best-height table cannot be computed from records. Rebuilding the object list needs the plan setup (not a simulator run, but the planning and scene setup); this is the next step if the table is wanted.

Other answers that are already known: the height is drawn uniform on 0.05 to 0.25 m and is not moved after the draw (see report 20261203_1431_pedestal_height.md).

## Not done

- Q1: the Dec 1 default run (829 s) record could not be identified.
- Q3: per-turn pass rate by angle (the records keep only the chosen window); time per turn (not logged).
- Q4: the split of random-restart time between grasp points and skill or place stops.
- Q5: collision at sampled poses between points; joint change between solved points (the saved solutions do not map reliably to the draws: the full-check record keys do not match the draw order).
- Q7: the best-height table (needs the sampler objects rebuilt from the plan).
- No simulation was run.

## Files

- Commit of this report: see progress.md (committed with this report).
- Scratch (outside the repo): scratch/4d5f/q/q1_q2.py, match.py, pedfit.py, q1_rows.json, pedset.json.
