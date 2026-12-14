# Exact-check profile and catch rates (overnight item, Dec 13)

Status: COMPLETE for the 100-record sample and the 15 other full-check passers (all 17 passers of the 911 are covered). Two open issues found in this run are not fixed (see "Open issues"): the place group's start state does not match the saved check, and two passers fail the ik part alone although the whole check passed. Timings and fail counts are as measured. Branch exact-check-profile (worktree ot-exact-check), from main. Read-only on src/ and config: no change there, and no change to the script in this step.
Script: experiments/exact_check_profile.py. Data (git-ignored): data/exact_check/sample100.jsonl, data/exact_check/passers.jsonl, summaries data/exact_check/summary_sample100.txt and data/exact_check/summary_passers.txt. Logs: data/logs/exact_check/.

## Decided design (David's text, word for word)

three tiers: (a) the score, instant, search and re-scoring while driving; (b) a fast approximate check, leaning OPTIMISTIC, re-run when the world model reports an object's uncertainty shrank or its estimate moved by more than a threshold since the last check, at most 10 s apart, finishing well within 10 s; (c) the exact check once on arrival before the arms move; on failure a short move to the next-best nearby stance. No midpoint exact check.

## Method

- Source records: ~/runs/layouts30_shabbat/code/data/logs/stance_failures/checks.jsonl (the Shabbat 30-layout rerun, code 9ac34ab; report docs/reports/20261212_0040_layouts30_rerun.md). It holds 911 computed full checks, 17 of which passed.
- Parts of the exact check, each run alone from the same saved state and NOT stopped at the first failure: clearance, body, view, occlusion, ik, place (the six GROUPS of src/full_check.py) and dry_run (the trial run, src/trajectory_dryrun.dry_run_stance, run only on candidates whose full check passed, as the stance search does; it needs the full check's approach angles).
- Each part timed with time.perf_counter. Pass/fail and reason kept.
- Consistency: the generator state at each part's start is chained from the previous part (as a check that runs every part would have it), and compared with the state the original check saved at that group's start; each part's answer is compared with the recorded whole-check answer.
- Not in the profile: the stance-search gates before the full check (path-in check and the body gate in src/stance_select.py) and the search's own scoring.

### Sample draw (seed 20261213)

- The 911 computed checks of checks.jsonl (records with a result), in file order. numpy `default_rng(20261213).choice(911, size=100, replace=False)`, indices sorted, so the 100 records are run in record order. The id list is data/exact_check/sample_ids.txt; a fresh draw from the seed reproduces it exactly.
- The 17 passers: 2 are in the sample; the other 15 are run separately (data/exact_check/passers_ids.txt). No overlap, so the two runs together cover all 17.

### Bugs found on the way (fixed in the script, not in src/)

1. The replay did not set the layout's hotplate position (a model body position, not a saved joint). The replay of record 304898-...-22 gave the view answer hotplate_corner5 at -13.8 % instead of the recorded beaker_corner2 at 8.7 %. Fixed in restore_scene. After the fix the whole check and the view part run alone both reproduce the record exactly.
2. The stance search pins the sim-truth stand-in for the base pose; NAV-12 has no fallback, so the script pins it too.

### Timing estimate (before the sample)

Three random records (seed 20261213), run_capped CAP_GB=4: wall 65 s, 107 s and 81 s per candidate, average about 85 s. This estimate is superseded by the measured sample (next sections).

## Run

- Driver: tmux session ecp_run, data/exact_check/driver.sh. The sample ran in 4 chunks of 25 and the passers in 2 chunks, each under `CAP_GB=4 SIM_MAX_JOBS=2 run_capped.sh`. All six chunks exited 0 (between 06:21 and 07:32 UTC).
- Memory admission waited from 04:45 to about 06:00 UTC (other jobs held the 8 GB budget), as in the earlier partial report. Peak RSS is not written to these logs; the earlier measured 3.7 GB stands.

## Results: part table (each part run alone, from the same saved state)

"Fails alone" = a failure of that part where no other part that ran for the same candidate failed.

Sample (100 of 911 computed checks):

| part | ran | median s | max s | fails | fails alone |
|---|---|---|---|---|---|
| clearance | 100 | 0.11 | 0.29 | 14 | 0 |
| body | 100 | 0.34 | 1.16 | 9 | 1 |
| view | 100 | 0.01 | 0.03 | 72 | 10 |
| occlusion | 100 | 0.45 | 4.42 | 17 | 0 |
| ik | 100 | 1.38 | 39.75 | 77 | 5 |
| place | 100 | 26.09 | 49.20 | 42 | 4 |
| dry_run (trial run) | 2 | 22.81 | 22.94 | 0 | 0 |

Passers (the other 15 full-check passers):

| part | ran | median s | max s | fails | fails alone |
|---|---|---|---|---|---|
| clearance | 15 | 0.11 | 0.13 | 0 | 0 |
| body | 15 | 0.33 | 0.44 | 0 | 0 |
| view | 15 | 0.01 | 0.02 | 0 | 0 |
| occlusion | 15 | 0.52 | 4.48 | 0 | 0 |
| ik | 15 | 11.85 | 18.52 | 2 | 2 |
| place | 15 | 27.66 | 31.66 | 0 | 0 |
| dry_run (trial run) | 13 | 22.98 | 24.22 | 4 | 4 |

- Sample failing sets (part names that failed together, count): view,ik 32; view 10; view,ik,place 10; ik,place 7; view,occlusion,ik,place 7; ik 5; place 4; the other 20 combinations 1 to 3 each. Two records passed every part.
- Passers: 9 pass every part; 2 fail ik alone (open issue 2); 4 of the 13 that reached the trial run fail it.
- Per candidate, all parts run (wall): sample median 29.7 s, mean 32.0 s, max 78.6 s, total 53.4 min. Passers median 59.0 s, mean 56.6 s, max 71.2 s, total 14.1 min (the passers include the trial run).

## Trial run (dry_run)

- Sample: 2 ran (both sample passers); median 22.81 s, max 22.94 s; 0 fail.
- Passers: 13 ran (the other 2 failed ik, so no trial run); median 22.98 s, max 24.22 s. 4 fail, each alone, all with the same reason at the pick: "STALL, the hand has stopped for 2.0 s, N mm from its waypoint, outside the 5 mm stop bound" (N = 6.5, 7.2, 11.2 and 13.0 mm; records 304393-...-32, 304704-...-19, 305234-...-34, 305234-...-39).
- Over all 15 trial runs: 4 fail (27 %), median about 23 s each.

## Consistency with the saved check

- Failing records (98 in the sample): the first failing part, run alone, reproduces the recorded failed list and reason in 98 of 98.
- Passing records: sample 2 of 2 pass every part as recorded. Passers: 13 of 15 pass every part as recorded; the 2 that do not are open issue 2. The place part passed on all 15 passers, as recorded.
- Generator state at each part's start against the state the saved check recorded: sample 306 of 314 comparisons match; passers 75 of 90 match. Every mismatch is at the place group (8 in the sample, 15 in the passers, one per passer). Clearance, body, view, occlusion, ik and dry_run states all match.

## Cost of stopping at the first failure (for the decision below)

From the same runs, summing group times (group run alone, so these are upper bounds: the real check also stops inside a group at its first failing item):

- Sample, first-failure stop: sum of group times up to and including the first failing group, median 0.5 s, max 55.6 s. Most candidates fail at view (0.01 s).
- Sample, all six groups run: median 29.7 s, max 75.3 s.
- Passers, all six groups run (no trial run): median 39.6 s, max 48.1 s. The trial run adds about 23 s.

## Full-set cost (estimate, not run)

Mean wall 32.0 s per candidate in the sample. The full 911 would take about 8 h (911 x 32 s), not the 21 h estimated before. PROVISIONAL, from the sample; not run.

## Open issues (found in this run, not fixed; no change in src/)

1. Place group start state. For every passer and 8 sample records, the generator state at the start of the place group (run after the chained earlier groups) differs from the state the saved check recorded. The place part therefore draws its random starts differently from the whole check. The place answers still agree with the record on the passers (place passed on all 15), but exactness of the place part is not shown. Not traced.
2. Two passers fail the ik part alone although the whole check passed: 303488-20261211224415-1 (stance nominal, pick point 26, grasp) and 304704-20261211232803-15 (stance y-1, pick point 0, over). Their ik start state matches the record, so the cause is elsewhere. Not traced. Possible causes not checked: state that the per-check snapshot does not hold (the IK batch log or the world sync), or the early-stop path of the whole check. Until this is traced, the passers' ik numbers and the trial-run count (13, not 15) should be read with care.

## Not run / not measured

- The full 911 (estimate above).
- The stance-search gates (path-in, body gate) and the search's own scoring.
- The trial run on candidates that failed the full check (no approach angles exist for them, so it cannot run).
- The trial run is timed with trace off. Occlusion is timed with the method in OCCLUSION_RAY_CFG (ray), as the check runs it.
- Peak RSS for these runs (not written to the logs).

## The planner reaches 6 of 29 (commit-rule measure, Dec 11)

Not about the exact check. It is the navigation planner's route from the spawn to each layout's approach spot.

- Code: experiments/commit_rule_measure.py, stage_planner (on branch commit-rule-measure, worktree openarm-tracer-sim-commit-rule). For each layout's best stance S, the approach spot is A = S minus back_m along its heading. plan_route(grid, fine, spawn, A, NAV_CFG) is run and the route counts as found when r["ok"] is true. The count is printed by line 707: "routes found" (len(ok) of len(recs)).
- The 23 failures carry the reason "can't line up": src/nav_smooth.py line 270 (`return _empty("can't line up")`). It is returned when no lead-in is possible: the candidate lead-ins run from lead_in_m down to lead_in_min_m in 0.1 m steps, and each needs a clear straight segment (_straight_clear) into the approach spot; the turn-hit check adds a 0.0 candidate. If none is clear, the route cannot line up with the goal heading. Most approach spots lie within 0.30 m of the bench, so there is no straight run into them.
- Result: 6 found (layouts 000, 004, 006, 008, 010, 030), 23 "can't line up". Data: data/commit_rule/planner.json (n 29, n_ok 6).

## Needs a decision (David)

- Whether the full exact check should run every part (measured: median 29.7 s per candidate on the sample, 39.6 s on the passers, plus about 23 s for the trial run on passers) or stop at the first failure (measured: median 0.5 s on the sample's failing candidates; the real check does this). Options: (a) keep the stop at the first failure as the real check does; (b) run every part, as the profile does, for diagnostics only. Nothing chosen. Any change to the tiers is David's.
- Whether to trace open issues 1 and 2 before the passers' numbers are used for catch rates. Options: (a) trace now (needs a short targeted run, and possibly a script fix in experiments/exact_check_profile.py, no src change); (b) report the numbers as they stand, marked with these caveats. Nothing started.
