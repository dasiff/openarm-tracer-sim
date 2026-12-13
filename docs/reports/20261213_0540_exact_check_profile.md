# Exact-check profile and catch rates (overnight item, Dec 13)

Status: PARTIAL. The timing run is queued but blocked by the memory admission (see Not run). No part table yet. Branch exact-check-profile (worktree ot-exact-check), from main. Read-only on src/ and config: no change there.
Script: experiments/exact_check_profile.py. Data (git-ignored): data/exact_check/sample100.jsonl, data/exact_check/passers.jsonl. Logs: data/logs/exact_check/.

## Decided design (David's text, word for word)

three tiers: (a) the score, instant, search and re-scoring while driving; (b) a fast approximate check, leaning OPTIMISTIC, re-run when the world model reports an object's uncertainty shrank or its estimate moved by more than a threshold since the last check, at most 10 s apart, finishing well within 10 s; (c) the exact check once on arrival before the arms move; on failure a short move to the next-best nearby stance. No midpoint exact check.

## Method

- Source records: ~/runs/layouts30_shabbat/code/data/logs/stance_failures/checks.jsonl (the Shabbat 30-layout rerun, code 9ac34ab; report docs/reports/20261212_0040_layouts30_rerun.md). It holds 911 computed full checks, 17 of which passed.
- Parts of the exact check, each run alone from the same saved state and NOT stopped at the first failure: clearance, body, view, occlusion, ik, place (the six GROUPS of src/full_check.py) and dry_run (the trial run, src/trajectory_dryrun.dry_run_stance, run only on candidates whose full check passed, as the stance search does; it needs the full check's approach angles).
- Each part timed with time.perf_counter. Pass/fail and reason kept.
- Consistency: the generator state at each part's start is chained from the previous part (as a check that runs every part would have it), and compared with the state the original check saved at that group's start; each part's answer is compared with the recorded whole-check answer.
- Not in the profile: the stance-search gates before the full check (path-in check and the body gate in src/stance_select.py) and the search's own scoring.

### Bugs found on the way (fixed in the script, not in src/)

1. The replay did not set the layout's hotplate position (a model body position, not a saved joint). The replay of record 304898-...-22 gave the view answer hotplate_corner5 at -13.8 % instead of the recorded beaker_corner2 at 8.7 %. Fixed in restore_scene. After the fix the whole check and the view part run alone both reproduce the record exactly.
2. The stance search pins the sim-truth stand-in for the base pose; NAV-12 has no fallback, so the script pins it too.

### Timing estimate (before the sample)

Three random records (seed 20261213), run_capped CAP_GB=4: wall 65 s, 107 s and 81 s per candidate (all six parts plus the trial run where it applies), average about 85 s. The full 911 would take about 21 h, so a random sample was used (see below). The place part alone takes 50 to 76 s because it runs for every candidate, even when an earlier part fails (that is the point of running every part).

## "The planner reaches 6 of 29" (commit-rule measure, Dec 11)

Not about the exact check. It is the navigation planner's route from the spawn to each layout's approach spot.

- Code: experiments/commit_rule_measure.py, stage_planner (on branch commit-rule-measure, worktree openarm-tracer-sim-commit-rule). For each layout's best stance S, the approach spot is A = S minus back_m along its heading. plan_route(grid, fine, spawn, A, NAV_CFG) is run and the route counts as found when r["ok"] is true. The count is printed by line 707: "routes found" (len(ok) of len(recs)).
- The 23 failures carry the reason "can't line up": src/nav_smooth.py line 270 (`return _empty("can't line up")`). It is returned when no lead-in is possible: the candidate lead-ins run from lead_in_m down to lead_in_min_m in 0.1 m steps, and each needs a clear straight segment (_straight_clear) into the approach spot; the turn-hit check adds a 0.0 candidate. If none is clear, the route cannot line up with the goal heading. Most approach spots lie within 0.30 m of the bench, so there is no straight run into them.
- Result: 6 found (layouts 000, 004, 006, 008, 010, 030), 23 "can't line up". Data: data/commit_rule/planner.json (n 29, n_ok 6).

## Run status and what is not run

- Planned: 100 random records (numpy default_rng(20261213), without replacement, record order) plus the 15 other full-check passers (the trial run needs passers). The driver is in tmux session ecp_run (data/exact_check/driver.sh), output data/exact_check/sample100.jsonl and passers.jsonl, logs data/logs/exact_check/sample_*.log.
- Blocked: run_capped admission needs MemAvailable >= cap + 1 GB; with CAP_GB=4 (measured peak RSS 3.7 GB, so 4 is the lowest safe cap) the job waited from 04:45 to 06:00 UTC because two other 4 GB jobs held the VM's 8 GB budget. Not started, not killed. Nothing was run on a smaller cap.
- Not run: the full 911 (about 21 h at 85 s per candidate); the sample table (median, max, fails, fails alone) and the dry-run numbers. To fill this in when the driver has run: `python experiments/exact_check_profile.py --summary data/exact_check/sample100.jsonl` (and the passers file).
- Not measured: the stance-search gates (path-in, body gate); the trial run on candidates that failed the full check (no approach angles exist for them, so it cannot run); occlusion is timed with the method in OCCLUSION_RAY_CFG (ray), as the check runs it; the trial run is timed with trace off.
- Needs a decision (David): whether the full exact check should run every part (as here, about 85 s) or stop at the first failure (the real check does, about 30 s on a pass and a few seconds on a failure). Any change to the tiers is David's.
