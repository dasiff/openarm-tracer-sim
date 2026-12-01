# Overlay (grid stance search): inventory, creep-in answer, baseline; deletion and retargeting NOT built

Date 2026-12-01. Scope: the first part of the overlay brief (inventory, creep-in question) and the baseline of the three named tests. The deletion and the retargeting were NOT built in this step (reason below). No code changed. Nothing pushed.

## Part 1: inventory (verified call sites)

The sampler path is `apply_stance_selection` (src/stance_select.py, the pipeline's only stance choice, M299). The overlay path is `select_bench_stance` and what only it calls.

Overlay-only (called only from the overlay path or from the overlay's own helpers):

| Item | Where | Evidence |
|---|---|---|
| select_bench_stance | src/stance_select.py:437 | the overlay entry point; called by stance_select_test, transit_clearance_test, place_theta_logic_test, place_theta_report, layout_sweep, nudge_ladder, checker_start_compare, place_over_angle_measure |
| _two_pass, _log_two_pass_failure | src/stance_select.py:359, 404 | called only from select_bench_stance |
| _grasp_z | src/stance_select.py:353 | called only from _two_pass |
| _overlay, _best_stance, _plan_for_runs | src/stance_select.py:656, 663, 671 | called only from select_bench_stance |
| _extra_held | src/stance_select.py:95 (StanceContext.extra_held) | called only from select_bench_stance (line ~532) |
| carry_blocked_mask | src/stance_select.py:314 | called from select_bench_stance (line ~541) |
| bs.overlay | src/bench_stance.py:669 (the grid search itself) | called from src/stance_select.py (overlay path, lines ~546 and ~658) and from 9 experiment scripts and experiments/bench_stance_test.py |
| config entries used only by the overlay | src/task_config.py BENCH_STANCE_CFG (full_check_fallbacks, the two-pass and overlay grid keys) | to be listed key by key before deletion |

Shared (used by the sampler path, must stay):

| Item | Where | Evidence |
|---|---|---|
| apply_stance_selection | src/stance_select.py:754 | the sampler entry point (called by make_pipeline_task) |
| _sampler_objects | src/stance_select.py:712 | called at src/stance_select.py:882 (inside apply_stance_selection) |
| _nav_before | src/stance_select.py:646 | called at lines 915, 917 (inside apply_stance_selection) and in the overlay |
| make_context, StanceContext, step_target, _manip_steps, points_at_heading, _footprint, _body | src/stance_select.py | used by apply_stance_selection (make_context builds the region and creep mask) |
| make_extra_blocked, creep_blocked | src/bench_stance.py:426, 395 | built by make_context; the creep mask is consumed only by bs.overlay (see Part 2) |
| edge sampler: pieces_for, draw_stances, select_edge_stance, iter_verified_stances | src/edge_sampling.py | the sampler's own candidate generation |

Not verified line by line (to check before any deletion): carry_blocked (src/stance_select.py:271) and run_transit_blocked (302): they are used by experiments/transit_clearance_test.py and by carry_blocked_mask; whether the sampler path reaches them was not established.

## Part 2: does the sampler protect the creep-in path?

Answer: no. Nothing in the sampler checks the straight creep-in path into the stance.

- Candidates come from the edge sampler (src/edge_sampling.py `pieces_for`, `draw_stances`): they are drawn from usable edge pieces and the reach region. They are not filtered by the creep-in path. (src/usable_edges.py treats a furniture edge's strip as usable; that is a different test.)
- The sampler's three callables (apply_stance_selection in src/stance_select.py): `gate` is the body-clearance check (FullCheck.clear.body_distance), `check` is the full check (src/full_check.py), `verify` is the trajectory dry run. None reads a creep-in path (grep for approach_back, creep, staging_approach in src/full_check.py and src/trajectory_dryrun.py: no matches).
- The creep mask is built as make_extra_blocked(... creep_back_m=staging_approach_back_m) in make_context (src/stance_select.py:86) and by creep_blocked (src/bench_stance.py:395). Its only consumer is bs.overlay through the context's `extra` argument. src/edge_sampling.py and src/stance_sampling.py do not reference `extra`, `extra_blocked` or the creep mask.

So the creep-in path is protected only in the overlay, which the sampler does not use. Per the brief (Part 3d, second branch): remove the old creep-in check; write no sampler code; David decides how the path in is protected.

## Baseline (current main, before any change)

| Test | Result | Failing check(s) |
|---|---|---|
| stance_select_test | 10 of 12 (exit 1) | "with the obstacle the algorithm picks a higher pedestal than without" (None against 0.14); "the creep-in sweep: each selection returns a stance" (stances without the sweep True, with it False) |
| transit_clearance_test | 26 of 27 (exit 1) | "the chosen spot's own carry is clear and it is one of the ranked spots of the baseline" |
| stance_select_moved_test | 9 of 9 (exit 0) | none |

These match the known failures of the previous suite (stance_select_test and transit_clearance_test in the overlay-deletion group).

## Not built in this step

- Part 3a, deletion: not built. bs.overlay (the grid search) has about nine experiment callers and experiments/bench_stance_test.py, and select_bench_stance has eight callers in tests and experiments. Deleting them means retiring those scripts and tests (CLAUDE.md retire rule: a tag, docs/retired_scripts.md). Retiring scripts is a decision for David, and the brief says to list such cases rather than improvise. The config keys used only by the overlay are not yet listed key by key.
- Part 3b (transit_clearance_test retarget), 3c (stance_select_test obstacle check retarget), 3d (remove the creep-in check, since Part 2 says the sampler does not protect the path): not built in this step. They are concrete edits but each needs the test's fixture rewritten against the sampler (apply_stance_selection), which was not done.
- Part 4: the full suite was started on this commit (see the progress note); its result will be reported when it finishes.

## Decision for David

1. Retire the overlay's callers (about nine experiment scripts and experiments/bench_stance_test.py, and the overlay-only tests) or keep bs.overlay for the experiments. Options: delete the overlay now with the experiments retired (tag and docs/retired_scripts.md); or keep bs.overlay as a tool for the experiments and only remove the stance-selection call path.
2. Creep-in path: nothing protects it in the sampler. Options: add a path-in check to the sampler (new code, decision for David); or leave it unprotected and remove the creep-in check from stance_select_test (as Part 3d says).
