# Stance optimizer with twins and calc rules (M532, M533, M535): 55 beaker_left layouts

Date: 2026-12-10, branch camera-head. Nothing merged or pushed.

## Summary

- The optimizer runs the cheap batched twins on every draw, the score (M532/M533 hard rules) on the survivors, and the real calc only on the final ranking (best plus fallbacks).
- Stances: the optimizer found a stance for 29 of 55 layouts. The exhaustive grid found one for 26. Both found one for 25. The optimizer is at least as good as the grid on 15 of those 25 and worse on 10.
- Missed-stance check (David's item 3) on the 26 layouts without an optimizer stance: 25 none found, 1 exists (layout_012). The optimizer had lost layout_012, which the grid also finds. A second check (grid rows passing the grid's own calc flag) finds a passing stance for layout_078, which the score-passing walk does not find (see below).
- Exact check on the 29 best stances: calc 29 of 29, pick 28 of 29 at rank 0, place 29 of 29 at rank 0. The one pick failure (layout_050) passes at rank 1. All 29 have a passing stance after fallbacks.
- Twins: no violation after tightening on 5,500 stances; the tightening is in-sample and a fresh-set check is still to run. Untightened, the body twin passed 67 real failures, home 28, placed 4. View and path twins agree on all 5,500.
- Timing: the search takes a median of 215 s per layout and the warm start a median of 3.9 s (max 4.6 s). Both are over the 2 s target. The body twin is 58 % of the twin time.
- Decision for David: M535 (tightening amounts; body surface points for speed). Not decided.

## 1. Score and optimizer

- Score: score_stance v2 with M532 calc hook and M533 place proxy P1 (2 cm, any approach bin).
- Search: CEM over (x, y, heading, pedestal), cloud 300, elite 10 %, max 25 rounds. Every draw goes through the twins (src/stance_twins.py LayoutTwin). Survivors are scored. The final ranking walks down the feasible set with the real calc until the best and 5 fallbacks pass (cap 400 calls).
- Stop reasons over 55 layouts: max_rounds 35, spread below stop limits 19, no draw inside region 1.
- Search totals: 10,711 s. Twins 7,799 s, score 1,578 s, real calc 51 s (130 calls, median 1 per layout, max 6; no cap hit), twin build 389 s.

## 2. Twin validation (M535)

Validation set: 5,500 stances (100 per layout across 55 layouts), sampled around each layout's region and with wider heading. Outputs: data/stance_optimizer/twin_validation.json, twin_samples.csv (every disagreement with its values).

| rule | agree | twin passes, real fails | twin fails, real passes |
|---|---|---|---|
| body | 5,053 / 5,500 | 67 | 380 |
| home | 5,419 / 5,500 | 28 | 53 |
| placed | 5,466 / 5,500 | 4 | 30 |
| view | 5,500 / 5,500 | 0 | 0 |
| path | 5,500 / 5,500 | 0 | 0 |

Tightening (added to the real thresholds; config STANCE_TWIN_CFG tighten_m):

| rule | tighten | effect |
|---|---|---|
| body | 0.0070 m | 67 violations to 0 (in-sample); over-strict 6.9 % to 7.9 % |
| home | 0.00516 m | 28 violations to 0; over-strict 1.0 % to 3.9 % |
| placed | 0.00684 m | 4 violations to 0; over-strict 0.5 % to 1.3 % |
| view | 0.0 | none needed |

- "Over-strict" means the twin fails a stance the real rule passes: the twins err on the safe side. The body twin is the least accurate: its body surface points are coarse (10 mm spacing) and the beaker is excluded from its world, as in PathClearance.
- The tightening was set on the same 5,500 stances that show it works, so it is not yet validated. A fresh set (--seed-offset 1) is still to run.

## 3. Missed-stance check (item 3)

Two routes, both with exact pick and place on the stances they pass calc:

**A. Score-passing walk** (experiments/missed_stance_check.py, data/stance_optimizer/missed.json). For each of the 26 layouts without an optimizer stance: score-passing grid rows in score order, real calc, exact on the first 5 that pass.

| result | layouts |
|---|---|
| exists | layout_012: stance (x -0.15, y 1.15, heading -86.57 deg, pedestal 0.00 m), score rank 10, passes calc, pick and place (3 candidates tested, the first passing one wins) |
| none found | 25 layouts (includes layout_078: 13 score-passing rows, all fail calc; layout_094: 147 rows, all fail calc; layout_096: 87; layout_098: 33; layout_100: 13) |

**B. Grid calc-pass walk** (experiments/missed_stance_grid_calc.py, data/stance_optimizer/missed_grid_calc.json; run earlier, on the grid rows with the grid's own calc_pass flag):

| layout | grid calc-pass rows | result |
|---|---|---|
| layout_014 | 1 | none: pick has no collision-free solution (point 2 grasp), place window 5 deg |
| layout_036 | 1 | none: calc clearance 19 mm vs 20 mm limit |
| layout_058 | 1 | none: calc clearance 19 mm vs 20 mm limit |
| layout_078 | 5 | exists: candidate 4 passes calc, pick and place (the other 4 fail calc or pick/place) |

- layout_078 passes route B but not route A. Its passing candidate is not among the 13 score-passing rows, so one of the score's hard rules rejects it. I did not check which rule.
- The two routes use different candidate sets, so "exists" in one and "none" in the other is a real gap between the score and the calc, not a bug in either walk.

## 4. Optimizer vs exhaustive grid (item 5)

Grid: every beaker_left grid row, twins, score, real calc walk for the best overall and the best sampler-spot row. Output: data/stance_optimizer/grid_best.json, compare.json.

| | count |
|---|---|
| optimizer found a stance | 29 |
| grid found a stance | 26 |
| both | 25 |
| optimizer at least as good as grid (both) | 15 |
| optimizer worse than grid (both) | 10 |
| optimizer only | 4 |
| grid only | 1 (layout_012) |
| neither | 25 |

- Largest gaps (optimizer total minus grid total, higher is worse): layout_004 +0.160, layout_030 +0.090, layout_000 +0.066, layout_088 +0.062.
- The grid finds a stance for layout_012 and the optimizer does not, and route A finds one too: the CEM missed a feasible region here.
- Grid timing: median 78 s per layout (twins 68 s; real calc under 1 s).

## 5. Exact check on the optimizer's best stances (item 5)

Output: data/stance_optimizer/exact.json (29 layouts with a stance).

- Calc (rank 0): 29 of 29 pass (the hard rule is the same function).
- Pick (rank 0): 28 of 29. layout_050 fails: at the stance 'y+1', point 2 (grasp) has no collision-free solution. Rank 1 passes pick and place.
- Place (rank 0): 29 of 29.
- After fallbacks: 29 of 29 have a stance passing calc, pick and place.

## 6. Warm start (item 5)

Output: data/stance_optimizer/warm.json (29 scenes, the previous stance shifted by a small offset).

- The old stance still passes after the shift in 12 of 29 scenes; the search found an update in 27.
- Moved distance: median 1.15 cm, max 3.48 cm.
- Time: median 3.9 s, max 4.6 s.

## 7. Timing per layout against 2 s

| stage | median | max | total | against 2 s |
|---|---|---|---|---|
| optimizer search | 215 s | 316 s | 10,711 s | over (about 100 times) |
| of which twins | 162 s | 202 s | 7,799 s | body 4,509 s, path 1,558 s, home 652 s, placed 326 s, view 95 s |
| of which score | 9 s | 89 s | 1,578 s | |
| of which real calc | 0.4 s | 2.7 s | 51 s | |
| twin build (per layout) | 7 s | 8 s | 389 s | |
| grid (exhaustive) | 78 s | 229 s | 5,107 s | |
| warm start | 3.9 s | 4.6 s | | over (about 2 times) |
| missed-stance walk (26 layouts) | 14 s | 158 s | 663 s | |

Speed options (not done; David's call): coarser body surface points (the body twin is 58 % of twin time), fewer draws per round, or a smaller round cap.

## 8. Tests

- experiments/stance_score_test.py: 66 of 66 checks pass (log data/logs/optimizer/score_test_*.log).
- Existing pipeline output not changed: the only edits to shared config add keys (STANCE_TWIN_CFG, final_calc_cap); the optimizer and twins are experiments and new src module.

## 9. Open items

1. Fresh-set check of the tightening (seed offset 1, run_capped 3.5 GB). Not run.
2. Search misses layout_012 (grid and route A find a stance).
3. layout_078: score rejects a stance that passes calc, pick and place. Cause not found.
4. Timing: 215 s per layout against 2 s. Decision needed on coarser body points.
5. M535 is PROPOSED in docs/mpvi_decisions.md; David decides the tightening and the speed trade-off.

## Files

- Code: src/stance_twins.py (new), src/task_config.py (STANCE_TWIN_CFG, final_calc_cap), experiments/stance_optimizer.py, experiments/stance_optimizer_warm.py, experiments/stance_twins_validate.py (new), experiments/missed_stance_check.py (new), experiments/missed_stance_grid_calc.py (new).
- Data (git-ignored): data/stance_optimizer/search.json, exact.json, grid_best.json, compare.json, warm.json, twin_validation.json, twin_samples.csv, missed.json, missed_grid_calc.json. Previous M532 versions kept as *_m532.json.
- Logs: data/logs/optimizer/search_twin_20261210_065614.log, exact_twin_20261210_070423.log, grid_warm_twin_20261210_072246.log, compare_twin_*.log, missed_twin_20261210_*.log (the run at 08:56), twin_validate_20261210_014150.log.
