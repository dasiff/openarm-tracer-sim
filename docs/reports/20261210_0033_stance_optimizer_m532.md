# Stance optimizer with calc hard rules (M532) and place proxy (M533), camera-head, 2026-12-10

Written for: David (design decisions on M532 and M533, both PROPOSED). Nothing is adopted until David decides.

## Summary

- Calc hard rules (M532) and the place proxy (M533) are in the stance score, PROPOSED. Score tests 66 of 66 pass.
- Search (55 beaker_left layouts): 31 layouts found a stance, 24 did not. The view-rule search had 52. The 21 that lost a stance are the ones the new rules reject; none gained one.
- Exact check on the 31 rank-0 stances: pick 31 of 31, place 31 of 31, calc 31 of 31. No failures, no rank-1 fallbacks needed. The calc number is by construction (see caveat 1).
- Time added by the calc rules: 5,916 s of the 9,899 s search time (60 %), about 0.36 s per call, 16,472 calls. This is far over the 2 s target in config. Decision needed (see below).

## What was built

1. Place proxy P1 (M533, PROPOSED): every approach bin is tested. The rule passes when some run of adjacent bins (circular, 12 bins) has every place target (above, set_down, release_retreat) reachable with a 2 cm voxel margin. Run length at least 1. Config: place_proxy_margin_m 0.02, place_proxy_min_run_bins 1.
   Study (experiments/place_proxy_study.py, against the 52 rank-0 exact place results from the view-rule run: 24 pass, 28 fail):

   | proxy | rank-0 failures caught | rank-0 passes wrongly rejected | all 101, with fallbacks: caught / wrongly rejected |
   |---|---|---|---|
   | P1, any bin, 2 cm, run ≥ 1 (chosen) | 27 of 28 | 4 of 24 | 56 of 57 / 9 of 44 |
   | P2, any bin, 1 cm, run ≥ 1 | 25 of 28 | 4 of 24 | 51 of 57 / 7 of 44 |
   | P4, max reach fraction, 2 cm, ≥ 0.9 | 26 of 28 | 4 of 24 | 52 of 57 / 7 of 44 |
   | P6, place-window bins 10, 11, 0 only, 2 cm, run ≥ 1 | 27 of 28 | 11 of 24 | 56 of 57 / 19 of 44 |
   | P5, robot-side bin 1 only, 2 cm, ≥ 0.5 | 28 of 28 | 22 of 24 | 57 of 57 / 42 of 44 |

   Item 2a (place-actual bins): the window bins 10, 11, 0 (from the reference episode) catch the same failures as P1 but reject 11 of 24 passes, against 4 for P1. The per-stance place-window turns are not stored, so a window-derived bin set was not tested (it would need the full place window rerun, about 25 s per stance).
   Recommendation: P1 at 2 cm, any bin, run ≥ 1.

2. Calc hard rules (M532, PROPOSED): experiments/stance_calc.py. Run with the pipeline's own groups (src/full_check.py FullCheck.check with only="clearance", "body", "view") and the grid's path-in (src/stance_select.path_in_clear_at). Items: home clearance and placed-beaker clearance at the three heights; body clearance over the nine error stances; eagle view margin with the gripper points; path-in. Fed from the layout's world model and the candidate stance; no running simulation is read.
   In the optimizer the rules run on each round's best 30 candidates by score (calc_elite_n, config) and on the final ranking (best and fallbacks). Calc-failing elites are dropped from the refit. Time measured per call: about 0.36 s (search), 0.39 s median (exact).

3. Partial results: after an OOM kill (kernel OOM in sim.slice, 5 layouts done; the scope had reached its 4 GB cap and the scratch cache was not cleared between layouts), the search now saves each finished layout to data/stance_optimizer/search_m532_partial.jsonl and clears the scratch cache per layout. Restart skips finished layouts; seeds are fixed.

## Search results (search.json, 55 beaker_left layouts)

- Layouts with a stance: 31. Without: 24 (21 lost against the view-rule search, 3 had none before).
- Median best score: 0.868 (view-rule search: 0.816 on 52 layouts).
- Stop reasons: max_rounds (25) in 32 layouts, spread below the limits in 22, no draw inside the region in 1 (layout_108).
- Layouts lost (no stance now): 014, 016, 018, 020, 036, 038, 040, 042, 058, 060, 062, 064, 078, 080, 082, 084, 086, 096, 098, 100, 102.
- Search time: 10,016 s wall (9,899 s search; env builds and writes the rest).

## Exact check (exact.json, 31 rank-0 stances)

| check | pass | failures | fallbacks run |
|---|---|---|---|
| calc (M532 rules) | 31 of 31 | none | 0 |
| pick (ik, full check) | 31 of 31 | none | 0 |
| place (place window, full check) | 31 of 31 | none | 0 |

Reasons: none (no failure to report). Median time per stance: pick 3.1 s, place 22.6 s, calc 0.39 s. Total 891 s.

Comparison with the view-rule run (52 rank-0 stances, grid single-pedestal calc): calc 8 of 52 pass (44 fail), place 24 of 52 pass (28 fail). The new stances are not the same set, so this is a comparison, not a paired test.

## Caveats

1. The calc column is by construction: the exact check uses the same function as the optimizer's hard rule. The independent result is pick and place.
2. The place proxy was chosen on the 52 earlier exact place results. The 31 new stances are not a fresh test of it. A fresh test needs new exact place runs on stances the proxy did not see.
3. The calc groups use the full check's three heights (pedestal q ± 0.02) and nine error stances. The earlier grid calc used one pedestal and the nominal stance, so the two disagree. Example: layout_000, the old rank-0 stance (x −0.178, y 0.947, heading −75.9°, pedestal 0.100): grid calc passed the view (margin 0.103) and failed home clearance (9.9 mm); the new calc fails clearance (10 mm to a task beaker wall at pedestal 0.100) and the view (9.4 % from the edge at pedestal 0.120).
4. Scope: beaker_left only (55 layouts, left arm, M529). beaker_right is not searched.
5. Not rerun under M532/M533: the grid comparison (compare.json, still the view-rule score) and the warm start (warm.json). Both should be rerun before any comparison claim.
6. The 24 layouts with no stance were not exact-checked (nothing to check).

## Decisions for David

- M532: adopt the calc hard rules in the score (PROPOSED)? Current cost is the problem below.
- Time: the calc rules add 5,916 s to the search (60 %), against the 2 s target. Options: keep the rules on the elite only (as now), cache results across layouts, or reduce the elite count. I have not changed the design; it needs your decision.
- M533: adopt P1 at 2 cm, any bin, run ≥ 1 (PROPOSED)? It is tested in-sample only (caveat 2).

## Noted for later (not investigated, per instruction)

- episode_cad_20261208_2110: the hand was 77.8 mm off the "above" place point and 62.7 mm off release_retreat (controller tracking, not reachability).

## Files

- experiments/stance_calc.py (calc hard rules), experiments/stance_score.py (place proxy, calc hook), experiments/stance_optimizer.py (search with calc on elite and final ranking, partial results), experiments/stance_optimizer_exact.py (exact check on the M532 rules), experiments/place_proxy_study.py (P1 to P8).
- data/stance_optimizer/search.json (new), exact.json (new); previous runs kept as search_view_rule.json and exact_view_rule.json.
- Logs: data/logs/optimizer/search_m532_20261209_211452.log, exact_m532_20261210_001703.log.
- Decisions: docs/mpvi_decisions.md rows M532 (PROPOSED) and M533 (PROPOSED).
