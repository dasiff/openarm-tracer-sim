# Stance optimizer on score v2: quality, exact check and speed (2026-12-09 20:22)

Branch camera-head. Not merged, not pushed. The existing pipeline, data/reach_map and its users are unchanged.
Settings are the PROPOSED ones in M527 (cloud 300, elite 10 %, at most 25 rounds). The region is M528, the scope is M529, the view rule is M531.

## What changed in this round

1. The eagle view rule is now a hard rule in score v2 (David's answer to M530, decision row M531). The rule projects the 8 corners of each object into the eagle camera image, with the full check's margin of 0.10. The projection is analytic: camera at camera_world(stance), axes Rz(heading) @ R_zero_heading, constants from experiments/stance_view_model.py (data/stance_score/view_model.json). Validation on 200 random stances against src/eagle_view.view_margins: pass/fail agrees on 100 % of 16 corners per stance, median margin difference 0.0004, largest 0.0062. The camera position matches to 0.03 mm. Unit tests: 62 of 62 pass (new: test_view_rule; the search sanity check now uses a horizontal test camera, because the real camera is tilted 50 degrees down).
2. The search was rerun on all 55 beaker_left layouts with the view rule. The first rerun crashed at layout_086 (np.cov of one elite gives NaN, then SVD fails). The refit now uses the floor only when there is one elite, and the widening step is capped. The search was then rerun in full, so every number below comes from the same code. The warm-start script had the same bug and is fixed.
3. The stale outputs from before the view rule are in data/stance_optimizer/void_pre_view_rule/ and data/logs/optimizer/VOID_pre_view_rule_*. They are not used.

## Results

### Search (view rule on, 55 beaker_left layouts)

| item | value |
|---|---|
| layouts with a stance | 52 of 55 (layout_104, 106, 108 have none) |
| stop reason | spread below the limits 19; 25 rounds (max) 35; no draw inside the region 1 |
| evaluations per layout | 7,500 (25 rounds x 300), median |
| wall time per layout | median 46 s, max 137 s (target 2 s: missed) |

### What happened to the 22 layouts where the grid had no stance

Before the view rule, the optimizer found a stance in 22 layouts where the grid had none (layouts 014, 016, 018, 020, 036, 038, 040, 042, 058, 060, 062, 064, 080, 082, 084, 086, 094, 096, 098, 100, 102, 104).

With the view rule:
- 21 of the 22 still have a stance. Their costs under the view rule are 0.66 to 1.21 (the pre-view costs were not compared one by one).
- layout_104 now has none.

### Quality against the grid (same score, same view rule)

| item | value |
|---|---|
| layouts where both find a stance | 31 |
| optimizer at least as good as the grid | 30 of 31 |
| the one case where the grid is better | layout_004: optimizer 0.561, grid 0.554 (a local optimum of the cross-entropy search) |
| optimizer only (grid has none) | 21 |
| neither finds one | 3 (layouts 104, 106, 108) |

The grid's candidates are its calc-pass rows, scored with the same score v2 (path_in_ok = True). The grid's spots are 5 cm apart, with 2 cm pedestal steps and 3 headings. The 31 layouts with a grid stance all have one under the view rule as well.

### Exact check (calculated checks, exact IK pick, exact place window; fallback on failure)

The check runs on every stance. The fallback (rank 1) runs when any of the calc, pick or place checks fails at rank 0.

| item | value |
|---|---|
| layouts checked | 52 (3 have no stance) |
| calc pass at rank 0 | 8 of 52 |
| pick pass at rank 0 | 52 of 52 (100 %) |
| place pass at rank 0 | 24 of 52 (46 %) |
| pick pass with fallback | 52 of 52 |
| place pass with fallback | 26 of 52 (50 %) |
| fallback runs | 49; the fallback passed pick 48 of 49 and place 20 of 49 |

Calc failures at rank 0, by the first failing item (44 stances):

| first failing calc item | count |
|---|---|
| body clearance | 26 |
| placed beaker | 9 |
| home clearance | 6 |
| eagle view (gripper points) | 3 |
| path-in | 0 |

Body clearance is the largest calc failure, and the view rule is the smallest. This is not the gripper view that David's instruction named. Per that instruction, the score is NOT changed. The body, home and placed-beaker rules are not in score v2 (the same situation as the view before M531). This is reported as an open question for David (M532).

Place failures at rank 0 (28 of 28): every one is `place_angle_window`, the place window check: the working hand turns at the place points must span at least 10 degrees (place_turn_min_window_deg), else "no place angle window". The exact reason text is not stored in exact.json, only the category.

Pick failures at rank 0: none.

### Speed

- Search: median 46 s per layout (7,500 evaluations); target 2 s. Missed. Score cost is about 6 ms per stance, so 2 s would need about 300 evaluations per layout.
- Exact check: about 30 to 47 s per stance for pick and place together, plus the environment build per layout. The whole run took about 60 minutes.

### Warm start (item 5)

Both objects shifted by 1 to 3 cm (seeded). Two tight rounds (30 draws, elite 3) around the old stance, sd 1 cm, 2 deg, 1 cm.

| item | value |
|---|---|
| scenes | 52 |
| the old stance still passes after the shift | 37 of 52 |
| an update was found | 49 of 52 |
| distance the stance moves (median / max) | 1.15 cm / 3.94 cm |
| time per update (median / max) | 0.43 s / 0.57 s (target 0.1 s: missed). The exact check was running at the same time, so the figure is high. |

### Relative position of the optimizer's answer (item 6)

Over the 52 scenes with a stance (min / median / max):

| measure | min | median | max |
|---|---|---|---|
| shoulder to beaker grasp point (m) | 0.437 | 0.599 | 0.630 |
| base angle around the beaker from the beaker-hotplate line (deg) | -71.0 | -40.0 | -26.6 |
| heading minus direction to the pick-place midpoint (deg) | -38.8 | -22.8 | -8.3 |
| pedestal height (m) | 0.062 | 0.117 | 0.204 |

The spread is not small (base angle sd 11 deg, heading sd 6 deg, pedestal sd 4 cm), so no formula is proposed, and no formula stance is tested, as specified.

## Open for David

- M530/M531: the view rule is in. The exact check's gripper-view failures (3) are small.
- M532 (new): the body clearance (26 of 44 calc failures), the placed beaker (9) and the home clearance (6) are not in score v2. The optimizer exploits any rule the score lacks, so these probably need the same treatment as the view rule. Decision needed.
- Place window (28 of 28 place failures at rank 0): whether the 10 degree minimum window should be part of the score, or stay with the exact check.
- Right-arm layouts (55 beaker_right, M529): not searched.
- Speed: 2 s search and 0.1 s warm update targets are missed at the proposed settings.

## Commits (branch camera-head; no push, no merge)

- 12d7b87: view rule in score v2 (M531), view model and tests.
- 546f9c5: optimizer fix for the one-elite covariance; full search rerun with the view rule.
- 97bcd0d: relative-position and warm-start scripts; exact check runs pick and place on every stance; M530.
- 2afd2ef: progress.
- This report and the M532 row are committed with it.

## Files

- Search: data/stance_optimizer/search.json; grid: grid_best.json; comparison: compare.json; exact: exact.json; relative positions: relpos.json; warm start: warm.json; view model: data/stance_score/view_model.json.
- Logs: data/logs/optimizer/ (search_view2_20261209_185337.log, grid_view_20261209_181540.log, exact_view_20261209_193526.log, view_model_*.log).
