> SUPERSEDED in part by docs/reports/20261209_1359_stance_score_followup2.md (corridor, reach floor, hand half-width, and the voxel term). Its numbers for the earlier geometry stand as a record.

# Stance score follow-up study (2026-12-09)

Branch camera-head. Nothing merged or pushed. Code: src/stance_score.py, src/task_config.py, experiments/stance_score_arm_model.py, experiments/stance_score_study.py, experiments/stance_score_test.py, experiments/stance_score_setc.py. Raw results: data/stance_score/setc_results.json (git-ignored). Labelled sets: data/stance_score/labelled_grid.csv (set B, 571 rows), data/stance_score/setc_labels/ (set C, 327 new records), setc_sample.csv.

## 0. Settings applied (David's decisions, 2026-12-09)

| item | value | row |
|---|---|---|
| reach sigma outside the centre | 0.10 m (M502 reverted from 0.15) | M502 |
| max reach (hard fail) | 0.634 m, measured by kinematics | M507 |
| base-room margin | 0.01 m | M504 |
| arm capsule radii | upper 0.0561 m, forearm 0.0504 m (max radius in the approved safety-filter shapes, data/safety_filter/robot_shapes.json) | M505 |
| hand half-width | 0.0842 m (palm plate, measured from the gripper model) | M506 |
| term weights | all 1 (placeholder; no conclusion) | M503 |
| sampler | not changed (r_max 0.6654 m stays; see 19.15) | none |
| approach rule | required in the score as specified; OFF for this analysis only (section 5) | M508 |

Tests: experiments/stance_score_test.py, 41 of 41 checks pass (log data/logs/neck/stance_score_test_20261209_m.log). Four checks are new: a target beyond arm_max_reach_m is a hard fail, a target inside it is not, approach on lists "no clear pick angle" as a fail, approach off has no approach fail and a 0 term. The shapes test has one failure that predates this work (1.015e-8 m against TOL 1e-12); not touched here.

## 1. Run time per stage

| stage | what | wall clock |
|---|---|---|
| sample | 898 stances drawn over 48 layouts, calc checks only | 6 s |
| label | exact IK on the 210 new calc-pass stances (pick IK only; place not run), 12 chunks | 1075 s summed (about 18 min) |
| retry | 20 restarts on a random 50 of the 140 IK failures, 7 chunks | 541 s summed (about 9 min) |
| analyse | all tables below | 41 s |
| variant analyses (section 8) | 5 runs of analyse with one setting changed | about 40 s each |

Chunk times are from the logs (data/logs/neck/setc_*_20261209*.log).

## 2. Set sizes (amendment: about 1000 total; 571 + about 450 new)

- Total labelled: 898 = 571 set B (last night, re-labelled under the current config) + 327 new (set C). The new count is short of the requested 450, so the total is short of 1000 as well.
- Why short: calc-pass stances exist in only 35 of 110 scenes, and the path-in stratum had no calc-pass failures. Quotas were spread over the scenes that had them.
- Each failing calc check has at least 30 examples except view:

| set C, first failing check | count | note |
|---|---|---|
| body | 30 | |
| home | 30 | |
| placed | 30 | |
| view | 27 | 3 short of 30 |
| exact IK failure | 37 | |
| exact IK pass (good) | 173 | |

Total 327. Calc-failing stances (117) are BAD without exact IK. Exact IK ran on the 210 calc-pass new stances (173 good, 37 failed). Set B, by contrast, was labelled by exact IK on every stance.

- View check disagrees between the grid and the recomputation for 5 records: B layout_004 row 4481 and layout_008 row 2905 (grid passes, recomputed view fails); new layout_010 row 2259, layout_012 row 1751 and layout_078 row 1450 (grid view fails, recomputed view passes). Agreement of the first failing check with the grid's first_fail column: 893 of 898 (99.4%). An earlier figure of 13% was a bug in the agreement test, which missed every pass; now fixed. The 5 view mismatches are open (see section 10).

## 3. A: hard-fail breakdown for the 466 good set B stances

The label in set B is exact IK (1 = good). Every one of the 466 good stances hard-fails the approach rule as specified (no clear pick angle on any layout), so the as-specified score ranks none of them. The table counts stances, not reasons; a stance can fail several rules.

| rule | good stances failing | note |
|---|---|---|
| approach (as specified) | 466 of 466 | corridor blocks every layout (section 5) |
| reach (floor 0.3, sigma 0.10) | 299 | all on the floor; 0 beyond max reach |
| elbow clearance | 43 | |
| camera (over 40% hidden) | 8 | |
| any rule except approach | 306 | 65.7% of good stances |

Values on the 466 good stances: reach cost (1/score - 1) median 7.3, range 0.25 to 56.2; elbow cost 0 on all; continuity 0 on all; load 0.63 to 1.20; camera hidden share 0 to 0.90, median 0.

## 4. M502: is sigma 0.15 better than 0.10?

Five analysis runs with one setting changed each (all with approach off for the analysis):

| variant | sigma out | margin | max reach | good rejected (any hard fail) | reach-floor fails | beyond max | holes | top choice good |
|---|---|---|---|---|---|---|---|---|
| current (decided) | 0.10 | 0.01 | 0.634 | 306 of 466 (65.7%) | 299 | 0 | 9 | 13 of 28 (46.4%) |
| sigma 0.15 only | 0.15 | 0.01 | 0.634 | 55 of 466 (11.8%) | 4 | 43 | 11 | 14 of 36 (38.9%) |
| margin 0.03 only | 0.10 | 0.03 | 0.634 | 306 | 299 | 0 | 9 | 13 of 28 |
| max reach removed | 0.10 | 0.01 | none | 306 | 299 | 0 | 9 | 13 of 28 |
| last night's config | 0.15 | 0.03 | none | 55 | 47 | 0 | 11 | 14 of 36 |

Reading: 0.15 rejects far fewer good stances (55 against 306), and the measured max reach then does the rejecting for 43 of them. But 0.15 keeps more bad stances passing (11 holes against 9), and its top choice is a little lower (38.9% against 46.4%; small counts). The evidence favours 0.15 on rejection of good stances. M502 is reverted as David decided. The 0.10 floor sits at 0.555 m (0.40 + 0.10 x 1.554), 0.08 m inside the measured 0.634 m limit, which is where the 299 rejections come from.

## 5. Approach rule (blocks every layout)

With the approach rule on as specified, no stance in any layout passes: 0 of 898 stances, and every set B stance fails. The corridor test uses the isotropic hand half-width 0.0842 m plus sigma plus 0.01 m margin, and at this radius there is no clear pick angle on any of the 48 layouts. The analysis was run with approach_required=False; the approach term is then 0 for every stance and cannot separate stances. This is a design decision for David (M508), not a fix made here: the corridor shape or the radius needs a decision.

## 6. B: exact IK failure pattern (140 failures; 50 retried)

Failed first target (set B + set C): grasp 99, lift 37, pre_grasp 4.

Failure class (the first-pass classification):

| class | total | grasp | lift | pre_grasp |
|---|---|---|---|---|
| POSITION | 107 | 92 | 11 | 4 |
| ARM CONFIGURATION | 21 | 1 | 20 | 0 |
| SOLVER | 7 | 5 | 2 | 0 |
| UNCLASSIFIED | 5 | 1 | 4 | 0 |

20x restarts on a random 50 of the 140 failures: solved 7, still failing 43, not retried 90. SOLVER in the table means "solved by the 20x restarts", so all 7 SOLVER cases are among the retried 50; the other classes come from the geometric rule (failing target outside the candidate rule, or closest attempt at a joint limit). The retry solved 14%; 86% still fail after 20 restarts, so restarts do not explain most failures.

Joint at its limit in the closest attempt (records where it was recorded): joint index 6 in 9, joint 2 in 4, joint 4 in 3, joint 1 in 2, joint 7 in 1.

Approach angle histograms (the module's approach angle, degrees, 0 to 180; counts good / failed):

| target | 0-30 | 30-60 | 60-90 |
|---|---|---|---|
| pre_grasp | 323 / 59 | 311 / 76 | 5 / 5 |
| grasp | 415 / 72 | 224 / 68 | 0 / 0 |
| lift | 564 / 115 | 75 / 25 | 0 / 0 |

Grasp reach fraction (of the max, per stance) — good / failed: 0.5-0.6 1/0; 0.6-0.7 11/25; 0.7-0.8 114/14; 0.8-0.9 217/7; 0.9-1.0 247/52; 1.0-1.1 49/42. Lift: 0.5-0.6 7/17; 0.6-0.7 81/21; 0.7-0.8 176/6; 0.8-0.9 217/32; 0.9-1.0 144/51; 1.0-1.1 12/13. The lift failures sit mostly at 0.9-1.0 (51) and 0.8-0.9 (32), where the good stances are also concentrated (144 and 217), so no reach band separates them. Height histograms and the other targets are in setc_results.json (histograms).

## 7. C: fair labelled set

See section 2. The fair set is the 327 new records; the 571 set B rows are used in sections 3, 4 and 8.

## 8. D: per-term AUC, catches, top choice

Weighted AUC (stratum weights) on the fair set, good 173 against bad 154:

| term | AUC | catches: body / home / placed / view / IK or place |
|---|---|---|
| reach | 0.477 | 3 / 7 / 5 / 0 / 11 |
| elbow + continuity | 0.500 | 6 / 3 / 3 / 0 / 7 |
| load | 0.316 | 6 / 11 / 0 / 0 / 5 |
| camera | 0.906 | 26 / 5 / 24 / 26 / 6 |
| ik candidate (section 9) | 0.491 | 2 / 5 / 2 / 0 / 7 |
| approach | NaN | constant 0 (approach off) |

Only camera is above 0.65.

Top choice: among 28 layouts with a candidate, the top-ranked stance is good in 13 (46.4%). A random pick gives 53.0% on average, and the base rate of good among rule-passing fair stances is 60.2%. So the top choice does worse than random and than the base rate. Caveat: 28 layouts, so the 95% range is wide (about plus or minus 18 points).

## 9. Candidate IK-margin rule (NOT ADOPTED)

Population: 779 records whose exact IK ran (639 good, 140 failed). Best overall: frac > 0.95, catches 55% of IK failures, rejects 27.1% of good stances, Youden 0.279. Best height rule: height < -0.3, catches 36.4%, rejects 24.9%. Best bearing rule: bearing > 45, catches 10%, rejects 3.8%. Not adopted; thresholds for David to choose if wanted.

## 10. E and F

E (refit): skipped, because fewer than three terms have AUC above 0.65 (only camera, 0.906). Weights stay 1 (M503 placeholder).

F (holes): 9 holes now (bad stances, exact IK failed, calc checks passed, best quarter of the layout by the equal-weight total). Caught by the candidate rule: 0 of 9. Last night's count of 11 is reproduced by the sigma 0.15 setting, with the margin and max reach not affecting it (section 4). So the change from 11 to 9 is the sigma revert (M502), not any other edit. Every hole still fails exact IK after passing the calc checks, so the calc model misses them.

## 11. Open items for David

1. Approach corridor (M508): the corridor blocks every layout at the measured hand half-width. Needs a shape or radius decision.
2. Reach floor against measured max reach: with sigma 0.10 the floor is at 0.555 m, below the 0.634 m limit, and the floor rejects 299 of 466 good stances.
3. Candidate IK-margin rule: thresholds not adopted (section 9).
4. Place check not run in exact IK labelling (about 38 s per stance against about 5 s for pick IK). Set C labels therefore cover pick IK only.
5. Only 35 of 110 scenes have calc-pass stances; the sample is 327 new stances, not 450.
6. Top choice below random and base rate (section 8).
7. View-consistency mismatch: 5 records (section 2).
8. Lens remains PROVISIONAL.
9. Shapes test failure predates this work (1.015e-8 m against TOL 1e-12).
10. 12-capsule rebuild mismatch (fix later).
11. Sampler r_max 0.6654 m against measured max 0.634 m (19.15): not changed.
