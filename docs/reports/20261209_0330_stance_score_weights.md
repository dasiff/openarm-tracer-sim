# Heuristic stance score: weight study (2026-12-09)

Written for: David (design review of section 19 of docs/design_plan.md).
Status: PROVISIONAL. The score is a standalone module (src/stance_score.py). Nothing calls it. The pipeline, the stance search and every existing test are unchanged.

## Result in brief
- Equal weights (all 1) are kept (M503). Learned non-negative weights did worse on held-out layouts: 80.6% top-choice success against 87.1% for equal weights (27 of 31 layouts).
- The hard-fail rules are not learned. They rule out 55 of 466 good stances (12%) and 47 of 105 bad stances (45%). David should look at the good-stance rejections (see Decisions needed).
- The data cannot identify the elbow, continuity or approach weights: those terms are constant on the grid scenes. Reach and load have almost no marginal separation; load points the opposite way to its learned sign (see Known issues).
- Robustness to object position error (sigma 0 to 3 cm, worst corner) keeps the top choice good in 86-90% of layouts.

## Data
Labelled set (neck grid, exact IK for the label). Source: ~/runs/camera_study/neck/grid. Of its 110 layouts, 35 have exact IK results for the left-arm beaker rows; only those are labelled.
- 571 stances: 466 good, 105 bad, in 35 layouts (data/stance_score/labelled_grid.csv).
- Hard-fail rules (calculated model): 55 good and 47 bad stances fail; 469 remain (411 good, 58 bad).
- Label rule: good = the calculated checks pass (calc_pass) AND exact IK solves (ik_exact), on the beaker_left rows with an exact IK result; bad otherwise.

Second set (30-layout rerun, ~/runs/layouts30_neck): 969 candidates with full checks, 86 with left-arm solutions, 0 with all left checks passing, 2 layouts successful (09, 14). Layouts 09 and 14 have accepted candidates whose full-check record says the left pick failed, so the labels are inconsistent. This set was not used for labels.

## Per-term separation
Cost: lower is better. AUC = P(cost of a good stance < cost of a bad one); 0.5 = no separation (data/stance_score/study_results.json).

| term | AUC | median good | median bad | note |
|---|---|---|---|---|
| reach | 0.499 | 2.05 | 2.40 | no marginal separation |
| elbow + continuity | 0.500 | 0.00 | 0.00 | never costs on these scenes |
| approach | 0.500 | 0.875 | 0.875 | constant per world by construction |
| load | 0.316 | 0.94 | 0.83 | good stances carry MORE load |
| camera | 0.531 | 0.00 | 0.00 | non-zero in 6.8% of rows |

## Holes
Bad stances that pass the hard-fail rules and rank in the best quarter of their layout (equal-weight total): 11. All 11 fail exact IK although the calculated checks pass. The calculated model is missing them; the score cannot see that failure.

## Weights and validation
Non-negative logistic regression, class-balanced, features standardised; hard-fail rules fixed. Validation: 5 folds of layouts (fit on 4/5, test on 1/5; layout permutation seed 0).

| term | equal | learned (all data, raw) | learned, reach = 1 | CV range of reach = 1 weight |
|---|---|---|---|---|
| reach | 1 | 0.108 | 1.00 | 1.00 |
| elbow + continuity | 1 | 0 | 0 | 0 |
| approach | 1 | 0 | 0 | 0 |
| load | 1 | 1.463 | 13.6 | 0 to 209 |
| camera | 1 | 7.093 | 65.8 | 8 to 13102 |

Top-choice success, held out (31 layouts with a good stance that passes the rules):

| fold | test layouts | learned | equal |
|---|---|---|---|
| 0 | 7 | 3 | 7 |
| 1 | 6 | 4 | 4 |
| 2 | 6 | 6 | 5 |
| 3 | 6 | 6 | 6 |
| 4 | 6 | 6 | 5 |
| total | 31 | 25 (80.6%) | 27 (87.1%) |

The learned weights change too much between folds to trust (load and camera span orders of magnitude). Rule: learned is used only if it beats equal by more than 3 points. It does not, so equal is recommended.

Reliability (learned fit; the fit is class-balanced, so it is not calibrated):

| predicted bin | n | mean predicted | actual good rate |
|---|---|---|---|
| 0.0-0.2 | 10 | 0.13 | 0.80 |
| 0.2-0.4 | 36 | 0.32 | 0.92 |
| 0.4-0.6 | 375 | 0.52 | 0.88 |
| 0.6-0.8 | 48 | 0.63 | 0.83 |
| 0.8-1.0 | 0 | - | - |

The base good rate is 0.82. The predictions do not track the outcomes, so they are not usable as probabilities.

## Robustness (equal weights)
Each object's position moved to each of the four corners at +/- sigma (worst corner per term). Top-choice good, layouts with at least one stance that passes all corners:

| sigma | top choice good | layouts | share |
|---|---|---|---|
| 0 cm | 27 | 31 | 0.87 |
| 1 cm | 27 | 31 | 0.87 |
| 2 cm | 25 | 29 | 0.86 |
| 3 cm | 26 | 29 | 0.90 |

At 2 and 3 cm, two layouts have no stance that passes at every corner; they are left out, so the denominators fall to 29. The sigma 0 row matches the held-out equal-weight result (27 of 31), which checks the re-scoring.

## Timing (default layout)
Default layout: beaker (1.00, 0.66), hotplate (0.80, 0.66). Full search: 153 base spots x 9 headings (-90 deg +/- 20 deg) x 22 pedestal heights; keep the best 300 for the other terms. Neighbourhood re-score: +/-10 cm, +/-10 deg, +/-4 cm height around the best stance. 10 runs each, one process under run_capped (CAP_GB=2, nice 19).

| measure | mean of 10 | max of 10 | target | met? |
|---|---|---|---|---|
| full search | 11.47 s | 13.40 s | under 2 s (M501, PROVISIONAL) | no (about 5.7x over the target's mean) |
| neighbourhood re-score | 1.73 s | 1.93 s | under 0.1 s (M501, PROVISIONAL) | no (about 17x over the target's mean) |

Both targets are missed. The score is not optimised for speed yet; the re-score time is the bigger gap, since a driving loop needs it under 0.1 s. Options for later: fewer pedestal heights or headings in the re-score, caching the per-stance corridor and camera terms, or a vectorised reach/elbow calculation. Not built.

## Known issues and limits
- Base room is not exercised by the study: the study scenes pass `others=()`, so the base outline check has nothing to test. Only the path-in result (from the grid's own path-in check) applies. The base margin value is open (M504).
- Elbow, continuity and approach are constant on these scenes (AUC 0.5). Their weights cannot be chosen from this data.
- Load: good stances carry more load (marginal AUC 0.32), yet the learned weight is positive. Load correlates with reach (r = 0.43) and the learned weight is conditional on reach and camera, so the sign flips. Treat load as unidentified until a set varies it alone.
- Camera: non-zero in only 6.8% of rows (469 rows). The learned camera weight (7.09) rests on those rows.
- Reach has no marginal separation (AUC 0.499). The score's reach term is set by the reach centre and sigmas (M490, M502), which are PROVISIONAL.
- The sampler's reach limit (sampler_r_max_m 0.6654 m) exceeds the measured maximum reach (about 0.634 m). The sampler can propose stances the arm cannot reach.
- Placeholders: hand half-width 0.04 m; arm capsule radius 0.05 m; eagle camera body origin about 3 cm off (approximation).
- Scene furniture is modelled only as the bench (the 30-layout set's furniture is not modelled).
- The labels come from the calculated checks plus exact IK on the neck grid; the holes show the calculated model misses some failures.

## Not built
- Not wired into the robot or the stance search (M487 scope: LEFT arm, one stance; the robot is not changed).
- No learned hard-fail rules; no calibrated probabilities.
- No two-arm terms, grouping or repositioning (later, M487).
- No neighbourhood re-score while driving (only timed; the driving loop is not built).
- No speed optimisation: both timing targets are missed (see Timing).

## Decisions needed
1. Equal weights (M503): confirm, or name a set to test once load and the other terms vary on the grid.
2. Reach outside width 0.15 m (M502 amends M490's 0.10 m): confirm. The study chose it; it was not David's decision.
3. Base room margin (M504): 0.03 m is what the study used. M495 says "as in the path-in check", but that margin is 0.01 m and is a stopping error, not a clearance.
4. Hard-fail rules rule out 55 of 466 good stances (12%). Accept that rate, or relax the rules and re-run.
5. Sampler reach limit 0.6654 m vs measured maximum reach 0.634 m: lower the sampler limit, or keep it.
6. Placeholders: hand half-width 0.04 m and arm capsule radius 0.05 m need measured values.
7. Timing targets (M501): the full search is 11.5 s and the re-score 1.7 s against 2 s and 0.1 s. Keep the targets and fund a speed pass, or relax them.

## Other open items (not this work)
- experiments/safety_filter_shapes_test.py fails before this work: 1.015e-8 m stick-out on eagle_cam_body_box against TOL 1e-12 (log data/logs/neck/shapes_test_digest_20261209.log). The shape values are identical to HEAD 3f5ce56.
- The rebuild tool does not reproduce the approved shapes file: 12 arm capsules differ (left_link1_1..3, left_link3_1..2, left_link5_1..2, right_link1_1..3, right_link5_1..2). The approved file stays the source of truth; fix later. The shapes fingerprint now covers capsule values and was re-stamped without shape change.
- Lens: 100 deg horizontal, PROVISIONAL, pending the team's camera model (M486).
- View-consistency mismatch (max 0.067; 25% within 1e-3): open.

## Reproduce
    cd ~/projects/openarm-tracer-sim && source .venv/bin/activate
    bash experiments/run_capped.sh <log> python experiments/stance_score_arm_model.py
    bash experiments/run_capped.sh <log> python experiments/stance_score_study.py rows
    bash experiments/run_capped.sh <log> python experiments/stance_score_study.py analyse
    bash experiments/run_capped.sh <log> python experiments/stance_score_study.py robust
    bash experiments/run_capped.sh <log> python experiments/stance_score_study.py timing
    bash experiments/run_capped.sh <log> python experiments/stance_score_test.py

Outputs: data/stance_score/ (arm_model.json, labelled_grid.csv, layouts30_counts.json, study_results.json, robustness.json, timing.json).
