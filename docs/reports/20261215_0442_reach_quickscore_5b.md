# Reach quick score (D4) and the 5b reach margin (Dec 14 run, items 4 and 5b)

Branch p5b-reach-quickscore (worktree ot-p5b), from main 883ac43e. Commit a77fe193 (the change), then the docs and report commit. Not pushed, not merged. Rows M840 to M846 (M845 record only).

## Headline

- **Part 1 (D4) built.** The quick score (src/stance_score.py) now has a hard max reach of 0.745 m, a soft preference from 0.65 m (cost 0 to 1 at 0.745 m, equal weight in the total), and no 0.634 m elbow limit. All values PROVISIONAL.
- **Part 2 (5b reach margin) NOT BUILT.** The exact check runs at the selection, not on arrival (the on-arrival check is M561 tier (c), not built). The choices of sigma, the reachability test and the sample count are David's; see Needs a decision.
- **Part 3 (rescoring, no new episodes):** Dec 3 set: 60 to 65 passing stances, 1 layout with a prior choice changes its chosen stance (none of them loses all candidates). Shabbat set: 52 to 59 passing, 1 layout changes its chosen stance. Each set gains one layout's first candidate, and that candidate is not an exact pass.
- **Tests:** stance_score_test 65 of 66: one expectation fails because of the change (see Needs a decision). The other three test runs passed (exit 0), see Tests.

## Part 1: what changed (src/task_config.py STANCE_SCORE_CFG, src/stance_score.py)

| item | before | after | row |
|---|---|---|---|
| arm_max_reach_m (hard reach) | 0.663 m (M515) | 0.745 m (kinematic, pad centre, grasp rules, 745.3 mm) | M840 |
| reach_soft_start_m (new) | none | 0.65 m: cost 0 to 1 linear at 0.745 m, equal weight with camera and load | M841 |
| overext_frac | 0.95 (0.630 m before) | 1.0 (so the only hard reach limit is 0.745 m) | M842 |
| elbow beyond upper_len + fore_len (0.634 m) | out of reach = hard fail | forearm kept (0.396 m), upper arm stretched to the target (straight arm) | M843 |
| sampler_r_max_m (grasp pool) | 0.6654 m | unchanged; comment records it is a pool limit | M844 |

- The score total is now camera + load + reach preference. The reach preference is 0 for every target within 0.65 m, so stances that were already within 0.65 m keep their totals exactly (checked on the 60 and 52 passing rows).
- Inside 0.634 m the elbow geometry is unchanged (the stretch only applies beyond the two-link sum).
- The production stance pipeline does not call the score: `grep` finds no src caller except src/stance_twins.py, which imports the view rule only. So the D4 change should not move the pipeline's stance outputs or the byte baselines. Not verified by a baseline run (the manager runs byte checks).
- Grasp sampler pool: unchanged (0.6654 m). The labelled good stances stop near 0.663 m (docs/reports/20261214_1610_arm_dimensions.md); recorded in M844.

## Part 2: reach margin in the exact check on arrival (item 5b): not built

- What David asked: the reach target stays reachable for the arrival pose error: the hand target shifted over a ball of radius 2 sd, at least 95 % of sampled points reachable. PROVISIONAL.
- "Exact check on arrival": not in the code. M561 tier (c) (the exact check once on arrival, before the arms move) is DECIDED and NOT BUILT. The exact check now runs at selection (src/stance_select.py, src/full_check.py FullCheck.check).
- Closest hook: FullCheck part_ik (src/full_check.py, the IK of each pick point through FullCheck._solve_stance and _solve_pose_point).
- Why stopped: the implementation choices are design choices, not details:
  1. The sd. The config has no arrival sd. Measured values: arrival along sigma 1.47 mm and jumps 0.79 mm, from n = 2 arrivals (docs/reports/20261214_run.md, item 3e: too few). The locator's object estimate sigma along is about 2.1 cm (item 2b, docs/reports/20261214_1850_locator_uncertainty.md), which is a different quantity. 2 sd would be a 2.9 mm ball with the first, a 4.2 cm ball with the second. The 2 cm voxel rule of the quick score sits between the two.
  2. The reachability test. IK in the exact check (a per-sample IK, about N times the part_ik cost) or the reach-map voxels (fast, the same data as the quick score). The voxel grid is 5 mm, so a 2.9 mm ball is decided by voxel quantisation.
  3. The sample count N, and whether it applies to the grasp point only or to all pick points.
  4. A margin test in part_ik draws random starts, so it changes the random stream and every later check result (byte baselines), unless the samples use their own seed.
- Nothing was added to src/ or config for 5b. No value is set, so there is no PROVISIONAL number to cite.

## Part 3: rescoring the recorded candidates (no new episodes)

Method: experiments/stance_score_vs_exact.py (score_stance with calc = None, path_in from the record, the reach maps data/reach_map_ext) run before the change (HEAD 06854f57 code, outputs data/quickscore_5b/before_*) and after (a77fe193, data/quickscore_5b/after_*). Both runs use the same 5199 (Dec 3) and 5111 (Shabbat) stances. The before numbers match the Dec 11 report (27 / 13 / 11 / 299 classes). Comparison: experiments/quickscore_5b_compare.py, output data/quickscore_5b/compare_dec3.json and compare_shabbat.json.

| | Dec 3 (layouts30) | Shabbat |
|---|---|---|
| stances | 5199 | 5111 |
| passing the score, before to after | 60 to 65 (+5, all failed before on overext 5 and elbow 4) | 52 to 59 (+7, overext 7 and elbow 4) |
| stances that passed before and fail now | 0 | 0 |
| passing score distribution (min / median / max), before | 0.794 / 0.994 / 1.161 | 0.581 / 1.031 / 1.182 |
| same, after | 0.794 / 0.994 / 1.284 | 0.581 / 1.014 / 1.214 |
| layouts with at least one passing stance, before to after | 7 to 8 | 8 to 9 |
| layouts whose chosen stance changes (among layouts with a prior choice) | 0 | 1 (layout 19) |
| layouts gaining a first candidate | 1 (layout 16) | 1 (layout 16) |
| layouts losing all candidates | 0 | 0 |
| class counts before to after (agree-pass / agree-fail / score-pass-exact-fail / score-reject-exact-pass / not run) | 11/4849/27/13/299 to 11/4846/30/13/299 | 1/4669/10/10/421 to 2/4667/12/9/421 |

Chosen-stance details:
- Dec 3 layout 16: new chosen draw 197 (total 0.805). Exact check: FAIL, full check at pedestal 0.059: arms at home 19 mm from the right finger and the hotplate base (limit 20 mm), a calc rule not in the score.
- Shabbat layout 19: chosen was draw 188 (total 0.958), exact FAIL (eagle view, beaker corner 10.0 % from the edge, limit 10 %). New chosen is draw 7 (total 0.809), NOT RUN by the exact search (it was not reached). Unverified.
- Shabbat layout 16: new chosen draw 71 (total 0.840), NOT RUN.
- No layout loses its candidates. The reach preference raises the largest passing total (1.161 to 1.284 Dec 3), which is the 0.65 to 0.745 m zone at work.

Caveats: calc rules (body, home clearance, eagle view with grippers, path-in through the environment) are not in these numbers, so the chosen stances above can still fail the calc rules (the Dec 3 layout 16 case shows it). No new draws were scored.

## Tests

- experiments/stance_score_test.py (run directly): 65 of 66 pass. One fails: "over-extension: a target 1 cm beyond X x max reach is a hard fail". Cause: overext_frac is now 1.0, so the target is now a "reach:" fail (0.755 m beyond the 0.745 m limit). Before: "overext:" fail at 0.630 m. Not edited (the test expectation is David's to decide, see Needs a decision). Log data/logs/p5b_score_test_20261215.log.
- experiments/stance_select_pipeline_test.py (CAP_GB=6, alone, through run_capped): exit 0, all checks PASS. Chosen stance x 1.0314, y 1.1156, heading -123 deg, pedestal 0.0657 m, the same stance as the Dec 13 reference runs. The stance finder does not use the score, so this is expected. Log data/logs/p5b/stance_select_pipeline_20261215_0500.log.
- experiments/edge_sampling_test.py (CAP_GB=4): exit 0, ALL PASS (39 checks). Log data/logs/p5b/edge_sampling_20261215_0500.log.
- experiments/four_doors_guard_test.py (CAP_GB=4): exit 0. Log data/logs/p5b/four_doors_guard_20261215_0500.log.
- The stance-select and edge tests waited for memory slots for 25 to 35 min (other workers' jobs); no run was cut short.
- Byte baselines: not run (the manager's check). The stance outputs of these tests did not change.

## Needs a decision (David)

1. Over-extension value (M842): 1.0 (my reading: the only hard reach limit is 0.745 m) or 0.95 (keeps the old backstop, hard fail at 0.708 m inside the soft zone). With 0.95 the stance_score_test check above passes again.
2. Elbow beyond 0.634 m (M843): straight arm with the forearm kept. The real elbow at 0.745 m sits 344 mm from the mount, here 349 mm. Options: this approximation, or the full joint solution for the elbow clearance.
3. Item 5b (M845), the reach margin: sigma (arrival sd source: a new measured value from the 3h rerun, the 2.1 cm estimate sigma, or a fixed value), the test (IK or reach-map voxels), the sample count and points, and the random-stream rule. Not built until chosen.
4. stance_score_test expectation (see Tests): keep the 1 cm over-extension check as "reach:" (value 1.0), or change the check to 0.95 (the test file is not edited by this run).
5. Soft preference shape and weight (M841): linear 0.65 to 0.745 m, equal weight with camera and load. Shape and weight are the agent's reading; David to confirm.

## Found along the way (not fixed)

- src/stance_score.py best_pedestal() uses an undefined name view_model (NameError when called; nothing calls it). Pre-existing, reported already in docs/reports/20261211_1815_stance_score_vs_exact.md.

## Not done

- Part 2 (5b margin) not built, see above.
- No byte baseline run (the manager's check). The score is not in the pipeline, so none expected to change.
- No MuJoCo runs of my own beyond the test queue.
