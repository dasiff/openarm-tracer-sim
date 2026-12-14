# Why the stance score rejects exact-pass stances (score-miss diagnosis)

2026-12-13, branch score-miss-diagnosis (worktree ot-score-miss). Overnight queue item. READ-ONLY on src/ and config: nothing changed there.
Script: `experiments/score_miss_diagnosis.py`. Output (git-ignored): `data/score_miss/part_a.json`, `data/score_miss/part_a_tables.md`.

## Headline

- The score rejects 13 of 24 exact-pass rows in Dec 3 (4 of 7 search draws) and 10 of 11 exact-pass draws in Shabbat.
- Cause, in both runs: the score's own hard rules, not the calc rules (the calc rules are not in these numbers; see scope). Voxel reach is the cause of 11 of 13 Dec 3 rows and 7 of 10 Shabbat rows. In 8 of those Dec 3 rows and 7 of the Shabbat rows, the voxel rule tests approach bin `kp` (the base-to-beaker direction), but the exact check passed the pick from another bin, and the same pre-grasp point is fully reachable in that bin. This is a bin-choice mismatch, not a reach-map error.
- Approach (corridor) rule: 2 Dec 3 rows, 1 Shabbat row. The best corridor clears the bench by 4.4 mm against a 10 mm line. The exact check accepted those same approaches.
- Two more single cases: overext + elbow (Shabbat draw 297; the arm model's link sum 0.634 m is shorter than the measured max reach 0.663 m), and the place proxy (M533, PROPOSED; Shabbat draws 131 and 18 at layout 14).
- Hand points (David's question): the routine's hand points rescue none of the 23 misses. They do cause false passes in the current score (27 Dec 3 and 10 Shabbat false passes are passed by the current points; the routine points reject 17 and 6 of them) and they cause new misses (5 Dec 3 agreed passes would be rejected). See the flip table.
- Sample of never-checked draws: NOT RUN (memory admission never came; section "Sample").

## Scope and inputs

- Job 10 (branch shabbat-reports, `docs/reports/20261211_1815_stance_score_vs_exact.md`): `experiments/stance_score_vs_exact.py`, rows in `~/runs/stance_score_vs_exact_dec3/rows.csv` (5199 stances) and `~/runs/stance_score_vs_exact_shabbat/rows.csv` (5111). Job 10 ran score_stance with calc=None. This report does the same, so it does not see the M532 calc rules (body, home clearance, eagle view with grippers, path-in through the environment).
- Reproduction: all 10,310 rows were scored again with the current `src/stance_score.py`. Pass/fail and hard-rule names match rows.csv in every row (0 mismatches in each run).
- The margins were recomputed in the script rule by rule (value, line, slack = line - value, or value - line for a minimum). The rule names match the score's fail texts for every missed row.
- Exact records: `search/candidates_list.json`, `search/full_check_solutions.json` (accepted pick approaches with the IK points), `search/dryrun_trajectories.json` (pick bin of the dry run), `pedestal_winner.json` (probes), all under `~/runs/layouts30` and `~/runs/layouts30_shabbat`.
- Maps and arm model: `data/reach_map_ext` and `data/stance_score/arm_model.json`, same md5 as the shabbat-reports worktree that Job 10 read.

## Counts (the unit matters)

| run | rows | exact-pass rows | of which score-rejected | exact-pass draws (search) | of which score-rejected |
|---|---|---|---|---|---|
| Dec 3 | 5199 | 24 (11 agreed, 13 missed) | 13 | 7 (3 agreed, 4 missed) | 4 |
| Shabbat | 5111 | 11 (1 agreed, 10 missed) | 10 | 11 (1 agreed, 10 missed) | 10 |

Dec 3's 13 missed rows are 4 draws plus 9 pedestal probes (the same base and heading at other pedestal heights, from the pedestal pass). Their pedestal probes pass or fail with the same stance; the probes are counted as rows here, as in Job 10.

## Per-stance table, Dec 3 (13 rows)

Rule value and line are the score's (margin in the last column is slack, negative = fails by that much). Exact measure is what the exact check measured for the same quantity.

| layout | stance (pedestal m) | rule that rejected it: value vs line | exact check, same quantity | cause |
|---|---|---|---|---|
| 1 | draw 1 (0.141) | approach: best pick corridor 4.4 mm vs 10 mm (slack -5.6 mm) | pick accepted at bins 0 and 11 (corridor 4.4 mm), and at bin 1 (corridor -8.7 mm in the score's geometry) | line too tight |
| 1 | probe 0.1955 | same | same | line too tight |
| 4 | draw 41 (0.193) | voxel: 19.8 % of voxels within 2 cm of the score's pre-grasp unreachable in bin 0 (line 0 %) | exact pre-grasp (standoff 0.12 m, bin 0) solved by IK; its own 2 cm sphere 1.1 % unreachable in bin 0, 0 % in bins 10 and 11 | badly estimated point (score 20 % vs exact 1.1 %); line too tight |
| 4 | probe 0.2217 | voxel 19.2 % | exact point 1.5 % in bin 0 | same |
| 4 | probe 0.2253 | voxel 20.0 % | exact point 1.5 % in bin 0 | same |
| 5 | draw 41 (0.113) | voxel: 100 % in bin 0 (line 0 %) | exact dry run bin 10 (300 deg); exact pre-grasp 0 % in bin 10 | wrong bin |
| 5 | probes 0.1471, 0.1557, 0.0800 | voxel 100 %, 100 %, 100 % (bin 0) | bin 10 at exact point 0 % | wrong bin |
| 9 | draw 25 (0.096) | voxel: 100 % in bin 0 | exact dry run bin 10; exact point 0 % in bin 10 | wrong bin |
| 9 | probes 0.1731, 0.2116, 0.2164 | voxel 100 % (bin 0) | bin 10 at exact point 0 % | wrong bin |

## Per-stance table, Shabbat (10 draws)

| layout | draw | rule that rejected it: value vs line | exact check, same quantity | cause |
|---|---|---|---|---|
| 1 | 31 | approach 4.4 mm vs 10 mm | bins 0 and 11 at 4.4 mm; bin 1 at -15.5 mm; accepted | line too tight |
| 3 | 18 | voxel 100 % in bin 1 | only accepted bin is 11; exact point 0 % in bin 11 | wrong bin |
| 4 | 45 | voxel 66.8 % in bin 0 | accepted bins 10 and 11 (dry run 11); 0 % at exact point | wrong bin |
| 5 | 37 | voxel 2.6 % in bin 0 | accepted bin 10 (dry run 10); 0 % at exact point | wrong bin |
| 7 | 88 | voxel 0.4 % in bin 2 | accepted bins 0 and 1 (dry run 0); 0 % | wrong bin; the 0 % line is strict for 0.4 % |
| 9 | 2 | voxel 85.4 % in bin 0 | accepted bins 10 and 11 (dry run 10); 0 % | wrong bin |
| 11 | 163 | voxel 100 % in bin 0 | accepted bins 10 and 11; 0 % | wrong bin |
| 14 | 18 | voxel 29.5 % in bin 2; place proxy 0 bins vs 1 | accepted bins 0 and 1 (dry run 0); 0 % | wrong bin; place proxy (see below) |
| 16 | 297 | overext 0.645 m vs 0.630 m (0.95 x 0.663 m); elbow: the target is beyond the arm model's link sum (0.634 m), so no elbow circle | IK solved at 0.645 m (accepted bins 0, 1, 2; dry run bin 1) | badly estimated arm model (0.634 m vs 0.663 m measured reach); overext line too tight |
| 19 | 131 | place proxy 0 bins vs 1 (only rule) | accepted pick bins 0 and 1, 0 % at the pre-grasp; the place window passed, since the draw was accepted (the place record was not read) | place proxy (PROPOSED M533) too strict |

## Per-rule summary

Counts are rows (stances in brackets). Verdict per rule: "badly estimated" = the score's input or geometry differs from the exact check's; "line too tight" = the exact check passes what the line rejects; "wrong" = the score tests something the exact check did not use.

| rule | Dec 3 rows failing | Shabbat rows failing | verdict and evidence |
|---|---|---|---|
| voxel reach (pick, bin `kp`) | 11 (3 stances) | 7 | Wrong bin, 8 Dec 3 rows (layouts 5, 9) and 7 Shabbat rows: the exact check's accepted pick bin (dry run) is not the score's bin, and the exact pre-grasp has 0 % unreachable in the exact bin. Bin 0 is the base-to-beaker direction (M523). Badly estimated point and line too tight, 3 Dec 3 rows (layout 4): score point 20 % vs exact point 1.1 % in the same bin, IK solved at the exact point. Line too tight also shows in Shabbat layout 7 (0.4 %). |
| approach (corridor) | 2 (1 stance) | 1 | Line too tight: best clear corridor 4.4 mm vs 10 mm; the exact check accepted pick approaches with the same corridor values (4.4 mm, and -8.7 mm and -15.5 mm at bin 1). The corridor's hand half-width (palm radius, 84 mm) and margin (10 mm, PROVISIONAL) appear stricter than the full check's own clearance. |
| overext (0.95 x max reach) | 0 | 1 | Line too tight: 0.645 m reached by IK, 15 mm beyond the 0.630 m line. |
| elbow | 0 | 1 | Badly estimated: the arm model link lengths (upper 0.238 m + forearm 0.396 m = 0.634 m) are shorter than the max reach the score uses (0.663 m, M515). Targets between 0.634 and 0.663 m have no elbow circle, so the elbow rule rejects them. |
| place proxy (M533, PROPOSED) | 0 | 2 (1 alone) | Line too tight or wrong for these draws: the proxy finds no approach bin with every place target reachable at 2 cm, but the place window passed in the exact check (draw accepted). M533's own study rejects some passes (4 of 24). |
| reach, camera, view, base room, path-in | 0 | 0 | Never failed for the missed stances. Smallest slack: reach 51 mm (Dec 3), 18 mm (Shabbat); camera 40 % margin (no failures); view margin at least 20.9 % (Dec 3) and 11.4 % (Shabbat), against a 10 % line. Base room has no obstacle in this scene (scene.others is empty), so it cannot fail. |

Note on the elbow slack: when the elbow circle does not exist the score's text has no value; the -1.0 in part_a.json is a placeholder.

## Hand points: routine versus the score (David's question)

The score's `move_targets` (src/stance_score.py:208-223) differ from the routine's `plan_pick` / `plan_place` (src/mpvi_modules.py:322, src/task_points.py pick_waypoints):

- Carry: the score puts the carry point at set-down + 0.10 m (`above`). The routine carries (OVER) at z_carry = max(plate top + 0.525 H + 0.04, grasp + 0.05) = set-down + 0.038 m. The LIFT is at set-down + 0.10 m in both (back_lift_m). The record agrees: the exact check's carry height at layout 4 is 1.1205 m, the formula's value.
- Back-off: the score retreats 0.08 m back toward the robot from the set-down, plus 0.10 m up. The routine's BACK retreats 0.05 m along the place approach at LIFT height.
- Pick: the score's pre-grasp is 0.08 m standoff; the routine's is 0.12 m (PICK_PLACE_CFG standoff_m), and the routine adds an OVER point at bench + 0.20 m.

Rescore with the routine's points (in the script only, `routine_move_targets`). Approximations: the pick direction is the score's d (the exact check's own angle is not used here), the place back-off direction is the stance heading, the pad sits on the beaker's centre line, and the corridors keep the score's own lift and standoff.

| run | class (current) | current pass | with routine points | count |
|---|---|---|---|---|
| Dec 3 | score-reject / exact-pass (missed) | reject | reject | 13 |
| Dec 3 | agree-pass | pass | pass / reject | 6 / 5 |
| Dec 3 | score-pass / exact-fail (false passes) | pass | pass / reject | 10 / 17 |
| Dec 3 | agree-fail | reject | reject / pass | 4847 / 2 |
| Shabbat | score-reject / exact-pass (missed) | reject | reject | 10 |
| Shabbat | agree-pass | pass | pass | 1 |
| Shabbat | score-pass / exact-fail (false passes) | pass | pass / reject | 4 / 6 |
| Shabbat | agree-fail | reject | reject / pass | 4667 / 2 |

Answer: the mismatch does not cause the misses (no miss is rescued). It does matter for false passes: the current points pass 27 (Dec 3) and 10 (Shabbat) stances that the exact check fails, and the routine points reject 17 and 6 of them, while creating 2 and 2 new false passes and 5 new misses (Dec 3, both on layouts 3 and 7, voxel). The false-pass rejections are by the score's own rules at the routine points (mostly voxel and reach), not by the calc rules.

## Sample of never-checked draws (exact check)

NOT RUN. Part B (`--sample`, seeded, 3 draws first for timing) was queued through run_capped (CAP_GB=4). It waited about 50 minutes for memory: two other jobs held the 8 GB budget, and admission also needs MemAvailable >= cap + 1 GB (4.3 GB free at the last checks, so 4 GB could not be admitted). Cancelled at the one-hour limit. Nothing was timed, so no miss-rate interval.

The planned estimate: the Shabbat pool is the 380 score-rejected never-checked draws (of 421; the other 41 are score passes). Sample: 20 seeded (seed 20261213) from the 380, exact check = FullCheck pick (ik) and place groups in the stance_calc study world (the optimizer's exact() call). Pass = both groups pass, which is an upper bound on an exact pass (body, path-in and dry-run not run). Miss rate = exact passes / sample, with a 95 % Wilson interval, scaled to the 380. Command, once memory allows: `SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh <log> python experiments/score_miss_diagnosis.py --sample 20 --seed 20261213` (part B is in the script; its partial file is data/score_miss/part_b_partial.json).

## Options (not chosen; for David)

1. Bin rule: test the voxel rule in all 12 bins (or in the bins the exact check accepts) instead of the base-to-beaker bin only. Would pass Dec 3 layouts 5 and 9 and 7 of the 7 Shabbat voxel rows on the evidence above. Reverses or revisits M523 (the d-bin choice; it was chosen over the corridor angle on 639 labelled stances).
2. Voxel line: test the voxel share at the pre-grasp point itself instead of every voxel within 2 cm (M516). Rescues layout 4 (1.1 % at the exact point).
3. Hand points: keep the score's points, or switch to the routine's (flip table above). Switching needs the pick approach from the score's chosen bin (not d), and the place approach from the place window; both are design choices.
4. Corridor: margin 10 mm and palm half-width 84 mm (M514, M518) against a corridor the full check passes at 4.4 mm and -15.5 mm. Options: lower the corridor margin, or use the full check's own clearance instead of the corridor.
5. Arm model: reconcile the link lengths (0.634 m) with the measured max reach (0.663 m, M515) before the elbow rule is used on far targets.
6. Place proxy (M533, PROPOSED): drop it, relax it, or keep it knowing it rejects accepted draws (2 of 10 Shabbat misses; M533's study showed 4 of 24 passes rejected).
7. Accept the misses: the score is a filter that rejects good stances, so it is not usable to pick the first stance without the exact check.

## Needs a decision

- Options 1 to 7 above. None chosen.
- Whether the corridor rule should be heading-relative. world_corridors computes clearance at world angles and does not use the stance heading; the exact check's approach is heading-relative (approach_unit(heading, k)). The 4.4 mm values here are the score's world-frame corridor at the exact standoff directions (heading + k + 180 deg). Not changed.
- The unit of "misses" for the report to David: Dec 3 is 13 rows or 4 draws; Shabbat is 10 draws (the phrase "10 of 11" refers to Shabbat draws).

## Caveats

- No MuJoCo scene in part A, so the calc rules are not in the scores (as in Job 10). The Dec 3 and Shabbat misses are misses of the score without calc.
- "Exact check accepted" is the candidate's status in the search record (all checks passed). Accepted pick bins come from full_check_solutions (ok pick entries) and dryrun_trajectories (the bin the dry run used).
- Probe rows reuse their base's draw record for the exact measure, because the pedestal changes the IK. Their pass is the probe's own result.
- The voxel shares are read from the score's maps (reach_map_ext, 12 bins). The exact check's own reach test is not in the records; the exact measure here is its IK solution at the exact points, with the map share at those points.
- Elbow -1.0 slack in the JSON is a placeholder for "no circle", not a clearance.
