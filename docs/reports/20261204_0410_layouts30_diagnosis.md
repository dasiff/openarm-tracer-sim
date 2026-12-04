# 30-layout batch: diagnosis

Date: 2026-12-04. Companion report: [20261203_2302_layouts30_batch.md](20261203_2302_layouts30_batch.md).

Read-only diagnosis. Nothing in `src/`, config or tests was changed, and nothing was pushed. The only new files in the repo are this report and its figures. The scripts and intermediate tables are in `~/runs/layouts30_diag/` (outside the repo). The one replay (lean) ran through `experiments/run_capped.sh` with a 4 GB cap and `nice 19`.

## Answers in brief

**1. Why no stance: 23 layouts, not 22.** The batch report counts 22 no-stance layouts. Layout 26 is the 23rd (its outcome is no_stance; it was left out of the 22). Of the 23:

- 5 stop on the 500-failure cap: layouts 2, 8, 13, 16, 17. The cap counts path-in failures and body-check failures together (in each of the five, 500 = path-in + body failures). The stop text "the body-check gate failed 500 times" is therefore misleading; the path-in check is what fills the cap.
- 17 try 50 candidates and none passes the full check plus the dry run: layouts 6, 10, 11, 12, 14, 15, 18, 19, 20, 21, 22, 23, 24, 25, 27, 28, 29.
- Layout 26: no candidate passes the path-in check (0 of 500).

Most rejections are the base's path-in check: 3,648 of 5,140 gate calls (71%). Among the 1,018 full-check rejections, the view check is the largest (714), then home clearance (163) and placed beaker (57). Rule d passes for all 30 layouts with both map sets, so the reach rule explains none of the 23. The two map sets give different stance counts in 26 of 30 layouts.

**2. Base lean during the drive.** The limit is 1.0 deg (`src/task_config.py:369`, `drive_max_lean_deg`). Its comment says it is the pedestal lift test's bound. Decisions-log row M109 is PENDING. Five of the seven drives trip it: layouts 1, 3, 4, 5 and 7, with peaks of 1.00 to 1.06 deg at 32.5 to 35.2 s of simulation time. Each trip lasts 3 to 7 ms above 1 deg (a few physics steps). Each peak falls within about 0.04 s of the end of a contact with a movable stool part (in layout 5, the bench top). The staging then fails at that step (PLAN_FAILED, no retry). Layout 0 (success) peaked at 0.004 deg. Layout 9 also peaked at 0.004 deg; it failed later on a transit stall, which is unrelated to lean.

**3. Shared code changes since 3118d62.** Three files changed. `src/stance_select.py` gained one import line, which matters only on the crash path. `src/full_check.py` gained logging fields and a per-group generator-state copy, which do not change the answers. `src/task_config.py` gained a new `LAYOUT30_CFG` dict that only the layouts30 experiments read. None changes robot motion in a normal run. Details are in section 3.

**4. Pedestal floor with the −0.02 m offset.** The corrected floor is higher than the recorded floor in 8 of the 11 cases, not 9 as an earlier note said. The calculated heights stay below the upper edge for all 7 winners. Nothing was probed.

**Item 5 (rejection records).** Each candidate's rejection lives in its search folder's `candidates_list.json` (one entry per gate call, with a status). `~/runs/layouts30/summary/candidates.csv` is built from those entries: 1,193 rows, one per entry whose status is not `not_checked`. The sampler record in `data/logs/sampler_records/` holds the gate tallies and the drawn candidates. Every layout has one sampler record, and layout 26 has two. The 89 rows in the drawn-minus-calculated table cover only the 7 layouts where a stance was found, because the pedestal pass runs only for those. The 17 candidate-cap layouts (850 full checks) have no pedestal rows. `write_record` was not skipped or failing silently on any other layout: the sampler's finish path wrote each one, and the only failing call (layout 26's first run, a NameError) was fixed in c330531.

**Not settled.** The meaning of "arms out" in the lean message (section 2d), and the yaw rate in layout 5 (section 2c).

## 1. Why no stance

### 1a. Rejections by layout and check

Source: the sampler record (gate tallies, drawn candidates with full-check and dry-run results) and each layout's `result.json`. Gate categories: "path-in" is the base's corridor check; "torso/top" is the openarm body link 0 against the bench top; "arm/hand" is any arm or hand contact with another object. Full-check groups: view, home clearance, placed beaker, body, occlusion, IK, place angle window. "passers" is the number of gate passers the search had (up to 50); "passers undrawn" are passers the search never reached because it stopped at an accepted stance.

| layout | range | gap m | outcome | gate fails | path-in | torso/top | arm/hand | view | home clr | placed beaker | body | occlusion | ik | place angle | other full | dry run | passed | passers | undrawn |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 0.092 | SUCCESS | 48 | 36 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 50 | 49 |
| 1 | 0 | 0.054 | PLAN_FAILED | 6 | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 50 | 49 |
| 2 | 0 | 0.146 | no_stance | 500 | 482 | 12 | 6 | 0 | 5 | 15 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 21 | 0 |
| 3 | 0 | 0.089 | PLAN_FAILED | 3 | 0 | 2 | 1 | 2 | 0 | 0 | 0 | 1 | 1 | 0 | 0 | 1 | 1 | 50 | 44 |
| 4 | 0 | 0.091 | PLAN_FAILED | 5 | 1 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 50 | 49 |
| 5 | 1 | 0.224 | PLAN_FAILED | 9 | 0 | 9 | 0 | 4 | 1 | 0 | 3 | 0 | 0 | 0 | 0 | 2 | 1 | 50 | 39 |
| 6 | 1 | 0.196 | no_stance | 56 | 53 | 3 | 0 | 4 | 33 | 0 | 7 | 0 | 3 | 3 | 0 | 0 | 0 | 50 | 0 |
| 7 | 1 | 0.216 | PLAN_FAILED | 139 | 139 | 0 | 0 | 9 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 0 | 1 | 50 | 36 |
| 8 | 1 | 0.228 | no_stance | 500 | 481 | 9 | 10 | 0 | 4 | 9 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 13 | 0 |
| 9 | 1 | 0.197 | PLAN_FAILED | 6 | 2 | 4 | 0 | 11 | 4 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 1 | 50 | 33 |
| 10 | 2 | 0.333 | no_stance | 4 | 1 | 3 | 0 | 36 | 7 | 0 | 1 | 1 | 4 | 1 | 0 | 0 | 0 | 50 | 0 |
| 11 | 2 | 0.264 | no_stance | 149 | 144 | 5 | 0 | 34 | 13 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 | 50 | 0 |
| 12 | 2 | 0.275 | no_stance | 38 | 31 | 1 | 6 | 17 | 10 | 0 | 3 | 10 | 10 | 0 | 0 | 0 | 0 | 50 | 0 |
| 13 | 2 | 0.266 | no_stance | 500 | 499 | 1 | 0 | 1 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 3 | 0 |
| 14 | 2 | 0.317 | no_stance | 1 | 0 | 1 | 0 | 28 | 6 | 1 | 1 | 8 | 0 | 6 | 0 | 0 | 0 | 50 | 0 |
| 15 | 3 | 0.394 | no_stance | 2 | 1 | 1 | 0 | 40 | 8 | 0 | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 16 | 3 | 0.36 | no_stance | 500 | 500 | 0 | 0 | 36 | 4 | 7 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 47 | 0 |
| 17 | 3 | 0.445 | no_stance | 500 | 499 | 1 | 0 | 35 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 43 | 0 |
| 18 | 3 | 0.43 | no_stance | 0 | 0 | 0 | 0 | 39 | 7 | 0 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 19 | 3 | 0.357 | no_stance | 194 | 192 | 2 | 0 | 39 | 6 | 0 | 2 | 0 | 2 | 1 | 0 | 0 | 0 | 50 | 0 |
| 20 | 4 | 0.479 | no_stance | 38 | 38 | 0 | 0 | 49 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 21 | 4 | 0.531 | no_stance | 7 | 0 | 2 | 5 | 45 | 3 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 22 | 4 | 0.463 | no_stance | 10 | 10 | 0 | 0 | 47 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 23 | 4 | 0.466 | no_stance | 9 | 0 | 2 | 7 | 39 | 5 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 24 | 4 | 0.52 | no_stance | 4 | 0 | 1 | 3 | 42 | 5 | 0 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 25 | 5 | 0.557 | no_stance | 18 | 0 | 1 | 17 | 31 | 9 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 26 | 5 | 0.579 | no_stance | 500 | 500 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 27 | 5 | 0.594 | no_stance | 15 | 0 | 1 | 14 | 38 | 7 | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 28 | 5 | 0.562 | no_stance | 40 | 39 | 0 | 1 | 46 | 3 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| 29 | 5 | 0.587 | no_stance | 12 | 0 | 3 | 9 | 42 | 7 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 50 | 0 |
| total |  |  |  | 3813 | 3648 | 86 | 79 | 714 | 163 | 57 | 28 | 23 | 20 | 13 | 0 | 3 | 7 | 1327 | 299 |

Totals by gap range (the six ranges of `LAYOUT30_CFG`, gap from the edge of the beaker to the edge of the hotplate):

| range | gap m | layouts | no-stance | gate fails | path-in | torso/top | arm/hand | view | home clr | placed beaker | body | occlusion | ik | place angle | other full | dry run | passed | passers | undrawn |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0.05 to 0.15 | 5 | 1 | 562 | 519 | 36 | 7 | 2 | 5 | 15 | 1 | 1 | 1 | 0 | 0 | 1 | 4 | 221 | 191 |
| 1 | 0.20 to 0.23 | 5 | 2 | 710 | 675 | 25 | 10 | 28 | 44 | 9 | 11 | 2 | 3 | 3 | 0 | 2 | 3 | 213 | 108 |
| 2 | 0.26 to 0.33 | 5 | 5 | 692 | 675 | 11 | 6 | 116 | 38 | 1 | 6 | 19 | 14 | 9 | 0 | 0 | 0 | 203 | 0 |
| 3 | 0.36 to 0.45 | 5 | 5 | 1196 | 1192 | 4 | 0 | 189 | 33 | 7 | 7 | 1 | 2 | 1 | 0 | 0 | 0 | 240 | 0 |
| 4 | 0.46 to 0.53 | 5 | 5 | 68 | 48 | 5 | 15 | 222 | 17 | 8 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 250 | 0 |
| 5 | 0.56 to 0.59 | 5 | 5 | 585 | 539 | 5 | 41 | 157 | 26 | 17 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 200 | 0 |

The 299 undrawn passers are all in the 7 layouts that found a stance (49+49+44+49 in ranges 0–1 for layouts 0, 1, 3, 4 and 39+36+33 for layouts 5, 7, 9). The search stops at the first accepted candidate, so those were never checked.

Totals by object depth from the usable bench edge (10 cm bins). A candidate's rejection is not recorded against a particular object, so the rejection counts cannot be split by depth. The table counts the objects in each bin, and how many of those objects belong to a no-stance layout:

| depth from usable edge (cm) | beaker objects | of which no-stance | hotplate objects | of which no-stance |
|---|---|---|---|---|
| 0-10 | 7 | 6 | 0 | 0 |
| 10-20 | 11 | 10 | 12 | 12 |
| 20-30 | 7 | 4 | 10 | 8 |
| 30-40 | 4 | 3 | 3 | 2 |
| 40-50 | 1 | 0 | 3 | 0 |
| 50-60 | 0 | 0 | 2 | 1 |
| 60+ | 0 | 0 | 0 | 0 |

### 1b. Candidate that passed (7 layouts)

Draw rank is the candidate's place in the score-ordered list of 50 (1 = first drawn). Logger number is the candidate's number in the search folder's `candidates_list.json`.

| layout | draw rank (of 50) | logger number | x m | y m | heading deg | pedestal m | score |
|---|---|---|---|---|---|---|---|
| 0 | 1 | 90 | -1.1335 | 0.852 | -120.39 | 0.1358 | 3.449 |
| 1 | 1 | 1 | -0.6622 | 0.8614 | -112.79 | 0.141 | 3.475 |
| 3 | 6 | 22 | -0.5792 | -1.0225 | 84.95 | 0.2112 | 3.26 |
| 4 | 1 | 41 | -1.2016 | -0.859 | 53.51 | 0.1934 | 3.321 |
| 5 | 11 | 41 | -1.0965 | -0.852 | 50.91 | 0.1128 | 2.265 |
| 7 | 14 | 97 | -1.6449 | -0.9902 | 76.71 | 0.1005 | 2.863 |
| 9 | 17 | 25 | 0.9747 | 0.9859 | -108.23 | 0.0961 | 2.611 |

### 1c. Rule d recheck (all 30 layouts, both map sets)

Rule d was recomputed for all 30 layouts with `data/reach_map` (search maps) and `data/reach_map_before_bench` (before-bench maps). Every layout passes with both sets, so no layout fails rule d and none of the 23 no-stance layouts is explained by it.

The two map sets differ. `data/reach_map_before_bench` (restamped 2026-10-22 for the neck removal) was built with the neck still as an obstacle. Over the left-arm voxel bins compared, the before-bench set reaches fewer voxels in total, but each set reaches voxels the other does not:

| quantity (left arm, 12 voxel bins) | voxels |
|---|---|
| reached, search maps (data/reach_map) | 1936359 |
| reached, before-bench maps (data/reach_map_before_bench) | 1876638 |
| reached by both | 1857343 |
| reached by search maps only | 79016 |
| reached by before-bench maps only | 19295 |

The stance counts differ between the sets in 26 of 30 layouts (table E).

| layout | range | gap m | beaker depth cm | hotplate depth cm | outcome | stances (search maps) | stances (before-bench maps) | rule d (search) | rule d (before-bench) |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 0 | 0.092 | 43.5 | 43.3 | SUCCESS | 43 | 42 | pass | pass |
| 1 | 0 | 0.054 | 36.9 | 43.1 | PLAN_FAILED | 51 | 58 | pass | pass |
| 2 | 0 | 0.146 | 33.4 | 13.1 | no_stance | 101 | 105 | pass | pass |
| 3 | 0 | 0.089 | 11.3 | 22.7 | PLAN_FAILED | 1133 | 1152 | pass | pass |
| 4 | 0 | 0.091 | 20.9 | 42.5 | PLAN_FAILED | 379 | 380 | pass | pass |
| 5 | 1 | 0.224 | 21.2 | 52.5 | PLAN_FAILED | 41 | 46 | pass | pass |
| 6 | 1 | 0.196 | 20.6 | 52.7 | no_stance | 3 | 2 | pass | pass |
| 7 | 1 | 0.216 | 28.3 | 24.2 | PLAN_FAILED | 174 | 151 | pass | pass |
| 8 | 1 | 0.228 | 37.4 | 17.7 | no_stance | 1 | 1 | pass | pass |
| 9 | 1 | 0.197 | 9.9 | 34.5 | PLAN_FAILED | 472 | 507 | pass | pass |
| 10 | 2 | 0.333 | 18.6 | 36.3 | no_stance | 62 | 74 | pass | pass |
| 11 | 2 | 0.264 | 6.6 | 26.9 | no_stance | 420 | 444 | pass | pass |
| 12 | 2 | 0.275 | 28.8 | 24.5 | no_stance | 86 | 75 | pass | pass |
| 13 | 2 | 0.266 | 20.1 | 15.6 | no_stance | 137 | 164 | pass | pass |
| 14 | 2 | 0.317 | 31.4 | 22.6 | no_stance | 22 | 22 | pass | pass |
| 15 | 3 | 0.394 | 14.2 | 24.9 | no_stance | 3 | 3 | pass | pass |
| 16 | 3 | 0.36 | 11.9 | 19.4 | no_stance | 6 | 6 | pass | pass |
| 17 | 3 | 0.445 | 19.1 | 21.3 | no_stance | 4 | 2 | pass | pass |
| 18 | 3 | 0.43 | 9.2 | 32.6 | no_stance | 61 | 47 | pass | pass |
| 19 | 3 | 0.357 | 11.2 | 24.5 | no_stance | 17 | 16 | pass | pass |
| 20 | 4 | 0.479 | 22.6 | 24.7 | no_stance | 2 | 1 | pass | pass |
| 21 | 4 | 0.531 | 14.0 | 19.5 | no_stance | 5 | 2 | pass | pass |
| 22 | 4 | 0.463 | 14.5 | 14.6 | no_stance | 42 | 32 | pass | pass |
| 23 | 4 | 0.466 | 14.6 | 14.3 | no_stance | 41 | 29 | pass | pass |
| 24 | 4 | 0.52 | 14.3 | 22.7 | no_stance | 5 | 3 | pass | pass |
| 25 | 5 | 0.557 | 9.2 | 13.1 | no_stance | 17 | 13 | pass | pass |
| 26 | 5 | 0.579 | 8.9 | 12.7 | no_stance | 10 | 7 | pass | pass |
| 27 | 5 | 0.594 | 10.1 | 17.2 | no_stance | 2 | 1 | pass | pass |
| 28 | 5 | 0.562 | 7.2 | 13.8 | no_stance | 16 | 10 | pass | pass |
| 29 | 5 | 0.587 | 6.6 | 19.6 | no_stance | 6 | 3 | pass | pass |

### 1d. The five body-gate-cap layouts and layout 26: what blocks the base

The path-in check of each candidate is the base's corridor test: the base footprint swept from the candidate spot to the approach, checked against the furniture base layer (`src/furniture_map.py`, base band 0.0 to 0.43 m). The table lists what each failed spot hits, from the geometry test (`~/runs/layouts30_diag/geom_check.py`). A spot can hit more than one obstacle, so the hit counts overlap.

| layout | stop | path-in failures | geometry hits (spots, overlapping) | spots with no hit | body-gate failures | body-gate pairs | picture |
|---|---|---|---|---|---|---|---|
| 2 | 500 cap (path-in + body) | 482 | bin_body 474, bench_leg_fl 169 | 7 | 18 | body_link0 vs bench_top 12; left_left_finger vs task_hotplate_top_plate 5; right_right_finger vs task_hotplate_top_plate 1 | 20261204_0410_layouts30_diagnosis_files/layout_02_pathin_topdown.png |
| 8 | 500 cap (path-in + body) | 481 | bench_leg_bl 481 | 0 | 19 | body_link0 vs bench_top 9; left_left_finger vs task_hotplate_top_plate 7; left_right_finger vs task_hotplate_top_plate 1; left_link6 vs task_hotplate_top_plate 1; right_right_finger vs task_hotplate_top_plate 1 | 20261204_0410_layouts30_diagnosis_files/layout_08_pathin_topdown.png |
| 13 | 500 cap (path-in + body) | 499 | bench_leg_bl 499 | 0 | 1 | body_link0 vs bench_top 1 | 20261204_0410_layouts30_diagnosis_files/layout_13_pathin_topdown.png |
| 16 | 500 cap (path-in + body) | 500 | bench_leg_fl 499, bin_body 36 | 1 | 0 | none | 20261204_0410_layouts30_diagnosis_files/layout_16_pathin_topdown.png |
| 17 | 500 cap (path-in + body) | 499 | stool_base_4 467, stool_base_2 221, stool_post 54, stool_base_1 43, stool_base_3 43 | 4 | 1 | body_link0 vs bench_top 1 | 20261204_0410_layouts30_diagnosis_files/layout_17_pathin_topdown.png |
| 26 | no path-in pass (clear-path stop) | 500 | bin_body 500, bench_leg_fl 112 | 0 | 0 | none | 20261204_0410_layouts30_diagnosis_files/layout_26_pathin_topdown.png |

The geometry test agrees with the map check on 2,949 of the 2,961 spots of these six layouts (99.6%). The 12 spots it does not explain are 7 in layout 2, 1 in layout 16 and 4 in layout 17.

Pictures (top-down, sampling region, rejected spots and what they hit):

- Layout 2: `20261204_0410_layouts30_diagnosis_files/layout_02_pathin_topdown.png`
- Layout 8: `20261204_0410_layouts30_diagnosis_files/layout_08_pathin_topdown.png`
- Layout 13: `20261204_0410_layouts30_diagnosis_files/layout_13_pathin_topdown.png`
- Layout 16: `20261204_0410_layouts30_diagnosis_files/layout_16_pathin_topdown.png`
- Layout 17: `20261204_0410_layouts30_diagnosis_files/layout_17_pathin_topdown.png`
- Layout 26: `20261204_0410_layouts30_diagnosis_files/layout_26_pathin_topdown.png`

## 2. Base lean during the drive

### 2a. Where the limit is set

- Value: `drive_max_lean_deg = 1.0` in `src/task_config.py:369` (unit: degrees; the base's tilt while it drives with the arms out).
- Decisions log: row M109 (`docs/mpvi_decisions.md:121`) covers the undocumented STAGING_CFG settings and is marked PENDING. The config comment reads "[row M109 PENDING David: no decision recorded]". No decision row records the value.
- Stated reason (config comment): the pedestal lift test's bound, `experiments/pedestal_lift_test.py`. The value was not derived for the drive.
- Check: `src/staging_source.py:884`. In phases DRIVE and CREEP_IN the lean is read every tick (`lean_deg()`, the tilt of `base_link`). Above the limit, `fail()` stops the stage.
- What the episode does on a trip: the stage fails (the message is `DRIVE: the base leans X deg with the arms out (limit 1.0 deg)`), the plan stops with PLAN_FAILED, and a navigation step is not retried ("no operator present").

### 2b. The seven drives

Source: replay of each recording to the end of its DRIVE phase (`~/runs/layouts30_diag/lean_drive.py`, read-only hook on every physics step, 750 Hz). "Trip" means the physics-step peak is above 1.0 deg. Speed is the forward component of the base's world velocity along its heading; yaw rate is about the vertical axis. Arm deviation is the largest absolute joint difference from the home pose (`src/task_config.py` `home_q_left` and `home_q_right`, row M080), in degrees, over the whole drive. Beaker height is the beaker body's z: 0.9598 m in all seven drives and unchanged through DRIVE, so the beaker was not held while the base drove.

| layout | outcome | peak lean deg | peak time s (sim) | time above 1 deg s | forward speed at peak m/s | accel at peak m/s2 | yaw rate at peak rad/s | max |yaw rate| rad/s | max forward speed m/s | pedestal m | arm dev left deg (max) | arm dev right deg (max) | beaker z m | distance to peak m | base contacts in DRIVE (end time, s) | doing at peak |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | SUCCESS | 0.0041 | 29.10 | 0.000 | 0.299 | 0.016 | 0.001 | 0.404 | 0.306 | 0.136 | 0.3 | 0.4 | 0.9598 | 1.28 | stool_base_2 30.58-30.60 s | near steady straight travel |
| 1 | PLAN_FAILED | 1.0074 | 33.38 | 0.007 | 0.258 | -0.046 | 0.006 | 0.403 | 0.307 | 0.141 | 1.6 | 5.2 | 0.9598 | 2.43 | stool_base_3 29.65-33.38 s; stool_base_1 30.22-32.12 s; stool_base_3 33.39-33.39 s | braking |
| 3 | PLAN_FAILED | 1.0020 | 32.67 | 0.003 | 0.287 | -0.008 | -0.011 | 0.404 | 0.306 | 0.211 | 4.9 | 1.8 | 0.9598 | 2.25 | stool_base_3 29.64-31.33 s; stool_base_1 29.91-32.67 s; stool_post 31.84-32.35 s; stool_base_1 32.68-32.68 s | near steady straight travel |
| 4 | PLAN_FAILED | 1.0025 | 32.48 | 0.005 | 0.286 | 0.034 | 0.005 | 0.404 | 0.306 | 0.193 | 2.1 | 2.1 | 0.9598 | 2.27 | stool_base_3 29.27-32.48 s; stool_base_1 29.65-32.10 s; stool_post 31.75-32.48 s; stool_post 32.49-32.49 s; stool_base_3 32.49-32.49 s | speeding up |
| 5 | PLAN_FAILED | 1.0590 | 35.19 | 0.004 | 0.252 | -0.303 | 0.248 | 0.404 | 0.319 | 0.113 | 82.5 | 70.9 | 0.9598 | 2.81 | stool_base_3 30.13-35.15 s; stool_base_1 30.49-35.15 s; stool_post 33.39-35.12 s; bench_top 35.11-35.19 s; bench_top 35.19-35.19 s | turning / braking |
| 7 | PLAN_FAILED | 1.0049 | 32.98 | 0.007 | 0.291 | -0.394 | 0.007 | 0.404 | 0.306 | 0.101 | 1.7 | 3.9 | 0.9598 | 2.18 | stool_base_3 30.10-32.98 s; stool_base_1 30.59-31.55 s; stool_post 32.15-32.40 s; stool_base_3 32.99-32.99 s | braking |
| 9 | PLAN_FAILED | 0.0038 | 31.70 | 0.000 | 0.298 | 0.032 | -0.000 | 0.404 | 0.306 | 0.096 | 0.2 | 0.2 | 0.9598 | 1.55 | none | speeding up |

Layout 9's failure is a transit stall, not lean: "STALL: UP (transit): the hand has stopped for 2.0 s, 53.1 mm from its waypoint". Its peak lean (0.004 deg) is far below the limit.

### 2c. Picture

Lean against time from the start of DRIVE for all seven drives, with the 1.0 deg line: `20261204_0410_layouts30_diagnosis_files/lean_vs_time_drive.png`.

What the table shows:

- Each trip is a single brief excursion: 3 to 7 ms above 1 deg, then back under.
- Each trip peak is within about 0.04 s of the end of the last recorded contact of the base with a movable stool part (stool_base_1/2/3/4, stool_post), or of the bench top in layout 5. The clearance watch does not see these contacts: it excludes free-joint bodies (`src/staging_source.py:496` to `504`), and the stool parts are movable, so, as far as I read the code, only the lean check catches them.
- Layout 5 is different in two ways. Its arms are far from the home pose at the peak (83° left, 71° right), and the base yaws at 0.25 rad/s at the peak while the logged command is 0.01 rad/s. Neither is explained here.
- Speed at the peak is 0.25 to 0.29 m/s. At the peak, layouts 0 and 3 are near steady travel, layouts 1, 5 and 7 are braking (layout 5 is also turning), and layout 4 is speeding up.

### 2d. "Arms out"

The lean message says "with the arms out". The code uses the phrase for the DRIVE and CREEP_IN checks (`src/staging_source.py:25`, `882`, `885`), but I did not find a definition of the arm pose it refers to. In the six drives other than layout 5, the largest arm joint deviation from the home pose is 5.21 degrees or less, so in those drives "arms out" does not mean the arms are far from home. Layout 5 is the exception (83° and 71°). Pedestal height at the drive is 0.10 to 0.21 m in the trips.

### 2e. Correlation with peak lean (n = 7)

Pearson correlation between peak lean and each quantity, all seven drives. Caveat: the two non-trip drives (layouts 0 and 9) are the two shortest, so the drive distance and stool contact count mostly separate trips from non-trips. With seven points these are not evidence of a cause.

| quantity | correlation with peak lean (n = 7) |
|---|---|
| pedestal height (m) | +0.37 |
| distance driven to peak (m) | +0.92 |
| forward speed at peak (m/s) | -0.63 |
| yaw rate at peak (rad/s) | +0.33 |
| largest arm deviation at peak (deg) | +0.35 |
| number of stool contacts in DRIVE | +0.90 |

## 3. Shared code changes since 3118d62

Diff range: `git diff 3118d62 HEAD -- src/stance_select.py src/full_check.py src/task_config.py`. Commits: c330531 (stance_select), abcd853 and b8e101a (full_check), fa7faa8, 555cebd and 403daab (task_config).

| File | Change | Why | Effect on robot behaviour |
|---|---|---|---|
| `src/stance_select.py` (c330531) | +1 line: `from src.stance_sampling import write_record` inside `apply_stance_selection` (~line 430). The clear-path stop (~line 584) calls `write_record` | The clear-path stop called `write_record` without importing it: a NameError in layout 26's first run | Normal output unchanged. Only the clear-path stop differs: before, it raised; now it writes its record and stops. This is pipeline code, not a measurement script, but the change only affects a path that used to crash |
| `src/full_check.py` (abcd853 M400, b8e101a WIP) | `check()` takes an optional `rng_state` (default None, so unchanged); `mark(name)` copies the generator state at the start of each group of a whole check (deep copy, does not advance it); `_log_computed` adds `group_generator_state_before`, `group_measured` and `place_window` to the check log | Logging, so a group can be replayed from the state the whole check had (for `experiments/stance_failure_replay.py`) | Check answers unchanged. Each full check now makes one deep copy per group and writes three more fields to the stance log when the log is on. This runs in the pipeline too, so it is a small cost, not a change in motion |
| `src/task_config.py` (fa7faa8, 555cebd, 403daab) | +37 lines at the end of the file: new `LAYOUT30_CFG` dict. No existing key changed | Layout batch settings (seed, gap rules, runner caps) | None. Only `experiments/layouts30_*.py` read it (grep: no `src/` module reads it) |

## 4. Pedestal floor, corrected (calculation only)

Method (`~/runs/layouts30_diag/pedestal_floor_corrected.py`): clearance is evaluated with the full check's home-clearance function on a 5 mm grid from 0.03 to 0.25 m, for the 7 winners and the 4 rejected candidates that have a recorded floor. The recorded floor is the lowest grid height that clears (0.05 to 0.25 m). The corrected floor is the lowest height h whose offset height h − 0.02 m clears. The corrected calculated height is the larger of the a8 best height and the corrected floor, as in the batch. No simulation and no probe.

| kind | layout | candidate | drawn m | floor recorded m | floor corrected m (h - 0.02) | change m | best (a8) m | calc recorded m | calc corrected m | upper edge m | drawn - calc recorded | drawn - calc corrected |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| winner | 0 | 90 | 0.1358 | 0.060 | 0.080 | 0.020 | 0.050 | 0.060 | 0.080 | 0.1750 | 0.076 | 0.056 |
| winner | 1 | 1 | 0.1410 | 0.055 | 0.075 | 0.020 | 0.050 | 0.055 | 0.075 | 0.1955 | 0.086 | 0.066 |
| winner | 3 | 22 | 0.2112 | 0.105 | 0.125 | 0.020 | 0.060 | 0.105 | 0.125 | 0.2366 | 0.106 | 0.086 |
| rejected | 3 | 36 | 0.1485 | 0.050 | 0.050 | 0.000 | 0.050 | 0.050 | 0.050 | none | 0.098 | 0.098 |
| winner | 4 | 41 | 0.1934 | 0.110 | 0.130 | 0.020 | 0.115 | 0.115 | 0.130 | 0.2253 | 0.078 | 0.063 |
| winner | 5 | 41 | 0.1128 | 0.060 | 0.080 | 0.020 | 0.080 | 0.080 | 0.080 | 0.1557 | 0.033 | 0.033 |
| rejected | 5 | 34 | 0.0515 | 0.060 | 0.080 | 0.020 | 0.050 | 0.060 | 0.080 | none | -0.009 | -0.029 |
| winner | 7 | 97 | 0.1005 | 0.050 | 0.050 | 0.000 | 0.050 | 0.050 | 0.050 | 0.1800 | 0.051 | 0.051 |
| rejected | 7 | 43 | 0.0629 | 0.070 | 0.090 | 0.020 | 0.050 | 0.070 | 0.090 | none | -0.007 | -0.027 |
| winner | 9 | 25 | 0.0961 | 0.050 | 0.050 | 0.000 | 0.085 | 0.085 | 0.085 | 0.2164 | 0.011 | 0.011 |
| rejected | 9 | 16 | 0.0766 | 0.060 | 0.080 | 0.020 | 0.060 | 0.060 | 0.080 | none | 0.017 | -0.003 |

Reading the table: for the 11 candidates the corrected floor is higher by 0.02 m in 8 cases and unchanged in 3 (layouts 3 rejected, 7 winner, 9 winner). Every winner's corrected calculated height lies below its upper edge, so the offset does not move any winner past its own limit. The drawn height is above the corrected calculated height in every winner.

## 5. Item 5: candidate counts and rejection records

### 5a. Where the rows come from

- Search folder `candidates_list.json`: written by `StanceSearchLogger` (`src/stance_search_logging.py`), one entry per gate call. Status values: `rejected_body_check`, `rejected_full_check`, `rejected_dry_run`, `accepted`, `not_checked`. Path-in gate failures and gate passers the search never drew are `not_checked`.
- `~/runs/layouts30/summary/candidates.csv` (1,193 data rows): written by `experiments/layouts30_summary.py` (about lines 205 to 224) from the entries whose status is not `not_checked`. It does not read the runner's own log.
- Sampler record `data/logs/sampler_records/sampler_<caller>_<seed>_<stamp>.json`: written by `write_record` (`src/stance_sampling.py:167`) from `_finish_gen` / `_finish` in `src/edge_sampling.py`. It holds the gate tallies (`gate_pairs`), the drawn candidates (`draws`) and the stop text. The directory holds 295 records from all runs; the batch uses one per search folder.

### 5b. Was `write_record` called, skipped or failing silently?

- Every layout except 26 has one sampler record, written by the sampler's finish path. The clear-path call (`stance_select.py` ~584) needs zero path-in passes, which only layout 26 has, so on the other 29 layouts it was never reached and could not fail.
- Layout 26 had two records. Its first run raised a NameError at that call after the sampler had already written a record with gate-cap text; the rerun, after c330531, wrote the clear-path text. `summary` reads the later record (timestamp). Both files are in the sampler records directory.
- No silent failure was found.

### 5c. Why the drawn-minus-calculated table has 89 rows

The 17 candidate-cap layouts each tried 50 full checks (850 in total; all rejected). The pedestal pass (`experiments/layouts30_pedestal.py`, `calc_all`) runs only for layouts where a stance was found, because it needs a winner to start from. It writes rows only for entries whose status is not `not_checked`. The 89 rows are therefore the status-not-`not_checked` entries of the 7 stance layouts: 13 + 7 + 9 + 5 + 20 + 14 + 21. The batch report's section 10 ("every checked candidate") overstates this coverage.

### 5d. Table: candidates tried and records found

Candidates tried = gate passers that reached a full check (full-check rejections, dry-run rejections and accepted). Records found = rows in `candidates.csv` (entries with a status) and sampler records in the search folder. Gate calls = entries in `candidates_list.json`.

| layout | outcome | gate calls (candidates_list entries) | body-check rejected | full-check rejected | dry-run rejected | accepted | not_checked (path-in fails + undrawn) | full checks run | rows in candidates.csv | sampler records | pedestal rows |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | SUCCESS | 98 | 12 | 0 | 0 | 1 | 85 | 1 | 13 | 1 | 13 |
| 1 | PLAN_FAILED | 56 | 6 | 0 | 0 | 1 | 49 | 1 | 7 | 1 | 7 |
| 2 | no_stance | 521 | 18 | 21 | 0 | 0 | 482 | 21 | 39 | 1 | 0 |
| 3 | PLAN_FAILED | 53 | 3 | 4 | 1 | 1 | 44 | 6 | 9 | 1 | 9 |
| 4 | PLAN_FAILED | 55 | 4 | 0 | 0 | 1 | 50 | 1 | 5 | 1 | 5 |
| 5 | PLAN_FAILED | 59 | 9 | 8 | 2 | 1 | 39 | 11 | 20 | 1 | 20 |
| 6 | no_stance | 106 | 3 | 50 | 0 | 0 | 53 | 50 | 53 | 1 | 0 |
| 7 | PLAN_FAILED | 189 | 0 | 13 | 0 | 1 | 175 | 14 | 14 | 1 | 14 |
| 8 | no_stance | 513 | 19 | 13 | 0 | 0 | 481 | 13 | 32 | 1 | 0 |
| 9 | PLAN_FAILED | 56 | 4 | 16 | 0 | 1 | 35 | 17 | 21 | 1 | 21 |
| 10 | no_stance | 54 | 3 | 50 | 0 | 0 | 1 | 50 | 53 | 1 | 0 |
| 11 | no_stance | 199 | 5 | 50 | 0 | 0 | 144 | 50 | 55 | 1 | 0 |
| 12 | no_stance | 88 | 7 | 50 | 0 | 0 | 31 | 50 | 57 | 1 | 0 |
| 13 | no_stance | 503 | 1 | 3 | 0 | 0 | 499 | 3 | 4 | 1 | 0 |
| 14 | no_stance | 51 | 1 | 50 | 0 | 0 | 0 | 50 | 51 | 1 | 0 |
| 15 | no_stance | 52 | 1 | 50 | 0 | 0 | 1 | 50 | 51 | 1 | 0 |
| 16 | no_stance | 547 | 0 | 47 | 0 | 0 | 500 | 47 | 47 | 1 | 0 |
| 17 | no_stance | 543 | 1 | 43 | 0 | 0 | 499 | 43 | 44 | 1 | 0 |
| 18 | no_stance | 50 | 0 | 50 | 0 | 0 | 0 | 50 | 50 | 1 | 0 |
| 19 | no_stance | 244 | 2 | 50 | 0 | 0 | 192 | 50 | 52 | 1 | 0 |
| 20 | no_stance | 88 | 0 | 50 | 0 | 0 | 38 | 50 | 50 | 1 | 0 |
| 21 | no_stance | 57 | 7 | 50 | 0 | 0 | 0 | 50 | 57 | 1 | 0 |
| 22 | no_stance | 60 | 0 | 50 | 0 | 0 | 10 | 50 | 50 | 1 | 0 |
| 23 | no_stance | 59 | 9 | 50 | 0 | 0 | 0 | 50 | 59 | 1 | 0 |
| 24 | no_stance | 54 | 4 | 50 | 0 | 0 | 0 | 50 | 54 | 1 | 0 |
| 25 | no_stance | 68 | 18 | 50 | 0 | 0 | 0 | 50 | 68 | 1 | 0 |
| 26 | no_stance | 500 | 0 | 0 | 0 | 0 | 500 | 0 | 0 | 2 | 0 |
| 27 | no_stance | 65 | 15 | 50 | 0 | 0 | 0 | 50 | 65 | 1 | 0 |
| 28 | no_stance | 90 | 1 | 50 | 0 | 0 | 39 | 50 | 51 | 1 | 0 |
| 29 | no_stance | 62 | 12 | 50 | 0 | 0 | 0 | 50 | 62 | 1 | 0 |
| total |  | 5140 | 165 | 1018 | 3 | 7 | 3947 | 1028 | 1193 | 31 | 89 |

## Corrections to earlier notes

- The batch report's "22 no-stance" omits layout 26: the count is 23.
- The batch report's section 10 says "every checked candidate": only 89 of the 1,193 checked rows are in the pedestal table, and only for the 7 stance layouts.
- The earlier pedestal note said the offset raises the floor in 9 of 11 cases. The data say 8 of 11.
- An earlier draft of the item 5 table had a column "records with a failing check" whose totals do not reconcile with the candidate list. It is replaced by table 5d, which comes from `candidates_list.json` directly.
- `~/runs/layouts30_diag/geom_check.json`: the `validation.agree` field is never incremented and reads 0. The per-layout `agree_geometry_vs_map` values are correct (they give 2,949 of 2,961).
- `~/runs/layouts30_diag/reject_tables.py` picks the latest sampler record by file-name string (seed first), not by time. The 30 results are unaffected because only layout 26 has two records and the string order picks the rerun, as the timestamp does. `geom_check.py` picks by timestamp.
- The batch's stop text "the body-check gate failed 500 times" counts path-in failures too (section 1a).

## Open for David

1. M109 and `drive_max_lean_deg = 1.0`: decide the drive lean limit (value, and whether the lift test's bound applies to driving). Five of seven drives trip it.
2. Reach maps: rule d and the base band use `data/reach_map_before_bench`; the pipeline uses `data/reach_map`. The two sets give different stance counts in 26 of 30 layouts.
3. Calculated pedestal floor ignores the −0.02 m offset (section 4).
4. Stool parts are free-joint bodies and are excluded from the clearance watch (`src/staging_source.py:496` to `504`). Only the lean check sees their contact. Decide whether they should be watched.
5. "Arms out": define the arm pose the DRIVE and CREEP_IN lean check refers to (section 2d).
6. Layout 5: the yaw rate at the lean peak (0.25 rad/s) does not match the logged command (0.01 rad/s), and its arms are 71° to 83° from home at that time.
7. Section 10 wording in the committed batch report (see Corrections).

## Files

- This report: `docs/reports/20261204_0410_layouts30_diagnosis.md`
- Figures: `docs/reports/20261204_0410_layouts30_diagnosis_files/` (lean_vs_time_drive.png; layout_02, 08, 13, 16, 17, 26 _pathin_topdown.png)
- Scripts and tables (outside the repo): `~/runs/layouts30_diag/` (reject_tables.py, reject_by_layout.csv, reject_summary.json, chosen_candidates.csv, lean_drive.py, lean_analysis.py, lean_summary.json, lean_correlation_rows.json, geom_check.py, geom_check.json, pedestal_floor_corrected.py, pedestal_floor_corrected.json, item5_table.md)
