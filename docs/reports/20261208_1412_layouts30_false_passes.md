# 30-layout batch (Dec 8): the seven false passes and the no-stance rejections

Written for: David (camera-head neck task, item 6 of his answers of 2026-12-08).

Scope: read-only. Nothing in `src/`, `experiments/` or the config was changed. The 30-layout batch of Dec 8 ran code `1daced1` from `~/runs/layouts30_neck/code` (layout file `layouts30_seed20261203.json`). The Dec 3 batch ran code `c330531` from `~/runs/layouts30`. The Dec 3 numbers are the ones in the Dec 4 diagnosis (`20261204_0410_layouts30_diagnosis.md`). Scripts and tables are in `~/runs/layouts30_diag/` (outside the repo).

## 1. Answer in brief

- The seven false passes are layouts 0, 1, 3, 4, 5, 7 and 11. All seven stop at the same place: segment 1 of 3 ("Go to the bench with the beaker and the hotplate"), the DRIVE phase of navigation, at the base clearance watch. The message is `DRIVE: clearance too small (base X mm, arms Y mm; minimums 50 / 30 mm)`, with X between 40.9 and 49.7 mm.
- Cause, in the Dec 4 categories: **stool**, 7 of 7. Stall: 0. Other: 0. The planner measures the base against the stool's bounding box, while the simulator's stool parts are 140 mm or more away. The lean check did not trip in any of the seven (peak 0.003 to 0.004 deg). This is not the Dec 4 lean failure.
- The Dec 8 batch report labels all seven "drive (navigation), other (PLAN_FAILED)". That label is wrong. `layouts30_summary.cause_of` has no rule for "clearance too small", so it falls through to "other". The cause is the stool clearance watch.
- No-stance layouts: 21 on Dec 8 and 23 on Dec 3 (Dec 3 also counts layout 26). Full table in section 2. View is the largest full-check cause in both batches (639 on Dec 8, 714 on Dec 3). Occlusion rejects 19 candidates on Dec 8 and 23 on Dec 3.

## 2. The seven false passes

Base clearance is the planner's figure (`min_base_to_obstacle_clearance_mm_by_phase` in each episode summary). "Sim nearest" is the closest base-to-obstacle distance in the simulator over the last 3 s of the recorded drive, from a read-only replay (`~/runs/layouts30_diag/clearance_obstacle.py`, one physics sample every 10 steps). The base is any collision geom under `base_link`, casters included.

| layout | gap m | DRIVE base clearance, planner mm | sim nearest mm | obstacle in the sim | DRIVE peak lean deg | stall | cause |
|---|---|---|---|---|---|---|---|
| 0 | 0.092 | 49.7 | 49.7 | stool_base_2 (lab_stool) | 0.0041 | no | stool |
| 1 | 0.054 | 48.6 | 148.5 | stool_base_3 (lab_stool), caster | 0.0036 | no | stool |
| 3 | 0.089 | 48.6 | 140.2 | stool_base_3 (lab_stool), caster | 0.0036 | no | stool |
| 4 | 0.091 | 48.2 | 200 or more (search cap) | stool_base_3 (lab_stool), caster | 0.0039 | no | stool |
| 5 | 0.224 | 40.9 | 174.5 | stool_base_3 (lab_stool), caster | 0.0044 | no | stool |
| 7 | 0.216 | 48.3 | 179.4 | stool_base_3 (lab_stool), caster | 0.0030 | no | stool |
| 11 | 0.264 | 49.7 | 189.0 | stool_base_3 (lab_stool), caster | 0.0030 | no | stool |

How to read it:

- Layout 0 is the only case where the simulator's nearest pair matches the planner's figure exactly (49.7 mm, stool_base_2). In the other six, the simulator has no part of the base within 140 mm of a stool part. Layout 4 reads 200 mm because the distance query stops at 200 mm.
- The planner's figure comes from the stool's bounding box. `src/world_model.py` says loose furniture enters the world model as a box from its outline and height range, and the clearance watch (`src/staging_source.py`, around lines 480 to 520 and 880 to 915) measures against those boxes. So a 40 to 50 mm box clearance next to a round stool 140 to 200 mm away is what the code should produce. I inferred this from the code. I did not measure the box distance directly.
- No stool contact happened. The Dec 4 lean trips came from real contacts with stool parts. These seven runs have no lean trip, so the stool is stopping the planner through its model, not through contact.

Against the Dec 4 categories:

| Dec 4 result | Dec 8 result |
|---|---|
| Layouts 1, 3, 4, 5, 7: lean trips (1.00 to 1.06 deg) with stool contact at the peak | Same five layouts stop on the stool clearance watch, 40.9 to 48.6 mm. Lean peaks 0.003 to 0.004 deg |
| Layout 9: stall (transit) | Now success (clean). Not a false pass |
| Layout 0: success | Now stool clearance stop (49.7 mm) |
| Layout 11: no stance | Now a false pass, stool clearance stop (49.7 mm) |

The seven false passes on Dec 8: stool 7, stall 0, other 0.

The lean limit (`drive_max_lean_deg` 1.0, row M109, PENDING) did not trip in this batch, so the Dec 4 open question about it does not arise here.

## 3. No-stance layouts: rejections by check, Dec 3 beside Dec 8

Counts are per layout and per gate or full-check group. A candidate counts once, at its first failing check. "Path-in" and the two gate columns come from the sampler records (`reject_tables.py`; the Dec 8 run uses the same script pointed at `layouts30_neck`, copy at `~/runs/layouts30_diag/reject_tables_dec8.py`). The full-check columns come from the candidate lists. Occlusion is the full check's occlusion group (`occlusion_ok`, limit 0.40 hidden per object).

| layout | batch | outcome | path-in | torso gate | arm/hand gate | view | home | placed | body | occl. | ik | place ang. | dry run | passed |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | Dec 3 | SUCCESS | 36 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 0 | Dec 8 | PLAN_FAILED | 37 | 8 | 0 | 1 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 1 | Dec 3 | PLAN_FAILED | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 1 | Dec 8 | PLAN_FAILED | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 2 | Dec 3 | no_stance | 482 | 12 | 6 | 0 | 5 | 15 | 1 | 0 | 0 | 0 | 0 | 0 |
| 2 | Dec 8 | no_stance | 485 | 12 | 3 | 1 | 9 | 26 | 0 | 0 | 1 | 0 | 0 | 0 |
| 3 | Dec 3 | PLAN_FAILED | 0 | 2 | 1 | 2 | 0 | 0 | 0 | 1 | 1 | 0 | 1 | 1 |
| 3 | Dec 8 | PLAN_FAILED | 0 | 0 | 2 | 4 | 2 | 0 | 0 | 1 | 0 | 0 | 3 | 1 |
| 4 | Dec 3 | PLAN_FAILED | 1 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 4 | Dec 8 | PLAN_FAILED | 2 | 5 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 1 |
| 5 | Dec 3 | PLAN_FAILED | 0 | 9 | 0 | 4 | 1 | 0 | 3 | 0 | 0 | 0 | 2 | 1 |
| 5 | Dec 8 | PLAN_FAILED | 0 | 7 | 0 | 3 | 3 | 0 | 3 | 0 | 0 | 0 | 2 | 1 |
| 6 | Dec 3 | no_stance | 53 | 3 | 0 | 4 | 33 | 0 | 7 | 0 | 3 | 3 | 0 | 0 |
| 6 | Dec 8 | no_stance | 65 | 4 | 0 | 0 | 31 | 0 | 5 | 0 | 0 | 14 | 0 | 0 |
| 7 | Dec 3 | PLAN_FAILED | 139 | 0 | 0 | 9 | 2 | 0 | 0 | 2 | 0 | 0 | 0 | 1 |
| 7 | Dec 8 | PLAN_FAILED | 94 | 3 | 1 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 1 |
| 8 | Dec 3 | no_stance | 481 | 9 | 10 | 0 | 4 | 9 | 0 | 0 | 0 | 0 | 0 | 0 |
| 8 | Dec 8 | no_stance | 490 | 7 | 3 | 0 | 3 | 12 | 1 | 0 | 0 | 0 | 0 | 0 |
| 9 | Dec 3 | PLAN_FAILED | 2 | 4 | 0 | 11 | 4 | 0 | 1 | 0 | 0 | 0 | 0 | 1 |
| 9 | Dec 8 | SUCCESS | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 1 |
| 10 | Dec 3 | no_stance | 1 | 3 | 0 | 36 | 7 | 0 | 1 | 1 | 4 | 1 | 0 | 0 |
| 10 | Dec 8 | no_stance | 2 | 4 | 0 | 35 | 5 | 0 | 0 | 2 | 8 | 0 | 0 | 0 |
| 11 | Dec 3 | no_stance | 144 | 5 | 0 | 34 | 13 | 0 | 1 | 0 | 0 | 2 | 0 | 0 |
| 11 | Dec 8 | PLAN_FAILED | 116 | 1 | 0 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 1 |
| 12 | Dec 3 | no_stance | 31 | 1 | 6 | 17 | 10 | 0 | 3 | 10 | 10 | 0 | 0 | 0 |
| 12 | Dec 8 | no_stance | 33 | 4 | 6 | 7 | 12 | 0 | 2 | 8 | 21 | 0 | 0 | 0 |
| 13 | Dec 3 | no_stance | 499 | 1 | 0 | 1 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 13 | Dec 8 | no_stance | 500 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 14 | Dec 3 | no_stance | 0 | 1 | 0 | 28 | 6 | 1 | 1 | 8 | 0 | 6 | 0 | 0 |
| 14 | Dec 8 | SUCCESS | 0 | 1 | 1 | 22 | 2 | 0 | 3 | 6 | 2 | 10 | 0 | 1 |
| 15 | Dec 3 | no_stance | 1 | 1 | 0 | 40 | 8 | 0 | 1 | 1 | 0 | 0 | 0 | 0 |
| 15 | Dec 8 | no_stance | 1 | 3 | 0 | 40 | 5 | 0 | 2 | 0 | 2 | 1 | 0 | 0 |
| 16 | Dec 3 | no_stance | 500 | 0 | 0 | 36 | 4 | 7 | 0 | 0 | 0 | 0 | 0 | 0 |
| 16 | Dec 8 | no_stance | 498 | 1 | 1 | 34 | 3 | 2 | 0 | 0 | 2 | 0 | 0 | 0 |
| 17 | Dec 3 | no_stance | 499 | 1 | 0 | 35 | 8 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 17 | Dec 8 | no_stance | 495 | 5 | 0 | 29 | 7 | 0 | 1 | 0 | 0 | 0 | 0 | 0 |
| 18 | Dec 3 | no_stance | 0 | 0 | 0 | 39 | 7 | 0 | 4 | 0 | 0 | 0 | 0 | 0 |
| 18 | Dec 8 | no_stance | 0 | 3 | 0 | 40 | 8 | 0 | 1 | 0 | 1 | 0 | 0 | 0 |
| 19 | Dec 3 | no_stance | 192 | 2 | 0 | 39 | 6 | 0 | 2 | 0 | 2 | 1 | 0 | 0 |
| 19 | Dec 8 | no_stance | 229 | 0 | 0 | 33 | 4 | 2 | 1 | 1 | 4 | 4 | 1 | 0 |
| 20 | Dec 3 | no_stance | 38 | 0 | 0 | 49 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 20 | Dec 8 | no_stance | 41 | 0 | 0 | 49 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| 21 | Dec 3 | no_stance | 0 | 2 | 5 | 45 | 3 | 2 | 0 | 0 | 0 | 0 | 0 | 0 |
| 21 | Dec 8 | no_stance | 0 | 5 | 1 | 43 | 7 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 22 | Dec 3 | no_stance | 10 | 0 | 0 | 47 | 3 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 22 | Dec 8 | no_stance | 24 | 0 | 0 | 46 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 23 | Dec 3 | no_stance | 0 | 2 | 7 | 39 | 5 | 6 | 0 | 0 | 0 | 0 | 0 | 0 |
| 23 | Dec 8 | no_stance | 0 | 3 | 7 | 43 | 3 | 4 | 0 | 0 | 0 | 0 | 0 | 0 |
| 24 | Dec 3 | no_stance | 0 | 1 | 3 | 42 | 5 | 0 | 3 | 0 | 0 | 0 | 0 | 0 |
| 24 | Dec 8 | no_stance | 0 | 1 | 1 | 46 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 25 | Dec 3 | no_stance | 0 | 1 | 17 | 31 | 9 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |
| 25 | Dec 8 | no_stance | 0 | 0 | 12 | 34 | 10 | 6 | 0 | 0 | 0 | 0 | 0 | 0 |
| 26 | Dec 3 | no_stance | 500 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 26 | Dec 8 | no_stance | 500 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 27 | Dec 3 | no_stance | 0 | 1 | 14 | 38 | 7 | 5 | 0 | 0 | 0 | 0 | 0 | 0 |
| 27 | Dec 8 | no_stance | 0 | 0 | 8 | 41 | 6 | 2 | 1 | 0 | 0 | 0 | 0 | 0 |
| 28 | Dec 3 | no_stance | 39 | 0 | 1 | 46 | 3 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| 28 | Dec 8 | no_stance | 24 | 0 | 1 | 43 | 7 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| 29 | Dec 3 | no_stance | 0 | 3 | 9 | 42 | 7 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| 29 | Dec 8 | no_stance | 0 | 2 | 10 | 41 | 5 | 3 | 1 | 0 | 0 | 0 | 0 | 0 |
| total | Dec 3 | | 3648 | 86 | 79 | 714 | 163 | 57 | 28 | 23 | 20 | 13 | 3 | 7 |
| total | Dec 8 | | 3636 | 86 | 57 | 639 | 145 | 57 | 23 | 19 | 42 | 29 | 6 | 9 |

Outcome counts: Dec 3, 23 no_stance, 6 PLAN_FAILED, 1 SUCCESS. Dec 8, 21 no_stance, 7 PLAN_FAILED, 2 SUCCESS.

Reading the table:

- View is the largest full-check cause in both batches (714 and 639). Home clearance is next (163 and 145).
- Occlusion is small: 23 on Dec 3 and 19 on Dec 8, most of them in layouts 12 and 14.
- The torso gate (base-to-bench-top body check) and path-in are the main reasons in the close layouts (0 to 8). The arm/hand gate dominates the far layouts (21, 23, 25, 27, 29).
- IK rejections rose from 20 to 42, mostly in layout 12 (+11) and layout 10 (+4). Place-angle rejections rose from 13 to 29, mostly in layout 6 (+11) and layout 14 (+4).

Caveat: the two batches ran different code (`c330531` and `1daced1`). The differences therefore combine the camera change and whatever else changed between the two commits. The Dec 3 code is not recorded in this report beyond its commit.

## 4. Records and corrections

- The Dec 8 batch report (`20261208_0616_layouts30_batch.md`) section 3 labels: the seven false passes should read "stool clearance (DRIVE, base clearance watch)". Section 5 counts rejections by full check, body and dry run only; it has no occlusion or view split. Section 1 counts stop at 7 false passes; the cause split in section 3 is corrected here.
- `experiments/layouts30_summary.py` `cause_of()` needs a rule for "clearance too small" (the DRIVE clearance watch) before the next batch.
- The Dec 4 diagnosis (`20261204_0410_layouts30_diagnosis.md`) stays correct for Dec 3.

## 5. For David

1. Stool clearance model. The DRIVE clearance watch measures the base against the stool's bounding box, so it stops the planner at 41 to 50 mm when the real stool is 140 mm or more away. Options: give loose furniture a round shape in the planner's clearance, or measure against the stool's actual geoms. This changes the world model's representation, so it is your call.
2. Lean limit M109 is still PENDING. It did not trip this batch.

## Files

- This report: `docs/reports/20261208_1412_layouts30_false_passes.md`
- Replay per layout: `~/runs/layouts30_diag/clearance/layout_NN.json` (scripts `clearance_obstacle.py`)
- Side-by-side tables: `~/runs/layouts30_diag/dec8/reject_by_layout.csv`, `~/runs/layouts30_diag/reject_by_layout.csv` (Dec 3)
