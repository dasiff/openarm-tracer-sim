# Stance score follow-up 2 (2026-12-09, after David's answers)

Supersedes the corridor, reach and hand-width statements in docs/reports/20261209_1331_stance_score_followup.md. Branch camera-head. Nothing merged or pushed.

Test set: the same set C, 898 labelled stances (571 set B + 327 new; 639 good, 259 bad). Labels cover the PICK only (place check not run), so every term and hard fail below uses the pick targets (pre_grasp, grasp, lift). Load and the place targets are not tested here. Raw results: data/stance_score/followup2_results.json. Code: experiments/stance_score_followup2.py, experiments/stance_score_test.py (54 of 54 pass, log data/logs/neck/stance_score_test_20261209_q.log).

## 1. Corridor (M512)

- The target object is not an obstacle (checked, no change needed): pick obstacles are the bench, the other objects and the hotplate; place obstacles are the bench and the other objects (the held beaker and the target hotplate are excluded).
- The bench top is the binding obstacle. The grasp point is 5.25 cm above the bench top; the old isotropic rule demanded 9.4 cm below the path, so every layout was blocked.
- New geometry: sideways and upward, hand half-width + sigma + margin (margin 0.01 m); toward the bench top, the margin only (10 mm, PROVISIONAL).

| rule | layouts with no pick or place corridor (of 48) |
|---|---|
| old isotropic, hand 0.0842 m | 48 |
| new, hand 0.0842 m (palm radial) | 0 |
| new, hand 0.04137 m (fingertip half-span, used) | 0 |

- Used corridor: pick clear angles per layout min 27, median 36, max 36 (of 36); best pick clearance min 0.0525 m (bench top); best place clearance min 0.1205 m.
- Good stances rejected by the corridor now: 0 of 639. Reason: none; the only binding obstacle at the best angle is the bench top at 5.25 cm.

## 2. Hand half-width (M514)

- Gripper model (experiments/stance_score_arm_model.py, fingertip_span): inner pad faces 5.26 mm apart closed, 82.74 mm apart at the open end of travel (opening 0.044 m).
- Half-width used = half the open span = 0.04137 m (config hand_half_width_m).
- The old 0.0842 m is the palm-plate radial distance from the approach line (hand_collision), not the finger span. It is about the full open span (82.7 mm) but not equal to it, and not half. Kept in arm_model.json as palm_plate_radial_m; not used.
- Caveat: the palm plate reaches 84.2 mm from the approach line, so a 41 mm corridor does not cover the palm. The blocked count is the same with either value (0 of 48), so this is David's call.

## 3. Reach (M511, M507)

- The 0.3 score floor is removed. Reach is a soft cost (1/score - 1); the max reach 0.634 m is the only hard reach limit. sigma_out stays 0.10 m (M502).
- Consequence: 49 good stances (pick) are rejected by the max reach on the grasp point. The full-check IK reached those grasps at 0.636 to 0.663 m from the shoulder. So the measured maximum reach (0.634 m; forearm length taken at the home pose) is too short. Not changed here (M507 as decided); David to re-measure or decide.

## 4. Voxel term (M513), unit test, and results

- Definition: for each pick target, every voxel (5 mm) within 2 cm of it must be reachable in the reach map of the approach bin. Bin = the robot-side direction d that the pre-grasp uses (move_targets). Hard fail otherwise. Maps: data/reach_map/left_bin0..11.npz (12 bins, shoulder frame).
- Unit tests (experiments/stance_score_test.py): bin mapping (heading turns the torso forward axis: bins 0, 3, 6, and heading 90 degrees), all-reachable passes, one unreachable voxel within 2 cm fails, one 2.5 cm away does not, out-of-map fails, and the failure names the target and bin. All pass.
- Bin choice on pick targets (set C, 898):

| approach bin | good passing (of 639) | bad passing (of 259) |
|---|---|---|
| robot side d (used) | 522 | 52 |
| corridor-chosen angle (the literal spec) | 22 | 18 |
| any of the 12 bins | 602 | 128 |

  The corridor's chosen angle is a world-level choice that does not match the approach the labelled stances used, so the literal reading rejects 617 of 639 good stances. Robot side is used; David to confirm.
- Voxel hard fail on pick targets: rejects 117 of 639 good (18%); catches 207 of 259 bad (IK 130 of 140; calc-failing 77 of 117).
- Place: every one of the 639 good stances fails the voxel check at the place target "above". The shoulder-frame y of the place targets is about -0.1 to 0 m, and the left-arm maps start at y = -0.12 m, so the place targets lie outside the maps and count as unreachable. The maps do not cover the hotplate side of the arm. Place is not tested here; this must be fixed before the score can be used.
- Pick voxel failures are inside the map (unreachable voxels) except 2 out-of-map cases.

## 5. POSITION failures (107; grasp 92, lift 11, pre-grasp 4)

Good stances use the grasp point (639). Histograms (counts):

| feature | bins | good | POSITION |
|---|---|---|---|
| distance fraction of max reach | 0.5, 0.6 ... 1.3 | 1, 11, 114, 217, 247, 49, 0, 0 | 6, 6, 3, 3, 49, 40, 0, 0 |
| height of target above shoulder (m) | -0.5 ... +0.0 | 3, 156, 374, 106 | 8, 33, 46, 20 |
| abs sideways bearing (deg) | 0-30, 30-60 | 276, 363 | 58, 49 |

AUC good vs POSITION (0.5 = no separation): distance fraction 0.733 (all POSITION), 0.847 (grasp-only); height 0.442 and 0.401; abs bearing 0.421 and 0.348.

Best separator: distance fraction. 89 of 107 POSITION failures sit at 0.9 to 1.1 of max reach.

## 6. Per-term separation and top choice (pick targets only)

AUC: weighted on the 327 new stances (valid estimator), and unweighted on all 898 (for reference).

| term | AUC new (weighted) | AUC 898 | good rejected at p90 threshold | catches by kind (p90) |
|---|---|---|---|---|
| reach (soft, pick) | 0.343 | 0.473 | 64 | IK 47, placed 3, home 5 |
| elbow + continuity (pick) | 0.500 | 0.500 | 49 | IK 42, body 1, placed 3, home 3 |
| approach (pick corridor) | 0.500 | 0.500 | 0 | constant per layout, no separation |
| camera | 0.906 | 0.667 | 51 | IK 20, body 26, home 5, placed 24, view 28 |
| voxel (pick share) | 0.836 | 0.811 | 62 | IK 33, body 18, home 11, placed 8, view 20 |
| ik candidate (comparator) | 0.491 | 0.560 | 1 | IK 2, body 1 |
| load | not tested | not tested | | place only |

Refit: skipped. Two terms above 0.65 (camera, voxel); three are needed.

Top choice (layouts with at least one candidate and one good candidate):

| set | layouts | top is good | top share | random pick (mean) | base rate (good among candidates) |
|---|---|---|---|---|---|
| (i) all pick terms and hard fails | 31 | 22 | 71.0% | 90.9% | 92.6% |
| (ii) camera + voxel + base room only | 31 | 31 | 100% | 91.3% | 92.7% |

Reading: (i) is below random. (ii) hits 31 of 31 but random is already 91%, and the candidate pools are 92–93% good. On this set the score does not clearly beat random picking.

## 7. Holes

- The 9 holes of last night (set B, approach off, calc pass, IK fail, best quarter): the voxel term catches 8 of 9. Not caught: layout_002 row 5946 (passes every hard fail, total 1.11).
- New holes under the corrected score (B, calc pass, IK fail, in the best quarter of its layout): 6. None is caught by a hard fail (they pass all pick hard fails by definition).

## 8. Run times

- Scoring 898 stances with voxel and pick terms: 106 s (earlier run 57 s, same code path with place targets). Whole analysis 200 s (includes loading 12 maps: 0.9 s).

## 9. Open items for David

1. Max reach 0.634 m rejects 49 IK-feasible grasps (reached to 0.663 m). Re-measure or decide.
2. Place targets are outside the reach maps (y < -0.12 m in the shoulder frame): the voxel term rejects every good stance at "above". Need a map that covers the hotplate side, or a decision on out-of-map targets.
3. Approach bin: literal corridor choice gives 22 of 639 good passing; robot-side d gives 522. Confirm d.
4. Hand half-width: fingertip half-span 0.04137 m used; palm radial 0.0842 m not used. Confirm.
5. Downward clearance 10 mm and the 2 cm voxel radius are PROVISIONAL.
6. Place is not tested; load and place terms have no labels.
7. The candidate IK-margin rule stays not adopted (M510).
8. The voxel term is not adopted until David sees these results (M513).
