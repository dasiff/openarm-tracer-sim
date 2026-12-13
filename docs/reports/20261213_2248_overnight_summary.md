# Dec 12-13 overnight run: summary (items 1-18 final, item 19 in progress)

Written 2026-12-13 22:48 UTC by the run manager. Running log: `docs/reports/20261212_overnight_run.md`.
Nothing was pushed or merged. Every item is on its own branch and worktree. Commits are authored by David Siff with no Co-Authored-By line.

## 1. Plain summary per item

| # | Item | Done? | Headline | Needs a decision |
|---|---|---|---|---|
| 1 | Perception bias | Done | The locator casts its ray from the box centre at mid-height, so the estimate lands beyond the beaker along the line of sight. Noise-free bias is 3.9-7.4 cm; sideways it is at most 0.7 cm; camera pose error is negligible. The Shabbat 2.4 cm median was not reproduced. | Which correction to use (candidates in the report). |
| 2 | Base clearance | Done | All 9 PLAN_FAILED runs stop in DRIVE at 39.5-49.8 mm, at 0.30 m/s. In 7 layouts the closest object is the same lab-stool foot. The planner knows the obstacle but is not in the DRIVE loop, and the path-in check never sweeps DRIVE. The watch uses the estimated pose; true clearance was 55 and 61 mm in two cases. | The 50 mm limit and the options (speed limit, path check in DRIVE, true or estimated pose). |
| 3 | Exact-check profile | Done | Running every part takes ~30 s; stopping at the first failure takes a median 0.5 s. The view part catches the most failures alone (10) and costs 0.01 s. Place (26 s) and trial run (23 s) are the slow parts. The "6/29" means navigation routes found. | Whether to stop at the first failure, and the part order. |
| 4 | N7 relaxed (read) | Done | The allow-forward checks use the lidar alone. N7 fails 8 starts; allow-forward fails 2. Start 25 is a false confidence (15.5 cm off) after a retry drive. | Feeds item 16. |
| 5 | Score misses | Done | The misses come from the voxel reach rule testing only the base-to-beaker bin (11 of 13 on Dec 3, 7 of 10 on Shabbat). The hand-point mismatch rescues no misses. Sample of 421 never-checked candidates: dropped (David, 22:45). | Voxel bins, hand points, corridor line, place proxy. |
| 6 | Creep drift | Done | Five seeds. The lateral error is a 2.7-4.8 mm filter bias carried in from DRIVE. Heading is not the cause. The filter barely follows the scan (1.9-4.6 % of its pull), but a flat likelihood along the bench gives the same result. | Which fix to test first; is a stop-and-scan allowed; are goal yaws of -106 to -159 deg intended. |
| 7 | Arm lag | Done | The safety filter causes the lag, not the bridge or the arm. During OVER the cross-arm push holds the left arm off the right finger, then releases it at ~0.02 m/s (0.06-0.08 rad/s); that release is the 4.4 s delay. The BACK shortfall is real only in seed 3. Without the beaker, OVER stalls too. | Cross-arm margin or choreography; whether OVER closes on settle. |
| 8 | Test hang (read) | Done | Most likely a ~73 min whole-VM stop (16:26-17:39 UTC Dec 11), host side, not a test deadlock (~85-90 %). | None. |
| 9 | Neck docs and rows | Done, byte-identical | Design plan and README "no neck" entries are marked superseded; rows M560-M562 added. | Commit-rule tier (b) threshold; STAND-IN default (M562). |
| 10 | Place records | Done, byte-identical | Grip creep is closed (at most 2.0 mm/s down and 1.3 mm/s up at 8 N). P4 code matches the decision, so P4 is BUILT. | None. |
| 11 | Stance no-peeking | Steps 1-4 done; step 5 partial; all byte-identical | S6, S4, N2 and N3 built; S5 not switched (an 8 mm hotplate box changes a view margin). Step 5: the map carries the exact fixture geoms, but 0 of 7 readers are switched (that is a geometry-engine change). | Hotplate and beaker shapes; cache-key form; geometry engine (M587). |
| 12 | Heading planner | Done (default "heading" as decided) | Planning takes a median 0.24 s (worst 0.56 s). REGRESSION: nav_pipeline_follow_test passes 5 of 14 checks with heading (CREEP_IN 11.1 mm off) against 14 of 14 with 2-D. The turn-cost sweep was not run. | Default planner given the regression; turn cost; spline. |
| 13 | Filter calibration | Done, byte-identical | Factor 2 changed to 1. Realistic conditions are still over-cautious; harsh conditions are now under-covered (87.8 %), and harsh parking is 3.32 cm, over the 2 cm limit. Self-orientation is 29/30 with no false confidence. | Factor; pass line pooled or per condition; is harsh a design case; accept 29/30. |
| 14 | Replay tolerance | Done, byte-identical, all 4 tests pass | Live runs are identical. Replays drift slightly from live (arms 2.3e-3 rad, objects 1.1 mm). Localizer recordings now replay within PROVISIONAL tolerances; truth recordings stay bit-exact. | Factor 10 on one recording; 11.4 mm object limit against the 6 mm placing check; make replays bit-exact instead; velocity limits; "bit-identical" check text; regenerate or retire the Oct 20 truth recording. |
| 15 | Test runner | Done | Per-test limit max(3 x median, 600 s); VM stops not counted; capture, TERM then KILL; TIMEOUT reruns alone; HUNG is marked. Self-test 29/29. Full suite not run. | Floor, multiplier, VM-gap threshold; HUNG memory. |
| 16 | Forward creep (build) | Done, tests pass | New switch allow_creep_while_lost. Build 23/30 with 0 false confidence; strict N7 22/30; both on 28/30 with 1 false confidence. | Which variant; the PROVISIONAL creep values. |
| 17 | Certainty during drive-in | Done | Of about 85 sighting updates per drive-in, a median of 7 change the estimate, all in DRIVE. Typical shift 11.6 mm; uncertainty shrinks about 20 %. | Fast-check trigger (suggested: shrink at least 20 % or shift over 10 mm); the false pre-drive estimate; per-frame camera pose logging. |
| 18 | Look coverage | Done (after a rerun) | Spawn sees 3 % of the bench and neither object. Approach points each cover ~86 %, 95-99 % together; both objects are visible at the first look from 85 % of points and at some pose from 99 %. 3 % never seen, mostly behind other furniture. The first full run was invalid (camera pose not refreshed) and was fixed and rerun. | Tilt range; single spawn pose; approach set; tally the furniture blockers. |
| 19a | Hang reproduction | Running | Runs 1 and 2 of `stance_select_pipeline_test` through the new runner: both exit 0 in ~612 and ~619 s of guest time, no VM stop, limit 2332 s not reached. Run 3 and the forced-timeout capture check are still to come. | Pending. |
| 19b | Transit crash | Done, not a plain bug, no code change | The crash is inside MuJoCo's renderer: its lookup table is sized from the 257 geoms in the scene list, but the occlusion model has 295 geoms. A pixel reports geom id 282 (a beaker wall left out of the scene), and the lookup fails on it. | Fix A (decode the segmentation ourselves) or B (keep unused slots and hidden geoms out of the occluder model); both change occlusion counts. |

## 2. Technical block

### Branches and commits (all local, none pushed)

| # | Branch (from) | Worktree | Commits | Report |
|---|---|---|---|---|
| 1 | perception-bias-diagnosis (main checkout) | main checkout | 2119fa7..8c6ae24 | docs/reports/20261213_0326_perception_bias_diagnosis.md |
| 2 | base-clearance-diagnosis | ../ot-base-clearance | 765fc42, e443678, 52a7ce7, 7ba98a2, 52b929f, 92d1814 | docs/reports/20261213_0612_base_clearance_diagnosis.md |
| 3 | exact-check-profile | ../ot-exact-check | 35a9e4c, 62f2aef, 504e263, 2ed3b08, a4ec64d, e7c61e8 | docs/reports/20261213_0540_exact_check_profile.md |
| 4 | nav-forward-creep | ../ot-forward-creep | ce12514 | docs/reports/20261213_0427_n7_forward_read.md |
| 5 | score-miss-diagnosis | ../ot-score-miss | 211ff6f, 80e24d1, 6b7c329, dc1ecc6 | docs/reports/20261213_0453_score_miss_diagnosis.md |
| 6 | creep-drift-diagnosis (nav-nopeeking a0482b8) | ../ot-creep-drift | 750bfe7..0ff608a | docs/reports/20261213_0835_creep_drift_diagnosis.md |
| 7 | arm-lag-diagnosis | ../ot-arm-lag | f7568c2..da775e9 | docs/reports/20261213_1119_arm_lag_diagnosis.md |
| 8 | runner-time-limits | ../ot-runner | a4785c4 | docs/reports/20261213_0431_shabbat_hang_read.md |
| 9 | neck-docs-rows | ../ot-neck-docs | 25880d4, 17a5c8a, 4e24268, c2a9c47, f550582 | docs/reports/20261213_0430_neck_docs_rows.md |
| 10 | place-records | ../ot-place-records | b438a67, 733473a | docs/reports/20261213_0430_place_records.md |
| 11 | stance-nopeeking | ../ot-stance-nopeeking | 00a829d, 34f17fd, f17aef5, 95d892a, 8fcdaa9, 5d49a8b, 4385a31, e819134, 49c92ca | 20261213_0435_..._step1.md, 20261213_0641_..._steps2_4.md, 20261213_0838_..._step5.md |
| 12 | nav-heading-planner | ../ot-heading-planner | 937db9b, d42d2de, 360ef90, 9166469, 9f129d7, 3ccc2ab, 8bd3335 | docs/reports/20261213_0620_heading_planner.md |
| 13 | localizer-calibration | ../ot-loc-calib | 873c0e9..b7872d5 (src last changed ecf8cdf) | docs/reports/20261213_0620_localizer_calibration.md |
| 14 | replay-tolerance | ../ot-replay-tol | 6ce6273, 74f9880, 88b2075, c85df69, 30747ee, b454693, cce4bf6 | docs/reports/20261213_1352_replay_tolerance.md |
| 15 | runner-time-limits | ../ot-runner | b874081, 6bada83 | docs/reports/20261213_0440_runner_time_limits.md |
| 16 | nav-forward-creep | ../ot-forward-creep | c2d5661, d94859c, bc33517, efe7efe | docs/reports/20261213_0746_forward_creep_build.md |
| 17 | perception-certainty-drivein (perception-standin cd63ed3) | ../ot-certainty | 7714838, 60bfaf7, 5fc42a0, c76e619, dc9dab4, fbdd42b | docs/reports/20261213_1209_perception_certainty_drivein.md |
| 18 | look-coverage | ../ot-look-coverage | bd9ed1c, 42c9a11, 3c2e6e8, b346083, b6e4d56 | docs/reports/20261213_1205_look_coverage.md |
| 19a | hang-repro (runner-time-limits 6bada83) | ../ot-hang-repro | in progress | pending |
| 19b | transit-crash-fix (main 81a5577) | ../ot-transit-crash | 4a93340, 109115b | docs/reports/20261213_2236_transit_crash.md |

### Byte checks (against main 62698ad: manual CSV sha f901347fbe4a7e1e; ssp and edge stdout equal after masking times, paths and temp dirs)

| Commit | Item | Manual CSV | ssp | edge |
|---|---|---|---|---|
| f550582 | 9 | identical | identical | identical |
| 733473a | 10 | identical | identical | identical |
| 00a829d | 11 step 1 | identical | identical | identical |
| 8fcdaa9 | 11 steps 2-4 | identical | identical | identical |
| 49c92ca | 11 step 5 | identical | identical | identical |
| ecf8cdf | 13 | identical | identical | identical |
| c85df69 | 14 (cce4bf6 adds only a one-word comment fix) | identical | identical | identical |

### Test results (builds)

| Item | Test | Result |
|---|---|---|
| 12 | nav_pipeline_follow_test | heading 5/14 (CREEP_IN 11.1 mm off); 2d 14/14. Localizer follow test fails at replay (pre-existing; item 14 adds tolerance) |
| 13 | localizer_test; Part C selftest; self_orientation_test | PASS; PASS; 22/22 |
| 14 | tolerance copy-check; nav_pipeline_follow_localizer_test; nav_pipeline_follow_test; mpvi_pipeline_test | all exit 0; 14/14, 14/14 bit-identical, 14/14 bit-identical (15175 ticks) |
| 15 | runner_limits_selftest | 29/29 |
| 16 | nav_n7_forward_gate; self_orientation; nav_follow_localizer | 17/17; pass; pass |
| 19b | transit_clearance_test (main, unchanged) | exit 1, 14/15 (IndexError 282 vs size 258) |

### Key numbers
- Item 2: stops at 39.5-49.8 mm in DRIVE; localizer median error 2.6 cm; stopping distance 2.4 cm (hold) or ~30 cm (drive ramp); watch period 33 ms.
- Item 3: medians in s / failures caught alone: view 0.01/10, ik 1.4/5, place 26/4, trial run 23/4, body 0.34/1, clearance 0.11/0, occlusion 0.45/0.
- Item 6: end errors 19.5 mm (s3), 11.8 mm (s4); scan-only position within 2.9 mm.
- Item 13 coverage, before -> after: position at 2.45 sd 99.8 -> 95.6 %, at 3.41 sd 100 -> 98.3 %; heading at 2 sd 99.7 -> 93.8 %, at 3 sd 99.98 -> 97.7 %. Parking: none 0.10 cm, realistic 0.10 cm (was 2.24), harsh 3.32 cm (was 0.36).
- Item 14 replay-vs-live gap: base 1.28e-7 m, heading 6.24e-7 rad, arms 2.32e-3 rad, objects 1.14e-3 m.
- Item 17: changing updates per drive-in median 7 (4-12); shift median 11.6 mm (p90 28.8, max 41.0); uncertainty shrink median 20.4 % (max 26.2).
- Item 18: both objects visible at the first look from 4,335/5,111 approach points; worst layout 26 (29 %); never-seen cells 654/21,120 (599 behind other furniture).
- Item 19a so far: run 1 611.8 s, run 2 619.1 s guest time; limit 2332 s (3 x median 777 s); 0 VM stops.

### PROVISIONAL values
- 13: filter factor 1.0 (David's), the pass lines.
- 14: REPLAY_TOL base 1 mm, heading 0.001 rad, arms 0.0232 rad, objects 11.4 mm, events 1 tick, safety factor 10 (NAV-30).
- 15: floor 600 s, 3 x median, VM-gap 30 s (M630).
- 16: creep values (allow_creep_while_lost and its creep strip, speed and length).
- 17: suggested trigger: shrink at least 20 % or shift over 10 mm.
- 18: lens 100 x 67.67 deg; tilt read as -10..65 deg; pan step 15 and tilt step 10; first look pan 0 tilt 50.
- 7: analysis thresholds (2 mrad for 0.5 s plateau, 0.02 rad settle, 3 s window).

### Not run, and why
- Item 5: sample of the 421 never-checked candidates. Dropped by David (22:45): the diagnosis of the 10 discarded stances is enough.
- Item 12: turn-cost sweep. Not run (memory queue). Item 15: full suite on the new runner. Not run.
- Item 7: forward kinematics for pad distances, and the source of the 0.022 m/s filter speed.
- Item 17: layouts (the runner has no layout argument).
- Item 18: tally of the "other furniture" blockers (needs a run).
- Item 11 step 5: the 7 geometry readers are not switched (a design choice, M587).

### Incidents (details in the run log)
- Kernel OOM kills (05:01-06:21) from pipeline runs over 4 GB. Fix: pipeline runs at a 6 GB cap.
- Haiku 5-hour usage limit, 07:00-07:46. Workers resumed.
- Queue starvation of 6 GB jobs. Fixed with a fair-share gap and a priority helper (tools/prio.sh).
- Three prio.sh faults (11:08-11:47 and 12:25):
  - It paused a lock holder.
  - It was edited while running.
  - It followed the wrong job.
  - All three are fixed. Lost time was about 40 min of slot idle.
- Item 18's first full run was invalid (a camera-pose bug in the study script). Fixed and rerun; about 5 h added.

## 3. Needs a decision (David)
1. Item 12: default planner. "heading" regresses nav_pipeline_follow_test (5/14 against 14/14). Also the turn cost and the spline.
2. Item 13: filter factor (1, between 1 and 2, change the harsh model, or back to 2); pass line pooled or per condition; is harsh odometry a design case; accept self-orientation at 29/30.
3. Item 2: the 50 mm base clearance limit and its options (speed limit, path check in DRIVE, true or estimated pose for the watch).
4. Item 7: the cross-arm push during OVER (keep it, change the margin or gap rule, or change the choreography); whether OVER closes on settle.
5. Item 6: which creep-drift fix to test first; is a stop-and-scan allowed in staging; are goal yaws of -106 to -159 deg intended; fix the DRIVE bias in DRIVE or at the final approach.
6. Item 16: the N7 variant (build, strict, or both) and the PROVISIONAL creep values.
7. Item 14: factor 10; 11.4 mm object limit against the 6 mm placing check; make localizer replays bit-exact instead; velocity limits; the "bit-identical" check text; regenerate or retire the Oct 20 truth recording.
8. Item 19b: transit_clearance crash fix A or B (both change occlusion counts; needs a baseline).
9. Item 3: stop the exact check at the first failure, and the part order.
10. Item 5: voxel reach bins, hand points, corridor line, place proxy.
11. Item 11: hotplate and beaker shapes; cache-key form; N5 geometry engine (M587).
12. Item 17: fast-check trigger rule; allow the false pre-drive estimate; per-frame camera pose logging.
13. Item 18: tilt range (brief or HEAD_CFG); single spawn pose; approach set (all candidates or full-check passers); tally the furniture blockers.
14. Item 1: which perception bias correction.
15. Item 9: commit-rule tier (b) threshold; STAND-IN default (M562).
16. Item 15: runner floor, multiplier, VM-gap threshold; HUNG memory.
