# Dec 12-14 overnight run and follow-up queue: final report (items 1-19, F1-F10)

Written 2026-12-14 02:35 UTC by the run manager. Running log: `docs/reports/20261212_overnight_run.md` (on main). Interim summary (items 1-18): `docs/reports/20261213_2248_overnight_summary.md`.

Nothing was pushed or merged. Each item and follow-up has its own branch and worktree. Commits are authored by David Siff, with no Co-Authored-By line. F1-F10 are read-only: each changes only `docs/` and `experiments/`, checked with `git diff --name-only <base> HEAD`.

## 1. Plain summary per item

### Items 1-19

1. **Perception bias.** The locator aims its ray at the box centre and stops it at the beaker's base height, so the estimate lands beyond the beaker along the line of sight. With noise off the bias is 3.9-7.4 cm. Sideways it is at most 0.7 cm. The Shabbat 2.4 cm median was not reproduced.
2. **Base clearance.** All 9 PLAN_FAILED runs stop in DRIVE at 39.5-49.8 mm, at 0.30 m/s. Seven of them stop at the same lab-stool foot. The planner knows the stool but is not in the DRIVE loop.
3. **Exact-check profile.** Running every part takes about 30 s. Stopping at the first failure takes a median of 0.5 s. The view part is the cheapest (0.01 s) and catches the most failures on its own (10).
4. **N7 relaxed (read).** The allow-forward checks use the lidar only. Start 25 is a false confidence, 15.5 cm off.
5. **Score misses.** The voxel reach rule tests only the base-to-beaker bin. The sample of the 421 never-checked candidates was dropped (David).
6. **Creep drift.** The sideways error is a 2.7-4.8 mm filter bias carried in from DRIVE. Heading is not the cause.
7. **Arm lag.** The safety filter causes it: during OVER, a cross-arm push holds the left arm, then releases it slowly. Without the beaker, OVER stalls too.
8. **Test hang (read).** Most likely a 73-minute stop of the whole VM, not a test deadlock.
9. **Neck docs.** The "no neck" entries are marked superseded and rows M560-M562 added. Byte-identical.
10. **Place records.** Grip creep is closed. P4 is BUILT. Byte-identical.
11. **Stance no-peeking.** S6, S4, N2 and N3 are built. S5 was not switched. In step 5 the map carries the exact fixture geoms, but none of the 7 readers was switched. Byte-identical.
12. **Heading planner.** Built as the default. Median plan time is 0.24 s. Regression: nav_pipeline_follow_test passes 5 of 14 checks, against 14 of 14 with the 2-D planner (F1 explains why).
13. **Filter calibration.** Factor 2 changed to 1. Realistic conditions are still over-cautious. Harsh conditions are under-covered (87.8 %), and harsh parking is 3.32 cm. Byte-identical.
14. **Replay tolerance.** Localizer recordings now replay within PROVISIONAL tolerances. All 4 tests pass. Byte-identical.
15. **Test runner.** Time limits, VM-gap handling, capture, TERM then KILL. Self-test 29/29.
16. **Forward creep (build).** New switch allow_creep_while_lost. Build 23/30 with no false confidence; both switches together 28/30 with 1 false confidence.
17. **Certainty during drive-in.** A median of 7 sighting updates per drive-in change the estimate, all in DRIVE. The typical shift is 11.6 mm.
18. **Look coverage.** The spawn pose sees 3 % of the bench. Both objects are visible at the first look from 85 % of approach points, and at some pose from 99 %.
19a. **Hang reproduction.** The hang did not reproduce: 3 runs exited 0. With a forced limit, the runner times out and captures state as designed. The TERM signal sufficed; the KILL path was never reached.
19b. **Transit crash.** The crash is inside MuJoCo's renderer: its geom table has 258 entries, while the occlusion model has 295 geoms. Not a plain bug; no code change.

### Follow-ups F1-F10

- **F1. Why the heading planner fails the follow test.** "5 of 14" counts the checks of one episode. The run fails at the final slow approach: 10.4 mm off sideways against a 10 mm limit. The follower cut a 20.6° corner and handed over with 7.8 mm of sideways error, and the creep cannot correct sideways error. The fault is mainly the follower's.
- **F2. Bias vs noise in the filter.** The odometry bias the filter does not model explains none of the harsh under-coverage: bias alone gives 100 %. The harsh random noise, twice the size the filter assumes, explains it.
- **F3. The second switch.** It is allow_forward_before_confident, the 0.5 m retry drive. Start 25 declared a pose 15.5 cm off after 10 scans passed during that drive.
- **F4. What blocks the 7 readers.** One question: what "through the map door" means for exact geometry. The options are exact primitives in each check's model, labels only, or waiting for the world-model builder.
- **F5. Where the DRIVE bias builds up.** Mostly on straight legs, where 15-30 mm of along-track error builds and scans correct only about 10 % per update. In seed 4, in-place turns dominate.
- **F6. The cross-arm push.** The left forearm pushes on the right hand's finger. The arms never come within the 30 mm margin, and the right arm stays at home. The slow release comes from the filter's 0.022 m/s ramp, not the gap rule.
- **F7. Ray what-ifs.** Aiming at the box centre with the plane lifted by half the beaker height gives 0.3-1.5 cm error, against 3.9-7.5 cm today. Using the bottom edge is not a fix.
- **F8. Stool-foot failures.** The localizer's clearance error is −15 to +10 mm, with mixed sign, so it does not explain the stops. The planner's map has the stool, and the planner would have rejected the route, but it was not in the loop.
- **F9. Cheapest-first order.** Putting the view check first is the fastest of 360 orders: it saves 0.30 s per candidate, about 4.6 min over 911.
- **F10. Fixes A and B for the transit crash.** Fix A (decode the segmentation ourselves) removes the crash. Fix B (smaller occluder model) does not. Neither changes any count or verdict across 1,028 stances in 29 layouts.

## 2. Technical block

### Branches, commits, reports (all local, none pushed)

| # | Branch (from) | Worktree | Commits | Report |
|---|---|---|---|---|
| 1 | perception-bias-diagnosis | main checkout | 2119fa7..8c6ae24 | docs/reports/20261213_0326_perception_bias_diagnosis.md |
| 2 | base-clearance-diagnosis | ../ot-base-clearance | 765fc42, e443678, 52a7ce7, 7ba98a2, 52b929f, 92d1814 | docs/reports/20261213_0612_base_clearance_diagnosis.md |
| 3 | exact-check-profile | ../ot-exact-check | 35a9e4c, 62f2aef, 504e263, 2ed3b08, a4ec64d, e7c61e8 | docs/reports/20261213_0540_exact_check_profile.md |
| 4 | nav-forward-creep | ../ot-forward-creep | ce12514 | docs/reports/20261213_0427_n7_forward_read.md |
| 5 | score-miss-diagnosis | ../ot-score-miss | 211ff6f, 80e24d1, 6b7c329, dc1ecc6 | docs/reports/20261213_0453_score_miss_diagnosis.md |
| 6 | creep-drift-diagnosis (nav-nopeeking a0482b8) | ../ot-creep-drift | 750bfe7..0ff608a | docs/reports/20261213_0835_creep_drift_diagnosis.md |
| 7 | arm-lag-diagnosis | ../ot-arm-lag | f7568c2..da775e9 | docs/reports/20261213_1119_arm_lag_diagnosis.md |
| 8 | runner-time-limits | ../ot-runner | a4785c4 | docs/reports/20261213_0431_shabbat_hang_read.md |
| 9 | neck-docs-rows | ../ot-neck-docs | 25880d4, 17a5c8a, 4e24268, c2a9c47, f550582 | docs/reports/20261213_0430_neck_docs_rows.md |
| 10 | place-records | ../ot-place-records | b438a67, 733473a | docs/reports/20261213_0430_place_records.md |
| 11 | stance-nopeeking | ../ot-stance-nopeeking | 00a829d, 34f17fd, f17aef5, 95d892a, 8fcdaa9, 5d49a8b, 4385a31, e819134, 49c92ca | 20261213_0435_stance_nopeeking_step1.md, 20261213_0641_stance_nopeeking_steps2_4.md, 20261213_0838_stance_nopeeking_step5.md |
| 12 | nav-heading-planner | ../ot-heading-planner | 937db9b, d42d2de, 360ef90, 9166469, 9f129d7, 3ccc2ab, 8bd3335 | docs/reports/20261213_0620_heading_planner.md |
| 13 | localizer-calibration | ../ot-loc-calib | 873c0e9..b7872d5 (src last changed ecf8cdf) | docs/reports/20261213_0620_localizer_calibration.md |
| 14 | replay-tolerance | ../ot-replay-tol | 6ce6273, 74f9880, 88b2075, c85df69, 30747ee, b454693, cce4bf6 | docs/reports/20261213_1352_replay_tolerance.md |
| 15 | runner-time-limits | ../ot-runner | b874081, 6bada83 | docs/reports/20261213_0440_runner_time_limits.md |
| 16 | nav-forward-creep | ../ot-forward-creep | c2d5661, d94859c, bc33517, efe7efe | docs/reports/20261213_0746_forward_creep_build.md |
| 17 | perception-certainty-drivein (perception-standin cd63ed3) | ../ot-certainty | 7714838, 60bfaf7, 5fc42a0, c76e619, dc9dab4, fbdd42b | docs/reports/20261213_1209_perception_certainty_drivein.md |
| 18 | look-coverage | ../ot-look-coverage | bd9ed1c, 42c9a11, 3c2e6e8, b346083, b6e4d56 | docs/reports/20261213_1205_look_coverage.md |
| 19a | hang-repro (runner-time-limits 6bada83) | ../ot-hang-repro | 921a139, 44c298b | docs/reports/20261213_2300_hang_repro.md |
| 19b | transit-crash-fix (main 81a5577) | ../ot-transit-crash | 4a93340, 109115b | docs/reports/20261213_2236_transit_crash.md |
| F1 | f1-heading-follow (nav-heading-planner 8bd3335) | ../ot-f1 | 4a6729d, c6e21a2 | docs/reports/20261213_2351_heading_follow_failures.md |
| F2 | f2-filter-bias (localizer-calibration 60931fa) | ../ot-f2 | 613e0f8, 36e05c4, 45a3496, 882d6f5 | docs/reports/20261214_0033_filter_bias_vs_noise.md |
| F3 | f3-creep-false-conf (nav-forward-creep efe7efe) | ../ot-f3 | a325947, dd5c7c8, d42353e, 5f9382d | docs/reports/20261213_2312_creep_false_confidence.md |
| F4 | f4-n5-readers (stance-nopeeking 49c92ca) | ../ot-f4 | bc49a02 | docs/reports/20261213_2301_n5_readers.md |
| F5 | f5-drive-bias (creep-drift-diagnosis 0ff608a) | ../ot-f5 | 3e878e7, 858463d, cc58cdd, fe084ff, c9c6ac8, 2e20df9, be05ec1 | docs/reports/20261214_0045_drive_bias_buildup.md |
| F6 | f6-cross-arm-push (arm-lag-diagnosis da775e9) | ../ot-f6 | 29ace09, 7cd68d5, 5cabc5d | docs/reports/20261213_2330_cross_arm_push.md |
| F7 | f7-ray-whatif (perception-bias-diagnosis 8c6ae24) | ../ot-f7 | cd0ff47, 9f4e262, bf81923 | docs/reports/20261213_2357_ray_whatif.md |
| F8 | f8-stool-clearance (base-clearance-diagnosis 92d1814) | ../ot-f8 | 33393d9, 3293351, 5789e99 | docs/reports/20261213_2358_stool_clearance.md |
| F9 | f9-check-order (exact-check-profile e7c61e8) | ../ot-f9 | 8241c1b | docs/reports/20261213_2304_check_order_whatif.md |
| F10 | f10-segfix-count (transit-crash-fix 109115b) | ../ot-f10 | f5b9acf, 68807e2, 9d71443 .. 81dbf26 | docs/reports/20261214_0221_segfix_counts.md |

Report paths are relative to each branch's worktree. Run log commits on main end at this report's commit (previous a6528a3).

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

F1-F10 change no src/ or config, so they need no byte check.

### Test results

| Item | Test | Result |
|---|---|---|
| 12 | nav_pipeline_follow_test | heading 5/14 (CREEP_IN 11.1 mm); 2d 14/14 (F1 reproduced both) |
| 13 | localizer_test; Part C selftest; self_orientation_test | PASS; PASS; 22/22 |
| 14 | tolerance copy-check; nav_pipeline_follow_localizer_test; nav_pipeline_follow_test; mpvi_pipeline_test | all exit 0 (22889 ticks within tolerance; 14/14; 14/14 bit-identical; 14/14 bit-identical, 15175 ticks) |
| 15 | runner_limits_selftest | 29/29 |
| 16 | nav_n7_forward_gate; self_orientation; nav_follow_localizer | 17/17; pass; pass |
| 19a | stance_select_pipeline_test x3 via the new runner | 3/3 exit 0, 619-644 s, 7/7 checks; forced 60 s limit -> TIMEOUT, 8 capture items, TERM sufficed |
| 19b | transit_clearance_test (main, unchanged) | exit 1, 14/15 (IndexError 282 vs size 258) |

### Key numbers

**Items:**
- 2: stops at 39.5-49.8 mm, at 0.30 m/s. Localizer median error 2.6 cm. Stopping distance 2.4 cm (hold) or about 30 cm (drive ramp).
- 3: median s / failures caught alone per part: view 0.01 / 10, ik 1.4 / 5, place 26 / 4, trial run 23 / 4, body 0.34 / 1, clearance 0.11 / 0, occlusion 0.45 / 0.
- 13: coverage at 2.45 sd 99.8 → 95.6 %; heading at 2 sd 99.7 → 93.8 %. Parking: realistic 0.10 cm, harsh 3.32 cm.
- 14: replay-vs-live gap: base 1.28e-7 m, arms 2.32e-3 rad, objects 1.14e-3 m.
- 17: changing updates median 7 (4-12). Shift median 11.6 mm (p90 28.8). Uncertainty shrinks a median 20.4 %.
- 18: both objects visible at the first look from 4,335 of 5,111 approach points. Never seen: 654 of 21,120 cells (599 behind furniture).

**F1** (heading vs 2d):

| | heading | 2d |
|---|---|---|
| Cross-track at the last turn | 22-23 mm | 11-12 mm |
| Sideways error at DRIVE hand-over | 7.8 mm | 5.2 mm |
| CREEP_IN end, sideways | 10.4 mm (fail, limit 10) | 7.9 mm |
| Route corners (stop-and-turn) | 3 + start | 11 + start |

**F2** (coverage at pos 2.45 sd / head 2 sd, with median ratio pos / head):

| case | realistic | harsh |
|---|---|---|
| bias only | 100 / 100 (0.21 / 0.14) | 100 / 100 (0.34 / 0.30) |
| noise only | 99.1 / 99.3 (0.45 / 0.28) | 88.0 / 87.1 (0.94 / 0.58) |
| both | 99.9 / 99.4 (0.46 / 0.29) | 90.2 / 86.3 (0.92 / 0.59) |

- long_harsh, position at 2.45 sd: bias 100, noise 85.7, both 87.8.
- Harsh parking, one draw: bias 0.68, noise 2.65, both 1.61 cm.

**F3:**
- Start 25 was 15.5 cm off (8.0 along, 13.3 right). Filter spread 1.7 cm.
- 10 scans passed: cluster 0.964-0.980 against 0.95; good fit 0.801-0.814 against 0.80.

**F5** (net goal-lateral change in DRIVE, estimate minus truth):

| seed | mm | main source |
|---|---|---|
| 3 | −3.0 | straight |
| 4 | −10.1 | turns (−3.9, −6.2, −4.8) |
| 1 | −1.1 | straight +13.2, turn −11.6 |
| 2 | −9.4 | straight |
| 5 | −3.4 | straight |

**F6:**
- Seed 1 distance: raw 73.6 mm, filtered 95-165 mm, against a 30 mm margin.
- Right arm within 0.005 rad of home.
- Release 0.018 m/s. The gap rule would allow 3.4 m/s.

**F7** (horizontal error cm, noise off / on median):

| seed | today | bottom edge | mid-height |
|---|---|---|---|
| 1 | 4.71 / 4.30 | 2.81 / 3.33 | 0.81 / 1.43 |
| 2 | 5.84 / 5.28 | 3.51 / 4.04 | 0.53 / 1.59 |
| 3 | 3.94 / 3.58 | 3.82 / 4.19 | 1.14 / 1.49 |

**F8** (true / estimated clearance, mm, by layout):

| layout | 1 | 3 | 4 | 5 | 7 | 11 | 19 |
|---|---|---|---|---|---|---|---|
| true | 43.4 | 44.5 | 55.2 | 37.2 | 29.8 | 60.6 | 37.3 |
| estimated | 48.2 | 49.1 | 42.9 | 41.0 | 39.1 | 45.2 | 41.4 |

- Planner inflation 0.30 m; route-check growth 0.05 m; follow = False.

**F9** (weighted time per candidate):
- Today 2.99 s, rank 17 of 360. Cheapest-first (view first) 2.69 s.
- Sample: 98 of 894 failures, 29 layouts.

**F10:**
- Transit occlusion call: A gives beaker 61 % hidden, hotplate 10.9 %, verdict fail, with 35 unlisted pixels left out. B gives the same IndexError.
- Layouts: 1,028 stances, 261 pass the view gate. A and B change 0 counts and 0 verdicts.

### PROVISIONAL values

| Item | Values |
|---|---|
| 13 | Filter factor 1.0 and the pass lines |
| 14 | REPLAY_TOL: base 1 mm, heading 0.001 rad, arms 0.0232 rad, objects 11.4 mm, events 1 tick, factor 10 |
| 15 | Floor 600 s, 3 × median, VM-gap 30 s |
| 16 | Creep values |
| 17 | Trigger: shrink ≥ 20 % or shift > 10 mm |
| 18 | Lens and tilt ranges, pan/tilt steps, first look |
| 7 | Analysis thresholds |
| F6 | MARGINS robot_robot_m 0.03 (config.py:34; already PROVISIONAL in code) |
| F8 | The estimate is extrapolated over 20-87 ms log gaps |

### Not run, and why

**Items:**
- 5: the sample of 421 never-checked candidates. Dropped by David.
- 12: the turn-cost sweep.
- 15: the full suite on the new runner.
- 7: forward kinematics for the pad distances.
- 17: layouts (the runner has no layout argument).
- 18: tally of the furniture blockers.
- 11 step 5: the readers were not switched (design question, see F4).
- 19a: about 10 more runs for a stall rate, and a test that ignores TERM (KILL/HUNG paths).

**Follow-ups:**
- F1: the localizer follow variant, the turn-cost sweep, and per-tick lateral logging (needs a src change).
- F2: realistic staging, multiple staging seeds, featureless drives.
- F5: reported odometry in turns (d1 saw m/s spikes), a stop-and-scan test, a heading-coupling test.
- F6: an instrumented seed-1 rerun to find the 0.022 m/s formula.
- F7: perception episodes and the base-circle candidate.
- F8: a base-only footprint, A* on the planner grid, the base top height.
- F10: an episode with fix A, whole-check verdicts, and the source of the extra ids (282 and 35 px).

### Incidents

- Kernel OOM kills from runs over 4 GB. Fix: 6 GB caps.
- Haiku usage limit, 07:00-07:46.
- 6 GB jobs starved in the queue. Fix: the prio.sh helper, which had three faults of its own, all fixed (about 40 min of idle slot time).
- Item 18's first run was invalid (about 5 h added).
- Item 7's 8 GB rerun could never be admitted, so it was cancelled. The 6 GB run was sufficient.
- API certificate errors around 23:10 killed the F1, F3, F6 and F10 workers. All were resumed; their jobs survived.
- Script bugs found by the workers themselves and rerun:
  - F5: d1 and d2 discarded.
  - F7: self-check tolerance set to the CSV rounding step.
  - F10: first layout sweep invalid (beaker not placed). OOM at 4 and 6 GB, so it was rerun in two-layout chunks.

## 3. Needs a decision (David)

**Navigation and localization:**
1. Item 12 and F1: the default planner. Options for the follow-test failure:
   - stop at corners
   - hold DRIVE until the sideways error is small
   - tighten the hand-over tolerance
   - add a sideways creep correction
   - tune the turn cost, or no corners in the last metre
   - keep 2d as the default
2. Item 13 and F2: the filter factor (1, between 1 and 2, treat harsh separately, or back to 2). Also: the pass line pooled or per condition, whether harsh is a design case, and accepting 29/30. Modelling the bias is a separate filter change, and F2 shows the bias is not what drives the under-coverage.
3. Item 2 and F8: the 50 mm clearance limit, and whether to put the planner (follow) in the DRIVE loop. Its footprint includes arms and torso and would reject the stool route. Also: speed limit, path check in DRIVE, true or estimated pose.
4. Item 6 and F5: which creep-drift fix to test first, and whether a stop-and-scan is allowed. Also: are goal yaws of −106 to −159° intended, and is seed 4's −123° then +123° turn pair intended staging behaviour.
5. Item 16 and F3: the N7 variant (build, strict, or both), the PROVISIONAL creep values, and whether to keep allow_forward_before_confident (its retry drive caused the start-25 false confidence).

**Arms:**
6. Item 7 and F6: options for the cross-arm push and the slow release:
   - an instrumented rerun to find the 0.022 m/s source
   - accept the slow release
   - change the lag or approach limit
   - change the place choreography
   Also: whether OVER closes on settle.

**Perception and checks:**
7. Item 1 and F7: the image point for the ray. Mid-height ray (box centre, plane lifted by h/2) is the strongest candidate. The beaker height M102 is pending.
8. Item 19b and F10: adopt fix A? Fix B as written does not fix the crash. Trace the extra ids before trusting A's numbers.
9. Item 3 and F9: stop the exact check at the first failure, and move view to the front of GROUPS (M398).
10. Item 11 and F4: what "through the map door" means for exact geometry: (A) primitives in each check's model, (B) labels only, or (E) wait for the world-model builder. Also: hotplate and beaker shapes, and the cache-key form.
11. Item 5: voxel reach bins, hand points, corridor line, place proxy.
12. Item 17: the fast-check trigger, the false pre-drive estimate, and per-frame camera pose logging.
13. Item 18: tilt range, single spawn pose, approach set, and the furniture tally.

**Replay and tooling:**
14. Item 14: factor 10; the 11.4 mm object limit against the 6 mm placing check; whether localizer replays should be bit-exact; velocity limits; the "bit-identical" text; whether to regenerate or retire the Oct 20 recording. DROPPED 2026-12-15 (David; M778).
15. Items 15 and 19a: runner floor, multiplier and VM-gap threshold; HUNG memory; refresh the median (n=1); more runs for a stall rate; a test that ignores TERM.
16. Item 9: commit-rule tier (b) threshold, and the STAND-IN default (M562).
