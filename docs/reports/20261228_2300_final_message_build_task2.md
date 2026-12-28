# Final message: build task 2 and the Dec 28 evening orders (branch hotplate-camera)

Written for: David. All times are Eastern (EST, VM clock minus 5 h).

## Plain-language summary

**What was stopped.** At 5:33 pm I ended only the runs I had started: the targeted test loop (it was in the middle of the whole-task camera test), the queued reruns of two big safety-filter tests at 6 GB and the bench comparison behind them, the queued 10 pm main-only full suite, and two monitors. Finished results are kept. At about 5:53 pm I stopped the first set of seed runs when your second order arrived (seed 1 of that set had not finished; its folder `data/m7/m8_seed1` is partial, ignore it). Earlier your reorder had already cancelled three groups of runs: the stop-distance what-if, the locator "before" runs and the push-rounds-10 runs. Nothing else of mine is running except the new queue described at the end.

**Where the scripted pick and place gets its targets.** The scripted pick and place stands in for the arm policy (the VLA). On both main and hotplate-camera it takes the beaker from the simulator's true beaker (since Dec 15, M861). The hotplate was different. On main the world model's hotplate entry is the simulator's own truth entry, so it was already true. On hotplate-camera that entry is the camera estimate, so the place aimed at the estimate: that is why seed 2 put the beaker 53.7 mm off the plate centre in the earlier branch run (the estimate was 30 mm off). Now, on hotplate-camera only, the stand-in reads the true hotplate position and plate height. These reads are marked as the stand-in's in the code. The no-peeking guard test does not flag them (it only scans the perception folder), so I listed them in the decision row M1080.

**The robot's own pose.** Your second order asked that the stand-in turn true positions into arm targets with the robot's true pose. I checked, and it already does: row M863 (Dec 15) moved the stand-in's arm geometry and heading to the true base pose, and the code still has that. So I changed no code for this order and wrote row M1082, which says where this is done and what the stand-in still takes from the robot's own estimate (the list of approach angles from the planner's check at the estimated stance, and fixed heights from the catalogue). I did not touch those.

**The bias term (M710).** Following your decision, for box-shaped objects the term is dropped where the edge fit works and kept where the fit fails. Round objects are unchanged, so they did not already differ. No formula or number changed. Effect on the hotplate: its claimed uncertainty (sd) at the hand-off fell from 16.5 / 21.5 / 14.1 mm to 10.5 / 14.0 / 8.8 mm (seeds 1 / 2 / 3), so the margin and slow zone (10 mm plus 3 sd) shrank from 60 / 75 / 52 mm to 41.5 / 52.0 / 36.4 mm. The error was inside 3 sd at the hand-off in all three seeds. But later in the run (about 90 s onward, during the place) the fused hotplate position drifts to about 50 mm off in seeds 1 and 3, which is more than 3 sd there. I have not investigated why; the plate itself did not move (at most 0.03 mm).

**Seeds 1 to 3 with all of today's changes.** All three succeeded. Place offsets: 9.51, 14.24 and 3.39 mm. In every seed the whole base of the beaker rests on the plate (at least 27 mm of room to the plate edge). Because the place now aims at the true hotplate, the place offset no longer tests the locator. The robot's own position estimate at the stance was off by 4.3, 6.6 and 17.2 mm (seed 3's is the largest). The stand-in is not affected by it.

**Rest latch (read-only).** The rest latch is a switch in the safety filter's braking layer. Off: an arm that has stopped with less than 1.33 mm of room left in front of it (one control tick of travel at the speed cap) stays frozen for good, because the stopping-distance test includes that one-tick cushion and the release needs more room than the cushion. On: at rest the cushion is not counted and the stop releases as soon as there is any room, so the arm creeps forward into the last millimetre. It was added to fix the seed 2 stall (the arm stood 90 mm short of its waypoint, with the hand 16 mm from the bench, no hold shown). Decision row M954 (Dec 20) asked for it, marked "PROVISIONAL, David to confirm". It was switched off on Dec 20 because the first closed-loop checks failed, and switched back on on Dec 28 in the queued task part B (row M1070) after seeds 1 to 3 succeeded with the same place offsets. The five failing checks in the two braking tests fail because the arm now stops 0.003 to 0.04 mm past the stop target instead of 0.6 to 1.3 mm short of it, and keeps creeping instead of freezing. The checks demand "at or before the target (1e-9 m)", "speed exactly zero", "pose exactly held", and "speed under 1 mm/s after release". I read all five as out-of-date checks, not worse behaviour, because the overshoot is 0.2 percent of the 20 mm between the stop target and the margin. I could only test this with synthetic arms plus the seed runs recorded in M1070, so I cannot rule out a real-arm effect.

**Merge recommendation: not yet.** The branch full suite has not run, the whole-task camera test and the two 6 GB reruns did not finish, and two things are open: the hotplate estimate drift late in the place, and the bias-term decision, which now needs your confirmation row.

## Technical block

**Branch** hotplate-camera (worktree `/home/vboxuser/projects/ot-hotplate-camera`). Nothing pushed, nothing merged into main.

**Commits this stretch (branch):** 18a317c5 rows M1077-M1079 + run_tests lines + study data; a5701fe0 design plan; e9d74ccf README; **4754c7de** stand-in aims at the true hotplate (M1080; `src/oracle.py`, `src/mpvi_modules.py`); **efb89d0d** bias term dropped for boxes where the fit succeeds (M1081; `src/perception/visible_features.py`, `docs/mpvi_decisions.md` rows M1080, M1081); **dde1afdc** row M1082; progress commits (8c4d940c, 2509edd9, the next one). Earlier in this task: 245746ca (neighbour parts exempt, M1078), 4b86bf7d (locator footprint), 65fe9a80 (rounds 20). Main: 6de4f2bc (queued suite cancelled).

### 1. Where pick and place get each target (file and line, after this change; the line before in brackets)

| target | main | hotplate-camera before | hotplate-camera now |
|---|---|---|---|
| beaker position (pick, place, recovery) | `src/mpvi_modules.py` 294-298 `obj_pose` -> `beaker_position` (the beaker_base site), used at 310, 332 (b), 481 | same | same |
| beaker height, bench top | `world.object_height` 310, 482; `world.bench_top_z` 315, 484 (catalogue constants) | same | same (not a position) |
| hotplate place position | 329 `world.object_pose(dest)`: the world model's hotplate entry = simulator truth entry (`hotplate_from_camera` absent, `hotplate_from_perception` False) = TRUE | same line: entry = camera estimate (`hotplate_from_camera` True, `src/task_config.py` 1243; `src/perception/source.py` `_hotplate_entry`) = NOT true | 333: `hotplate_top_position(model, data)` (new, `src/oracle.py` 192-197, the hotplate_top site) when the destination is the hotplate |
| plate top height (carry clearance, on-plate test, recovery) | `world.plate_top_z()` at 311, 458, 480 = truth entry | estimate: bench top + catalogue height (`src/world_model.py` 279-286) | `plate_top_true()` (301-303) at 315, 462, 484 |

Stand-in reads (all ORACLE, labelled in code and row M1080): beaker position (existing), hotplate top centre (new), plate top height (new). The no-peeking guard (`experiments/perception_no_peek_test.py`) scans only `src/perception/*` and `src/perception_source.py` and passes; it does not flag them. Main-style runs (truth entry) get identical values, so output there is unchanged. Noticed, not changed: module docstring lines 8 and 32 of `src/mpvi_modules.py` still say the modules read the world only through `object_pose`; parameter `carry_ref` (line 193) is never read.

**Second order (true pose).** The stand-in already uses the robot's TRUE pose: `src/mpvi_modules.py` 214 (`SensedKinematics(..., base_fn=lambda: robot_base_pose(model, data))`; `src/scratch_state.py` 73, 88) and 250 (`forward()`), since row M863 (Dec 15, amends M861). No code change; row M1082. Still estimate-driven in the stand-in's path, NOT changed: approach angles (`task_approach_angles`, `src/approach_angle.py` 29: from the full check at the estimated stance, applied to the true heading); `world.held_by`/`set_held`. The control loop's own kinematics (`src/control_loop.py` 436-445) use the estimate and serve the safety filter, not the targets.

### 2. Bias term M710 (row M1081)
`visible_fix` (`src/perception/visible_features.py`): `box_shaped = isinstance(r, (tuple, list))`; the term is 0 for a box in the fit's covariance (and in the two `locate()` calls of the no-config path). The fit's failure keeps the box-centre `locate()` result with the term (`src/perception/source.py _kind_locate`, unchanged). Round objects (beaker, `r` a number): unchanged, so they did not already differ. Diff checked by `git diff --name-only` (only the three named files), no formula or number changed.

### 3. Tests (targeted; no full suite; peak under 4 GB each)
Exit 0: `perception_no_peek_test`, `perception_locator_test`, `perception_visible_features_test`, `perception_box_footprint_test`, `perception_fusion_test`, `perception_detector_test`. Exit 1: `perception_kinds_test`, 2 FAILs, the same two as before today's changes (check 6 untouched: "with noise off the hotplate is located at its true base" error 1.09e-02 m; "horizontal error below 1e-6 m (noise off)": the catalogue hotplate is one full 0.18 m box, the real top plate is narrower). Logs `data/logs/dec28/m8t_*.log` (main repo). Earlier today (before the two code changes): 48 of 49 targeted tests finished, failures listed in section 6.

### 4. Seeds 1 to 3, all of today's changes (run 5:55 to 6:52 pm EST, whole task with `--perception`, true-distance observer, 6 GB cap; tag m9, outputs `data/m7/m9_seed*`, logs `data/logs/dec28/m7_m9_seed*.log`)

| | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| result | SUCCESS | SUCCESS | SUCCESS |
| place offset (beaker base to plate centre, truth) | 9.51 mm | 14.24 mm | 3.39 mm |
| (earlier branch run, estimate-aimed / main) | 14.27 / 9.44 | 53.73 / 3.76 | 14.26 / 4.14 |
| beaker rests fully on the plate (disc r 35 mm inside the 150 mm top; room to the edge x / y) | yes, 30.6 / 38.7 mm | yes, 26.8 / 34.8 mm | yes, 37.9 / 37.3 mm |
| hotplate fused sd at hand-off | 10.5 mm | 14.0 mm | 8.8 mm |
| margin = slow zone (10 mm + 3 sd) | 41.5 mm | 52.0 mm | 36.4 mm |
| true error at hand-off | 5.9 mm | 28.9 mm | 8.7 mm |
| error / sd; 3 sd covers it | 0.56; yes | 2.06; yes | 0.99; yes |
| fused error at end of run; covered | 5.9 mm (sd 8.9); yes | 20.0 mm (sd 10.6); yes | 51.7 mm (sd 10.8); NO (4.79 sd) |
| reads after hand-off with error > 3 sd; when | 24 of 230; 90.2-98.8 s (max 3.40 sd, 49.5 mm) | 0 of 211 (max 2.06) | 26 of 210; 95.2-113.0 s (max 4.79 sd) |
| localizer error at the stance (estimate minus truth) | 4.31 mm (along +1.95, lateral -3.84), heading -0.085 deg | 6.63 mm (-1.41, -6.48), +0.057 deg | 17.18 mm (-16.60, +4.39), +0.093 deg |
| true pose vs stance target / believed pose vs target | 5.39 / 3.66 mm | 6.78 / 4.03 mm | 20.99 / 3.90 mm |
| smallest true distance to hotplate: finger / hand / wrist (link7) | 43.4 / 46.6 / 47.3 mm | 42.5 / 42.6 / 42.8 mm | 20.3 / 25.9 / 27.3 mm |
| forearm link5 / link6; right arm | 88.5 / 82.7 mm; at least 174 mm | 75.4 / 77.3 mm; at least 130 mm | 93.4 / 72.2 mm; at least 254 mm |
| contact with the hotplate (held beaker; peak, span) | 5.90 N, 82.2-101.0 s | 1.83 N, 83.9-101.8 s | 7.82 N, 98.2-113.1 s |
| hotplate moved / tilt / turn (max) | 0.033 mm / 0.031 deg / 0.001 deg | 0.017 mm / 0.003 deg / 0.0002 deg | 0.027 mm / 0.023 deg / 0.002 deg |
| filter HOLD ticks (all within 100 mm of the hotplate) | 33 (84.3-84.5 s, SHAPE_RECHECK) | 0 | 0 |
| slow-zone limit (0.04 m/s) active: ticks (s); with hotplate the worst object | 1787 (11.9 s); 108 | 2961 (19.7 s); 925 | 891 (5.9 s); 243 |
| stop flag with the hotplate worst | 0 | 0 | 0 |
| statuses PASS / STEP_SHORTENED / KONG_PUSH | 3737 / 1882 / 2530 | 4190 / 791 / 2357 | 3568 / 2442 / 1602 |
| ticks over 10 push rounds | 34 | 0 | 46 |
| top true speed within 60 mm of the hotplate: wrist / hand / finger | 0.044 / 0.049 / 0.145 m/s | 0.067 / 0.092 / 0.130 m/s | 0.057 / 0.058 / 0.206 m/s |
| contact pairs seen | held beaker with bench (before pick), with hotplate (place) only | same | same |

Notes: the localizer error at the stance is DERIVED, the difference of the staging report's `base_pose_error_at_handoff` (believed pose) and `..._ORACLE_true` (true pose) vectors, both against the same stance target; there is no direct estimate-minus-truth log field. The speeds above are true speeds of the hand parts from the simulator, including finger actuation. Seed 2's wrist/hand ran 0.067 / 0.092 m/s inside 60 mm of the hotplate, above the 0.04 m/s zone limit: not investigated. The late rise of the fused hotplate error (seeds 1 and 3) coincides with the place; the cause (occlusion by the arm or beaker, or the object recognizer's box) was not checked. The place offset no longer tests the locator (the place aims at truth). Seed 2's earlier 53.7 mm place offset is explained by the estimate-aimed place (its estimate was 30.4 mm off at the hand-off).
The effect of the bias-term decision (at hand-off, sd / zone, before then after): seed 1 16.5 -> 10.5 mm / 60 -> 41.5 mm; seed 2 21.5 -> 14.0 / 75 -> 52.0; seed 3 14.1 -> 8.8 / 52 -> 36.4. These equal the read-only replay's "removed" column (10.4 / 14.0 / 8.8), as expected.

Computing time and the bias-term study (earlier today, kept): row M1077 (computing times main vs rounds 20), row M1079 and `docs/reports/20261228_build_task2_data/` (bias check: as is / removed / literal / r-squared scaling).

### 5. Rest latch (`BRAKING["rest_no_cushion"]`, `src/safety_filter/config.py` 264; rows M954 (Dec 20), M1070 (Dec 28); `src/safety_filter/braking.py` 689, 737-738, 776)
With the latch on, `stopping_distance(..., 0 instead of cush)` at rest (hand speed under `stop_speed_m_s` 0.002 m/s), and a latched stop releases at room above 0 (not above the 1.33 mm cushion). Probe (synthetic arm, same code as the tests, `rest_no_cushion` True vs False):

| | latch off | latch on |
|---|---|---|
| `safety_filter_braking_c_test` step 4: final gap to the 30.0 mm target | 30.554 mm (0.55 mm short) | 29.985 mm (0.015 mm past) |
| `safety_filter_braking_test`: hand position vs stop target | 1.33 mm short | +0.003 mm past after 700 ticks; at the end of the "arm stopped" loop (200 ticks) the arm is still creeping at 3.7 mm/s, 0.56 mm short; settles 0.043 mm past after 300 more ticks, speed 0 |
| after the stop, one more closing command | out equals held pose, stop flag set | moves 0.027 mm in the tick, stop flag set |
| distance from the stop target to the margin | 20 mm (braking_test) / 20 mm (c_test) | unchanged; overshoot 0.2 percent of it |

Failing checks and why: (1) braking_test "hand stops at the stop target or just short": needs `x_stop - 5 mm <= x_end <= x_stop + 1e-9`; got 0.560003 vs 0.560000 (0.003 mm past). (2) "arm stopped before the obstacle": the test's loop waits for speed exactly 0.0 within 200 ticks; with the latch the arm is still creeping. (3) "stays stopped while the command keeps closing": expects the exact held pose; the latch released at room above 0 so the arm moves 0.027 mm. (4) "released ... then speeds up": expects speed under 1 mm/s after release; it is already creeping (4.6 mm/s). (5) braking_c_test step 4: needs the final gap on the safe side of the target within 1e-6 m; got 15 microns past. All five vanish with `rest_no_cushion=False` set in-process (both tests then exit 0). Judgement: out-of-date checks (they encode the old rule that a stopped arm freezes short of the target), not worse behaviour; M954 itself recorded that the last creep step can overshoot the target by a fraction of a millimetre and left open whether a latched stop below 0 room should release. Caveat: synthetic arms only; the real closed-loop evidence is M1070 (seeds 1 to 3 unchanged) and today's seeds. Not changed: the checks (decision for David below).

### 6. Failing tests today (all on the branch; same two braking failures on main)
`safety_filter_braking_test` (4 FAIL) and `safety_filter_braking_c_test` (1 FAIL): section 5. `perception_kinds_test` (2 FAIL): section 3. NOT finished: `safety_filter_spec_test`, `safety_filter_sequential_push_test` (exit 143 at the 4 GB cap; need CAP_GB=6, not rerun), `pipeline_perception_success_test` (cut off by the stop order at 5:33 pm), bench comparisons (manual / teleop / policy) not run. Pipeline run on the branch itself: the three seeds above.

### 7. Not built / stopped
Stopped at 5:33 pm: tmux m7tests, m7rerun, m7mainsuite (queued 10 pm main full suite), monitors bfafv2ddo and b26j14zt1. Stopped at about 5:53 pm: tmux m8seeds (seed 1 partial). Skipped on your reorder: what-if (stop distance 0), locator "before" runs, rounds-10 runs. Not built: a change of the approach-angle source, a force limit, any new number.

### 8. Needs a decision
1. Bias term (M1081 is recorded as your decision; PROVISIONAL): the fused hotplate error exceeds 3 sd in seeds 1 and 3 late in the place (max 3.40 and 4.79 sd, about 50 mm). Margin and zone are 10 mm + 3 sd, so the filter's margin was smaller than the real error then. Cause not investigated. Options: leave; investigate occlusion in the object recognizer stand-in during the place; freeze the hotplate estimate once the beaker is on it.
2. Out-of-date braking checks (section 5): option A update the five checks to a tolerance (for example 0.1 mm past, "settles" instead of "freezes"); option B keep the latch off (the stall returns). I changed nothing. Row M954/M955 stay PROVISIONAL.
3. `perception_kinds_test` check 1 and check 6 (catalogue hotplate footprint is the full 0.18 m box): update or give the catalogue the top plate's footprint.
4. Approach angles are chosen on the estimated stance (row M1082): make the stand-in recompute them from the true pose, or keep.
5. Seed 2: stand-in wrist/hand speeds 0.067 / 0.092 m/s inside 60 mm of the hotplate (zone limit 0.04 m/s); unexplained.
6. Merge: do not merge into main yet (branch suite not run; items above).
Carried: `_rules_for` cache key lacks `position_sd_m` (`braking.py` ~216); the allowed-contact neighbour (hotplate) loses palm-surface/held-surface rules; the filter's own `top_in_zone` 0.83 m/s artifact in `exempt.json`; `braking.py` 641 default neighbour for `stop_gap`.

### 9. Decisions made without you (taste/design, with the alternatives)
- Hotplate truth read via a new `src/oracle.py` function (alt: read the site inside `mpvi_modules.py`; alt: make the world model's hotplate entry true for the stand-in only).
- Plate-top height also made true for the pick's carry clearance and the recovery (alt: only the place target).
- `box_shaped` decided by "r is a tuple or list" (alt: a new catalogue flag).
- Bias term also dropped in the path without config (alt: leave that path as it was, since the live runs use the config path).
- For the second order I made no code change (alt: copy the true pose in a second place; I judged it redundant with M863).
- Localizer error at the stance derived from two existing report fields (alt: add a new log field, which is a code change to the staging report).
- Seeds run under the true-distance observer, one at a time, 6 GB cap (as before).

### 10. Queue
10 pm (03:00 UTC) suites follow on the final code, one at a time: main first, then the branch, one detached tmux session `nightsuites`, logs `data/logs/suite_main_dec28_night_*` and the branch's own `data/logs/`. The summaries are `data/logs/suite_main_dec28_night_summary.txt` and `data/logs/suite_branch_dec28_night_summary.txt` (in the respective worktrees).
