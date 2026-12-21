# Unfinished branches, bench-distance result, M540 coverage, origin check (2026-12-21)

Written for: David (decides which branches to merge, keep or drop). Read-only study: nothing deleted, moved, merged, pushed or run. "Main" is main at 2b67bdf7; "vfp" is overnight-2-vfp-fix (493da24a). "Could not tell" means the evidence in git, the reports and the logs does not show it.

Method for "solved another way": for each branch I checked (1) whether its commits are in main or vfp (`git cherry`: none are, for all 14 branches), (2) whether its decision rows exist on main or vfp, (3) whether a feature it adds is present in main or vfp source (searched by name), (4) what the design plan on main says. A feature absent by name could still exist under another name; where that matters it says "could not tell".

Rows introduced by the branches (NAV-60..65, NAV-90..92, NAV-105..111, NAV-115..119, M800/801, M810..814, M820..829, M840..846, NAV-77..79) exist on neither main nor vfp. The branches' reports (all but navigation's plan) are on neither.

## 1. Files saved (Part 1)

| What | Result |
|---|---|
| pick_forearm_clearance.md in ot-night-1 and ot-night-2 | byte-identical (sha256 708ccdac...). One copy committed as docs/reports/20261220_1248_pick_forearm_clearance.md |
| bench_distance folder (11 files, 3.4 MB) | copied to ~/saved_from_worktrees/bench_distance/; `diff -r` against the original shows no difference |
| summary.json | docs/reports/20261214_1820_bench_distance_summary_layouts_09_14.json |
| housekeeping survey | docs/reports/20261221_2225_housekeeping_survey.md |
| Commit | 2b67bdf7, no Co-Authored-By line, not pushed |

## 2. Bench-distance result (branch p3e-distance-measure, item 3e)

- Run: `experiments/bench_distance_measure.py` on layouts 09 and 14 of the Shabbat rerun (~/runs/layouts30_shabbat). Four attempts on Dec 14: 15:18, 16:00 and 16:02 each ended EXIT 1 (stdout files); the fourth, started 16:17 and queued for the 6 GB slot until about 18:14, ended EXIT 0 at 18:20 with JOB_DONE. So the run completed once, on the fourth try. I did not read why the first three failed (the logs hold only memory snapshots and the command).
- summary.json holds 2 arrivals and 2 creeps (the only 2 of 30 layouts that reached the stance; the other 9 with an episode log failed in DRIVE on base clearance 40-50 mm).
  - Arrival (estimate minus truth): layout 09 along +0.67 mm, lateral -5.96 mm, heading -0.55 deg, 6.00 mm in xy; layout 14 along +2.75 mm, lateral -0.69 mm, heading -0.12 deg, 2.84 mm in xy.
  - Creep: duration about 10.3 s and 10.4 s; true distance to the goal 201.9 to 17.4 mm (09) and 199.6 to 12.8 mm (14); overshoot 0.0 mm everywhere.
  - Jumps of the estimate (0.1 s proxy, n = 205 pooled): mean -0.095 mm, median -0.084 mm, p95 1.25 mm, max 1.51 mm, sigma 0.786 mm.
  - Derived, PROVISIONAL: planned distance 19.4 mm, alarm distance 17.1 mm (standoff 15 mm, 3 sigma).
  - The file's own note: "PROVISIONAL. Two arrivals and two creeps only; the 0.1 s jump proxy is not per update."
- Gaps in the file: `code_commit` is null; `replay_divergence` is null for both layouts, so the replay's fidelity to the recording is not reported even though the branch report promised it. During ARMS and PEDESTAL the estimate differs from truth by a constant 68.0 mm (median, both layouts); the report on the branch does not explain this, and I could not tell why.
- Has anything used it? Yes, once: p3e-build (docs/reports/20261215_0130_bench_distance_planned_alarm.md, on that branch) computed 19.4 / 17.1 mm from it. David then SHELVED item 3e on 2026-12-14 late evening (row NAV-98; main's design plan line 580): the values are not used, the creep keeps its 10 mm stop, and the next step is to log truth and every localizer update in the 3h rerun. The 3h report on main (docs/reports/20261215_1047_layouts30_3h.md) is that rerun. Nothing in src/ on main or vfp reads the result. The branch report p3e-distance-measure still says "results to follow" (it was committed before the run ended).

## 3. M540: what it changed and what covers it

M540 = commit 331584c5 (2026-12-11, David). Only experiments/full_check_test.py and the decisions row changed. No expected value anywhere else.

| Change in full_check_test.py | Old | New |
|---|---|---|
| pad point | box centre (passed: open fingers straddle the 25 mm box) | 2 mm outside the box's rear thin face; now asserted to FAIL on "ik" |
| "6 cm to its right" point | 60 mm inside the box | renamed "right of the box, just outside it": on its ray, 2 mm past the box surface; with the box on, asserted failed == ["ik"] |
| control with box collision off | all three near points pass | only the behind and front points must pass (box is the cause) |
| new check | none | the point just outside the box STILL fails IK with the box off (observed 2026-12-11; the box is not its cause) |
| check count | 31 earlier (e52b7e7f) | 32 |

Later runs of full_check_test that I found (logs and reports, not rerun): 32 of 32, exit 0 on 2026-12-11 (r12 and suite_ovn logs), 2026-12-12 (docs/reports/20261212_0815_suite_lanes_job1.md), 2026-12-14 (p0 suite 16:17-16:20; exact-check early-stop 16:01; transit fix A; transit view), and 2026-12-15 11:41-11:43 (quick set, suite_quick_20261215_111330). The test file has not changed on main or vfp since 2481c4c8 (also Dec 11). I found no run after 2026-12-15, so the Dec 16-21 code changes on main and vfp are not covered by a recorded full_check_test run. The test is in run_tests.sh and quick_set.txt, so the next suite run covers it.

## 4. origin check

`git ls-remote origin` shows only refs/heads/main (f57d5762). overnight-2-vfp-fix, postplace-fix and synonym-test do NOT exist on origin; they are local only. (Local postplace-fix is at 6b3bd40c and moving: the other session is working on it.) Related: origin/navigation-localizer is b30b52d5 (local 792937cc, 3 ahead) and origin/cheating-audit-build is 81340764 (local d4a65297).

## 5. The branches

Legend: DONE = built and reported. Folder names in brackets.

### navigation-localizer [openarm-tracer-sim-navigation]
- Meant to: be the localizer line; its last 3 commits are the Dec 10-11 night's read-only "navigation no-peeking plan" (Part B).
- Finished: the plan, docs/reports/20261211_1304_navigation_nopeeking_plan.md (792937cc): 16 sites, decisions N1-N8. The report is also on main and vfp, but main's copy differs from this branch's (revised later, not checked line by line).
- Not finished: its own commit 4d6478f4 says overnight Parts A (arm-position trace), B and C (filter uncertainty) were "not started" on this branch; the branch holds no code.
- Solved elsewhere: yes. N1-N4, N7, N8 were built on nav-nopeeking, which is in main (design plan "Navigation no-peeking", NAV-13 to NAV-16). N5 (viewer shows the estimate) and N6 (margins widen with uncertainty) are "recorded only" on main.
- Follow-up: none for code. Untracked in its worktree: assets/ and two guess_clouds_failed_starts PNGs. A memory note from Dec 9 says the new manual reference "comes from navigation-localizer at merge"; the branch has no commit that could produce it, so that note looks stale. Could not tell if David still means it.

### p-demo-video [ot-demo]
- Meant to: render a demo video of one normal episode with overlays (brief docs/reports/20261215_0500_david_demo_video_brief.md, on main).
- Finished: `experiments/demo_episode_video.py` run pass plus render fixes; 7 commits, all WIP (last: no blue ghost after the localizer stops at the handover).
- Not finished: no report and no successful video. Videos in the worktree: demo_seed20261216_TIMEOUT.mp4, demo_seed20261226_TIMEOUT_REPLAY-MISMATCH-at-110s.mp4 and a stills mp4. Brief allowed up to 3 seeds; the log shows seed 20261216 tried. The with/without compare (step 3) is not done.
- Solved elsewhere: no. Main only has the Oct 27 demo (20261027_1125 report); videos/seed3_overshoot.mp4 on main is a different job.
- Follow-up: David decides whether the Dec 15 video is still wanted. If yes: the replay mismatch at 110 s (seed 20261226) and the timeout (seed 20261216) are the open faults.

### p3e-distance-measure [ot-p3e] (item 3e measurement)
- Meant to: measure arrival error and estimate jumps at the bench, to set a planned and alarm distance.
- Finished: the script (commits b8864410..d7604146) and the run (section 2 above); the result is now saved in git and in ~/saved_from_worktrees.
- Not finished: the branch report never got its results ("to follow"); replay_divergence not reported; only 2 arrivals.
- Solved elsewhere: item 3e shelved (NAV-98); the 3h 30-layout rerun on main logs truth beside the estimate.
- Follow-up: none required if the shelving stands. Needs David only to say whether to merge the script as a tool.

### p3e-build [ot-p3e2] (item 3e build)
- Meant to: put planned 19.4 mm and alarm 17.1 mm into config.
- Finished: config values (STAGING_CFG, PROVISIONAL), rows NAV-90, NAV-91, NAV-92 (proposal), report 20261215_0130.
- Not finished: nothing wired into the creep (reference mismatch: staging pose vs bench; a 19.4 mm stop breaks the 10 mm hand-off tolerance); NAV-92 back-out rule not built; sigma from 2 arrivals is not a basis.
- Solved elsewhere: not solved; shelved by David (NAV-98). Values not on main or vfp.
- Follow-up: none; drop or keep as record. NAV-90..92 rows exist only here, while main's NAV-98 refers to them.

### p3b-pickmiss [ot-p3b] (item 3b pick miss)
- Meant to: find why the pick misses by 5-8 mm after the route-follow changes (localizer test 7/14 with follow on).
- Finished: localizer diagnosis (20261215_0350): hand ends 5-8 mm from the beaker; cause traced to the creep-in S ending 0.27 deg off the goal heading (main about 0.1 deg); rows NAV-60..65; plus code in nav_follower, nav_smooth, staging_source (route-shape work, see below); analysis scripts.
- Not finished: the pick-miss split report (20261215_1155) says "Numbers: (to add after the run)"; its logging run was queued for the 6 GB slot, and I found no result. Choice of fix A, B or C is David's. Needs a decision list in 20261214_2120 (creep S 5 deg vs 2 deg verified; back-off 5 mm / 0.10 m PROVISIONAL; nav_follow_test check 6 conflicts; byte baselines change; localizer test 7/14 with follow on).
- Note: this branch sits on p3b-route-shape (12 commits, local only, not in main, not in your list), so merging it means merging that too. The route-follow code is on neither main nor vfp (`creep_s_max_deg` absent).
- Solved elsewhere: no.
- Follow-up: David chooses fix A/B/C; run the queued split run (about 25 min, 6 GB alone) before choosing; decide the p3b-route-shape merge.

### p3h-logging [ot-p3h] (item 3h)
- Meant to: run the 30-layout batch with perception on and log truth and localizer updates.
- Finished: wrapper `experiments/layouts30_episode_p3h.py`, batch call, summary script (31be2ae3). The batch ran (09:01-10:46 Dec 15) and its report is on main: docs/reports/20261215_1047_layouts30_3h.md (11 stances, SUCCESS 2, PLAN_FAILED 9, all DRIVE base clearance).
- Not finished: the wrapper itself is not on main, yet main's report names af6f9f6c on this branch as the run commit ("not merged"). So the result is on main but the code that produced it is only here. Whether the summary script's numbers were used in the main report: could not tell.
- Solved elsewhere: the report, yes; the tool, no.
- Follow-up: David decides whether to merge the 2 files so the 3h run can be reproduced. They touch only experiments/.

### p4a2-braking [ot-p4a2] (item 4, filter braking)
- Meant to: replace the PLACEHOLDER braking constants (0.50 m/s^2, 2.00 m/s^3) with measured ones.
- Finished: measurement (arm peak decel 1.35-2.6 m/s^2, jerk 58-445 m/s^3), constants 1.08 / 46.4, rows M810..M814, split test.
- Not finished: seed 1 rerun FAILS the place with 1.08 / 46.4 (HOLD SHAPE_RECHECK, TIMEOUT); split test: accel 1.08 with jerk 2.0 TIMEOUT stall, accel 0.5 with jerk 46.4 SUCCESS. Step 4 filter tests cancelled by the manager. The worker recommends NOT merging. Cause of the seed 1 navigation timing change (DRIVE 24 s to 36 s) open.
- Solved elsewhere: no; main and vfp keep 0.50 / 2.00 PLACEHOLDER (vfp's filter config changed 7 times since, but the two values are unchanged).
- Follow-up: David chooses: keep 1.08/46.4 and fix the HOLD, lower one constant (test accel alone or jerk alone first), or revert and keep the measurement as a note. The "jerk 46.4 alone works" result suggests the stall comes from accel 1.08, but that is the report's reading, not tested further.

### p-filter-shapes [ot-pfs] (item 1, M800/M801)
- Meant to: tighten the filter's arm shapes (left link 1 middle capsule, both link 2) and rebuild the zombie-pose neck table.
- Finished: shapes patched with an enclosure check, table rebuilt, rows M800, M801, report 20261215_0745. Capsule volume left link 1 -35 %, link 2 -7 %.
- Not finished: 14 of 17 filter tests pass; 3 fail because their saved expectations were written for the old shapes (braking_e 377, resolver SHAPE_RECHECK fixture, neck_margin 7 fixtures; sequential_push 2.4e-4 rad). Byte check not run. 11 filter tests not in run_tests.sh not run. Left shoulder mount is now the limit at 75-82 deg. Working pose (pan 0, tilt 50) still outside the table. Build tool tools/build_filter_shapes.py does not reproduce the committed arm shapes.
- Solved elsewhere: no (robot_shapes.json unchanged on main and vfp since the branch point).
- Follow-up: 7 decisions listed in the branch report (accept shape change and update 3 tests' expectations; tighten shoulder mount; neck at -59 while driving; mirror rule; split parameters; re-save sequential_push reference; fix or drop the build tool).

### p2c2-kinds-world [ot-p2c2] (detector kinds in the world)
- Meant to: let the detector and locator work for all known kinds (beaker, hotplate, stool, test-added), rows M820..M829.
- Finished: build in src/perception (detector, locator, camera_frames, log, source), new perception_kinds_world_test and study script, added to run_tests.sh.
- Not finished: perception_kinds_test 9 of 31 fail "from decided changes (not edited)": expectations need updating; perception_shared_source_test and 6 others were still queued at the last report; whether they ran afterwards: could not tell. 8 open decisions (stool seat label vs model vs wider sigma, occluded hotplate boxes, chair kind, catalogue, hotplate noise values PROVISIONAL, fused sigma, stool duplicate). Byte check not run.
- Solved elsewhere: partly different work. Main's detector.py changed once since (738ed2b6: WORLD_OBJECTS lookup table, M869); vfp's once. Neither carries M820-M829 ("kinds world" absent by name). Could not tell if M869 replaced part of this design.
- Follow-up: David resolves the 8 decisions; manager updates perception_kinds_test; run the queued tests; then rebase onto the WORLD_OBJECTS change (likely conflicts in src/perception/detector.py).

### p3g2-study [ot-p3g2a] (item 3g follow-up, NAV-76)
- Meant to: make "unseen space counts as NOT clear" (NAV-76) and study camera refusals, start 25 and a threshold sweep.
- Finished: NAV-76 code in depth_check, self_orientation, robot_specs; diagnosis scripts; rows NAV-77..79; report 20261214_2337.
- Not finished: with NAV-76 built, 0 of 30 starts are confident (all stop "no clear space to turn: upper body in the strip"); the sweep shows nothing (0 of 30 at all 7 settings); sweep 6b not run; 10 false refusals traced to a 0.3-0.7 deg heading error vs a 5 cm tolerance, thresholds unchanged. Band-height bug found (reported).
- Solved elsewhere: the band-height bug yes, on main (merge 76d73636, p3g-band-fix); the NAV-76 behavior no (`unseen_counts_as_blocked` absent on main and vfp, though row NAV-70 and NAV-76 text are on main). p3g4-lost-sweep replaces NAV-76's rule with a sweep-only version.
- Follow-up: superseded in effect by p3g4-lost-sweep. David decides between the two; the report's recommendation list (estimate a heading offset first; recalibrate on realistic errors 0.3-0.8 deg) is not acted on.

### p3g3-neck-drive [ot-p3g3] (neck while driving, NAV-105..111)
- Meant to: aim the neck at the bench while driving, with the path staying inside the allowed-angle table.
- Finished: neck path through whole-degree allowed cells, rate limit, route test 21 of 21, clamp test PASS, four_doors_guard exit 0 after re-pin; 2 reports (20261215_0506, 0556).
- Not finished: exit from the working pose (pan 0 / tilt 50) passes through excluded cells, needs David (cannot be in the table at the start); exit cells not checked against the 30 mm margin (not measured); table assumed unchanged by the pedestal lift (argued, not measured); bench-share numbers from the earlier clamp not rerun; rate limit 1 deg cell at about 30 deg/s PROVISIONAL; byte check not run (the neck now moves in every DRIVE, outputs reading the head or eagle camera should change); the table is being rebuilt by p-filter-shapes.
- Solved elsewhere: no (no path logic in neck_drive.py on main or vfp; the table and clamp are on main via p3g2-neck-wiring, route NAV-86 not built).
- Follow-up: David answers decisions 1-6 in the reports; byte check; rebase after the shape table changes.

### p3g4-lost-sweep [ot-p3g4] (NAV-76 upper-body sweep, NAV-115..119)
- Meant to: apply "unseen = blocked" only to the space the arms sweep.
- Finished: built, 5 degree steps, camera checks only while stopped; self_orientation_test, localizer_test, nav_n7_forward_gate_test (17/17), camera_position_check_wiring_test exit 0.
- Not finished: result 27 of 30 confident with 1 false confidence (commit 2ed88ca4); the target was about 28 of 30 with 0 false confidences. four_doors_guard_test exit 1 on static pins (23 unlisted reads in each of depth_check.py and self_orientation.py, moved line pins); not re-pinned per the brief. Decision list in section 6 of the report.
- Solved elsewhere: no.
- Follow-up: David decides: re-pin the guard labels and label the new reads, or move the home-pose geometry out; whether 27/30 with 1 false confidence is acceptable. Which of p3g2-study or p3g4 to keep.

### p5b-reach-quickscore [ot-p5b] (D4 and 5b)
- Meant to: change the quick stance score (hard reach 0.745 m, soft from 0.65 m) and add a reach margin (5b).
- Finished: part 1 (D4) in src/stance_score.py and task_config; rows M840..M846; rescoring on the Dec 3 and Shabbat sets (1 layout changes its chosen stance in each).
- Not finished: part 2 (5b margin) NOT BUILT (sigma source, reachability test, sample count, random stream are David's). stance_score_test has one expectation the new value fails (over-extension 1.0 vs 0.95). Byte check not run. Pre-existing bug found: best_pedestal() uses undefined `view_model`.
- Solved elsewhere: no (stance_score.py unchanged on main and vfp since the branch point).
- Follow-up: David answers 5 decisions in the report (over-extension 1.0 or 0.95, elbow approximation, 5b parameters, test expectation, soft-zone shape).

### cheating-audit-build (no worktree)
- Meant to: the aa62 follow-up, Parts 1-4 and merge into main (Dec 7).
- Finished: the report (d4a65297, the single commit ahead of main): navigation check, test fixes (grounding 65/65, mpvi_monitor 15/15), VLM checker fix (src/orchestrator.py:335), identity runs identical, suite 75 of 75 on c9f15f9. Per the report the branch was merged into main (merge commit); the one extra commit is only the report. Local tip d4a65297 differs from origin/cheating-audit-build (81340764).
- Not finished (its open items): M435 confirm; navigation reads the live model not the map (staging_source); step-2 reroutes and parts 3-5 of the earlier task not done; plan_route fallback ends with a wrong final heading on two route sets; loose-shape storage (decision 4).
- Solved elsewhere: item 2 yes, by no-peeking N2 (NAV-14: planner obstacles from the lab map and world model, on main). Items 1, 3 and the loose-shape one: could not tell. M435: the row is on main, and appears TWICE there (two identical lines in docs/mpvi_decisions.md, a duplicate id); whether David confirmed it: could not tell.
- Follow-up: David confirms M435; the report itself is not on main (cheap to save). The branch can then be dropped.

## 6. Decisions for David (collected)

1. p3e-distance-measure / p3e-build: nothing pending; both can be archived after NAV-98 (keep or drop the branches).
2. p3b-pickmiss: choose fix A/B/C; decide the p3b-route-shape merge; approve the 25-min split run.
3. p4a2-braking: which braking constants.
4. p-filter-shapes: 7 decisions; 3 tests' expectations.
5. p2c2-kinds-world: 8 decisions; rebase after M869.
6. p3g2-study vs p3g4-lost-sweep: keep which NAV-76 rule; p3g4 guard re-pin; accept 27/30 with 1 false confidence.
7. p3g3-neck-drive: exit from the working pose; rate limit; byte check.
8. p5b-reach-quickscore: 5 decisions (5b margin parameters).
9. p-demo-video: still wanted?
10. p3h-logging: merge the 2 experiment files for reproducibility?
11. cheating-audit-build: M435, then drop.
12. navigation-localizer: drop (no code), note the stale memory entry.
13. Push: overnight-2-vfp-fix, postplace-fix, synonym-test exist only locally.
