# Overnight 2026-12-11 (manager session; David's pasted task, steps 0-4; no push)

Started 23:01 EST (04:01 UTC). Hard stop 07:00 EST (12:00 UTC).

## HOW TO WORK
- No package installs or downloads tonight (they are denied). If a speedup needs a new package, list it under Needs a decision with the time it would save.

## Step 0 (done 04:05 UTC)
- Nothing running: no tmux, no MuJoCo/python test processes. One other Claude Code process (VS Code tab, resumed) is open with no child jobs.
- systemd user timer openarm-suite-parallel: disabled and stopped (`systemctl --user disable --now`); script and unit files left in place.
- Main at f33317b, clean. Step 1 items already committed by the earlier session:
  - a 331584c (M540), b 0ee4c8f (M539, experiments/known_failing.txt), c 29c5d90 (M541), d 0ee4c8f (M537), e 3454efb (M538)
  - f(1)/f(2) switches f33317b (experiments/neck_switch_run.py), results in the commit message.

## Step 1 remaining
- f(1) DONE (read-only; wrapper experiments/neck_pair_diag.py, Haiku-written, reviewed; logs data/logs/ovn_f1_neckpairs_<test>.log).
  With the neck shapes OFF all four pass (f33317b: resolver, kong_style, spec pass; sequential_push passes its own 41 checks, its two sub-test checks
  fail only because the children do not inherit the switch). With the neck ON:
  * resolver / kong_style / spec, case "forced SHAPE_RECHECK" (hand-hand approach, left hand y 0.034 -> 0.026 m, stop_m -1): the LEFT shoulder capsule
    left_link1_3 (link 1 = shoulder category) is a closing candidate against head_bracket_plate 40.0 mm (raw 39.84), head_pan_servo 60.5, head_pan_part 72.3,
    head_tilt_bracket 74.8 mm (resolver also: eagle_cam_body_box 77.6 mm). A shoulder-category pair goes to step shortening, which can never pass with
    stop_m -1, so the result is HOLD SHORTEN_ZERO before the shape re-check runs. Nearest: mounting plate vs left link 1.
  * sequential_push, cases hand_vs_box_link7 and hand_link7_vs_box_converges (left link 7 pushed against a box): the left arm's push swings link 1 toward
    the camera: eagle_cam_body_box vs left_link1_2 33.9 mm at last, raw 31.2 mm (case 1) and 27.1 mm (case 2, inside the 30 mm margin);
    head_tilt_bracket vs left_link1_2 36.1 -> 34.7 / 33.0 mm. The neck pairs join the push, so the outputs differ from the saved ones (2.9e-2, 1.8e-1 rad).
- f(2) DONE (f33317b): with the neck mass at 1e-6 kg nav_pipeline_follow still ends PLAN_FAILED (base leaves the route at 44.4 s). Answer: no.
- f(3) DONE (read-only): "29/31" counts CHECKS of full_check_test on 84fdef2 (data/logs/suite_main84fdef2_full_check_test.log lines 51-52), not layouts.
  Failing: (1) control "with the box's collision off the same points pass": "6 cm to its right" fails IK with the box off; (2) "pad point at the box's
  centre passes": fails IK. Both points sat inside the new eagle_cam_body_box (M459). Item a (M540) moved them out; full_check 32/32 on f33317b.
  NOTE for David: M540 also flipped two expectations to the observed failures (pad point now asserted to FAIL; right point asserted to fail with box off).

## Step 2 prep (trial merge in a scratch worktree, aborted, removed)
- origin/main b30b52d = 5 commits (NAV-12) on top of 33facb8. Only conflict: docs/mpvi_decisions.md (ours M444-M541, theirs NAV-12 row): keep both, no renumber.
  Auto-merged: design_plan, progress, run_tests.sh (theirs drops the flock, ours adds known-failing lines), reach_map_build.py, beaker_hotplate_eagle_views.py.

## Step 3 prep
- Last full suite (84fdef2) took 166 min. Biggest: cc_mode_tests 2296 s, landing_cue 1257, beaker_hotplate_correction 1127, stance_select_pipeline 757,
  mpvi_pipeline 753, gripper_force 668, home_pose 528, grasp_lift 492, pour_scene 320, nav_pipeline_follow 308, nav_follow_sim 258.

## Step 2 merge (done 04:13 UTC)
- Merge commit 3b3bf20 (main + origin/main b30b52d). One conflict, docs/mpvi_decisions.md: both kept, no renumber; NAV-12 row placed after NAV-11.
- run_tests.sh auto-merge: origin's lock removal + our known-failing lines. Checked: changed .py compile; four_doors_guard_test, safety_filter_structure_test pass.

## Step 3 full suite (running)
- tmux ovn_suite: `bash experiments/run_tests.sh ovn_main3b3bf20`, start ~04:15 UTC; summary data/logs/suite_ovn_main3b3bf20_summary.txt; driver output data/logs/ovn_suite_driver.out.

- 05:46 UTC: command_bridge_test waited 8 min for admission (cap 6 GB + 1 GB headroom needs MemAvailable 7.0 GB; VM had 6.90-6.96 GB with VS Code / codegraph / two Claude processes). Not started; wrapper stopped (suite records exit 143). To rerun alone after the suite: same cap 6, SIM_ADMIT_HEADROOM_GB=0.5.

- Suite done 07:10 UTC (SUITE_EXIT 0): 71 exit 0. Non-zero: reach_map_restamp 1 (KNOWN, M539); safety_filter_resolver 1, kong_style 1 (SHAPE_RECHECK = known case f(1));
  OOM-killed at the 4 GB cap (journal 'oom-kill', exit 143): full_check, nav_pipeline_follow, mpvi_pipeline, safety_filter_spec, safety_filter_sequential_push; command_bridge not admitted (143).
- RERUN at 6 GB (alone, headroom 0.5): tmux ovn_rerun6, data/logs/ovn_rerun6.sh, summary data/logs/suite_ovn_main3b3bf20_rerun6_summary.txt (start ~07:14 UTC).

- RERUN6 done 07:34 UTC: full_check 0 (32/32, peak 4.48 GB), mpvi_pipeline 0 (14/14, 4.25 GB), command_bridge 0 (21/21, 5.92 GB);
  nav_pipeline_follow 1 (5/14; PLAN_FAILED at 44.37 s, base left the route = KNOWN f(2); test pins sim truth, NAV-12 localizer not exercised; peak 4.15 GB);
  safety_filter_spec 1 (forced SHAPE_RECHECK = KNOWN f(1)), sequential_push 1 (hand_vs_box_link7, hand_link7_vs_box_converges = KNOWN f(1)); both peak ~2.6 GB RSS but were OOM-killed at 4 GB in the suite (cgroup counts more than one process's RSS).
- STEP 3 RESULT: no NEW failure. Table data: scratchpad step3_table.txt (to go into the final report).

## Step 4 (in progress, worktree ../openarm-tracer-sim-speedup, branch suite-speedup; data/ = symlinks to main's entries, own data/logs; deps hard-link copies)
- 71f21cf: two-lane runner experiments/run_tests_lanes.sh REFTAG [TAG] + experiments/suite_lanes.py (Haiku-written, reviewed); run_tests.sh LIST_ONLY mode.
  Big (ref peak > 3 GB / unknown / arm_collision, cc_loop, command_bridge) alone; small in two lanes; estimate on 84fdef2 times: 9859 s serial -> 8905 s.
- Rejected tonight: lazy camera rendering (render order changes pixels: search_display_isolation_test notes the first render differs) -> Needs a decision only.
- Profile (cProfile, cc_mode_tests D, worktree): staging_source.clearances.nearest (Python pair loop with a norm per pair) ~45 s cum of 307 s; world_model _loose_entry
  loops all geoms per loose body each refresh ~24 s; numba compile ~45 s only because the worktree's cache was cold (main's cache is warm).
- ba036ef planner 6 GB caps; c5b39c8 hot-path edits (cc_mode D output identical, filter recording 37 arrays byte-identical).
- PROOF RUN: tmux ovn_lanes in the worktree, `bash experiments/run_tests_lanes.sh ovn_main3b3bf20 lanes_speedup ovn_main3b3bf20_rerun6` (start ~07:46 UTC),
  summary ../openarm-tracer-sim-speedup/data/logs/suite_lanes_speedup_summary.txt. Compare pass/fail and times against ovn_main3b3bf20 (+rerun6).
- (done) exact-equivalent edits (Haiku) to nearest (vectorised bound + 1e-9 three-way rule) and _loose_entry (per-body geom list); planner gets 6 GB alone caps from the rerun peaks.
- (old) Next: profile one staging episode after the suite to find repeated work in the big tests.

- PROOF RUN DONE (07:45-10:03 UTC, LANES_EXIT 0): TOTAL wall 8279 s (alone phase 7388 s, lanes phase 891 s) vs serial suite 10740 s wall
  (04:11-07:10) + 6 GB reruns. Sum of test times 9112 s vs 11412 s. Pass/fail same as Step 3 for 78 of 80; two changed:
  - four_doors_guard_test FAIL: my c5b39c8 nearest() edit shifted lines above the audited LABELS lines and added two read sites. Fixed in d3e7de2
    (same reads, as row copies; no line shift above the labels): guard PASS without touching its tables; cc_mode D output identical again.
  - stance_select_pipeline_test exit 143: cgroup OOM at the planner's 4 GB alone cap (ref peak 3.83 GB). Not caused by the lanes (it ran alone).
    c45ee70: alone tests whose sized cap (peak x 1.25 + 0.5) exceeds 4 GB get 6 GB. Rerun at 6 GB: see below.
  - Output (difflib, volatile lines dropped): identical except wall-time-throttled status lines, a libEGL warning interleave, timings/RSS, and the face
    notice (worktree had no git-ignored assets/private; now symlinked; the face is visual only, group 5, no mass/collision; lidar model hash differs for it).
  - full_check "6 cm in front of it" gave ['ik'] instead of []: this flips on main too (02:54 [] vs 03:37 ['ik'] today), pre-existing nondeterminism; check passes.
- d3e7de2 and c45ee70 are small fixes I wrote directly (not Haiku) because of the 07:00 deadline.

## Next
- (old) Step 4 planning/coding (no tests) in worktree ../openarm-tracer-sim-speedup, branch suite-speedup, while the suite runs.
