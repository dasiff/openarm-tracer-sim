# Seeds 1-3 and the full suite on backout-lift (pedestal raise back-out)

Times are Eastern (EST). Seeds ran 10:45 pm to 11:33 pm on Dec 30; the suite ran 11:33 pm Dec 30 to 3:04 am Dec 31 (3 h 31 min). Branch backout-lift at d738fd44 (code and tests unchanged from d40f578e). No merge, no push.

## Plain summary
The three seeds, run with normal settings, all succeeded. The full suite ran 140 tests: 133 passed and 7 failed. Four of the failures are the four known ones from hotplate-camera (same checks failing with the same numbers). Three failures are new, and all three come from the worktree, not the code. The worktree's own data folder lacks files that are not stored in git (the older demo recordings and the camera baseline file), so those tests could not open them. I confirmed this by running the same three tests from the main checkout, where the files exist: all three passed. Those main-checkout runs test main's code, not the branch's code, so they show the data is the cause but do not run the branch's code against the data. Nothing was fixed. The six big tests passed at 8 GB, one at a time. The two tests new on this branch passed (39/39 and 14/14).

## Seeds (tag m24, true-distance observer, forearm exemption on, no forced failure)
| seed | outcome | place offset | handoff | recording |
|---|---|---|---|---|
| 1 | SUCCESS | 11.08 mm | 55.1 s | run_20261231_034735.npz |
| 2 | SUCCESS | 9.51 mm | 59.7 s | run_20261231_040258.npz |
| 3 | SUCCESS | 4.15 mm | 71.0 s | run_20261231_041745.npz |
Last night on hotplate-camera (forearm exemption): seed 1 9.42 mm, seed 2 8.4 mm, seed 3 4.08 mm. Seed 1 hotplate moved 0.032 mm at most. Outputs: data/m7/m24_seed*/ and m24_seed*_obs.json.

## Suite compared with hotplate-camera (134 pass, 4 fail of 138)
This branch adds 2 tests (backout_clearance_test, safety_filter_zone_clip_test), so 140 tests; 133 pass, 7 fail.
- Same four known failures: reach_map_restamp; no_peeking_guard_test (src/localizer_log.py line 67); safety_filter_braking_test ("released when the command moves away, then speeds up on the S-curve", v 0.0046); perception_kinds_test (2 checks, hotplate base error 10.9 mm).
- New tests: backout_clearance_test 39/39 and safety_filter_zone_clip_test 14/14, both pass.
- Three new failures, all worktree data missing (not fixed):
  1. search_timeline_test: FileNotFoundError data/demo_record/rerun_staging_20261113_000814/candidates_list.json.
  2. search_display_isolation_test: FileNotFoundError data/demo_record/rerun_staging_20261228_1810/candidates_list.json.
  3. cc_loop_tests: FileNotFoundError data/cc_baseline/manual_headless_cams.csv (then the known harmless EGL teardown error).
  In this worktree data/demo_record holds only stance_search and data/cc_baseline is missing. Last night's branch worktree evidently had them. From the main checkout the three tests exit 0 (logs data/logs/bo_confirm_0805_* in the main repo).
- Big six, 8 GB, each admitted within 1 s: nav_pipeline_follow_test 14/14, nav_pipeline_follow_localizer_test 14/14, stance_select_pipeline_test 7/7, stance_select_moved_test 9/9, mpvi_pipeline_test 14/14 (first completed run on this branch), pipeline_perception_success_test 3/3.
- Recovery tests: orchestrator_retry_test 13/13, plan_failed_pick_test 14/14, forced_failed_pick_rule_test 7/7, release_gripper_fixes_test pass. No timeouts, no hangs, no reruns.

## Technical block
- Driver: tmux bo_run, scratchpad driver_bo.sh; status data/logs/backout_run_status.txt; summary data/logs/suite_branch_backout_summary.txt; per-test logs suite_branch_backout_<name>.log (worktree).
- Temporary edit: one line in experiments/run_tests.sh (cap 8, headroom -1.5, i.e. admission at MemAvailable >= 6.5 GB, as last night). Restored by the driver with git checkout; git status shows no change under experiments/ or src/.
- Needs a decision: whether the worktree should get the missing data (symlink to main's data, as the other worktrees have) before the branch is merged; then rerun the three tests with the branch's code.
