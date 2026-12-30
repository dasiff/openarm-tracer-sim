# Full test suite on hotplate-camera, run branch_dec29 (filter_from_measured off)

Times are Eastern (EST). The suite ran from 11:18 pm on Dec 29 to 2:51 am on Dec 30 (3 h 33 min; last night's branch suite took about 4 h 10 min).

## Plain summary

The whole test suite was run on the hotplate-camera branch with the measured-position switch off and the forearm exemption (M1095) in the code. 134 of 138 tests passed and 4 failed. That is exactly last night's branch result (134 pass, 4 fail), and the four failing tests are the same four, failing the same way. Nothing new failed, nothing timed out, nothing hung, and no test needed a rerun.

The four failures are the ones already known:
1. reach_map_restamp (exit 1): on the known-failing list.
2. no_peeking_guard_test: one read of simulator state that is not on the list of allowed reads, at src/localizer_log.py line 67 (make_localizer_monitor.step), same as last night.
3. safety_filter_braking_test: the check "released when the command moves away, then speeds up on the S-curve" fails (speed 0.0046 m/s). David said to leave it.
4. perception_kinds_test: 2 checks fail, "with noise off the hotplate is located at its true base" (error 10.9 mm) and "horizontal error below 1e-6 m (noise off)". Same as last night.

The six large tests ran one at a time with the temporary 8 GB cap and all passed:

| Test | Result | Started-finished (UTC) |
|---|---|---|
| nav_pipeline_follow_test | 14/14 | 06:07:54-06:23:49 |
| nav_pipeline_follow_localizer_test | 14/14 | 06:28:33-06:51:34 |
| stance_select_pipeline_test | 7/7 | 06:55:18-07:06:22 |
| stance_select_moved_test | 9/9 | 07:06:22-07:18:10 |
| mpvi_pipeline_test | 14/14 | 07:18:17-07:30:08 |
| pipeline_perception_success_test | 3/3 | 07:37:33-07:51:38 |

Each was admitted at once (0 to 1 s wait). The logs do not record a peak memory figure, so none is reported.

The temporary edit to experiments/run_tests.sh that raised those six to 8 GB was restored with git checkout after the suite showed ALL_DONE; git status shows no change under experiments/.

Four of the five recovery tests passed in the suite: release_gripper_fixes_test, forced_failed_pick_rule_test (7/7), orchestrator_retry_test (13/13), plan_failed_pick_test (14/14). mpvi_retry_sim_test has no exit line in this suite's summary (it is not in the suite list), so it was not run.

## Seeds 1 and 3 (before the suite)
See docs/reports/20261229_2330_seeds_1_3_forearm_exempt.md: both SUCCESS (offsets 9.42 mm and 4.08 mm), beaker fully on the plate, no second track, forearm closest 74.6 mm.

## Technical block
- Command: `cd ~/projects/ot-hotplate-camera && bash experiments/run_tests.sh branch_dec29` in tmux suitebranch; summary data/logs/suite_branch_dec29_summary.txt (worktree), per-test logs suite_branch_dec29_<name>.log.
- Branch head at start: 9c094813 (code unchanged by this report). No code changed, no push, no merge.
- Count: 138 tests, 134 exit 0, 4 exit 1 (list above). Last night: 134 / 4, same four.
