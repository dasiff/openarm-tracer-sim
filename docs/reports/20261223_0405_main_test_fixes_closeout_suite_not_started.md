# main-test-fixes close-out: Part 1 done, full suite NOT started (no quiet window by 04:00)

Written for: David. Branch `main-test-fixes`, worktree `~/projects/ot-test-fixes`. Not merged, not pushed.

## Part 1 (commit 3014f3f4; progress commit d6d8517e)
- Guard test (`experiments/four_doors_guard_test.py`): 22 reads approved as ORACLE, each by file, function and code text, with its reason: the 20 log-only reads and the 2 success-check reads (`src/mpvi_pipeline.py` `make_pipeline_task.make_policy` `make_oracle_checker`; `src/task_beaker_hotplate.py` `make_task` `check_success`; reason: the simulator's truth stands in for the VLM judge, which will make this call later). The 12 carried-over approvals are unchanged. NOT approved: `src/localizer_log.py:67` and `src/odometry_log.py:41` (the tracker start-pose reads).
- Result, run alone through `run_capped.sh` (log `data/logs/mtf3/four_doors_guard_test_part1.log`): exit 1, 2 FAILs: (1) no unlisted read outside the doors: `localizer_log.py` 1 read (line 67), `odometry_log.py` 1 read (line 41); that is all. (2) The known-open counts for `staging_source` (12) and `task_beaker_hotplate` (10) match again.
- Deleted `experiments/bounce_freeze_metrics.py`, `bounce_ramp_metrics.py`, `sag_feedforward_check.py` (`git rm`). Re-check: no import, call, `run_tests.sh` entry, README or design-plan mention; only their own docstrings and old reports name them.
- M539 row in `docs/mpvi_decisions.md` corrected (maps rebuilt 2026-12-22; restamp check passes; off `known_failing.txt`, commit c14ece18). Beyond the brief, the same stale statement in the README "Known failures" paragraph and in one `docs/design_plan.md` line was corrected (so docs and code agree).

## Part 2: not started
A detached watcher (`data/logs/mtf3/suite_watcher.sh`, status `data/logs/mtf3/watcher_status.txt`) polled every 10 s from 02:02:12 to 04:00:09 UTC for any simulation or test from any session. It saw one the whole time (698 busy records; the longest gap between two records was 12 s, 03:22:58 to 03:23:10): jobs through `/tmp/overnight_sim.lock` and `run_capped.sh` from another session (bisect_weight_clock runs, later started from the `ot-pp-fix` worktree; tmux sessions bisect2, bisect3, bisect4). The 30-minute quiet window never came, so at the 04:00 deadline the watcher wrote `NOT_STARTED` and exited. No suite test ran; no failures to classify; no reruns. I did not touch the other session's processes.

## For David
1. Pick a time for the suite when the other session is idle (or tell me the other session may be paused), then run: `TAG=mtf3_<date> EXPECT_HEAD=<tip> setsid nohup bash data/logs/mtf3/suite_watcher.sh` (edit the DEADLINE line first; it is fixed at 2026-12-23 04:00). It uses the same runner (`experiments/run_tests.sh`) as the Dec 22 run.
2. Merge readiness: not decided by a full suite yet. Targeted results on this branch (report 20261222_2355 section 7): vlm_checker 48/48, orchestrator_retry 13/13, mpvi_pipeline 14/14, full_check 32/32, reach_map_restamp exit 0; four_doors_guard red only on the 2 tracker reads (expected).
