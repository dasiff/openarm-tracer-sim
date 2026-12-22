# Full suite on main (bfbeb68b + progress commit e3cd713d), 2026-12-22

Command: `bash experiments/run_tests.sh hk_20261222_0145` in tmux hk_suite, each test through run_capped.sh. Started 01:41, ended about 05:14 UTC (3 h 33 min). Summary: data/logs/suite_hk_20261222_0145_summary.txt; per-test logs suite_hk_20261222_0145_<test>.log. No test, expected value or config was changed. Runner exit 0.

Result: 105 test entries, 97 end with exit 0, 8 do not (7 exit 1, 1 timeout exit 124, rerun alone also timed out).

| test | result | known or new | what the log shows |
|---|---|---|---|
| full_check_test | 30/32, exit 1 | **NEW** (32/32, exit 0 in every earlier run: Dec 11, 12, 14, 15) | two FAILs: "the stance of TASK_CFG is still valid in the quick search with the clearance map" (score 0.0 cm, 0 candidates with and without the map) and "every stance of the windowed search faces the targets within 45 degrees" (0 stances). The quick search returns no candidates at all. Not diagnosed. Commits to src since Dec 15 include 738ed2b6 (WORLD_OBJECTS lookup, M869), which touched many modules; a possible but unchecked cause |
| vlm_checker_test | 42/48, exit 1 | NEW (48/48 on Dec 15) | FAIL "the deciding check calls the VLM once and the oracle once": verdict list is [('gripper_closed', False), ('end of pick', True)] |
| orchestrator_retry_test | 10/13, exit 1 | NEW (13/13 on Dec 15) | FAIL "no routine to take a failed check ..." |
| mpvi_pipeline_test | 13/14, exit 1 | NEW as red (Dec 11 suite: exit 143, no verdict) | FAIL "the pick's close event was logged and the place's open event decided and passed": verdicts [('gripper_closed', False, True), ('end of pick', True, True), ('gripper_opened', False, True), ('end of place', True, True)] |
| nav_pipeline_follow_localizer_test | 13/14, exit 1 | NEW | the same verdict-list FAIL as mpvi_pipeline_test |
| nav_pipeline_follow_test | exit 124 TIMEOUT, and again alone (05:14) | red since Dec 11 (5/14, audit F3, not in known_failing.txt); now a timeout instead of a verdict | |
| four_doors_guard_test | exit 1 | NEW (exit 0 on Dec 15) | FAILs: unlisted reads (src/control_loop.py: 6, src/elbow_clearance_log.py: 6) and stale LABELS lines (control_loop.py:388, :439). Matches the logging-only commits to control_loop.py since Dec 15 (fd59733b, b6d3b097) |
| held_mass_ramp_test | exit 1 | NEW (exit 0 on Dec 15) | FileNotFoundError: data/closed_loop/on_20261029_1453/recording/meta.json (git-ignored data missing from this worktree) |

Four of the new failures (vlm_checker_test, orchestrator_retry_test, mpvi_pipeline_test, nav_pipeline_follow_localizer_test) show the same shape: the orchestrator's list of check verdicts now has an extra ('gripper_closed', False ...) entry. That points at one shared cause in the orchestrator or its checks, not four. Not diagnosed.

Known-failing list (experiments/known_failing.txt) holds only reach_map_restamp; none of the eight above is on it.

full_check_test: 30/32 (see the table).
