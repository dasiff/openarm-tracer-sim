# Full suite on the release and gripper fixes (code commit 3423eb1), 2026-12-01

Run: `bash experiments/run_tests.sh 20261201_fix` on the code commit 3423eb1 (report 6bdacbd committed during the run, documentation only). Started 17:27:22, finished 19:36:44: 2 h 09 min. Summary: data/logs/suite_20261201_fix_summary.txt (git-ignored); per-test logs data/logs/suite_20261201_fix_<test>.log.

Result: 76 tests run, 72 exit 0, 4 exit 1. No test failed for a new reason.

| Test | Result | Failing check | Known before this task |
|---|---|---|---|
| gripper_force_test | 23 of 24 | "three closings measured (free beaker)": 1 closing | yes: report c341bc7 (relax on, passes 34 of 34 with the relax off), and report 8542ef2 |
| stance_select_test | 10 of 12 | "with the obstacle the algorithm picks a higher pedestal than without"; "the creep-in sweep: each selection returns a stance" | yes: overlay baseline, report 20261201_1435_overlay_inventory_creep_in_baseline |
| transit_clearance_test | 26 of 27 | "the chosen spot's own carry is clear and it is one of the ranked spots of the baseline" | yes: overlay baseline, same report |
| mpvi_text_test | 6 of 12 | the stored Gemini replies do not match the scene (LLMCacheMiss, key 10d2ec2970f8); the episode and the grounding checks that depend on it | yes: the cached-reply group in report 6a489d3 (2e6d70a suite) |

Nothing new. Each failing check is one that already failed on main before this task (the same checks as the 2e6d70a and c341bc7 suites, and the overlay baseline).

What this batch did and did not change:
- gripper_force_test: the release and gripper fixes (items 1 to 4) did not clear it. Its cause, the pause of the test's source while the beaker is weighed, is unchanged (report 20261201_1730_release_gripper_fixes).
- stance_select_test and transit_clearance_test: unchanged by this task (overlay deletion not built).
- mpvi_text_test: unchanged (cached replies).
