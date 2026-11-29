# Full test suite on main 3fc7a3b, after the safety-filter merge and the held_mass_ramp_test repair (2026-11-29)

Branch `main`, local HEAD `3fc7a3b` (safety-filter merge `642fe45` plus the held_mass_ramp_test repair). Not pushed. Run by `experiments/run_tests.sh` with `SKIP="face_test"`. Log: `data/logs/suite_main_3fc7a3b_20261129_1736.log`; summary: `data/logs/suite_main_3fc7a3b_20261129_1736_summary.txt`; per-test logs `data/logs/suite_main_3fc7a3b_20261129_1736_<test>.log`. All git-ignored.

Written for: David (suite result on main before it is pushed).

## Plain-language summary

**Result.** The suite ran 68 tests: 61 passed and 7 failed. `face_test` was skipped, as agreed. The run took 1 hour 38 minutes (17:36 to 19:14).

**The 7 failures are all pre-existing.** Each one also failed in the last full run on the earlier main commit `7518703` (log `data/logs/suite_main2_summary.txt`, 2026-11-26). None is new since the merge. The baseline is the closest full run that exists: there is no full suite run on `1ea7f0d` itself, and `7518703` is an ancestor of it.

**`held_mass_ramp_test` passes**, 75 of 75 checks. It is not in the suite list, so I ran it separately after the suite finished. Nothing else was running at that point.

**Eight tests that failed in the baseline now pass**: `cc_mode_tests`, `command_bridge_test`, `gripper_force_test`, `mpvi_pipeline_test`, `nav_pipeline_follow_test`, `safety_filter_sequential_push_test`, `safety_filter_spec_test` and `stance_select_pipeline_test`. I did not investigate why they changed; the merge brought in changes to these areas.

**Other processes.** During the suite, nothing else ran: the tests ran one after another, one MuJoCo process at a time. Before the start I checked for other sim runs and found none.

## Failures

Category (a) means the test also failed in the baseline (`suite_main2`, commit 7518703). Category (b) means new since the merge. All seven are (a).

| test | result | category | one-line reason |
|---|---|---|---|
| elbow_guard_test | exit 1 | (a) | a clamped target is at or above the minimum, and the clamp count is hit (the elbow guard is off, per M278) |
| target_mode_test | exit 1, 9 of 16 checks | (a) | same count as the baseline |
| full_check_test | exit 1, 30 of 31 checks | (a) | same count as the baseline |
| stance_select_test | exit 1 | (a) | OpenGL EGL error raised by the headless graphics setup |
| stance_select_moved_test | exit 1 | (a) | IndexError: list index out of range |
| transit_clearance_test | exit 1, 26 of 27 checks | (a) | same count as the baseline |
| mpvi_text_test | exit 1, 6 of 11 checks | (a) | one more check passes than the baseline's 5 of 11 |

## Technical block

- **Commit tested:** `3fc7a3b` (local main, not pushed).
- **Suite:** `SKIP="face_test" bash experiments/run_tests.sh main_3fc7a3b_20261129_1736`. Started 17:36:13, ended 19:14:19, exit 0. 69 names in the list: 68 run, 1 skipped; 61 passed, 7 failed (table above).
- **Baseline:** `data/logs/suite_main2_summary.txt`, main at `7518703`: 49 of 64 passed, 15 failed.
- **held_mass_ramp_test (run separately):** `python experiments/held_mass_ramp_test.py`: exit 0, PASS 75, FAIL 0. It is not in `run_tests.sh`.
- **Files changed by this report:** this file only.
- **Not changed:** no source, config or test file was edited; `elbow_guard_test` and `face_test` were not touched; `scratch/` was not touched.
- **Not pushed:** nothing.
