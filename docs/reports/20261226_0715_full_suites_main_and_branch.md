# Full suites on main and on hotplate-camera (Shabbat brief)

Written for: David, to compare with the Dec 25 full suite (117 of 135).

Both runs: `bash experiments/run_tests.sh <tag>` in tmux under the repo's memory caps; nothing fixed.

| | tag | started | finished | passed | failed |
|---|---|---|---|---|---|
| Dec 25 (earlier) | dec25_full | 15:0x | 18:22 | 117 | 18 |
| main (9682ab73's parent line, head 8b5af3d0 + docs) | shab_main | 23:29 | 03:15 | 125 | 10 |
| hotplate-camera (9682ab73) | shab_branch | 03:15 | 07:01 | 125 | 10 |

Summaries: `data/logs/suite_shab_main_summary.txt`, `data/logs/suite_shab_branch_summary.txt`.

## The same 10 failures on both
search_display_isolation_test (state-size TypeError at the first line, then an EGL error while cleaning up; old recording has nq 105, the scene has 112), gripper_force_test (33/34, uneven finger split, since c21b2c4a), reach_map_restamp, mpvi_monitor_test (14/15, expects a place after the failed pick, M944), no_peeking_guard_test, safety_filter_step_limit_test, safety_filter_braking_rest_latch_test, safety_filter_guard_landing_test, forced_finger_push_test (7/9), forced_drop_held_test (17/20).

## New compared with Dec 25: none.
## Fixed since Dec 25 (8): perception_catalogue_furniture_test, perception_kinds_test, safety_filter_touch_test, safety_filter_spec_test, safety_filter_sequential_push_test (the 0.068 height expectations), scene_builder_same_test (P1.6), runner_limits_selftest (P1.5), nav_pipeline_follow_localizer_test (14/14 at the 6 GB cap on both runs, so it was the cap).

## What the branch suite does not show
No suite test runs the whole plan with a perception source, so the branch suite cannot see the end-to-end failure of row M1067 (seed 1: place offset 100.71 mm on the branch, 9.44 mm on main). Equal suites are not evidence for merging.
