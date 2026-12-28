# Queued task part C: four out-of-date tests updated (2026-12-28)

Written for: David.

Only expected values or inputs that follow from decisions already made were changed (the decision is named for each). Details and old/new values: decisions row M1071.

| test | before | after | what changed (decision) |
|---|---|---|---|
| forced_drop_held_test | 17 of 20 | 27 of 27 | check 4 (pressure, past_width, slip): expected position pad + grasp offset = [0.30, 0, 0] instead of the bare pad [0.32, 0, 0.05] (M996, M1002). Slip case: known_occluders off in this stub (M993, see below), so the three disagreeing looks of M1004 arrive; the seven slip checks that never ran now run and pass |
| forced_finger_push_test | 7 of 9 | 9 of 9 | check 4: known_occluders off in this stub (M993); check 6b: sd not larger after the settle instead of smaller (M993: same viewpoint adds nothing) |
| mpvi_monitor_test | 14 of 15 | 15 of 15 | drop during the pick: one failed attempt, arm goes home once, place skipped, status [failed, skipped] (M944 supersedes M424) |
| search_display_isolation_test | crash (state size) | pass, 7 checks | new recording data/demo_record/rerun_staging_20261228_1810 (same launcher and seeds, SUCCESS); RUN path changed; the Dec 11 recording is kept |

## Why known_occluders is off in two stub tests
M993 turned the known-occluder rule on (default True). The stub scenes have no lab map and the stub camera is not where it would be in the lab, so the occluder mask covers all 230400 pixels and the depth locator returns nothing. The two tests set `PERCEPTION_CFG["known_occluders"] = False` for their own process; the config default is unchanged. This is a judgement about the input, not an algorithm change. **Needs David**: keep this, or build the stub scene with a lab map and a camera placed as in the lab.

## Nothing left failing in these four
Logs: data/logs/dec28/m6c_before_*.log, m6c_after_*.log. The full suite (LAST) will rerun them.
Noticed, not changed: experiments/orchestrator_retry_test.py:8 docstring still says "advance (the plan goes on)" (its check already uses the M944 text).
