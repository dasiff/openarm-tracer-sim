# orchestrator_retry_test: the 5 failing checks on the merged tree (read-only review, 2026-12-24)

Tree: main at 99e9de09 (merge 22965522 plus the rename 84382b8e and the constants 99e9de09). Probe: ~/scratch/part3/probe.py (replays the five scenarios and prints every part of each check); raw log data/logs/part3_probe_20261224.log. Nothing in src/ or the tests was changed.

Cause for all five: the Dec 20 failed-pick rule (M944, src/orchestrator.py lines 29-33, fail() 251-257, pick_failed() 263-291, home_step() 293-309). It arrived with postplace-fix; the test was written for the older rule (M424, "a place runs with an empty hand"). M436 plays no part in any of the five: no deciding check fails in them (a module error, a give-up and a time limit end the step).

| # | check | what it expects | what the merged orchestrator does (probe) | rule | verdict |
|---|---|---|---|---|---|
| 1 | a failed pick is not retried | one attempt, recovers == 0, status ['failed'], failed_steps gave up | all true except recovers == 0: recovers is 1 (pick_failed() calls the module's recover(), the home move, orchestrator.py:289) | M944 | out of date |
| 2 | the decision is 'advance (the plan goes on)' | that text | 'failed pick: skip the steps on its object, arm to home pose (M944)' (set at orchestrator.py:255 over the line-251 default) | M944 | out of date |
| 3 | a failed pick: the place runs next | status ['failed','done'], attempt 2, checker called for the place | ['failed','skipped'], attempt 1, no check; place skipped by skip_dependents (orchestrator.py:86-111, called from 271) with "pick of beaker failed after 1 tries"; home move done | M944 | out of date |
| 4 | a routine that gave up | failed with 'gave up' and the routine's reason, plan advances to the place | failed step identical; status ['failed','skipped'], place skipped, home move done | M944 | out of date |
| 5 | a step that runs out of its time limit | 'time limit' failure, one start, place runs | failure record identical; place skipped, recovers 1, plan ends at tick 102 | M944 | out of date; the fixture makes the home move also run to its limit |

Time-limit case. A time limit reaches fail() like any failure, so a hung pick now ends in the failed-pick path: place skipped, arm home. The test's Hang fixture keeps done() False while its attempt is 1, and recover() does not change that, so the home move cannot finish and ends at its own time limit (home_move at_home False, error "the home move ran past the manipulation time limit"). That is the fixture, not a deadlock: the home move has its own limit, so a hung pick costs at most two limits before the plan goes on (0.5 s each in the test, 48 s each with ORCH_CFG manip_time_limit_s 48, so up to 96 s of sim time). M436 and M944 meet only where a pick's own end check fails and the module has no check_failed hook: M436 keeps the step running to its limit, then M944 treats the limit as a failed pick. Nothing tests that case (the existing M436 checks use a place); read from the code, not run.

New expectations (not written into the test):
1. recovers == 1; also home_move == {"segment":0,"started":True,"at_home":True,"error":None}, failed_picks == [{"segment":0,"object":"beaker","reason":"the arm did not settle","tries":1}], skipped_steps == []; the rest as now (finished, no plan failure, attempt 1, attempts [(0,1,"failed")], status ["failed"], failed_steps as now). Name: "a failed pick is not retried and its arm goes home (M944)".
2. decision == "failed pick: skip the steps on its object, arm to home pose (M944)"; reason == "the arm did not settle".
3. status == ["failed","skipped"], manip.attempt == 1, manip.recovers == 1, ck["calls"] == [], skipped_steps == [{"segment":1,"description":"Place the beaker on the hotplate","reason":"pick of beaker failed after 1 tries"}], finished and no plan failure. Name: "a failed pick: the place that names the beaker is skipped, the arm goes home, the plan finishes".
4. status == ["failed","skipped"], failed_steps[0] as now, skipped_steps as in 3, recovers 1.
5. failed_steps as now; status == ["failed","skipped"]; manip.attempt == 1; ck3["calls"] == []; manip.recovers == 1; skipped_steps as in 3; home_move == {"segment":0,"started":True,"at_home":False,"error":"the home move ran past the manipulation time limit"}.

plan_failed_pick_test 14/14 and forced_failed_pick_rule_test 7/7 pass at 99e9de09; orchestrator_retry_test is 8/13 there. Not committed (Part 3 is read-only).
