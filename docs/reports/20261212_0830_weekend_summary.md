# Weekend summary (Shabbat run, Dec 11 to Dec 12)

Unattended run of 14 jobs. Nothing was merged into main and nothing was pushed. Each job is on its own branch. The running log, with every
number and incident, is docs/reports/20261211_shabbat_run.md on main.

## What each branch holds

| Branch | Jobs | What it contains |
|---|---|---|
| suite-speedup | 1 | The lanes test runner. Full suite run against the Dec 11 baseline: no new failure. 2.1 times faster on the second part; one test hung in the first part and cost about 1.5 hours. Report 20261212_0815_suite_lanes_job1.md. |
| nav-nopeeking and nav-nopeeking-35 (same head) | 2, 11 | Navigation that does not peek at the simulator: the base moves on its true heading (N1), the planner uses the lab map (N2), no forward driving before the localizer is confident (N7), a simulated tilt sensor (N3), localizer versions of the follow tests (N8), and a fix for the route follower cutting corners. The follow tests pass (14 of 14, 5 of 5). Reports 20261211_2100_nav_nopeeking_job2_final.md and 20261212_0700_nav_nopeeking_job11_final.md. |
| commit-rule-measure | 3 | Measurement of the stance commit rule. Report 20261211_1955_commit_rule_measure.md. |
| shabbat-reports | 4, 5, 8, 9, 10, 12 | Reports only: 30-layout rerun, stance optimizer round, status sweep, stance no-peeking plan, stance score against the exact checks, place and grip diagnoses. |
| nav-followup-ac | 7 | Navigation follow-up Parts A and C: is the localizer's reported uncertainty honest? Report 20261212_0115_localizer_uncertainty_honesty.md. |
| perception-standin | 13 | The perception stand-in (detector, locator, fusion) behind a switch. Switch off: byte-identical to main. Switch on: the pick misses by about 2 cm. Report 20261211_2038_perception_standin_episode.md. |
| docs-update | 14 | README rewritten (how the robot works and how to use it), docs/repo_map.md, docs/experiments_index.md, design plan and progress brought up to date, a list of possibly dead files (nothing deleted). |

Job 6 (lens study) was skipped: its result already exists (~/runs/camera_study/neck/occlusion/FINDINGS.md).

## Main results

- The stance search gives the same results as on Dec 10 (optimizer round, Job 5).
- The 30-layout rerun finds more stances than on Dec 3 (11 against 7), but none succeeds. 8 of them stop in the drive just under the 50 mm base clearance line (Job 4).
- Forbidding forward driving before the localizer is confident (N7) drops the self-orientation study from 28 to 22 of 30 starts (Job 11).
- The localizer's reported uncertainty is 2 to 3 times too cautious, never too confident (Job 7C).
- With the perception stand-in on, the locator places the beaker about 2 cm too far away, and the pick hits it (Job 13).

## Waiting for David

Design choices (none was made by the run):
1. N7: keep it, allow only the retry drive, or allow forward driving with a clearance check (Job 11).
2. The drive's 50 mm base clearance: check it in the stance search, or change the line (Job 4).
3. How to replay a run that drives on the localizer (the replay settles on the true pose) (Job 11).
4. The localizer's pass line: "inside 2 sd 95 % of the time" cannot be met in 2-D; redefine it, and should over-caution fail (Job 7C).
5. Perception: the locator bias fix, a bias term in the uncertainty, whether the pick refreshes its target, and the open questions in report section 6 (Job 13).
6. The place's move back ends 22 to 33 mm from its target with the elbow at its limit (Job 12); the 2 N grip re-test; the scope of P4.
7. The stance score is too strict on the stances the exact checks pass (Job 10); the commit rule's open points (Job 3).
8. The two frozen sequential_push cases with the neck on: re-freeze or change the code (item A).
9. The lanes runner: a per-test time limit, and what to do with a job that ignores KILL (Job 1).

Housekeeping:
- CLAUDE.md and src/robot_specs.py still say there is no neck.
- The hold-policy default and the stance commit rule have no decisions row.
- transit_clearance_test crashes in the occlusion meter on the post scene (an old bug, on main too).
- 44 test files are not in the suite runner, and 60 data folders (about 1.4 GB) look superseded (docs/reports/20261212_0300_docs_sweep_dead_files.md).
- Merging: nav-nopeeking, perception-standin, suite-speedup and docs-update all change README and docs; merge in that order and expect doc conflicts only.
