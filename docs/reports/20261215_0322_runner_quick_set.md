# Runner quick set and no-record limit (Dec 14 run, items 7 and 10; rows M790 to M794)

Branch p1b2-runner-quick (from main b8e2b44). Worker, Dec 15. Not pushed, not merged. No simulation was run; the self-test is pure Python.

## Headline
- **Quick set:** `bash experiments/run_tests.sh quick [TAG]` (or `QUICK=1`) runs the 65 tests the 4b audit marked quick. The list is `experiments/quick_set.txt`. The default still runs everything: 100 names in list mode, as before.
- **No-record limit:** a test with no run on record and no row in `experiments/test_medians.csv` now gets **3600 s (1 h) as the limit**. It was the 600 s floor. This is a PROVISIONAL reading (see "Needs a decision").
- **HUNG path:** already marked `HUNG: reboot needed` in the summary, and the run already carries on. No code change; now checked by a static self-test case.
- **Median of last 5:** already in place (M650, `HISTORY_N = 5`). No change.
- **Self-test:** 56 of 56 pass (`experiments/runner_limits_selftest.py`, about 1 min).

## What changed (commits on p1b2-runner-quick)
| file | change |
|---|---|
| experiments/run_timed.py | `NO_RECORD_S = 3600.0` replaces the floor for tests with neither history nor seed. Tests with a record keep `max(3 x usual time, 600 s)`. |
| experiments/quick_set.txt | new; the 65 audit "quick = Y" names, with a header. |
| experiments/run_tests.sh | quick mode: first argument `quick` or `QUICK=1`; `run()` skips names outside the quick set; the known-failing report skips names outside the quick set; the default list and order are unchanged. Header comment updated (see below). |
| experiments/runner_limits_selftest.py | new checks I1 to I8. Two existing expectations changed (G unknown test, H6): from the floor (600 s) to 1 h. Nothing else in the checks changed. |
| README.md | how to run the quick set; full suite "about 3 hours"; the 1 h rule and HUNG line. |
| docs/design_plan.md | section 20: 1 h no-record rule (PROVISIONAL), quick set bullet, HUNG label. |
| docs/mpvi_decisions.md | rows M790 to M794. |
| docs/progress.md | task log. |

Commit 729bc41 holds steps 1 to 3 (runner, quick set, self-test). Step 4 (docs and this report) is committed after this file.

## Checks run
- `LIST_ONLY=1 bash experiments/run_tests.sh selftest` lists 100 names. With `quick` (or `QUICK=1`) it lists 65, the same 65 as `quick_set.txt`.
- Self-test: I1 no-record limit 3600 s; I2 quick_set.txt has 65 unique names; I3 each is in run_tests.sh; I4 quick mode lists exactly those; I5 default lists all (100); I6 quick set equals the audit's 65 Y rows (the audit has 94 rows); I7 all 94 audit tests are still in the default list; I8 run() shows the HUNG label and has no exit or break.
- Not run: a real quick suite run (not asked; about 12.5 min of sims), a real hung test (the HUNG path is covered only by the fixture and a mocked liveness check, as before).

## Changed expectations (existing checks)
| check | before | after | why |
|---|---|---|---|
| G "unknown test gets ..." | floor, 600 s | 1 h, 3600 s | M775 item (b) / M792 |
| H6 "no history and no seed ..." | floor, 600 s | 1 h, 3600 s | same |

All other existing checks are unchanged.

## Run header change (run_tests.sh)
- Before: "About an hour in all (cc_mode_tests alone is about 20 minutes)."
- After: full suite "about 3 h in all (Dec 11 run: the 81 timed tests took 188.5 min; cc_mode_tests alone about 38 min)"; quick set "about 12.5 min (audit 4b estimate)"; usage line for quick mode; a sentence on the time limit, the rerun and HUNG.
- The audit's D7 asks David to approve this header text (row M794).

## 4b proposals explained (copied from docs/reports/20261214_1545_test_suite_audit.md; nothing decided here)

Retirement candidates (all are in the full suite only; none is removed by this change):
- **landing_cue_test** (23 min): protects that each landing cue lands the beaker on its own (M360). The audit says the scripted place it tests is replaced by the VLA, so it can go once the VLA does the place. Not safe to drop now.
- **release_relax_test** (0.1 s): protects the relax-at-release rule (M364). The audit says the scripted release it belongs to is replaced; retire when the VLA releases.
- **script_release_feedback_test** (3.5 s): protects release feedback of the scripted place (M365). Retire with the scripted place.
- **release_gripper_fixes_test** (3.5 s): protects the release and gripper fixes of 2026-12-01 (M364 to M367). Retire with the scripted release.
- **sequential_policy_test** (0.0 s): protects the scripted sequential policy with made-up stages (no simulator). The audit says it is replaced by the VLA; retire with the scripted policy.
- **reach_map_restamp** (3.6 s): protects re-stamping of reach-map staleness (M160). It is a known failure (M539); the audit says retire once the new stance optimizer is wired in.

Merge candidates:
- **safety_filter_resolver_test with safety_filter_kong_style_test**: both test the resolver on fixed poses and scripted command streams (Stage 2 and 2b). The audit says the scope is the same, so one could cover both. Both are red on Dec 11 (see known failures).
- **Braking pins B to E into safety_filter_braking_test**: each phase pin protects the fixes of one braking phase (one pin per fix). The audit marks this as a later candidate.
- **The two stance pipeline layouts** (stance_select_pipeline_test and stance_select_moved_test, 13 min each): both run bench stance selection in the live pipeline, the second with the layout moved 15 cm. The audit says keep one, since full_check and mpvi_pipeline overlap.

Trim candidates:
- **cc_mode_tests** (38 min, about 20 % of the suite): auto and teleop controller modes with scripted keys and the scripted task policy. The audit says trim or split; its scripted-policy scenarios retire with the scripted policy.
- **beaker_hotplate_correction_test** (21 min): base disturbances during staging. The audit says trim cases.
- **gripper_force_test** (13 min): gripper max_force limit (applies to any gripper command). The audit says shrink the sweep.
- **home_pose_test** (10 min, 34 checks) and **grasp_lift_test** (10 min): zombie-pose clearance and hollow-beaker grasp and lift. The audit says candidates to shorten or trim.

Not proposed for removal: the navigation pipeline overlap (nav_pipeline_follow_test, nav_follow_sim_test, mpvi_pipeline_test); the audit says keep until the navigation failure is settled.

## M536 to M538 expectation changes (from docs/mpvi_decisions.md)
| row | test | before | after | why |
|---|---|---|---|---|
| M536 (David, 2026-12-10) | safety_filter_structure_test | src.head is not an allowed robot-only project import | src.head allowed, same status as src.battery and src.cameras | the neck module; caveat: src/head.py reaches two four-doors modules through it, which the test does not see |
| M537 (David, 2026-12-11, approved) | safety_filter_shapes_test | tolerance 1e-12 m | tolerance 1e-6 m | eagle_cam_body_box sticks out 1.015e-8 m, which floating-point noise (about 1e-16 m) cannot explain; shape values unchanged |
| M538 (David, 2026-12-11) | safety_filter_braking_e_test | 366 never-close pairs | 377 pairs | 366 - 11 old eagle_cam_body pairs + 22 neck pairs (M464, M465, M467, M470, M471) |

## Known failures
- In `experiments/known_failing.txt`: **reach_map_restamp** (M539), unchanged.
- Red on Dec 11 in the audit (F3), not in known_failing.txt: **safety_filter_resolver_test**, **safety_filter_kong_style_test**, **safety_filter_spec_test**, **safety_filter_sequential_push_test**, **nav_pipeline_follow_test** (5/14).
- Four of those five are in the quick set (the audit marked them quick = Y), so quick runs will show them red. nav_pipeline_follow_test is not in the quick set.
- Not diagnosed (as asked). Whether they go into known_failing.txt is undecided (audit D5).

## Needs a decision
1. **No-record limit (M775 item (b), M792).** Implemented as the limit itself: 3600 s, not 3 x 1 h. Option A (built): limit 1 h. Option B: 1 h as the usual time, so the limit is 3 h (a one-line change, `NO_RECORD_S` and its use in `limit_for`). Marked PROVISIONAL in run_timed.py.
2. **Quick set mode (M790) and content (M791).** Built as the audit's 65. The six tests added after the audit are not in it: camera_position_check_wiring_test, neck_drive_clamp_test, nav_follower_corner_test, exact_check_early_stop_test, perception_camera_log_test, perception_kinds_test. Options: leave them out until classified, or add the ones that are timed short.
3. **Run header text (M794).** Approve or change.
4. **Four red safety tests in the quick set** (see Known failures). Options: keep them in the quick set (as built), or take them out until fixed (the audit's D2(b)).
5. **Retirement, merge and trim proposals** (audit D3): none done; each needs David's decision.

## Not done
- No simulator run; no real quick suite run; no real hung test.
- The lanes runner (run_tests_lanes.sh) was not changed; it does not use the quick mode.
- Values follow the existing pattern: runner constants stay in experiments/run_timed.py (as M630 and M650), not in src/task_config.py.
- Existing header line "# Code generated by Claude" in the scripts was left as it was; no new one was added.
