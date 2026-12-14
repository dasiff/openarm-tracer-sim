# Navigation no-peeking, Job 11 (plan steps 3 to 5): final report

Date: 2026-12-12, 07:00. Branch nav-nopeeking-35 (worktree openarm-tracer-sim-nav35), HEAD 890dad1. nav-nopeeking was fast-forwarded to the same commit. NOT pushed.

Plan: docs/reports/20261211_1840_nav_nopeeking_steps35_plan.md. Decision rows: NAV-14 (N2), NAV-15 (N7), NAV-16 (N3 and N8). NAV-17 (follower corners) is from Job 2.

This pass changed documentation only: docs/ and README.md. No file under src/ or experiments/ changed. No simulation or test ran. Nothing was committed or pushed. The numbers below are the run manager's measurements, as given.

## 1. Summary

- Built and measured: N2 (planner obstacles from the lab map and the world model), N7 (route follower on the estimate, no forward move before confidence), N3 (simulated tilt sensor), N8 (localizer versions of the key follow tests).
- Passing: the pinned follow tests on the merge (nav_pipeline_follow_test 14/14, nav_follow_sim_test 5/5), the pure tests, nav_follow_localizer_test 4/4, tilt_sensor_test 19/19. The manual scenario is byte-identical to main.
- Not passing: nav_pipeline_follow_localizer_test. Its replay check fails at the settle. transit_clearance_test is 14/15; the crash is pre-existing and not Job 11.
- Open for David: the N7 cost (28 to 22 of 30 starts), how to replay localizer runs, the PROVISIONAL values, the lidar near-field stop (not built), and the transit crash.

## 2. Commits

| Commit | Step | What |
|---|---|---|
| abbcf0f | plan | Plan report, steps 3 to 5 |
| ea68ad5 | 3, N2, NAV-14 | Planner obstacles from the lab map fixtures and the world model's furniture |
| ac17d2c | 4, N7, NAV-15 | Follower on the estimate; no forward move before confidence |
| a6a08ce | 5, N3 and N8, NAV-16 | Simulated tilt sensor; localizer versions of the two key follow tests |
| cbe76db | 5 fix | Localizer pipeline test pins the sim-truth stand-in after the episode (harness fix; no check changed) |
| 890dad1 | merge | nav-nopeeking (Job 2: 2c, 2d corner fix, docs) merged into nav-nopeeking-35 |

## 3. Step 3: N2, route planner obstacles (NAV-14)

**Built.**
- `src/nav_footprint.planner_obstacles(fixture_map, world)`: the 23 fixtures of `data/safety_filter/lab_map.json` (read through `src/fixture_map.py`) plus the world model's furniture outlines. Same dict shape as before.
- `NAV_CFG["planner_cylinder_sides"]` = 16. PROVISIONAL. The 16-gon is circumscribed: its edges touch the cylinder, and its corners reach about 2 % of the radius beyond it. The obstacle is slightly larger than the cylinder, so this is conservative.
- Staging `nav_build` uses the new list when follow is on. `obstacles_from_model` stays for the stance and layout tools.
- Loose furniture still comes from the world model, which is sim truth until perception (stage 7).
- Not built: the lidar near-field stop (part of N2 in the plan). It needs its own step and margin.

**Results.**

| Check | Result |
|---|---|
| Obstacles, old vs new | 70 model bodies vs 33 (lab-map fixtures plus world-model furniture) |
| 5 cm grid, `nav_planner_map_compare` | 102 of 90000 cells (0.11 %) blocked only by the new map; 0 freed. More conservative only. |
| nav_pipeline_follow_test, before merge | 5/14 (the pre-2d follower corner bug, not N2) |
| nav_pipeline_follow_test, after merge 890dad1 | 14/14 |
| nav_follow_sim_test | exit 0 before merge; 5/5 after merge |
| mpvi_pipeline_test | exit 0 before merge (peak 4.3 GB) |
| Pure tests on the merge | nav_follower_corner 7/7, nav_core 27/27, nav_planner_map 16/16, nav_n7_forward_gate 11/11; four_doors_guard PASS |

## 4. Step 4: N7, route follower on the estimate (NAV-15)

**Built.**
- The refusal to follow with the localizer is removed (`src/staging_source.py`).
- The route controller is reset at the START handover and after each relocation. Before, relocate() reset only the drive controller.
- DRIVE, and CREEP_IN after a relocation, start only at rest inside the confidence belt: `LOCALIZER_SPECS` `drive_confident_pos_sd_m` = 0.03 m and `drive_confident_heading_sd_rad` = 0.02 rad. PROVISIONAL and unmeasured. Outside the belt the stage stops with "not confident at handover".
- `SELF_ORIENTATION_SPECS` `allow_forward_before_confident` = False. The creep (up to 1.0 m) and the retry drive (0.5 m) are off. `self_orientation_check.py --allow-forward` runs the old behaviour for comparison. The config is not changed by the flag.
- The conflict with the self-orientation design is applied as written: N7 says no forward driving before confidence.

**Results.** self_orientation_test exit 0. nav_n7_forward_gate_test 11/11 (pure).

Self-orientation study, 30 starts (realistic 20, none 5, harsh 5):

| Case | N7 (default) | --allow-forward |
|---|---|---|
| realistic | 17/20 | 19/20 |
| none | 3/5 | 5/5 |
| harsh | 2/5 | 4/5 |
| Total | 22/30 (0.733) | 28/30 (0.933) |

- The 8 N7 misses end with 7 "N7 forbids the retry drive" and 1 "N7 forbids the creep".
- The --allow-forward miss ends with "could not find position".
- The --allow-forward total equals the earlier 28/30 baseline.
- Kidnap: lost again, and detected.

Localizer staging, seed 1 (all STAGING_COMPLETE, PASS):

| Level | Error (cm / deg) | Handoff (s) |
|---|---|---|
| none | 0.40 / 0.17 | 49.8 |
| realistic | 0.46 / 0.18 | 49.9 |
| harsh | 1.26 / 0.26 | 61.7 |
| realistic + kidnap | 1.03 / 0.23 | 86.6 |

Peak memory at most 3.55 GB.

**Needs David (N7 cost).** Three options:
1. Keep N7 as built. 22 of 30 starts; the 8 misses stop and report.
2. Allow only the retry drive. 7 of the 8 misses are retry-drive stops, so this targets most of the loss. Not measured.
3. Allow forward moves with a clearance check (creep and retry only when the clearance check passes). Not measured.

## 5. Step 5: N3 tilt sensor and N8 localizer follow tests (NAV-16)

**Built.**
- `src/tilt_sensor.py` (TiltSensor, lean_trips): reads the true lean of base_link through the robot sensors door, adds a bias and a seeded random error, and gives one reading per control tick. Seed S+5.
- `src/robot_specs.py` `TILT_SPECS`: sd_deg 0.1, bias_deg 0.0. PROVISIONAL.
- Staging: the lean check reads the tilt sensor in localizer mode only. Pinned sim-truth runs keep the world-model tilt, so their logs do not change.
- N8: `experiments/nav_follow_localizer_test.py` and `experiments/nav_pipeline_follow_localizer_test.py`. They do not pin the base pose source. Arrival and handoff errors are reported against 2 cm and 1 deg; they are not failed. The pinned versions are unchanged.
- Harness fix cbe76db: the after-episode checks read the world model after run_episode had removed its localizer. The test now pins the stand-in after the episode. No check changed.

**Results.**

| Check | Result |
|---|---|
| tilt_sensor_test | 19/19 (pure). Noise mean and sd over 9000 reads; expected peak about 0.4 deg |
| nav_follow_localizer_test | 4/4 (peak 3.4 GB) |
| nav_pipeline_follow_localizer_test | 13 checks pass: episode SUCCESS, beaker 6 mm from the hotplate centre. The replay check FAILS: ReplayMismatch at the settle (qpos 2.7e-6). Same after the merge. |
| transit_clearance_test | 14/15. The post-in-carry-path run crashes (see section 7). Same on nav-nopeeking. |
| Manual scenario | byte-identical to main |

**The replay failure.** In localizer mode the settle's gravity feedforward reads the base pose through the world model. That pose is the localizer's belief (`src/control_loop.py:425-437`). `src/replay.py` never sets a base pose source, so the replay settles on the true pose. This is not a Job 11 code bug. Localizer-mode runs are not replayable as built.

**Needs David (replay of localizer runs). Options:**
1. Record the base-pose setting and the localizer seed, and have replay_run swap in the same belief.
2. Settle on the true pose in both the live run and the replay. This changes the baselines.
3. Drop the replay check from the localizer test only.

**Open on the lean check.** No debounce: one reading over 1.0 deg fails the stage. A true lean of 0.9 deg would fail about 16 % of reads. Not built. No bias model.

**Needs David (N8 pass criteria).** Should the handoff error be a pass check at 2 cm and 1 deg? Now it is reported only.

## 6. PROVISIONAL values

| Value | Where | Set to | Status |
|---|---|---|---|
| planner_cylinder_sides | NAV_CFG | 16 (circumscribed; corners about 2 % of the radius outside the circle) | PROVISIONAL |
| Belt position sd | LOCALIZER_SPECS drive_confident_pos_sd_m | 0.03 m | PROVISIONAL, unmeasured |
| Belt heading sd | LOCALIZER_SPECS drive_confident_heading_sd_rad | 0.02 rad | PROVISIONAL, unmeasured |
| Tilt noise sd | TILT_SPECS sd_deg | 0.1 deg (MEMS-class noise) | PROVISIONAL |
| Tilt bias | TILT_SPECS bias_deg | 0.0 deg (assumed calibrated) | PROVISIONAL |
| Localizer arrival and handoff criteria | N8 tests | reported against 2 cm and 1 deg, not failed | PROVISIONAL |

## 7. Not built, not run, pre-existing

- Lidar near-field stop (N2): not built.
- Tilt bias model and lean debounce: not built.
- Follow-on localizer staging run: no command yet. `experiments/localizer_remembered_staging.py` refuses follow on.
- Not run here: localizer_test and localization_map_test (scene).
- transit_clearance_test crash, pre-existing: the post-in-carry-path run crashes in the segmentation render of `stance_checks.OcclusionMeter` (`src/stance_checks.py:117`). MuJoCo segid 282 is larger than the table size 258, because the meter's renderer is built for a model without the post. The same crash happens on nav-nopeeking. Not Job 11; not touched here.

## 8. Decisions for David

1. N7 cost (28 to 22 of 30) and the option: keep, allow the retry drive only, or allow forward with a clearance check.
2. Replay of localizer runs: options 1 to 3 in section 5.
3. Confirm or change the PROVISIONAL values in section 6.
4. Handoff error as a pass check at 2 cm and 1 deg (section 5).
5. Lidar near-field stop: its own step and margin.
6. The transit crash: fix the meter's renderer for the model with the post. Not Job 11's.
