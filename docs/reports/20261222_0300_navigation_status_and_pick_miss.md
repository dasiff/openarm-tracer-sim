# Navigation status on origin/main, and the pick miss (read-only, 2026-12-22)

Written for David. Read-only: nothing in `src/`, config or tests was changed and no simulation was run. The code was read at **f57d5762** (origin/main on Dec 22; `git ls-remote origin` shows the same commit). Earlier reports were used only to find the list of items; every "in main" and "ON" below comes from the code at that commit. Where I did not read the code for a point, it says so.

"Switched ON in normal runs" means: the default setting, with no flag, in an automatic episode. The localizer is built for every automatic episode whose task has a policy (`src/episode_runner.py:79`, `NAV_CFG base_pose_source "localizer"`).

## A. Navigation status

### A1. The Dec 11 plan and its decisions (plan report sections 1 to 6, rows NAV-13 to NAV-17)

| Item | In origin/main | ON in normal runs | Evidence (at f57d5762) | If missing: which branch |
|---|---|---|---|---|
| Plan step 1: records and guard (flag truth reads outside allowed modules) | yes | n/a (a test and a list, not a runtime switch) | `KNOWN_STANDIN` is used 9 times in `experiments/four_doors_guard_test.py` | |
| N1 / D1: the simulated base moves along its TRUE heading; the robot gives only a body twist | yes | yes (no switch) | `src/base_control.py:10, 40, 52, 71` ("projected with the TRUE heading on the simulator side (N1, NAV-13)") | |
| N2 / D4: the route planner's obstacles come from the stored lab map plus the world model | yes | built, but only used when the route follower is on (it is OFF, see A2) | `src/nav_footprint.py:97 planner_obstacles(fixture_map, world, cfg)`, `src/fixture_map.py` | |
| N2 (d): lidar near-field stop as a safety layer | NO | no | `src/nav_footprint.py:104` says "Not in this function: the lidar near-field stop"; no near-field stop found in `src/` | not found on any branch I read; could not tell whether anyone built it elsewhere |
| N2 / D2, D7, D8: loose-furniture and stance reads moved off simulator truth | NO for the stance and staging readers | no | decisions row M587 (record of Dec 13): "N5 readers: NONE switched in step 5"; the staging clearance watch still builds loose furniture from `loose_furniture_bodies` (`src/staging_source.py:74`) | `stance-nopeeking` (49c92ca2) is in main as records only |
| N7 / D5: route follower runs on the estimate; no forward move before confidence | yes | yes for the confidence rule (`allow_forward_before_confident False`, the confidence belt check at `src/staging_source.py:862-877`); the follower itself is OFF | `src/robot_specs.py:374-376` | |
| NAV-40 / NAV-70: while lost, creep forward on lidar alone, and any checked move allowed | yes | yes | `src/robot_specs.py:374` `allow_creep_while_lost True`, `:376` `allow_checked_moves_while_lost True` | |
| N3 / D3: simulated tilt sensor feeds the lean check | yes | yes in localizer mode (the default) | `src/staging_source.py:42, 78, 610`; `src/tilt_sensor.py`. Note NAV-96 (Dec 14) says lean is not a limit | |
| N8: localizer versions of the key follow tests | yes | n/a (tests) | `nav_follow_localizer_test`, `nav_pipeline_follow_localizer_test`, `nav_n7_forward_gate_test` are in `experiments/run_tests.sh` | |
| N4: keep the stance search before the turn | decided "keep"; nothing to build | n/a | the plan says the search does not depend on the believed base; that claim was never checked with a run (plan section 5) | |
| N5: viewer shows the estimate with the truth as a faint outline | NO | no | no use of the estimate in `src/viewer_layout.py`, `src/glfw_viewer.py` or `src/viewer_composite.py` | none (recorded only) |
| N6: widen safety margins by the pose uncertainty; stop and look around past a limit | NO (the second half, stop and look around, exists as the lost-state self-orientation) | the lost-state behaviour yes; margin widening no | no margin term in `src/staging_source.py`; confidence belt only | none (recorded only) |
| NAV-17: the follower stops at each stop-and-turn corner | decisions row on main; I did not re-read the follower code for this | not applicable while the follower is off | row NAV-17 | `p3b-route-shape` changes the corner rule again (turns only at planner-marked corners) |

### A2. The Dec 14 navigation decisions (David's items 3a to 3g, and the Dec 14 evening decisions in `docs/reports/20261215_0300_david_decisions.md`)

| Item | In origin/main | ON in normal runs | Evidence | If missing: which branch |
|---|---|---|---|---|
| Route follower ON for normal episodes (NAV_CFG follow True) | **NO** | **no**: `"follow": False` | `src/task_config.py` NAV_CFG; `experiments/nav_follow_test.py:119` still asserts follow is False (David approved changing check 6 to expect ON) | `p3b-route-shape` (follow True, NAV-65; also `p3b-pickmiss` which sits on it) |
| S-shaped (gentle S) final approach in the creep-in, up to 5 deg | **NO** | no | no creep S in main's staging code (NAV-60 to NAV-65 rows are not in main's log) | `p3b-route-shape` (ef96a776, fc2b95f7) |
| Sideways check / sideways error taken at the creep start (NAV-60 c, NAV-63) | **NO** | no | same as above | `p3b-route-shape` |
| Back-off at hand-over above 5 mm (NAV-64) | **NO** | no | same | `p3b-route-shape` |
| Heading-aware route planner built | yes | no: `"planner": "2d"` is the default | `src/task_config.py` NAV_CFG planner comment: becomes default only when `nav_pipeline_follow_test` passes 14/14 (it passed 5/14 on Dec 13). David's Dec 14 evening decision says make it the default | built on main; the default switch is not made on any branch I read (`p3b-route-shape` still has "2d" although its report shows 14/14 with the route shape) |
| Fine scan before the creep-in (item 3d) | **NO** | no | the Dec 14 run log says "3d (fine scan before creep-in; after 3e)" and "Not started"; no fine-scan code found | none |
| Moving while lost (forward creep, checked moves, upper body included) | yes | yes | see A1 (NAV-40, NAV-70) | `p3g4-lost-sweep` has an extra lost sweep (27 of 30 confident, 1 false confidence, its guard test fails); not in main |
| Camera confirmation of position before declaring confident | yes | yes | `src/robot_specs.py:287 "camera_position_check": True` (NAV-80); `src/depth_camera.py` | |
| Neck moves while driving, clamped to the safe-angle table | **PARTLY**: the clamp table and pure functions are in main; the neck is **not driven** | **no** | `src/neck_drive.py` is imported only by tests and `src/viewpoint_plan.py`; nothing in `staging_source.py`, `control_loop.py` or `episode_runner.py` uses it (NAV-86: the route from DRIVE to the neck was not decided at the time) | `p3g3-neck-drive` (path built; open decisions) |
| Look route (look first: drive toward the bench, pan, then search the stance) | **NO** | no | M580 is "DECIDED, NOT BUILT"; the viewpoint plan module `src/viewpoint_plan.py` (M850) is in main and "not wired" | none |
| Self-orientation fix (whole-map start only) | yes | yes | `src/self_orientation.py:15, 33, 191 whole_map_candidates` | |
| Clearance fixes: loose furniture, stools in the clearance watch | yes (as the world-model boxes of the Dec 4 fix) | yes | `src/staging_source.py:74, 496` (loose furniture bodies feed the watch); the Dec 11 sweep calls this "partly": no separate margin rule was found and the stool box shape caused false passes | `f8-stool-clearance` and `base-clearance-diagnosis` are read-only reports |
| Angle-units sweep | **NO** | n/a | no sweep commit, report or row found in `git log` since Dec 8; the Dec 11 sweep also found none | none |
| Lidar baseline-probability floor | yes | yes | `src/robot_specs.py:299 "baseline_floor_weight": 0.1` (NAV-3; value PROVISIONAL) | |
| Hotplate tracker (M332, classic vision) | **NO** | no | no tracker module in `src/` or `src/perception/` (files: camera_frames, detector, fastcheck_trigger, fusion, locator, log, source); the perception stand-in detector is a different thing | none |
| Unknown-object search | **NO** | no | `src/full_check.py` accepts unknown objects as an input list but nothing finds them; no frontier or search module | none |
| Normal runs start the localizer | yes | yes | `src/episode_runner.py:79`; `base_pose_source` defaults to "localizer"; no silent fallback | |
| Perception source (stand-in detector) | yes | **no**: the default is `sim_truth` | `src/perception_source.py` | `p-demo-video` flips it on by flag for videos |

### A3. Reading the table in one paragraph

The robot's own pose estimate, the lost-state moves, the camera confirmation and the confidence rule are all in main and on by default. The route follower, the heading planner, the gentle-S creep-in with its back-off and the neck drive are not on in normal runs. The gentle S and the follow-ON default exist only on `p3b-route-shape` (12 commits), and the neck drive only on `p3g3-neck-drive`. The look route, the fine scan, the hotplate tracker, the unknown-object search, the angle-units sweep, the near-field lidar stop and the viewer showing the estimate were not built anywhere I could find.

## B. Pick miss (branch `p3b-pickmiss`, built on `p3b-route-shape`)

**Does current main still end the creep-in off the goal heading?** Only a run on the current code can say for sure. What is known:

- Main has no creep S. The branch's S ends the creep 0.27 degrees off the goal heading. In the one recorded main run (commit 378298f, with the follower switched on inside the test) the creep ended about 0.1 degrees off the goal heading, with a reading resolution of 0.1 degrees. The creep code in main has not changed since 378298f (the only commit touching the staging code is 738ed2b6, a constants lookup), so main very probably still ends about 0.1 degrees off. That is inside the 0.5 degree yaw tolerance (`drive_yaw_tol`, `src/task_config.py:375`) and the pick succeeded there.
- `postplace-fix` (read only): its staging code differs from main only by the pre-M869 constant (`BENCH_BODY` against the literal "bench"). Its creep-in is the same code, so the same answer applies. Neither has been measured for the end-of-creep heading on the current commit.
- Main's pick margin is thin, about 1 to 2 mm. Two things separate main's success from the branch's miss: a yaw about 0.17 degrees worse and a stop 2.5 mm short along the heading.

**What fixes A, B and C mean** (nothing built, none chosen):

- **Fix A: correct the S so it lands on the goal heading.** Keep the gentle S that takes up the sideways error, but fix its yaw feed-forward and fade so the heading turned adds up to zero, and add an along-distance target so the base stops at the goal and not 2.5 mm short. Trade-off: this is the design David approved (the S), and if it works the hand lands within about 1 mm. It changes NAV-63, which is PROVISIONAL, and needs the 14-test pipeline run again. The risk is that the shortfall has another cause and the pick stays marginal.
- **Fix B: keep the S, then finish with a turn to the goal heading and a short straight correction.** This is David's fallback "pivot slightly", adapted: a pivot about the base centre cannot fix the 2.5 mm along-heading shortfall, so a short straight correction after the turn is needed too. Trade-off: it is simple and the follower's in-place turns are accurate (0.017 degrees), so the heading is nearly exact. It adds a final stage and a little time, and it makes the S less important, because the last step does the exact work.
- **Fix C: go back to main's creep for the hand-over and keep only the route shape and follow-on.** Trade-off: lowest risk for the pick because main's creep gave about 0.1 degrees and the pick held. But it gives up the gentle S David wanted and it does not fix the S, which stays unused. Fix D in the report (widen the pick margin) was not recommended there and is not explained here.

Also not proven in the diagnosis: the localizer's own belief at the pick was not logged, so about 3 to 5 mm of the 8 mm is a guess. A rerun with the belief logged is needed before A, B or C can be shown to be enough.

## C. Not checked

- I did not re-read the follower code for NAV-17 (corner stops).
- I did not run the guard test or any other test.
- "Neck while driving: not driven" is from the absence of any use of `neck_drive` outside tests and the viewpoint plan; I did not read `control_loop.py` line by line.
- Nothing about the demo-video branch's flags beyond the brief text.
