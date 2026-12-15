# Neck while driving: route, aim at the bench, filter fixed pose (NAV-86, NAV-105 to NAV-110)

Date: 2026-12-15, 05:06 UTC. Branch p3g3-neck-drive (from main b8e2b44). Not pushed, not merged. Every value PROVISIONAL unless a row says DECIDED.
Decisions used: David 2026-12-14 item 3 (neck moves continuously while driving, clamped to the table, pan-body pair excluded; moves only while the arms are still; fixed value to the filter; capsules unchanged; range 82 PROVISIONAL; stale docs) and David 2026-12-15 item 1 (aim AT THE BENCH, do not hold the working pose, clamp via neck_drive.clamp, read the table through the loader, do not edit the table file).

## Headline

- **The neck is aimed at the target bench while the base drives.** The staging DRIVE phase sends a neck command on each tick at which the arms are at home and still; the target is the bench top centre from the lab map (0, 0, 0.96 m), the aim is computed from the neck pivot (base pose, pedestal height, HEAD_CFG base_pos_m), then clamped with `neck_drive.clamp` (table in force, without the never-close pair). The loop clamps it again. (NAV-105 to NAV-107, NAV-110.)
- **The filter gets the neck's commanded pose once,** when the arms next command a move after the last neck command, as a fixed value (`RobotShapes.set_neck`, `SafetyFilterPlugin.set_neck`). No live tracking, no RobotState change, the arm capsules are placed exactly as before. With no neck command the filter is unchanged. (NAV-108.)
- **Sim test: 18 of 18 PASS.** 2175 neck commands in one staging episode, all inside the table, all in DRIVE; no neck command and no neck motion in ARMS, PEDESTAL, START; the neck reaches the last commanded pose; the last command equals the clamped aim from the last DRIVE pose (within 1 deg); the filter got one call with that pose.
- **Bench share during the approach (geometry, current table):** with the clamped aim the bench stays in view (24 approach poses at 0.1 m steps: median 0.87, minimum 0.59 at 0.6 m from the bench). The old working pose clamped to (-59, 50) gives median 0.008. The view uses the approach poses at yaw -90; the sim's first in-place turn is not in that view.
- **Byte check: not run here** (manager's job). The neck now moves in every staging DRIVE, so outputs that read the head or the eagle camera will change in pipeline runs. I expect them to change; I have not measured it.

## What was built

| row | change | file |
|---|---|---|
| NAV-105 | mode "neck" (pan_deg, tilt_below_level_deg) in SUBSYSTEMS, ROUTE_KEYS, route filter; neck bypasses the exclusivity hold | src/commands.py, src/control_loop.py |
| NAV-106 | staging neck_command in DRIVE: sent when the arms' applied targets are at the zombie pose (within arms_tol) and the clamped aim changed; START and CREEP_IN send nothing | src/staging_source.py |
| NAV-107 | apply_cmd for "neck": neck_drive.clamp, then HeadController.command; hold = nothing | src/control_loop.py |
| NAV-108 | RobotShapes.set_neck (fixed joint pose written in set_state and set_arms; default qpos0); plugin forwards it to the filter's and the braking feed's shapes once, at the first arms command after a neck command (neck_fix latch) | src/safety_filter/shapes.py, src/safety_filter_plugin.py, src/control_loop.py |
| NAV-109 | range stays 0 to 82 deg below level (PROVISIONAL); M580 "10 deg up..65 deg down" corrected; docs/TODO.md neck item (SO-101 text) replaced | docs/mpvi_decisions.md, docs/TODO.md |
| NAV-110 | aim at the bench: neck_drive.bench_top_centre (lab map bench_top), neck_pivot, aim_angles | src/neck_drive.py, src/staging_source.py |

Unchanged: src/neck_allowed_angles.json (read through load_table), the link1_2 and link2 capsule shapes, RobotState.

Docs: design plan 3g marker, README neck paragraphs (two places), decision rows NAV-105 to NAV-110, run_tests.sh entry (neck_drive_route_test after neck_drive_clamp_test).

## Tests

| test | result | log |
|---|---|---|
| experiments/neck_drive_route_test.py (new) | 18/18 PASS, exit 0, peak RSS 3.85 GB (CAP_GB=4) | data/logs/p3g3_neck_route_test_20261215_0341.log |
| experiments/neck_drive_clamp_test.py | RESULT PASS, exit 0 | data/logs/p3g3_clamp_20261215_0327.log |
| experiments/camera_position_check_wiring_test.py | exit 0, 9 PASS, peak RSS 2.28 GB | data/logs/p3g3_camera_position_check_wiring_test_20261215_0327.log |
| experiments/self_orientation_test.py | exit 0, 22 PASS, 0 FAIL, peak RSS 2.28 GB | data/logs/p3g3_self_orientation_test_20261215_0327.log |
| experiments/localizer_test.py | exit 0, 10 PASS, 0 FAIL, peak RSS 2.28 GB | data/logs/p3g3_localizer_test_20261215_0327.log |
| experiments/four_doors_guard_test.py | exit 0, all PASS | data/logs/p3g3_four_doors_f.log |
| experiments/neck_bench_aim_view.py (geometry, not a test) | 24 poses, see below | data/logs/neck_bench_aim_view.json |

Route test checks (Part A, no simulator, 8): the clamp of the working pose is (-59, 50); set_neck moves the eagle camera's box (28.5 mm); every arm capsule is placed exactly as before; set_neck at the working pose gives back the default placement exactly; the plugin forwards the pose to every shapes object; the aim geometry (straight ahead 0, left positive, below positive, base yaw removed); the bench top centre from the map (0, 0, 0.96); neck command validation.

Route test checks (Part B, one staging episode, safety filter on, arms held after the handoff): 2175 neck commands, all in DRIVE; all inside the table; no neck command or motion in ARMS, PEDESTAL, START; the neck reaches the last commanded pose (end pan -31.13, tilt 4.00; commanded -31.13, 4.0); the final pose inside the table; the last command equals the clamped aim (within 1 deg); set_neck called once, with the last commanded pose, at 46.5 s (last neck command 35.1 s).

Changes to my own test after the first run: the first run (aim version, log data/logs/p3g3_neck_route_test_20261215_0324.log, admitted only after the view bug fix) had one failure: "neck does not move while the arms move" with a limit of 1e-9 rad. The joint settles under gravity by 0.0044 deg before any command (no neck command in those phases). I changed that check to "no neck command and less than 0.1 deg" and reran; that is the 18/18 run. Disclosed because the limit was mine and was set after seeing the drift.

Four-doors guard: the new and moved lines shifted the pinned line numbers of control_loop.py, safety_filter/shapes.py and staging_source.py (25 pins). I re-pinned the line numbers only (commit 56693032). No check changed; the guard passes. The shapes neck lookup uses the existing joint helper, so the guard sees no new raw read.

## Bench share during the approach (current table)

Source: data/logs/neck_bench_aim_view.json (experiments/neck_bench_aim_view.py, 24 poses from neck_bench_view.approach_rows, each 0.1 m; arms at the zombie pose; pedestal 0.155 m; base at z = base_rest_height). Share = fraction of the bench top's sample points inside the eagle image and in front of the lens. No occlusion test.

| pose | distance to bench (m) | aim (pan, tilt below level) | clamped aim share | working pose clamped share |
|---|---|---|---|---|
| 0.0 m into the approach | 2.60 | (-11.7, 1.8) -> (-11.7, 2.0) | 1.00 | 0.00 |
| 1.2 m | 1.40 | (-18.7, 2.7) -> (-18.7, 3.0) | 0.86 | 0.01 |
| 2.0 m | 0.59 | (-29.0, 3.9) -> (-29.0, 4.0) | 0.65 | 0.03 |

Over the 24 poses: clamped aim share min 0.586, median 0.867, max 1.000; working pose clamped median 0.008. The clamp held nowhere (the table has allowed angles at every aim tilt used, since the aim tilt is at most about 4 deg, where the table allows every pan).

## Needs a decision (David)

1. **The move to the first aim is not checked along its path.** At the first DRIVE tick the neck is at the working pose (pan 0, tilt 50 deg below level), outside the table. The first aim, clamped, is (90, 2.0) in the sim run. The neck moves in a straight joint-space line from (0, 50) to (90, 2), which passes through table-excluded poses (for example about pan 45 at tilt 25: the table allows only pan -90..-60, -8..10 and 61..90 there). The clamp checks the target only (NAV-107). Options: (a) ramp the neck along allowed poses; (b) accept it (arms at home, the 30 mm margin not checked on the path); (c) hold the neck until the first aim is inside the table. Not chosen.
2. **The neck sweeps about 120 deg during the first in-place turn.** The aim follows the base yaw, so the sim run goes from pan +90 to pan -31 during DRIVE. Options: aim through the whole DRIVE (as built); aim only on the straight leg after the turn; a slower neck (the speed limit is HEAD_CFG 60 deg/s).
3. **Which point of the bench to aim at.** Built: the top centre of the map's bench (0, 0, 0.96 m). The share is 0.59 to 1.00 along the approach. Option: the near edge or a point on the approach side.
4. **The aim pivot is an approximation** (base pose, pedestal height, HEAD_CFG base_pos_m, not the camera's optical centre; a few cm at 2 m, about 1 to 2 deg). PROVISIONAL.
5. **Byte check** of the stand-in pipeline: the neck now moves in every staging DRIVE, so outputs that read the head or the eagle camera should change. Not run here.
6. **Table rebuild by the other worker** (link1_2 and link2 tightening): the aim reads the table through load_table, so the new table drops in. The shares above use the table in force now.

## Not done and why

- Byte check (manager's job, see 5).
- Aim during CREEP_IN: not in the decision (DRIVE only). The neck keeps its last setpoint there.
- The aim during START (the robot's own turn): not in the decision; the neck stays at its working pose there.
- A scanning pattern: not invented (none decided).
- Push and merge: not done (branch for the manager).

## Commits

190393e progress plan; f2e3b08 WIP route (loop, filter, staging once); fab0711 rows and docs; ce31d9f aim at the bench; 56693032 guard re-pin, rows and docs for the aim; 3c4b048 and 421f6aa bench view script and fix; c53c3c7 route test tolerance. (Short hashes as in git log.)
