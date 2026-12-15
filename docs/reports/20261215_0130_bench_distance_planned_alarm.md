# Planned and alarm distance for the creep-in (item 3e, build part)

Date: 2026-12-15, 01:30 UTC. Branch p3e-build from main 147c6b7, worktree /home/vboxuser/projects/ot-p3e2. Not pushed, not merged. Measurement: data/logs/bench_distance/summary.json (earlier worker, not rerun; draft report on branch p3e-distance-measure, docs/reports/20261214_1718_bench_distance_measure.md). Every number is PROVISIONAL: the sample is 2 arrivals and 2 creeps (layouts 09 and 14).

## Short answer

- Today the creep-in has no planned stop distance and no alarm. It stops when the estimate is within drive_pos_tol (10 mm) of the staging pose, at the staging-pose reference.
- Values computed: planned = 19.4 mm (15 mm + 3 x 1.47 mm), alarm = 17.1 mm (planned - 3 x 0.79 mm, quadrature). Both are in config (STAGING_CFG, PROVISIONAL, rows NAV-90 and NAV-91).
- The lidar near-field hard limit (min_range_m 0.15 m, row M328) is far larger than the alarm (17.1 mm). The hard limit wins: no lidar-based alarm can sit below 0.15 m from the mount.
- The values are NOT wired into the creep. The reference they are measured in (distance to the staging pose) does not match the brief's reference (distance to the bench), and in the staging-pose reference a 19.4 mm stop breaks the 10 mm hand-off tolerance. The back-out-and-retry rule (NAV-92) waits on that decision. This is the blocked part; the rest of the item is done.

## 1. Current values (step 1)

| item | where | value today |
|---|---|---|
| creep-in stop (arrival) | src/staging_source.py `_creep_controller`, arrival within `real_pos_tol` = drive_pos_tol | 10 mm (task_config STAGING_CFG drive_pos_tol) |
| creep-in aim | `frac * pos_tol`, frac = correction_aim_frac | 0.5 x 10 mm = 5 mm |
| creep-in travel limit | creep_in_max_pos | 0.35 m |
| creep-in timeout | creep_in_timeout | 90 s |
| staging standoff (base front to bench edge, layout search candidates) | task_config LAYOUT_CFG "standoffs" | 0.08, 0.10, 0.12, 0.14, 0.16 m |
| planned stop distance to the bench | none | not present |
| alarm distance | none | not present (the creep's only failure is the controller's own CHECK fail, on sideways error or yaw error above correction_arms_max_yaw) |
| lidar near-field (minimum range) | src/robot_specs.py LIDAR min_range_m | 0.15 m from the mount (M328, placeholder for the unit's value) |
| lidar mount | src/lidar.py deck_mount | front centre of the base deck |

## 2. Sigmas and the computed values (step 2)

Inputs from data/logs/bench_distance/summary.json (sample sd, ddof 1; overshoot and jumps as the earlier worker defined them).

| quantity | n | sigma (mm) | source |
|---|---|---|---|
| arrival along error | 2 | 1.472 | layouts 09 (0.673) and 14 (2.755) |
| arrival xy error (alternative) | 2 | 2.236 | 6.002 and 2.840 |
| arrival lateral error (alternative) | 2 | 3.731 | -5.964 and -0.688 |
| creep jumps (0.1 s proxy) | 205 | 0.786 | pooled; per layout 0.758 (09) and 0.815 (14) |
| creep overshoot | 205 | 0.000 | overshoot is zero in every sample |
| jumps + overshoot, quadrature | 205 | 0.786 | sqrt(0.786^2 + 0^2) |

Used: the along error for sigma(arrival), because the stop distance is measured along the heading. The lateral error moves the base sideways and does not change the distance to the staging point to first order. The xy alternative gives planned 21.7 mm and alarm 19.4 mm; the lateral alternative gives planned 26.2 mm.

| value | formula | result | config |
|---|---|---|---|
| planned | 15 mm + 3 x 1.472 mm | 19.415 mm, shown as 19.4 | creep_planned_mm = 19.4 (NAV-90) |
| alarm | 19.415 - 3 x 0.786 mm | 17.057 mm, shown as 17.1 | creep_alarm_mm = 17.1 (NAV-91) |

Hard limit check: alarm 17.1 mm <= lidar near-field 150 mm, so the hard limit wins. The lidar cannot range inside 0.15 m of its mount, so a lidar-based alarm cannot be set at 17.1 mm; the staging standoffs of 0.08 to 0.14 m also lie inside that near-field.

## 3. Build (step 3)

Built:
- src/task_config.py STAGING_CFG: creep_planned_mm 19.4 and creep_alarm_mm 17.1, with plain-word comments and row ids.
- docs/mpvi_decisions.md: rows NAV-90 (planned), NAV-91 (alarm, hard limit, reference decision), NAV-92 (back out and retry once; PROPOSAL, not built).
- docs/design_plan.md: item 3e status bullet in the navigation section.
- docs/progress.md: task entry.

Not built, and why:
- Wiring the planned stop and the alarm into the creep and the back-out-and-retry. The reference does not work for today's geometry:
  - Measured from the staging pose (the measurement's reference): the creep stops at the staging pose within 10 mm. A planned stop 19.4 mm short of it would never meet the 10 mm hand-off tolerance, and a 17.1 mm alarm would fire on every normal creep (the estimate ends at 3.4 and 4.1 mm from the staging pose in the two runs).
  - Measured from the bench edge (the brief's wording): the staging standoffs are 80 to 160 mm from the bench edge, so a 15 mm stop from the bench would move the hand-off far into the arms' reach. No code computes a bench-edge distance in the creep.
  - Either way the creep-in is blocked on David's decision (design rule: architecture and physical layout are David's). The config values are in place for when he decides.
- Route smoothing (item 3b) was not touched.

Finding that matters for the decision: in truth the creep ends 12.8 and 17.4 mm from the staging pose, but the estimate says 3.4 and 4.1 mm. The robot's own check is 9 to 14 mm optimistic at arrival (the localizer's offset; the truth-based numbers are the measurement's, from the replay). A planned distance in truth would not be visible to the creep, which acts on the estimate.

## 4. Tests (step 4)

| test | run? | result |
|---|---|---|
| config import (src/task_config.py, STAGING_CFG keys) | yes | 19.4 and 17.1 read back |
| grep for readers of creep_planned_mm / creep_alarm_mm | yes | none outside task_config.py (so no behaviour change) |
| experiments/four_doors_guard_test.py (static guard of simulator reads) | yes | exit 0, all PASS |
| nav_core_test, nav_follow_sim_test, nav_follow_localizer_test, nav_pipeline_follow_test, nav_pipeline_follow_localizer_test, self_orientation_test, stance_select_pipeline_test, mpvi_pipeline_test | no | Not run: the change adds two constants that no code reads, so these cannot change. Running the 6 GB episodes in the shared queue would test nothing new. Rerun them when the creep is wired. |

No test expected value was changed. No test failed because of the new distance (there is no new distance in any code path).

## Needs a decision

1. The reference of planned and alarm: (a) distance from the staging pose, as measured (then the planned stop must change the hand-off tolerance or the stop rule); (b) distance from the bench edge, as the brief says (then the creep needs a bench-edge position in the creep frame and the hand-off geometry changes); (c) keep the values for logging only (a log line "would alarm" in the creep record) until the reference is chosen.
2. The lidar: may the creep alarm use the lidar at all? The lidar cannot see inside 0.15 m of its mount, and the staging standoffs are 0.08 to 0.16 m. Option: estimate-based alarm only, or move the lidar, or accept the near-field as the hard limit (alarm at 0.15 m).
3. Sigma: 2 arrivals is not a basis for 3 sigma. Option: rerun the bench distance with more layouts (needs DRIVE to reach the stance on more layouts; 9 of 11 layouts fail DRIVE clearance at 40 to 50 mm, see the draft report) before fixing the values.
4. Sigma column: along (used here) or xy (planned 21.7 mm).
5. NAV-92 (back out and retry once, then stop with an error) is proposed only; it waits on decision 1.

Not done: the 30-layout measurement; any run of the MuJoCo tests; push (not asked).
