# Route shape (3b) and route follower on (3a), Dec 14 run

Branch `p3b-route-shape` (worktree ot-p3b, from main). Not pushed, not merged. Planner default stays "2d" (item 3c is the manager's call). Every new number is PROVISIONAL in `NAV_CFG` with rows NAV-60 to NAV-65 in `docs/mpvi_decisions.md`.

Status: all runs in the brief finished (22:48 UTC). Result: follow on, route curves and creep S built; nav_follow_sim 5/5; pipeline 14/14 with 2d and 14/14 with heading; localizer 7/14 (see below). Not merged, not pushed.

## What changed

Commits (oldest first): 26e74bc (progress start), 8be3cec (WIP route shape and creep S), ef96a77 (3a: follow on; creep S; back-off; rows; README; design plan 13.1), fc2b95f (fix: two-point piece has no curvature; NAV-63 and NAV-64 rows updated), 8572bb3 (progress).

- **Route shape (NAV-61, NAV-62).** `src/nav_smooth.py`: the planner's polyline is cut at its hard vertices into pieces; each piece is smoothed and fitted as one curve and checked against the exact outlines (FineRaster, track tolerance). A failing sample hardens the nearest corner (turn above `corner_min_deg`) so the corner stays where a curve would leave free space. Turns on the spot are kept only where the planner marks no room (rotate-to-heading points). Falls back to the old polyline route if a junction is not clear.
- **Follower stops only at marked corners.** `src/nav_follower.py`: the base stops and turns in place only at marked corners; unmarked sharp corners are no longer stops. Routes without the marker keep the legacy rule (nav_follower_corner_test is unchanged).
- **Creep-in S (NAV-63).** `src/staging_source.py` `_creep_controller`: in MOVE, a gentle S takes the sideways error out while ending on the goal heading. Planned from the goal frame at the start of MOVE, with yaw-rate feed-forward and a feedback that fades over the last half of the creep. Heading change at most `creep_s_max_deg`.
- **Sideways check before creep (NAV-64).** CHECK: if the sideways error at hand-over is above `creep_handover_lateral_max_mm`, the base backs off `creep_backoff_m` along its heading (BACK), once (`creep_backoff_max`), then checks again.
- **Follow on (NAV-65).** `NAV_CFG["follow"] = True`. Starting settings of the follower (M149) unchanged.
- README navigation paragraph and design plan section 13.1 updated.
- Experiments (committed as part of the WIP): `experiments/route_shape_diag.py` (diagnosis of the spline failure), `experiments/route_shape_planner_run.py` (wrapper that sets the planner and follow for the 14-check test, then restores them; `--planner 2d|heading`; not in any test list).

## PROVISIONAL values (all in `src/task_config.py` NAV_CFG)

| key | value | row |
|---|---|---|
| corner_min_deg | 5.0 | NAV-61 |
| creep_s_max_deg | 5.0 | NAV-63 |
| creep_s_k_lat | 10.0 | NAV-63 |
| creep_s_steer_gain | 1.0 | NAV-63 |
| creep_s_fade_frac | 0.5 | NAV-63 |
| creep_handover_lateral_max_mm | 5.0 | NAV-64 |
| creep_backoff_m | 0.10 | NAV-64 |
| creep_backoff_max | 1 | NAV-64 |
| follow | True (was False) | NAV-65 |

## Diagnosis (Dec 11 sampled stance, both planners)

Before the change both sampled routes were corner polylines (2d: 11 corners; heading: 3 corners). The whole-route spline failed verification and fell back. With the piecewise smoother the 2d route keeps curves where they verify (3 repairs, 0 failing samples in the final check, length 2.35 m); the heading route keeps its two marked corners (length 2.34 m). Staging goal: start turn only, lead-in 0.8 m, length 2.11 m for both planners.

Data: `data/logs/p3b/diag_new_20261214_1843.json`.

## Tests

Pure (CAP_GB=4):

| test | result |
|---|---|
| nav_core_test (rerun on fc2b95f) | 27/27 PASS (`data/logs/p3b/core_after2_20261214_1928.log`). Earlier run crashed in section 6 (degree-1 spline), fixed in fc2b95f. |
| nav_follower_corner_test | 7/7 PASS (fc2b95f) |
| nav_heading_planner_test | 11/11 PASS (fc2b95f) |
| nav_planner_map_test | 16/16 PASS (fc2b95f) |
| nav_follow_test | 9/10 (fc2b95f). FAILS check 6, "NAV_CFG["follow"] is False (today's DRIVE, the pipeline byte-identical)". Expected: that check asserts follow=False, and 3a sets it True. Not changed here (see Needs a decision). |

Pure tests were run directly (no MuJoCo import, so no run_capped slot; common_rules) on fc2b95f: logs in `data/logs/p3b/pure_final_20261214_2038/`.

Sims (CAP_GB=6, one at a time):

| test | result |
|---|---|
| nav_follow_sim_test | 5/5 PASS (`data/logs/p3b/sims_20261214_1902/follow_sim.log`; run before the fc2b95f degree-1 fix, which only touches a 2-point piece) |
| nav_pipeline_follow_test, planner 2d | 14/14 PASS, outcome SUCCESS (`data/logs/p3b/sims_20261214_1902/pipeline_2d.log`) |
| nav_pipeline_follow_test, planner heading | 14/14 PASS, outcome SUCCESS (`data/logs/p3b/sims_20261214_1902/pipeline_heading.log`; was 5/14 before this item, Dec 13 F1) |
| nav_pipeline_follow_localizer_test | 7/14 (follow on). Episode TIMEOUT: the pick closed on nothing ("empty grasp", 2.7 mm finger travel, t=88.5 s), the recovery opened, the place then failed (beaker 419 mm off the hotplate). Failed checks: outcome, plan finished, pick/place events, arm home (0.23 rad), beaker on the hotplate, beaker entry, replay bit-identical (mismatch at tick 13200, objects 22.8 mm). Log `data/logs/p3b/sims_20261214_1902/localizer.log`, run dir `keep_localizer/`. |

### Sideways error (sim numbers)

| run | creep start (hand-over) | creep end (handoff pose) |
|---|---|---|
| follow_sim, follow off | - | 3.8 mm, 0.00 deg |
| follow_sim, follow on | - | along 3.81 mm, lateral 0.03 mm, yaw -0.01 deg; arrival at approach spot 3.8 mm, 0.29 deg; 0 replans, cross-track 3.0 mm |
| nav_pipeline_follow_test, planner 2d | 6.2 mm (over 5 mm): one back-off, S started at -5.0 mm over 0.31 m | along 3.8 mm, lateral 2.6 mm, yaw 0.32 deg (arrival and handoff checks pass) |

| nav_pipeline_follow_test, planner heading | 6.4 mm, one back-off, S started at -5.7 mm over 0.31 m | along 3.8 mm, lateral 2.6 mm, yaw 0.33 deg (arrival 6.9 mm, 0.19 deg; arrival and handoff checks pass) |

Localizer run: creep start 3.4 mm lateral, no back-off, S over 0.21 m with 1.4 deg max; creep end 2.5 mm along, 0.07 mm lateral, yaw 0.26 deg. Its pick was at base pose (1.033, 1.118, -122.7 deg); the truth-pose 2d run picked at (1.031, 1.120, -122.7 deg) and succeeded. Whether the localizer failure comes from this change or from the pick's small margin is NOT established; a run of the same test on main (follow on, old creep) is the check needed.

Both planners end the creep at 2.6 mm lateral. The pipeline creep ends with 2.6 mm lateral, larger than the kinematic sweep (0.0 mm, 21 cases). Not investigated in this item; noted for David.

## Needs a decision

1. Creep S heading up to 5 deg (`creep_s_max_deg`) is more than the 2 deg base-yaw range the stance search verified (`correction_arms_max_yaw`). Options: keep 5 deg PROVISIONAL and add a check; or cap the S at 2 deg and back off more.
2. Back-off threshold (5 mm) and distance (0.10 m): values chosen by me, PROVISIONAL. The 2d run needed the back-off once (6.2 mm at creep start).
3. `nav_follow_test` check 6 asserts follow=False. It conflicts with 3a. Update the check (David or manager); not changed by this worker.
4. Follow on, and the new creep S, also change CREEP_IN with follow off and the normal pipeline outputs. Byte-identity baselines will change; the manager runs the byte check and decides.
5. Planner default stays "2d" until nav_pipeline_follow_test passes 14/14 with heading (item 3c). Heading now passes 14/14 with this branch's code (the default change is the manager's call, item 3c).
6. The localizer test is 7/14 with follow on (it was 14/14 on Dec 13 with follow on and the old creep). Options: (a) rerun the localizer test on main with follow on to see whether the change causes it; (b) accept follow on only after the localizer test passes; (c) investigate the pick margin at a 2 to 3 mm base offset. Not chosen here: I did not change any test or the design.

## Commits

26e74bc, 8be3cec, ef96a77, fc2b95f, 8572bb3 (progress). Not pushed. Not merged.
