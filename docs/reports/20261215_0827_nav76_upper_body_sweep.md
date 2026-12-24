# Item 3g follow-up (NAV-76 upper body sweep): unseen = blocked only for the arms' sweep

Date: 2026-12-15 (UTC stamp 20261215_0827). Branch `p3g4-lost-sweep` from main `dbbc47e`, worktree `/home/vboxuser/projects/ot-p3g4`. Not pushed, not merged. Decision rows NAV-115 to NAV-119 (`docs/mpvi_decisions.md`). All values PROVISIONAL.

## Outcome in one paragraph

David's decision 2 is built: "unseen = blocked" now applies only to the space the arms would sweep in the planned move, checked from the stops at which the robot looks, in 5 degree steps, with the camera checks run only while stopped. The target was about 28 of 30 confident with 0 false confidences. The result is 27 of 30 confident with **1 false confidence** (start 25, 17.55 cm at confidence and at handover). The target is not met, so nothing here should be pushed or merged until David has decided section 6.

## 1. Option choice (decision 2)

None of A1 to A4 in `docs/reports/20261214_2337_3g_followup_study.md` matches exactly.
- Closest is **A2** (check the sweep from each stop, no accumulation over the sector behind the neck): the arm points are rotated by the next step and checked in the views of the stop they are seen from. The arms only sweep about +/-60 to 120 deg of the body, so no behind-neck accumulation is needed for them. Points beyond the neck's reach (about 136 deg from the heading) are reported as unseen, not assumed clear.
- It also uses **A4's** tilt-50 views (NAV-118), because the level view cannot see most arm points (922 of 1282 lie below the level view's reach at r 0.3 m).
- Option C is built: the camera checks run only at a stop (NAV-116); the turn, creep and retry drive are run as steps, each preceded by a 0.5 s stop.
- Difference from A2 as written: A2 assumed the whole behind-neck sector is checked; here only the arm points are checked, which is the decision as worded.

## 2. Build

- `src/depth_check.py`: arm points at the home pose (`upper_body_points`, 2 cm cells); `turn_sweep`, `drive_sweep`; `views_at` renders each neck pose once per stop; per-point classes EMPTY, UNSEEN, HIDDEN, OUTSIDE (NAV-117).
- `src/self_orientation.py`: stepped turn, creep and retry drive; `_look_checks` runs the sweep at each stop; the camera confirmation runs at a stop (`_camera_confirm`); blocks are recorded in `upper_blocks` as (time, where, nearest, reason, (checked, unseen, hidden)).
- `src/robot_specs.py`: `look_turn_step_deg` 5.0, `look_dwell_s` 0.5, `sweep_views_deg` (7 poses, all inside `src/neck_allowed_angles.json`; the pan 0 tilt-50 pose is not allowed and is not used), `seen_tol_m` 0.05, `sweep_sample_m` 0.02, `own_neighbour_px` 1.

Three defects found and fixed while running the study:
1. Points outside every view counted as occluded (the lowest-class rule put "outside the image" into UNSEEN). Fixed: OUTSIDE is its own class; a point is unseen only when no view shows it empty and some view shows it occluded, or no view reaches it. Commit 5f75295c.
2. The 20 deg turn step: the far-side arm points (about 136 deg from the heading and beyond) fall outside every sweep view. At the start pose, 10 deg blocks one way (3 points), 20 deg blocks one way (52 points), 5 deg is clear both ways. Commit c5693a32.
3. One point on the robot's own forearm (depth 0.108 m) had an own-body sample of False at its exact pixel, which blocked a turn on a single point. Fixed by counting own-body pixels within 1 px (`own_neighbour_px`). Commit e26bf74f.

Runs that are void: the first 30-start run (04:41, every start blocked at t=0 by defect 1); the 20 deg run (06:36, 13 of 30 confident, 0 false, 18 turn-sweep blocks, by defect 2); the 5 deg run before defect 3 (stopped at 22 of 30 by me). They are kept as logs under `data/logs/p3g4/`.

## 3. Study: 30 lost starts (same script and seeds as the study)

Command: `experiments/self_orientation_check.py --skip-kidnap --skip-timing --skip-blocked` (default, camera on), through `run_capped.sh` CAP_GB=4, tmux `p3g4_study4`. Log `data/logs/p3g4/study_20261215_0720.log`, output `data/logs/p3g4/study_20261215_0720/self_orientation_check.json`. Run time 3982 s, 14996 camera renders.

| | main today (2026-12-14 v2 study) | this build |
|---|---|---|
| confident and handed over | 28 of 30 | 27 of 30 |
| false confidence | 0 | **1** (start 25, harsh) |
| starts with a camera refusal | 8 (13 refusals) | 9 (14 refusals) |
| worst error at confidence | 3.07 cm | 17.55 cm (start 25) |
| median time to confidence | 11.35 s | 21.56 s (all 27 confident: median 21.6 s) |
| median time to handover | 23.8 s | 59.3 s |

Endings: 27 handed over; start 12 "no clear circle to turn in" (a band point in the clear circle at t=0.0 s, NAV-70 check); starts 3 and 14 "retry drive blocked: the arms' sweep is not seen" (251 unseen points of 33361 at the retry).

Median times rose because each 5 deg step is a stop (0.5 s dwell) with a full camera look; the time to handover is about 2.5 times the main run's. This is a cost, not a fault, but it is for David to weigh.

## 4. Start 25 false confidence (must be resolved)

Start 25 is the harsh start. In this run the retry drive was not blocked (the main run blocked it), the robot reached confidence after one camera refusal, and the pose was 17.55 cm off. The camera confirmation accepted it.

## 5. Start 25 diagnosis (option D, read-only, nothing built)

`experiments/start25_retry_diagnosis.py` (oracle used for diagnosis only) reran start 25 and cast rays across the retry corridor (drive 0.5 m, margin 0.1 m, half length 0.358 m, end 0.958 m from the origin, lanes across the half width plus margin, heights 0.30 to 2.00 m). Result: 54 rays, 10 inside the corridor, the nearest object 0.47 m ahead is the **back counter base**, a real object. So the corridor is genuinely blocked by a real object in the drive's path: the earlier block was right, and this run's pass into the corridor was not. Why this run did not block at the retry (the sweep at the retry stop passed, which the start-pose check did not predict) is not diagnosed. Output `data/logs/p3g4/start25_20261215_0657/start25_diagnosis.json`.

## 6. Needs a decision (David)

1. **The false confidence at start 25.** Blocks the push. Either the camera confirmation must reject this pose (its share threshold, NAV-71, is already calibrated and is not changed here), or the retry corridor must be checked against the real object (NAV-119). Not built.
2. **Tilt-50 side views (NAV-118).** The sweep needs tilt-50 views at pans -90, -70, 70, 90. That is a neck pose choice (inside the clamp table; the neck is not moved by the check).
3. **Option choice.** A2 with A4's views, as built. Confirm or choose another option.
4. **Stepped turns (NAV-116).** 5 deg steps with a 0.5 s stop: about 2.5 times the time to handover (median 59 s, main 24 s).
5. **Own-body neighbourhood (NAV-117, 1 px).** A small classification change to fix a single-point block; PROVISIONAL.

## 7. Tests (run 20261215_0827, sequential, run_capped CAP_GB=4)

| test | result |
|---|---|
| self_orientation_test | exit 0 (PASS lines, none FAIL) |
| localizer_test | exit 0 |
| nav_n7_forward_gate_test | exit 0, 17 of 17 PASS |
| camera_position_check_wiring_test | exit 0 |
| four_doors_guard_test | **exit 1: STOPPED, not re-pinned** |

four_doors_guard_test fails on its static pins, as expected from the new reads and moved lines: (a) "no unlisted read of simulator state outside the doors": src/depth_check.py has 23 unlisted reads (the home-pose `upper_body_points`: MjData, model.joint, d.qpos, geom reads), and src/self_orientation.py has 23 (the home-pose arm points at line 312); (b) "the known-open counts match the code": the LABELS entries for src/depth_check.py (lines 57 to 68) and src/self_orientation.py (lines 305 to 358) point at lines that have moved. The brief says never change what a test checks and to stop on a failure, so the pins are not changed. Decision needed: re-pin the labels to the new lines and label the new reads (as the study did for the earlier build, NAV-70 to NAV-76), or move the home-pose geometry out of the two files. The test checks are unchanged.

Nothing else was run: no push, no merge, no install.

## 9. Commits (branch p3g4-lost-sweep, not pushed)

- 27002767 (WIP: first build), 5f75295c (OUTSIDE class), c5693a32 (5 deg step), e26bf74f (own-body neighbourhood), plus progress and docs commits.
