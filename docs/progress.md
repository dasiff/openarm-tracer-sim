# Progress log

## 2026-10-20 18:45: recovery check after the lost session; waiting for David
Suite had finished (26/26 exit 0, summary data/logs/suite_20261020_150132_summary.txt; the 16:10 report's "28/28" should read 26), main == origin/main at 08b7e7e, no tmux, nothing lost. Two items added to the LATER list (design plan 9: 4 mm retreat clearance past the placed beaker; reframing at each manipulation step). Report docs/reports/20261020_1845_recovery_check.md. Open: the three questions of docs/reports/20261020_1447_postprocess_tags_origin.md. No run in progress.

## 2026-10-20 16:10: arm limit restored, video rendered, full suite GREEN (28/28 exit 0), main pushed; waiting for David
Report docs/reports/20261020_1610_suite_green_push.md. Video: data/notebook/mpvi_pipeline_success/. Open: the post-processing module proposal (docs/reports/20261020_1447_postprocess_tags_origin.md, three questions). MPVI skeleton: src/mink_arm.py, mpvi_plan.py, mpvi_modules.py, orchestrator.py, mpvi_pipeline.py, experiments/mpvi_pipeline_test.py. No run in progress.

## 2026-10-20 13:56: minimal MPVI pipeline skeleton (D3 + D4) RUNS END TO END, waiting for David
experiments/mpvi_pipeline_test.py 8/8 (SUCCESS, replay bit-identical; log data/logs/mpvi_pipeline_20261020_135325.log). Report: docs/reports/20261020_1356_mpvi_skeleton_runs.md. Code: src/mink_arm.py, mpvi_plan.py, mpvi_modules.py, orchestrator.py, mpvi_pipeline.py; settings MINK_CFG, PICK_PLACE_CFG. LATER list in design plan 9 (bridge, contact audit, pre-flight, other tests, LLM, VLM). The full suite was not rerun (only additions). No run in progress. Next: David's call.

## Previous: design plan §12 (real-robot replacements for sim ground truth) added; §11 got the localization-sensor question.

## D2 done 2026-10-20, WAITING for David before D3
D2 (stance) is done: the zombie pose (the home pose search's rank 1) is applied at its finder stance (0.765, 1.085, -90 deg, pedestal 0.155, range 0.10..0.21) in TASK_CFG; the requirement set (src/task_config.STANCE_REQUIREMENTS) and the finder rule (widest pedestal range, then small arm coverage, then tolerance) are in design plan 1 and 3.4 as the method for future scenes. Suite (bash experiments/run_tests.sh, summary data/logs/suite_20261020_022806_summary.txt) all green after two test fixes: gripper_force_test 34/34 (the 1 N closing with the beaker centred on the pads and welded to the bench, +-0.10 N per finger; the free closings as before) and cc_mode_tests 48/48 (time budgets of B and R1 follow the longer staging since the 10-19 reorder; R1's pedestal restore and its control tested with the move in DRIVE). Baselines regenerated: byte-identical to experiments/baselines (the combined scene does not depend on the stance), nothing to rename. Local commits tidied into topic commits, main pushed, wip/new-stance deleted (see the git log). Reports: docs/reports/ (2026-10-19 and 2026-10-20). No run in progress. Next: D3 (scripted pick, place, release, home task with mink, plus the viewer status panel) after David's go.

Week's deliverables (David, 2026-10-19): D1 import (done), D2 stance (DONE 2026-10-20: the home pose and the stance are chosen by the finder and applied, tests green), D3 scripted pick, place, release, home task using mink PLUS the viewer status panel (built as part of D3), D4 MPVI pipeline with scripted stand-ins (design plan 8), D5 lab note. mink is for D3 and later the demo generator (B4); D3 is NOT the demo generator.
Viewer status panel (part of D3, David): replaces the bare "mode" display; a compact window of the plan: the previous step (checked), the current step (highlighted, with its phase and status: running, checking, done, failed + reason), the next N steps (setting, default 3), "+k more" if the plan continues; the full plan goes to the episode log and the console; D3 shows its phases before D4 exists; viewer and notebook renders only, never in the policy camera images.
Earlier (one line each): reachability maps (24, 63 min), open bench default, column kernel, finder + IK verification, grasp band 45-60 % (BEAKER_CFG grasp_band); staging order ARMS, PEDESTAL, DRIVE, CREEP_IN, NECK with the arms at home at all times except manipulation (design plan 1 and 3.4); stance checks (home clearance, neck repeatability, pixel occlusion, framing slack, placed beaker, arm coverage) in src/stance_checks.py; home pose search and candidates in experiments/home_pose_*.py; design plan edits (3.x, 4.1, 5, 8 D4 block incl. the paper's segment format, 9, 11, 12).


## Done (docs only): design plan updated for Dan's direction
§8 is now MPVI as in the paper (LLM decides the order; scripted staging stands in for navigation; the A* task-level search moved to §10 LATER with its text); prompts no longer name the arm (§§3.4, 5, 6, 7, 8); new §13 (exploration and object localization; numbered 13 to avoid renumbering 9-12); VLA arm-only (7.3) with the base-adjustment option in LATER; build order (§9) revised. Follow-up answers from David applied: the demo generator picks the arm by a deterministic rule (better reach score at the stance, ties left; for the pour, each pick among the free arms) instead of a random arm (§§3.4, 5, 6, 7.2); two differences from the paper in §8 (stance, no LLM fine-tuning: the paper fine-tunes on annotated BEHAVIOR plans, Appendix C.1); §9 says staging must accept a stance input by B4; docs/TODO.md and the README planner line match.


## Open
- Nothing pending. docs/design_plan.md written (blockers resolved by the user: camera rates, face marked DONE, neck added to §1, wrist camera and camera model in §11, camera-tuned tests in LATER). Every task's commit updates the plan's status markers.
- Camera parameters check answered in chat: all three policy cameras are in CAMERA_SPECS (+ ORBBEC_RESOLUTION / ORBBEC_FOVY_DEG) in src/robot_specs.py; the eagle camera's real pose also depends on NECK_SPECS and the vendored SO-101 XML; names are hard-coded in a few places.

## Finished (one line each)
- Battery pack (Anker SOLIX C800, 11.3 kg box on the flat deck): BATTERY_SPECS, src/battery.py; arms never closer than 138 mm, not in any camera, lean unchanged; new baselines (2026-10-15).
- Grip force: the 5 N grasp was marginal; a sweep of 30 runs (docs/grip_force_sweep.md); the glass beaker is 8 N per finger (2026-10-15).
- Planner direction from Dan (2026-10-15): MPVI as in the paper first, prompts do not name the arm, deterministic arm rule (better reach score, ties left), exploration section (§13), VLA arm only, build order as B-numbers (design plan §8, §9, §13).
- B2.1 to B2.4 (2026-10-16): src/arm_kinematics.py, grasp_rules.py, reach_map.py (IK flood fill), arm_collision.py, gripper_geometry.py (pad centre and axes derived from the model); pilot maps for left and right arm bin 0 (mirror IoU 0.94); pushed.
- B2.9 furniture map (22/22) and B2.10 stance finder core (28/28), synthetic only; the room walls collide in the task scene (2026-10-18, pushed).
- B3 pouring scene with balls (21/21) and timing test: every ball flows at 15 deg/s; 30 balls 0.9x real time, 40 balls 1.5x, 60 balls 3.2x (2026-10-18, pushed).
- B1c comparison with the updated robot description (report only, 2026-10-18): design plan §9 and §11; no model change yet.
- Recovery after the VM shutdown (2026-10-14): WIP commit inspected, baselines restored (777d1a2), face_test 23/23 and home_pose_test 28/28 passed, crash-recovery rules in CLAUDE.md.
- Teleop neck investigation: not the finger gain (kp 100 gives the same); the old solver had a redundant lift/elbow/wrist direction (1 rad spread on 0.1 degree noise).
- Neck frames once per skill, then holds (2026-10-14): solver defaults (posture 0.003 to the drive pose, move weight 0, wide simplex), staging re-sends stored targets, neck_auto once per stop, neck keys off while --record / --record-run. Tests: neck_once_test 21/21, neck_framing_test, home_pose_test 28/28, face_test 23/23. kp 100 vs 300 teleop: neck differs <= 3.5e-5 rad, same final pose.
- Baselines regenerated (temp file, checked, renamed) and committed as the new reference: ab903d0 (manual and policy equal the 12:16 files; teleop neck is new by design).
