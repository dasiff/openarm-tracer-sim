# Progress log

## Latest: design plan §12 (real-robot replacements for sim ground truth) added; §11 got the localization-sensor question.

## Current: first end to end demo, STANCE CHECK (David, 2026-10-18), REPORT ONLY, wait for the go-ahead before changing the layout or stance
Task: can one stance reach both the beaker (grasp band) and the hotplate (place point), left arm, level grasp rule, 10 deg joint margins, direct IK checks (not a full map)? If not, propose a hotplate 25 to 30 cm from the beaker and the stance with the most margin from a small search of positions and headings along the bench; report margins at the grasp and place points. Note: §4.1 says opposite ends of the bench but TASK_CFG has the hotplate 20 cm from the beaker (beaker 1.00, 0.66; hotplate 0.80, 0.66).
Answered first (chat): why no face in the videos: the follow camera sees the robot from behind and the side, the face is on the front of the head (points at the bench), the head is a plain grey ball from behind; a render from the front shows the face (neutral). Scratch renders deleted (private images).
Steps: (1) scratch script /tmp/claude-1000/-home-vboxuser-projects-openarm-tracer-sim/7a14db81-3b3a-4e59-8c52-5c5c81f79405/scratchpad/stance_two_points.py (no repo changes) searching stances with direct IK for six layouts (hotplate 20, 25, 30 cm to the robot's right or left of the beaker); run in tmux `stance`, started 14:57, log data/logs/stance_two_points_resume_20261018_150909.log (resumed after a margin bug fix; done). First results: every layout has stances reaching all 24 points but the margins are small and the best are at the edge of the searched headings; extended search (headings -180 to -30) running in tmux `stance3`, log data/logs/stance_two_points_ext_20261018_153037.log, results /tmp/claude-1000/-home-vboxuser-projects-openarm-tracer-sim/7a14db81-3b3a-4e59-8c52-5c5c81f79405/scratchpad/stance_out/stance_results.json [in progress]; (2) report.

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
