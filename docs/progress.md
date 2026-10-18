# Progress log

## Latest: design plan §12 (real-robot replacements for sim ground truth) added; §11 got the localization-sensor question.

## Current: B1c, IMPORT OF THE UPDATED ROBOT DESCRIPTION, GO-AHEAD GIVEN (David, 2026-10-18); report when done, then WAIT (no baselines, no map rebuilds)
Decisions (David): (1) pedestal: one slide joint 0 to 0.418 m, torso 0.3048 m above the pedestal base, keep our mass estimates and collision boxes, Tracer mounting stays; (2) gripper: one actuator per hand, finger 2 coupled to finger 1, 9 N force ceiling; (3) arm gains: the real values from control_gains.yaml (kp 70/70/70/60/10/10/10, kd 2.75/2.5/2/2/0.7/0.6/0.5); (4) keep our neck, cameras, battery, face, beaker contact pairs, base contact spheres. Reproducible import script (not hand edits), handle the mirrored right finger mesh. Then checks: model vs URDF test, rest contacts and lean, arm sag at the new gains, beaker closing, the grasp at 8 N under the 9 N limit, home pose, framing, geo_kin, all tests.
Sources (session scratchpad mbr/): Luke-kC/mobile_bimanual_ros2 and enactic openarm_description at 1fba2cb (also openarm_mujoco a8c9796); expanded URDF mbr/expanded_pedestal_openarm.urdf; a scratch xacro venv with an ament_index_python stub (stubs/).
Interrupted work, NOT delivered, to redo after the import on the new geometry: the stance check for the first end to end demo (can one stance reach beaker grasp band and hotplate set-down, left arm, level rule, 10 deg margins). Partial results on the OLD geometry (data/notes/stance_search_old_model/, scripts and json): every layout (hotplate 20, 25, 30 cm to the robot's right or left of the beaker; beaker 1.00, 0.66, hotplate at x 0.80 in the current layout, so §4.1 'opposite ends' no longer describes TASK_CFG) has stances that reach all 24 points (beaker grasp band 8 heights, set-down 8, 10 cm above 8), but only about 0.5 % of the coarse stances qualify, the margins are small (about 1.4 to 2 cm of stance tolerance for the full band, about 4 cm for 4 heights), and the best stances sit at the edge of the searched headings (-120 degrees, i.e. turned 30 degrees) with the pedestal at its lowest torso height 0.3048. The extended search (headings -180 to -30) was killed. Nothing is changed in the layout or stance.
Also answered earlier: no face in the videos because the follow camera sees the back of the head; a front render shows the face.
Steps: (1) note saved [done]; (2) read our combined_robot.xml structure; (3) write the import script (sync from the expanded URDF: arm link inertials, hand and fingers, pedestal, link8), generate the new robot file; (4) adapt pedestal, gripper, gains in code and config; (5) checks; (6) report.
Current step: 2.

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
