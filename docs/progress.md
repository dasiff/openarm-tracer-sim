# Progress log

## Latest: design plan §12 (real-robot replacements for sim ground truth) added; §11 got the localization-sensor question.

## Current: D2 sensitivity check (David, 2026-10-18), REPORT ONLY, no layout or stance changes; WAIT after it
Previous task (post-B1c tasks, one line): done except the D2 report: d2b finished (EXIT 0, log data/logs/d2_by_heading_20261018_194750.log, data/d2/current_by_heading.json): best stance per heading -90 to -130, joint margin 18 deg at -90 (xy tol 2 cm) and 30 deg (cap) from -100 on, xy tol 3 cm at -100/-110, 5 cm at -120 (no pedestal raise), 4 cm at -130; reported to David in chat.
Task: vary one thing at a time from the current settings with the existing stance search; per case report the number of stances reaching all points, best xy and heading tolerance, best heading, tolerance at -90 and -100: (1) beaker and hotplate 12 and 8 cm from the bench edge (centres, 20 cm apart; now 14 cm), (2) level 10 deg, (3) joint margin 5 deg, (4) 4 middle grasp heights, (5) final IK check with warm starts (false negatives). Also the beaker's distance from the bench edge and from the torso at the best stance, and a hand/finger check against the bench and hotplate for the top stances.
Steps: (a) log [done]; (b) script experiments/stance_sensitivity.py (+ .sh runner; cases baseline edge12 edge8 level10 margin5 mid4 warm; wider x grid 0.45 to 1.20 because the old best stances sat at the grid edge 0.60; higher caps xy 8 cm, heading 8 deg); (c) smoke test; (d) full runs in tmux d2s, one case after the other, results data/d2/sens/<case>_summary.json; (e) report in chat and WAIT.
Case 6 added (David): "open" = bench open below the top (frame rails removed, top and legs stay), base may drive under; reports how close the torso gets and the tolerance at -90.
Smoke tests passed (warm and open cases). Fresh finding: with the open staging gripper the fingers/hand touch the bench or hotplate at the lowest heights (25 to 35 %), so no stance has all 24 points hand-clear.
Current step: (d) RUN IN PROGRESS (restarted twice): run 1 (log d2_sens_20261018_203803.log) and run 2 (22:56, log d2_sens_20261018_225636.log, died at 22:58 in level10 stage 2, 20/267) were both lost to VM freezes. Journal of that boot: no OOM, 204 forward time jumps and soft lockups on idle CPUs since 16:15, i.e. the host stops scheduling the guest (not memory). baseline, warm, mid4 done (data/d2/sens/*_summary.json); level10 stage 1 done.
Run 3: started 2026-10-19 (time in the log name), tmux d2s, command: nice -n 19 taskset -c 1-3 (OMP/OPENBLAS/MKL threads 1) experiments/stance_sensitivity.sh level10 margin5 edge12 edge8 open, log data/logs/d2_sens_<timestamp>.log (see newest). A finished case is skipped on rerun, stages resume with --resume, so after a crash just rerun the same command. Check the log, do not wait in the session. Then (e) report in chat and WAIT.
Old B1c entry (one line): B1c done and approved 2026-10-18: import script, one-joint pedestal, one gripper actuator, real arm gains; all tests pass; details in design plan section 9.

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
