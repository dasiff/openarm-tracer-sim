# Arm use of the robot's base pose (Job 7 Part A, read-only), 2026-12-11

Read on main at a555859 (later than d6be8bb), with the nav-nopeeking worktree at 931e3e2 compared. Nothing was edited or run.

## Summary

Every runtime arm path takes the base pose from a WorldModel. The base is written by `SimGroundTruthSource` or `BaseTruthSource` (src/world_model.py:438-440 and 488-489). Both call `base_pose_source.estimated_base_pose()` first, so in "localizer" mode they get the localizer's estimate, or the `RememberedBelief` during the stance search. Only in "sim_truth_stand_in" mode do they fall back to `robot_base_pose` (the free joint). The arm consumers then use that pose in one of two ways:
- They build a scratch MjData from it: `SensedKinematics` or `scratch_state` (src/scratch_state.py:82-84 and 109-111).
- They read `world.base_pose()` directly.

These consumers are the scripted pick and place, recovery, MinkArm IK, the gravity feedforward, the sag layer, the elbow guard, the live load and landing cue, the mock policy, the safety filter, and the staging ARMS clearance and lean checks.

The stance selection, the full check and the trajectory dry run do read a world-model base through `sync` and `scratch_state`. They then overwrite it with the candidate stance (`StanceChecks.place`, `PathClearance.place`, `ArmCollisionChecker`), so their base is planned, not read.

I found no arm-target or arm-check path that reads the live free joint, `qpos[0:7]` of the live data, or base_link `xpos`. One function reads the live gripper link poses and so carries the true base implicitly: `view_points_world` called through `_view_points_for`. No arm code calls it. Three things are worth knowing:
1. Object poses in the world model are still exact sim truth. Arm targets are true object positions reached from an estimated base, so a localizer error shows up as a hand-to-object offset. This is by design until perception exists, but it is the real exposure.
2. Several world models are built over check scene copies (full check, stance checks ray world, stance search). In localizer mode their base slot holds the live robot's estimate or belief, not the copy's own pose. That base is overwritten or unused in every case I traced.
3. In localizer mode the lean check is always 0 deg. Already noted in nav-nopeeking (D3/N3).

## Table

| # | area | file:line | what it computes | base pose read from | flag |
|---|------|-----------|------------------|---------------------|------|
| 1 | world model fill (all runtime users) | src/world_model.py:439-440 (SimGroundTruthSource) | base entry of the world model | world model estimate (localizer mode); world model in sim-truth only otherwise | - |
| 2 | world model fill (control loop, filter fallback) | src/world_model.py:488-489 (BaseTruthSource) | base entry of the world model | world model estimate / sim-truth only | - |
| 3 | runtime world for the skills | src/mpvi_pipeline.py:80 (make_sim_world_model, built after staging registers the localizer) | world passed to nav, manipulation, oracle checker, grounder | world model estimate | - |
| 4 | skills: routine kinematics | src/mpvi_modules.py:209-214 (SensedKinematics + sense()) | scratch state used by every pad pose, IK step, dry run, landing cue | world model estimate | - |
| 5 | skills: forward direction | src/mpvi_modules.py:244-247 (forward(): world.base_pose().yaw) | pick approach heading, place approach, pick waypoints heading | world model estimate | - |
| 6 | pick plan | src/mpvi_modules.py:289-307 (plan_pick) | OVER/DOWN/IN/UP/BACK/HOME waypoints: object pose (sim-truth object) + heading from forward() + R0 from sense() | world model estimate (base); objects sim truth | note: object/base frame mix |
| 7 | place plan | src/mpvi_modules.py:309-333 (plan_place) | offsets from measured pad (sense()) to beaker, destination waypoints, home pad pose | world model estimate | note: object/base frame mix |
| 8 | home / commanded pad pose | src/mpvi_modules.py:226-240 | pad pose at home q / q_cmd in a scratch copy of sense().qpos | world model estimate | - |
| 9 | recovery | src/mpvi_modules.py:440-487 (recover()) | retract waypoints (pick_waypoints with forward(), place_approach_xy), arm.reset(sense()) | world model estimate | - |
| 10 | landing cue / live load | src/mpvi_modules.py:392, 403 (live_held_weight(sense()), pad_pose(sense())) | the place's landing detection | world model estimate | - |
| 11 | mink IK targets | src/mink_arm.py:81, 86, 142, 193 (data.qpos.copy() of the data passed in) | IK configuration incl. base; callers pass sense() (mpvi), self.scratch (mock), chk.d (dry run) | whatever data the caller passes: world model estimate at runtime; candidate stance in the dry run | - |
| 12 | mock policy | src/mock_policy.py:63-74 (other_joints_state: world.base_pose()), 312 | the mock's scratch base for MinkArm | world model estimate | - |
| 13 | control loop kinematic scratch | src/control_loop.py:425-440 (base_world = BaseTruthSource; sense_kin) | gravity FF, sag layer, elbow guard, pad point, live load | world model estimate | - |
| 14 | gravity feedforward | src/gravity_ff.py:101 (d.qpos[0:7] = data.qpos[0:7] of sense_kin()) | arm gravity torque offsets | world model estimate | - |
| 15 | sag layer | src/control_loop.py:756 (correct_command(..., sense_kin())); src/sag_layer.py:92, 157 | sag trim pad error | world model estimate | - |
| 16 | elbow guard | src/control_loop.py:525 (elbow_guard.clamp(sense_kin().qpos, ...)); src/elbow_guard.py:61 | elbow joint height clamp on arm targets | world model estimate | - |
| 17 | live held weight (loop) | src/control_loop.py:1204, 1342 (kin.data) | lift-weigh, record | world model estimate | - |
| 18 | obs["base_pose"] | src/control_loop.py:1147-1149 | the base pose every source sees (staging drive, episode runner) | world model estimate | - |
| 19 | safety filter world | src/safety_filter_plugin.py:321 (make_sim_world_model), 325 (BaseTruthSource fallback), 346-348 (RobotState base_xyz/quat = world_model.base_pose()) | filter robot shapes placed at base; shapes.py:187-188, 210-211 write state.base_* | world model estimate | - |
| 20 | safety filter objects | src/safety_filter/world.py:114-120 (WorldModelAdapter over the same world) | obstacle list | objects sim truth (no base read) | - |
| 21 | staging ARMS clearance | src/staging_source.py:510-534 (scene_now -> scratch_state(world)), 850-871 (path_clearance), 983-990 (watch) | ARMS path clearance to scene; arm/base clearance during START/DRIVE/CREEP_IN | world model estimate (ARMS phase in localizer mode: the localizer's remembered_pose, since ARMS runs before START and skips pose_known()) | note |
| 22 | staging lean check (arms out) | src/staging_source.py:585-589 (lean_deg: world.base_pose().quat) | tilt limit while driving with arms out | world model estimate (level by construction in localizer mode, so the check is inactive) | note (known D3/N3) |
| 23 | stance search belief | src/stance_select.py:441-445, 637 (register RememberedBelief; dry_world) | base slot of every world built during the search | world model estimate (belief) in localizer mode; sim-truth of fc.scene_data copy otherwise | - |
| 24 | stance search world -> full check | src/stance_select.py:454-459, 505 (fc.check(world=world, robot_q=sensed_q)) | scene for the check; base then replaced | candidate stance (planned, not a pose read) | - |
| 25 | full check sync | src/full_check.py:355-361 (scratch_state(world)), 334-353 (_scene_world over scene copy) | q_scene; base slot overwritten by place() | candidate stance (planned, not a pose read) | - |
| 26 | full check body/arm clearance | src/full_check.py:117-125 (PathClearance.place: qpos[0:7] = stance) | body and arm path distances | candidate stance (planned, not a pose read) | - |
| 27 | full check IK / torso frame | src/full_check.py:419 (ArmCollisionChecker base_pose = stance), 425-429 (to_torso) | IK targets in the torso frame, IK collision | candidate stance (planned, not a pose read) | - |
| 28 | stance checks place | src/stance_checks.py:211-230 (place: qpos[0:7] = candidate) | home clearance, view, occlusion at a candidate | candidate stance (planned, not a pose read) | - |
| 29 | stance checks ray world | src/stance_checks.py:334-337 (SimGroundTruthSource over chk.d) | target/occluder shapes; robot shapes from chk.d | base slot unused (robot from chk.d at candidate); objects sim truth of the copy | note: base slot holds live estimate in localizer mode, unused |
| 30 | arm collision checker | src/arm_collision.py:86-87 | IK collision scratch at the bench base pose | candidate stance (planned, not a pose read) | - |
| 31 | trajectory dry run | src/trajectory_dryrun.py:207-223 (chk.place(stance); MinkArm(chk.d); heading = stance[2]) | pick/place dry run of a candidate | candidate stance (planned, not a pose read); objects from world model | - |
| 32 | StanceContext (experiments only) | src/stance_select.py:93-99 | furniture map and home clearance map | sim-truth only (raises in localizer mode without a registered runtime) | - |
| 33 | robot-model helpers | src/stance_finder.py:71-80, 112-118; src/bench_stance.py:80-91; src/usable_edges.py:44 | base-frame geometry from a private MjData at origin | not a pose read (robot model only) | - |
| 34 | oracle completion checker | src/oracle.py:63-91 (pad_pose() from sense(), object from world) | pick/place completion | world model estimate (pad); objects sim truth | note: frame mix |
| 35 | legacy view points (camera, not arm) | src/task_beaker_hotplate.py:297-298 via _view_points_for 333-336 (rs.link_pose(live data)) | gripper points the camera must see | TRUE pose (implicit: live link xpos) | flagged, unused |
| 36 | drive actuator (nav-nopeeking, not arm) | nopeeking src/base_control.py:70-85 simulated_drive_velocity; control_loop.py:1328 | simulated base velocity along the true heading | TRUE pose (intended simulator side) | not arm |

## Flagged: reads the true pose

- Arm targets and arm checks: none. No arm path reads the live free joint, live `qpos[0:7]` or base_link `xpos`, apart from the `robot_base_pose` fallback inside the world model in sim-truth mode.
- `src/task_beaker_hotplate.py:297-298` (`view_points_world`, through `_view_points_for` at 333-336 and the make_task "view_points" key at 379): reads the gripper link poses from the live data, so the true base is in them. This is a camera-view helper, not an arm target. Nothing in src/ or experiments/ calls the "view_points" key (episode_runner.py:17 says the runner does not use it). The guard lists it as OPEN (legacy).
- Not arm, for completeness: `simulated_drive_velocity` (nopeeking base_control.py:70-85, intended simulator side). `base_yaw` in cat_demo.py:134, replay.py:431 and viewer_layout.py:318 (HUD/demo). `oracle.base_pose` in odometry_log, localizer_log and the nopeeking staging report (logs only).

## Watch items (not true-pose reads)

- World-model objects are still exact sim truth (SimGroundTruthSource), while the arm frame comes from the estimated base. Rows 6, 7, 9 and 34 mix the two frames. In localizer mode the pose error becomes a hand-to-object error.
- World models built over check scene copies hold the live estimate or belief in their base slot (rows 23, 25, 29). In every traced case that value is overwritten by the candidate or unused, but a future reader of `world.base_pose()` there would get the live robot's pose, not the copy's.
- In localizer mode the staging ARMS clearance runs at the remembered start, before the turn (row 21), and the lean check sees a level base (row 22).

## Not checked

- experiments/ scripts (tests and studies), except confirming StanceContext and view_points callers.
- legacy/.
- Viewer, HUD and replay internals beyond confirming they are not arm code (glfw_viewer, viewer_composite, viewer_layout, ghost_robot, replay).
- Navigation-only consumers of obs["base_pose"] (staging DRIVE/CREEP_IN steering, nav_follower, episode_runner:222).
- `weight_estimate.hand_load` / `_robot_scratch` callers outside src/ (none found in src/).
- Head/camera pose (src/head.py, eagle_view) beyond confirming it uses the passed state.
- geo_kin self-collision filter internals (base-frame self collision; no world base found).
- Runtime behaviour: nothing was run, so the localizer-mode order (which world exists before `register`) is from reading only.
