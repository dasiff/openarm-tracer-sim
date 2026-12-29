"""Guard of the no-peeking rule (DECIDED 2026-12-02, task aa62, Part 6): the runtime modules read the robot's own state only through the sensors, the
world model, the oracle or the map. A fast static test: no simulation, no MuJoCo run.

    python experiments/no_peeking_guard_test.py [--print-counts] [--print-standin]

Exit 0 when every check passes. What is scanned: every module of src/ (recursively), the scripted routine included. A module is one of:
  * a DOOR module (ALLOWED_DOORS below): its reads are the door itself and are not counted;
  * an ALLOWED CATEGORY module (ALLOWED_CATEGORIES below: simulator tools, sensor simulators, allowed-to-cheat sources): its reads are allowed by
    category, with the reason; they are counted and printed, not open;
  * any other module: every read of simulator state is a violation, listed by module and counted.
What counts as a read of simulator state (AST, so comments and strings do not count):
  * an attribute of MjData-like names (data, d, d2, sc, scene_data, source_data, ...) named qpos, qvel, qacc, xpos, xmat, xquat, xipos, geom_xpos,
    geom_xmat, site_xpos, site_xmat, contact, ncon, efc_*, qfrc_*, actuator_force, sensordata, cvel, subtree_com, ...;
  * an attribute of a model (model, m, mm, self.model, ...) named geom_* (the geometry in the model file), body_mass, body_inertia, body_ipos,
    body_subtreemass;
  * a name lookup with a literal name: .body("x"), .geom("x"), .site("x"), .joint("x"), .actuator("x"), mj_name2id(...), mj_id2name(...);
  * a name lookup whose argument is one of the lab objects' body-name constants (OBJECT_NAME_CONSTANTS: BEAKER_BODY, HOTPLATE_BODY, BENCH_BODY, also under an import alias or as
    task_config.NAME): the same read as a lookup with the literal name (added 2026-12-22; before, the scan saw only literal names);
  * a call of any public function of the oracle door (src/oracle.py: beaker_position, base_pose, check_success, ...), however it was imported (from src.oracle import X [as Y], oracle.X, or
    through a module that re-exports it) (added 2026-12-22; before, such a call from a module outside the doors was not seen);
  * a segmentation render: enable_segmentation_rendering, or a segmentation=True keyword;
  * a new MjData made from a live state: mujoco.MjData(...) with an argument, or mj_copyData(...). MjData(model) with only the model is a blank
    scratch and is counted in the same way (a scratch is only allowed in a door module, see scratch_state).
APPROVED READS (APPROVED_READS below) are named by file, function and code text, not by line number (2026-12-22): code that moves keeps its approvals, and a second copy of an approved read in
another place is not covered (an approval covers exactly `count` reads). Run with --print-open to list every read that is neither approved nor in a door or an allowed category.
EXCEPTIONS (one place): KNOWN_OPEN below lists, per module, how many reads are still open and why. The count must match exactly: a new read
fails the test, and so does a removed read (lower the number then). The aim is zero; each entry says what it is and what replaces it.
STAND-IN CALLS (stance no-peeking plan, step 1, docs/reports/20261211_1558_stance_nopeeking_plan.md on branch shabbat-reports; navigation
plan step 1 is the same mechanism): base_yaw, robot_base_pose, make_sim_world_model, SimGroundTruthSource and simulated_drive_velocity return
or use the simulator's true state. scan_standin_all() finds every call of them in src/ (an alias from `from X import NAME as ALIAS` counts as
NAME). The modules that define them (STANDIN_HOME) are skipped. KNOWN_STANDIN lists every other call site per module, with its exact count and
a label; a new call, a changed count or a removed call fails the test, the same way as KNOWN_OPEN (keyed by function and code text like the approved reads). This step only records them: no behaviour change.
KNOWN_UNSCANNED lists the reads the scan cannot see (a lookup with a variable name), each by hand, checked to be still there.
"""

import ast
import io
import pathlib
import sys
import tokenize

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "src"

# The doors: their modules are allowed to read simulator state (each says why in its docstring; the labels are the no-peeking names).
ALLOWED_DOORS = {
    "src/robot_sensors.py": "door 1 SENSORS: the robot's own joints, efforts, fingers, clock (the hardware's readings, sim truth stands in)",
    "src/world_model.py": "door 2 WORLD MODEL: base pose, objects, loose furniture (STAND-IN: exact sim truth until perception and the localizer exist)",
    "src/oracle.py": "door 3 ORACLE: the success check and the contact-based holding for logs (never a robot decision)",
    "src/scratch_state.py": "the scratch states built from sensed joints and the world model (the copy the checks run on; not a read of the live state)",
    "src/localization_map.py": "door 4 MAP: builds the pre-made lab map (fixed fixtures) from the scene file (PRIOR: pre-made lab map, allowed)",
    "src/simulator.py": "the simulator itself (loads the scene, steps the physics; not a runtime module)",
}

# Attribute names that are simulator state (MjData fields) when read from a data-like name.
DATA_ATTRS = {
    "qpos", "qvel", "qacc", "qacc_warmstart", "xpos", "xmat", "xquat", "xipos", "ximat", "geom_xpos", "geom_xmat", "site_xpos", "site_xmat",
    "ctrl", "contact", "ncon", "actuator_force", "actuator_length", "actuator_velocity", "sensordata", "cvel", "cacc", "subtree_com", "subtree_linvel",
    "ctrl_unused_marker",
    # task aa62 harness leftovers, follow-up 4: the world-pose fields the list missed (joint anchors and axes, camera and light poses, the
    # per-dof and contact-force arrays): each is a read of the live pose or of the state the poses come from
    "xanchor", "xaxis", "cam_xpos", "cam_xmat", "light_xpos", "light_xdir", "cdof", "cdof_dot", "cfrc_ext", "cfrc_int", "subtree_angmom",
}
DATA_PREFIXES = ("efc_", "qfrc_")
MODEL_ATTR_PREFIXES = ("geom_",)
MODEL_ATTRS = {"body_mass", "body_inertia", "body_ipos", "body_subtreemass",
               # follow-up 4: the model's pose fields (the scene's kinematic offsets and the start configuration): reads of the scene layout
               "body_pos", "body_quat", "site_pos", "site_quat", "jnt_pos", "jnt_axis", "cam_pos", "cam_quat", "light_pos", "light_dir", "qpos0",
               # task aa62 harness leftovers, Part 1: the joint limits (the robot's own geometry; every read of them is labelled ROBOT MODEL)
               "jnt_range"}
DATA_NAMES = {"data", "d", "d_", "d2", "sc", "sc_d", "scene_data", "source_data", "live", "state", "kd", "ds", "sd_data", "scratch", "scratch_d", "dd"}
MODEL_NAMES = {"model", "m", "mm", "mdl", "model_"}
LOOKUP_METHODS = {"body", "geom", "site", "joint", "actuator", "sensor", "camera", "light", "mesh", "tendon", "hfield"}
LOOKUP_FUNCS = {"mj_name2id", "mj_id2name"}

# Allowed categories (task aa62, Part 3; DECIDED by David, Dec 4): modules outside the doors whose reads of simulator state are allowed by
# category, not listed as open. Each says why in one line. They are counted and printed, not checked for their count.
ALLOWED_CATEGORIES = {
    'src/episode_runner.py': ('SIMULATOR TOOLS', "the test harness's episode loop: it runs and records the episode, it is not a robot decision"),
    'src/glfw_viewer.py': ('SIMULATOR TOOLS', 'the interactive viewer: draws the simulator state for people to watch'),
    'src/viewer_composite.py': ('SIMULATOR TOOLS', "the viewer's composite picture: draws the simulator state for people to watch"),
    'src/viewer_layout.py': ('SIMULATOR TOOLS', "the viewer's layout: draws the simulator state for people to watch"),
    'src/run_record.py': ('SIMULATOR TOOLS', 'the run recorder: writes what happened for the logs, not a robot decision'),
    'src/signal_trace.py': ('SIMULATOR TOOLS', "the signal trace: logs the simulator's signals for analysis, not a robot decision"),
    'src/cameras.py': ('SENSOR SIMULATORS', 'the camera simulator: renders what the cameras see (the sensor stand-in)'),
    'src/lidar.py': ('SENSOR SIMULATORS', 'the lidar simulator: produces the lidar returns (the sensor stand-in)'),
    'src/odometry.py': ('SENSOR SIMULATORS', 'the wheel odometry simulator: reports the base motion with the injected error (the wheel sensor stand-in; navigation stage 3)'),
    'src/perception/camera_frames.py': ('PERCEPTION STAND-IN', 'the fake detector\'s camera: the segmentation render is the only object-state read in the perception chain (design plan section 18.2, M473; experiments/perception_no_peek_test.py)'),
    'src/depth_camera.py': ('SENSOR SIMULATORS', 'the eagle camera\'s depth render for the neck position check (NAV-75, moved from experiments/depth_camera_standin.py): a simulated sensor, rendered at the commanded neck angles on a scratch copy; the segmentation render gives the robot\'s own-body mask (the stand-in label is in the module docstring)'),
    'src/cat_demo.py': ('ALLOWED TO CHEAT', 'the cat demo: a scripted scene that is allowed to read the simulator'),
    'src/face.py': ('ALLOWED TO CHEAT', 'the face demo: a scripted scene that is allowed to read the simulator'),
    'src/keyboard_source.py': ('ALLOWED TO CHEAT', 'the keyboard command source: a test input that is allowed to read the simulator'),
    'src/mock_policy.py': ('ALLOWED TO CHEAT', 'the mock policy: a stand-in policy for tests that is allowed to read the simulator'),
    'src/command_channel.py': ('COMMANDS', 'the one command channel: arm and gripper targets, the feedforward offset and the base velocity are written here only (task aa62 Part 3)'),
    'src/episode_start.py': ('SIMULATOR TOOLS', "the episode start, spawn and scene setup: writes the simulator's initial state, not a robot decision (task aa62 Part 3)"),
    'src/safety_filter/config.py': ('ALLOWED TO CHEAT', "the filter's config: its scene and geometry lookups are allowed (the config is not a runtime decision)"),
}

# ROBOT CODE that may read only the sensors and the map (navigation stage 4, task of 2026-12-08): the particle filter. It must have ZERO reads of simulator
# state; any read in it is a failure (it is not a door and not an allowed category, so an unlisted read already fails). It is listed here so the rule is
# explicit and the module must exist. Its inputs: the lidar scan's measured ranges and beam states, the odometry's reported motion, the localization map.
ROBOT_CODE_NO_SIMULATOR_READS = {
    'src/localizer.py': 'the particle filter (navigation stage 4): reads the scan ranges and states, the reported odometry and the map only; never the simulator or the sensors\' truth fields',
}

# KNOWN OPEN reads: module -> (count, reason). A module not listed must have zero reads outside its approved reads (APPROVED_READS below). The count must match exactly.
# These reads are not approved: they are known and open, counted per module, and each is meant to be removed (a second copy of one changes the count and fails the test).
KNOWN_OPEN = {
    'src/arm_collision.py': (3, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/bench_stance.py': (1, 'U1 TESTS ONLY (stance plan): the segmentation render at line 197 (robot_silhouettes, via camera_poses) is reached only through StanceContext (src/stance_select.py:90), which only experiments build (make_context); the robot path does not use it. Relabelled, not rerouted.'),
    'src/full_check.py': (10, 'stance/nav: cheating, unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/furniture_map.py': (8, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/home_clearance_map.py': (5, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/nav_footprint.py': (6, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/staging_source.py': (12, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/stance_checks.py': (15, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/stance_twins.py': (17, 'experimental stance score, not wired into the robot; reroute before wiring'),
    'src/task_beaker_hotplate.py': (10, 'stance/nav (legacy plate_top_z, view_points: DEPRECATED, callers in stance/nav): cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
    'src/task_points.py': (4, 'U2 TESTS ONLY (stance plan): task_points() has no src caller; it is reached only by experiments (full_check_test.py:87 through the full_check re-export, reach_inverse_scene, f4_full_check, c1_validate_stance). Relabelled, not moved to experiments/.'),
}


# APPROVED reads. Each approval names the read by its FILE, its FUNCTION (the qualified name of the def that holds it) and its CODE TEXT (the stripped source line without its comment,
# and the read's own text), never by a line number, so code that moves keeps its approvals and a SECOND COPY of an approved read in another function (or a further copy in the same one)
# is not covered: an approval covers exactly `count` reads. Row: (function, code line, read text, label, reason, count).
# Labels: SENSORS, ROBOT MODEL, SCRATCH, ORACLE, SIMULATOR TOOLS (not cheating); WORLD MODEL (the base pose through the world model, decision 1); NAME ONLY (object name as identity only,
# decision 2); ALLOWED TO CHEAT (VLA stand-in, decision 6); WORLD MODEL STAND-IN FILL (setup fills the world model with the simulator's truth until perception exists; David Dec 8).
# ROBOT MODEL rows are the geometry and name-lookup reads of the robot's OWN parts (its base, arms, hands, fingers, pedestal, battery, wheels and actuators; task aa62 Part 3, David's rule
# 2026-12-06), one-line reason each. Every approval must match a read in the code (an approval listing more reads than the code has fails the test as stale).
# Converted on 2026-12-22 from the line-keyed tables (LABELS and ROBOT_MODEL) as they stood on the last tree where the guard passed (the parent of 9455aaec); 12 rows whose literal body name
# became a config constant (M869) are carried over, marked in their reason; the rows David approved on 2026-12-15 (M861, M863) and the two logging reads are marked "Added 2026-12-22".
APPROVED_READS = {
    'src/arm_collision.py': [
        ('ArmCollisionChecker.__init__', 'body_name = lambda g: m.body(int(m.geom_bodyid[g])).name', 'm.geom_bodyid', 'ROBOT MODEL', 'Body names are used only to classify the arm’s own links and the other robot parts, never bench or objects.', 1),
        ('ArmCollisionChecker.__init__', 'col = np.array([bool(m.geom_contype[g] or m.geom_conaffinity[g]) for g in range(m.ngeom)])', 'm.geom_conaffinity', 'ROBOT MODEL', 'Collision flags of all geoms are read, but only geoms named as robot parts are kept in moving or static (objects are excluded).', 1),
        ('ArmCollisionChecker.__init__', 'col = np.array([bool(m.geom_contype[g] or m.geom_conaffinity[g]) for g in range(m.ngeom)])', 'm.geom_contype', 'ROBOT MODEL', 'Collision flags of all geoms are read, but only geoms named as robot parts are kept in moving or static (objects are excluded).', 1),
        ('ArmCollisionChecker.__init__', 'd.qpos[0:7] = [bx, by, 0.1527, math.cos(byaw / 2), 0.0, 0.0, math.sin(byaw / 2)]', 'd.qpos', 'SCRATCH', 'Base pose is the candidate stance the caller passes (or the origin), not the true base pose.', 1),
        ('ArmCollisionChecker.__init__', 'd.qpos[a] = v', 'd.qpos', 'SENSORS', 'The other arm is held at the configured home pose, a commanded value.', 1),
        ('ArmCollisionChecker.__init__', 'd.qpos[m.jnt_qposadr[j]] = m.jnt_range[j, 1] if finger_open is None else finger_open', 'd.qpos', 'ROBOT MODEL', 'Finger opening is the robot’s own finger joint limit from the model file, or the configured finger_open.', 1),
        ('ArmCollisionChecker.__init__', 'd.qpos[m.jnt_qposadr[j]] = m.jnt_range[j, 1] if finger_open is None else finger_open', 'm.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('ArmCollisionChecker.__init__', 'd.qpos[m.joint(jn).qposadr[0]] = pq', 'd.qpos', 'SENSORS', 'Pedestal joints are set to the stance’s commanded pedestal value.', 1),
        ('ArmCollisionChecker.__init__', 'm.geom_conaffinity[g] = 0', 'm.geom_conaffinity', 'SCRATCH', 'Zeroes the copy’s contact affinity for every geom that is not a robot part or a chosen bench geom, so objects are left out of the filter.', 1),
        ('ArmCollisionChecker.__init__', 'm.geom_contype[g] = 0', 'm.geom_contype', 'SCRATCH', 'Zeroes the copy’s contact type for every geom that is not a robot part or a chosen bench geom, so objects are left out of the filter.', 1),
        ('ArmCollisionChecker.__init__', 'm.geom_margin[self.active] = max(self.margin, 0.0)', 'm.geom_margin', 'SCRATCH', 'Writes the filter copy’s contact margin from the caller’s configured margin; no world state is read.', 1),
        ('ArmCollisionChecker.__init__', 'self.data = d = mujoco.MjData(m)', 'MjData(...)', 'SCRATCH', 'Fresh MjData built from a copy of the check’s own model, not from live data, with only the robot’s parts placed at the candidate pose.', 1),
        ('ArmCollisionChecker.check', 'd.qpos[self.qadr] = q', 'd.qpos', 'SENSORS', 'Sets the robot’s own candidate joint vector (IK output) into the filter copy.', 1),
    ],
    'src/arm_kinematics.py': [
        ('arm_chain', 'assert model.jnt_type[jid] == mujoco.mjtJoint.mjJNT_HINGE and np.allclose(model.jnt_pos[jid], 0)', 'model.jnt_pos', 'ROBOT MODEL', 'hinge joint offsets of the robot’s own openarm_<side> bodies (an assert on the model file); a fixed robot description with no world data.', 1),
        ('arm_chain', 'axis = model.jnt_axis[jid].copy()', 'model.jnt_axis', 'ROBOT MODEL', 'hinge axes of the robot’s own openarm_<side> joints from the model file; a fixed robot description with no world data.', 1),
        ('arm_chain', 'out.append((model.body_pos[b.id].copy(), _quat2mat(model.body_quat[b.id]), axis))', 'model.body_pos', 'ROBOT MODEL', 'body offsets of the robot’s own arm links from the model file; a fixed robot description with no world data.', 1),
        ('arm_chain', 'out.append((model.body_pos[b.id].copy(), _quat2mat(model.body_quat[b.id]), axis))', 'model.body_quat', 'ROBOT MODEL', 'body orientations of the robot’s own arm links from the model file; a fixed robot description with no world data.', 1),
    ],
    'src/bench_stance.py': [
        ('camera_poses', 'Rb, pb = d.xmat[root].reshape(3, 3), d.xpos[root]', 'd.xmat', 'SENSORS', 'Base link orientation from the fresh copy’s kinematics, used only relative to the camera (the robot’s own sensor mount).', 1),
        ('camera_poses', 'Rb, pb = d.xmat[root].reshape(3, 3), d.xpos[root]', 'd.xpos', 'SENSORS', 'Base link pose from the fresh copy’s kinematics, used only relative to the camera (the robot’s own sensor mount).', 1),
        ('camera_poses', 'd = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'Fresh MjData copy of the model file, used only for the robot’s own camera kinematics.', 1),
        ('camera_poses', 'd.qpos[model.joint(jn).qposadr[0]] = float(q)', 'd.qpos', 'SENSORS', 'Sets the pedestal joint to the commanded stage value.', 1),
        ('camera_poses', 'root, c = model.body("base_link").id, model.camera(camera).id', "model.body('base_link')", 'ROBOT MODEL', 'Name lookups of the robot’s own base link and its eagle camera.', 1),
        ('robot_silhouettes', '"res": [int(v) for v in model.cam_resolution[c]], "pos": np.round(model.cam_pos[c], 5).tolist(), "quat": np.round(model.cam_quat[c], 5).tolist(),', 'model.cam_pos', 'ROBOT MODEL', 'The eagle camera mount from the robot’s model, used only to name the cache file.', 1),
        ('robot_silhouettes', '"res": [int(v) for v in model.cam_resolution[c]], "pos": np.round(model.cam_pos[c], 5).tolist(), "quat": np.round(model.cam_quat[c], 5).tolist(),', 'model.cam_quat', 'ROBOT MODEL', 'The eagle camera mount from the robot’s model, used only to name the cache file.', 1),
        ('robot_silhouettes', 'keep = np.array([under_root(int(model.geom_bodyid[g])) for g in range(model.ngeom)])', 'model.geom_bodyid', 'ROBOT MODEL', "the geoms of the robot's own subtree (under base_link)", 1),
        ('robot_silhouettes', 'm2.geom_rgba = model.geom_rgba.copy()', 'model.geom_rgba', 'SCRATCH', 'Render-only copy of colours used to hide non-robot geoms; the scene-render question is on the 195 row.', 1),
        ('robot_silhouettes', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
    ],
    'src/control_loop.py': [
        ('run_loop', 'base_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")', 'mj_name2id(...)', 'ROBOT MODEL', "base_link, the robot's root body (base body id for the base velocity)", 1),
        ('run_loop', 'jr = lambda a: model.jnt_range[model.actuator_trnid[a, 0]]', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('run_loop.aid', 'a = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)', 'mj_name2id(...)', 'ROBOT MODEL', 'Looks up the robot’s own actuators (wheel motors, arms, grippers, pedestal) by name.', 1),
        ('run_loop.pad_point', 'return lambda _kd: kin.data.xpos[tcp] + kin.data.xmat[tcp].reshape(3, 3) @ pad', 'data.xmat', 'SCRATCH', 'pad_point reads the kinematic scratch built from sensed joints and the world-model base, not the live MjData.', 1),
        ('run_loop.pad_point', 'return lambda _kd: kin.data.xpos[tcp] + kin.data.xmat[tcp].reshape(3, 3) @ pad', 'data.xpos', 'SCRATCH', 'pad_point reads the kinematic scratch built from sensed joints and the world-model base, not the live MjData.', 1),
        ('run_loop.sense_kin', 'kin.data.qvel[kin_dadr] = rs.joint_velocities(data, kin_dadr); kin.data.time = rs.clock(data)', 'data.qvel', 'SENSORS', 'The velocities are read through rs.joint_velocities (the encoders); the flagged name is the kinematic scratch being written.', 1),
    ],
    'src/depth_check.py': [
        ('camera_pose', 'adr = model.joint("base_float").qposadr[0]', "model.joint('base_float')", 'ROBOT MODEL', "name lookup of the base's free joint on the private copy", 1),
        ('camera_pose', 'c = model.camera("eagle_cam").id', "model.camera('eagle_cam')", 'ROBOT MODEL', "name lookup of the robot's eagle camera", 1),
        ('camera_pose', 'd = mujoco.MjData(model)', 'MjData(...)', 'ROBOT MODEL', "a private MjData copy of the robot model (never the running simulation), for the camera's kinematics at the believed base pose", 1),
        ('camera_pose', 'd.qpos[adr + 3:adr + 7] = [math.cos(h / 2.0), 0.0, 0.0, math.sin(h / 2.0)]', 'd.qpos', 'ROBOT MODEL', "sets the base's heading (quaternion) on the private copy to the believed heading", 1),
        ('camera_pose', 'd.qpos[adr:adr + 3] = [x, y, float(base_z)]', 'd.qpos', 'ROBOT MODEL', "sets the base's position on the private copy to the believed pose (the robot's belief, not the truth)", 1),
        ('camera_pose', 'd.qpos[int(model.jnt_qposadr[pan])] = float(readings[0])', 'd.qpos', 'ROBOT MODEL', 'sets the head pan to the commanded or encoder reading on the private copy', 1),
        ('camera_pose', 'd.qpos[int(model.jnt_qposadr[tilt])] = float(readings[1])', 'd.qpos', 'ROBOT MODEL', 'sets the head tilt to the commanded or encoder reading on the private copy', 1),
        ('camera_pose', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])', 'd.qpos', 'ROBOT MODEL', 'sets the pedestal to its task pose on the private copy (TASK_CFG pedestal_q)', 1),
        ('camera_pose', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])', "model.joint('pedestal_joint')", 'ROBOT MODEL', 'name lookup of the pedestal joint', 1),
        ('camera_pose', 'return d.cam_xpos[c].copy(), d.cam_xmat[c].reshape(3, 3).copy()', 'd.cam_xmat', 'ROBOT MODEL', "the eagle camera's axes from the private copy's kinematics: the robot's own sensor mount", 1),
        ('camera_pose', 'return d.cam_xpos[c].copy(), d.cam_xmat[c].reshape(3, 3).copy()', 'd.cam_xpos', 'ROBOT MODEL', "the eagle camera's position from the private copy's kinematics: the robot's own sensor mount", 1),
        ('upper_body_points', 'd = mujoco.MjData(model)', 'MjData(...)', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: a private MjData scratch copy of the robot model made in this function (never the running simulation), for the home pose [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'd.qpos[adr:adr + 7] = [0.0, 0.0, float(base_z), 1.0, 0.0, 0.0, 0.0]', 'd.qpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: sets the private scratch copy to the home pose (base at the origin at its rest height, pedestal at its task pose, both arms at their home joints) [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])', 'd.qpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: sets the private scratch copy to the home pose (base at the origin at its rest height, pedestal at its task pose, both arms at their home joints) [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'adr = model.joint("base_float").qposadr[0]', "model.joint('base_float')", 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: name lookup of the base's free joint on the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])', "model.joint('pedestal_joint')", 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: name lookup of the pedestal joint on the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'd.qpos[ids["qadr"][i]] = q', 'd.qpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: sets the private scratch copy to the home pose (base at the origin at its rest height, pedestal at its task pose, both arms at their home joints) [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'b = int(model.geom_bodyid[g])', 'model.geom_bodyid', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: own model geometry: which body holds each geom (selects the arm geoms) [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'gt = int(model.geom_type[g])', 'model.geom_type', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: own model geometry: the geom's type (mesh, box, other) [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'rot = d.geom_xmat[g].reshape(3, 3)', 'd.geom_xmat', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: the robot's own geom orientations at the home pose, from the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'mid = int(model.geom_dataid[g])', 'model.geom_dataid', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: own model geometry: the mesh id of an arm geom [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'out.append(d.geom_xpos[g] + model.mesh_vert[va:va + vn] @ rot.T)', 'd.geom_xpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: the robot's own geom positions at the home pose, from the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'half = np.asarray(model.geom_size[g], float)', 'model.geom_size', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: own model geometry: a box geom's half sizes [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'out.append(d.geom_xpos[g] + local @ rot.T)', 'd.geom_xpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: the robot's own geom positions at the home pose, from the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
        ('upper_body_points', 'out.append(d.geom_xpos[g][None, :])', 'd.geom_xpos', 'ROBOT MODEL', "own model geometry / private scratch copy at the home pose: the robot's own geom positions at the home pose, from the private scratch copy [Added 2026-12-24 (David's rule for the merge of p3g4-lost-sweep, row M1048): checked: the function reads only the model and the MjData it creates itself]", 1),
    ],
    'src/elbow_clearance_log.py': [
        ('make_elbow_clearance_monitor', 'bench = [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.body(BENCH_BODY).id and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.body(BENCH_BODY)', 'ORACLE', 'Looks up the bench body for the logged gap and contact record only. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_elbow_clearance_monitor', 'bench = [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.body(BENCH_BODY).id and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_bodyid', 'ORACLE', 'Selects bench geoms from the model file for a logged gap and contact record that no robot decision reads. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_elbow_clearance_monitor', 'bench = [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.body(BENCH_BODY).id and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_conaffinity', 'ORACLE', 'Collision flags select the logged bench geoms only; the record is written to JSON. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_elbow_clearance_monitor', 'bench = [g for g in range(model.ngeom) if model.geom_bodyid[g] == model.body(BENCH_BODY).id and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_contype', 'ORACLE', 'Collision flags select the logged bench geoms only; the record is written to JSON. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_elbow_clearance_monitor', 'geoms[name] = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_bodyid', 'ROBOT MODEL', "the arm links' geoms (openarm_<side>_<link>), the robot's own parts", 1),
        ('make_elbow_clearance_monitor', 'geoms[name] = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_conaffinity', 'ROBOT MODEL', "the arm links' geoms (openarm_<side>_<link>), the robot's own parts", 1),
        ('make_elbow_clearance_monitor', 'geoms[name] = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_contype', 'ROBOT MODEL', "the arm links' geoms (openarm_<side>_<link>), the robot's own parts", 1),
        ('make_elbow_clearance_monitor.step', 'z = float(oracle.joint_anchor(data, A["joint4"])[2])', 'oracle door: joint_anchor(...)', 'ORACLE', "Log only: the true height of each elbow joint goes into the lowest-elbow record written to the clearance JSON; no robot decision reads it. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_elbow_clearance_monitor.step', 'for i in range(oracle.contact_count(data)):', 'oracle door: contact_count(...)', 'ORACLE', "Log only: the number of live contacts is a loop bound for the logged contact record. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_elbow_clearance_monitor.step', 'c = oracle.contact_at(data, i)', 'oracle door: contact_at(...)', 'ORACLE', "Log only: each live contact is compared with the arm-part and bench geom sets to set 'touched' in the logged JSON. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_elbow_clearance_monitor.step', 'oracle.contact_force(model, data, i, f6)', 'oracle door: contact_force(...)', 'ORACLE', "Log only: the contact force goes into the largest-bench-force-per-part entry of the logged JSON. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_elbow_clearance_monitor.step', 'dist = oracle.geom_gap(model, data, g, b, GAP_LIMIT_M, gap_fromto)', 'oracle door: geom_gap(...)', 'ORACLE', "Log only: the true gap from an arm part to the bench goes into the smallest-gap-per-part entry of the logged JSON. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/elbow_guard.py': [
        ('ElbowGuard.__init__', 'self.scratch = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'The guard’s own scratch, fed the sense_kin() qpos by control_loop.py:518, not the live state.', 1),
        ('ElbowGuard.elbow_z', 'd.qpos[:] = qpos', 'd.qpos', 'SCRATCH', 'Copies the qpos that control_loop.py:518 passes in from the sense_kin() scratch.', 1),
        ('ElbowGuard.elbow_z', 'd.qpos[self.arm_qadr[side]] = arm_q', 'd.qpos', 'SCRATCH', 'Writes the candidate arm joints into the sense_kin() scratch copy.', 1),
        ('ElbowGuard.elbow_z', 'd.qpos[self.ped_qadr] = ped', 'd.qpos', 'SCRATCH', 'Writes the pedestal command into the sense_kin() scratch copy.', 1),
        ('ElbowGuard.elbow_z', 'return float(d.xanchor[self.joint4[side]][2])', 'd.xanchor', 'SCRATCH', 'The elbow joint centre is kinematics of the scratch (sensed joints and world-model base), not the live state.', 1),
    ],
    'src/episode_start.py': [
        ('scene_heights_from_model', 'return {"bench_top": bench_top_z(model), "plate_top": plate_top_z(model, data), "beaker_z": float(data.site("beaker_base").xpos[2]),', "data.site('beaker_base')", 'WORLD MODEL STAND-IN FILL', 'Setup fills the world model with the simulator truth (the beaker base height, the task heights) until perception exists. Not a robot decision reading the simulator.', 1),
    ],
    'src/full_check.py': [
        ('FullCheck.__init__', 'self._beaker_free = m.joint("task_beaker_free").qposadr[0]', "m.joint('task_beaker_free')", 'SCRATCH', 'Index of the beaker’s free joint into the scratch state built from the world model (sync), not into the live simulation.', 1),
        ('FullCheck._place_hotplate', 'offset = np.asarray(m.site_pos[m.site("hotplate_top").id], float)', "m.site('hotplate_top')", 'NAME ONLY', 'site name used only to look up that constant (no state read)', 1),
        ('FullCheck._place_hotplate', 'offset = np.asarray(m.site_pos[m.site("hotplate_top").id], float)', 'm.site_pos', 'SCRATCH', "The hotplate's top-face site offset in the model file (a fixture constant): the body position is the world entry minus this offset.", 1),
        ('FullCheck._restore', 'mujoco.mj_copyData(self.scene_data, self.model, snap["data"])', 'mj_copyData(...)', 'ORACLE', 'Restores the check’s own scene copy after logged diagnostic group re-runs; the answer is already cached and returned before this runs.', 1),
        ('FullCheck._snapshot', 'd = mujoco.MjData(self.model)', 'MjData(...)', 'ORACLE', 'Snapshot of the check’s own scene data (not the live simulation) written only to the failure log and used to restore state after logged diagnostic re-', 1),
        ('FullCheck._snapshot', 'mujoco.mj_copyData(d, self.model, self.scene_data)', 'mj_copyData(...)', 'ORACLE', 'Snapshot of the check’s own scene data (not the live simulation) written only to the failure log and used to restore state after logged diagnostic re-', 1),
        ('FullCheck.set_objects', 'm.geom_pos[g] = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2]', 'm.geom_pos', 'SCRATCH', 'Places an unknown-object slot from the world model’s outline centre; the value comes from the world model, not the live simulation.', 1),
        ('FullCheck.set_objects', 'm.geom_pos[g], m.geom_size[g], m.geom_rgba[g, 3] = SLOT_PARK, [0.01, 0.01, 0.01], 0.0', 'm.geom_pos', 'SCRATCH', 'Parks unused slot geoms at a constant position, invisible; no world state is read.', 1),
        ('FullCheck.set_objects', 'm.geom_pos[g], m.geom_size[g], m.geom_rgba[g, 3] = SLOT_PARK, [0.01, 0.01, 0.01], 0.0', 'm.geom_rgba', 'SCRATCH', 'Parks unused slot geoms with alpha 0; no world state is read.', 1),
        ('FullCheck.set_objects', 'm.geom_pos[g], m.geom_size[g], m.geom_rgba[g, 3] = SLOT_PARK, [0.01, 0.01, 0.01], 0.0', 'm.geom_size', 'SCRATCH', 'Parks unused slot geoms with a constant size; no world state is read.', 1),
        ('FullCheck.set_objects', 'm.geom_rbound[g] = float(np.linalg.norm(m.geom_size[g]))', 'm.geom_rbound', 'SCRATCH', 'Writes the bounding radius of a slot geom sized from the world model’s unknown-object outline into the check’s own model.', 1),
        ('FullCheck.set_objects', 'm.geom_rbound[g] = float(np.linalg.norm(m.geom_size[g]))', 'm.geom_size', 'SCRATCH', 'Reads the size of a slot geom that was itself sized from the world model’s outline.', 1),
        ('FullCheck.set_objects', 'm.geom_rgba[g, 3] = 1.0', 'm.geom_rgba', 'SCRATCH', 'Sets the alpha of a used slot to 1; a render setting with no pose or shape truth read.', 1),
        ('FullCheck.set_objects', 'm.geom_size[g] = [max((hi[0] - lo[0]) / 2, 1e-3), max((hi[1] - lo[1]) / 2, 1e-3), max((z1 - z0) / 2, 1e-3)]', 'm.geom_size', 'SCRATCH', 'Sizes an unknown-object slot from the world model’s outline and height range.', 1),
        ('PathClearance.__init__', 'beaker = m.body(BEAKER_BODY).id', 'm.body(BEAKER_BODY)', 'NAME ONLY', 'object name used only as identity (decision 2, Dec 8): no position, shape or state [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('PathClearance.__init__', 'bname = lambda g: m.body(int(m.geom_bodyid[g])).name', 'm.geom_bodyid', 'ROBOT MODEL', 'Reads the body names of geoms to pick the robot’s own hand and openarm_left links; robot names only.', 1),
        ('PathClearance.__init__', 'root = m.body("base_link").id', "m.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('PathClearance.__init__', 'self.d.qpos[a] = v', 'd.qpos', 'SCRATCH', 'Writes the robot’s own commanded home joints into the scratch copy; no true state is read.', 1),
        ('PathClearance.__init__', 'self.d.qpos[m.jnt_qposadr[j]] = STAGING_CFG["finger_open"]', 'd.qpos', 'SCRATCH', 'Writes the robot’s own commanded finger opening (STAGING_CFG) into the scratch copy; no true state is read.', 1),
        ('PathClearance.__init__', 'self.robot = [g for g in range(m.ngeom) if col[g] and under(int(m.geom_bodyid[g]), root)]', 'm.geom_bodyid', 'ROBOT MODEL', "the geoms under base_link, the robot's own parts", 1),
        ('PathClearance.arm_distances', 'd.qpos[self.qadr] = q', 'd.qpos', 'SCRATCH', 'Writes candidate joint vectors (the robot’s own IK solutions) into the scratch copy; no true state is read.', 1),
        ('PathClearance.body_distance', 'd.qpos[self.qadr] = self.home_left', 'd.qpos', 'SCRATCH', 'Writes the robot’s own commanded home pose (TASK_CFG home_q_left) into the scratch copy; no true state is read.', 1),
        ('PathClearance.place', 'd.qacc[:] = 0.0', 'd.qacc', 'SCRATCH', 'Writes zeros into the scratch copy’s accelerations; no world state is read.', 1),
        ('PathClearance.place', 'd.qacc_warmstart[:] = 0.0', 'd.qacc_warmstart', 'SCRATCH', 'Writes zeros into the scratch copy’s warm-start accelerations; no world state is read.', 1),
        ('PathClearance.place', 'd.qpos[0:7] = [x, y, self.base_z, math.cos(th / 2), 0.0, 0.0, math.sin(th / 2)]', 'd.qpos', 'SCRATCH', 'Writes the candidate stance (the robot’s own planned base pose) into the check’s scratch copy before its clearance tests; reads no true pose.', 1),
        ('PathClearance.place', 'd.qpos[a] = q', 'd.qpos', 'SCRATCH', 'Writes the candidate pedestal command (the robot’s own planned value) into the scratch copy; no true state is read.', 1),
        ('PathClearance.place', 'd.qvel[:] = 0.0', 'd.qvel', 'SCRATCH', 'Writes zeros into the scratch copy so each check starts from rest; no world state is read.', 1),
        ('PathClearance.sync', 'self.d.qpos[self.world_qadr] = np.asarray(q, float)[self.world_qadr]', 'd.qpos', 'SCRATCH', "Writes the world's object poses (free joints of the bodies that are not the robot's) from the check's scratch state (sync) into the clearance scratch; the scratch comes from the world model, not the live simulation.", 1),
    ],
    'src/furniture_map.py': [
        ('footprint_polygon', 'if int(model.geom_bodyid[g]) in bodies and (model.geom_contype[g] or model.geom_conaffinity[g]):', 'model.geom_bodyid', 'ROBOT MODEL', 'Body ids are compared only against the robot’s own base_link and battery bodies.', 1),
        ('footprint_polygon', 'if int(model.geom_bodyid[g]) in bodies and (model.geom_contype[g] or model.geom_conaffinity[g]):', 'model.geom_conaffinity', 'ROBOT MODEL', 'Collision flags of only the robot’s own base_link and battery geoms (the bodies passed by robot_geometry) are read.', 1),
        ('footprint_polygon', 'if int(model.geom_bodyid[g]) in bodies and (model.geom_contype[g] or model.geom_conaffinity[g]):', 'model.geom_contype', 'ROBOT MODEL', 'Collision flags of only the robot’s own base_link and battery geoms (the bodies passed by robot_geometry) are read.', 1),
        ('footprint_polygon', 'local = (P - data.xpos[root]) @ data.xmat[root].reshape(3, 3)', 'data.xmat', 'ROBOT MODEL', 'Base rotation of the robot’s own base_link in a private zero-pedestal kinematics copy made in robot_geometry, with no world state involved.', 1),
        ('footprint_polygon', 'local = (P - data.xpos[root]) @ data.xmat[root].reshape(3, 3)', 'data.xpos', 'ROBOT MODEL', 'Base frame of the robot’s own base_link in a private zero-pedestal kinematics copy made in robot_geometry, with no world state involved.', 1),
    ],
    'src/ghost_robot.py': [
        ('GhostRobot.__init__', 'self.base_z = float(data.qpos[2])', 'data.qpos', 'SIMULATOR TOOLS', 'The live base height only places the drawn ghost; nothing in the robot decides from it.', 1),
        ('GhostRobot.__init__', 'self.d = mujoco.MjData(model)', 'MjData(...)', 'SIMULATOR TOOLS', 'The ghost is a second MjData used only to draw a see-through copy of the robot in the viewer.', 1),
        ('GhostRobot.__init__', 'self.d.qpos[:] = data.qpos', 'd.qpos', 'SIMULATOR TOOLS', 'The ghost’s own qpos is copied from the live state for drawing only.', 1),
        ('GhostRobot.__init__', 'self.d.qpos[:] = data.qpos', 'data.qpos', 'SIMULATOR TOOLS', 'The live qpos is copied into the ghost copy, which is only drawn in the viewer.', 1),
        ('GhostRobot.__init__', 'self.geom_is_robot = np.array([int(model.geom_bodyid[g]) in self.bodies for g in range(model.ngeom)])', 'model.geom_bodyid', 'ROBOT MODEL', "the bodies below base_link, the robot's own parts", 1),
        ('GhostRobot.__init__', 'self.home = {s: np.array([self.d.qpos[a] for a in self.qadr[s]]) for s in ("left", "right")}', 'd.qpos', 'SIMULATOR TOOLS', 'Reads the ghost’s home arm joints for drawing only.', 1),
        ('GhostRobot.set_pose', 'd.qpos[0:7] = [x, y, self.base_z, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]', 'd.qpos', 'SIMULATOR TOOLS', 'Writes the requested stance into the ghost copy for drawing only.', 1),
        ('GhostRobot.set_pose', 'd.qpos[a] = pedestal', 'd.qpos', 'SIMULATOR TOOLS', 'Writes the pedestal value into the ghost copy for drawing only.', 1),
        ('GhostRobot.set_pose', 'd.qpos[a] = v', 'd.qpos', 'SIMULATOR TOOLS', 'Writes the arm joint values into the ghost copy for drawing only.', 1),
        ('_robot_bodies', 'root = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, root_name)', 'mj_name2id(...)', 'ROBOT MODEL', "base_link, the robot's root body (default root_name)", 1),
    ],
    'src/grasp_rules.py': [
        ('joint_bounds', 'rng = model.jnt_range[arm_ids(model, side)["jnt"]]', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
    ],
    'src/gravity_ff.py': [
        ('ArmGravityFeedforward.__init__', 'b = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_{s}_{name}")', 'mj_name2id(...)', 'ROBOT MODEL', "the arm's own body names (openarm_<side>_<link>)", 1),
        ('ArmGravityFeedforward.__init__', 'if model.body_mass[b] > 0:', 'model.body_mass', 'ROBOT MODEL', "the mass of the robot's arm bodies (the gravity feedforward's own list)", 1),
        ('ArmGravityFeedforward.__init__', 'self.bodies.append((int(b), float(model.body_mass[b])))', 'model.body_mass', 'ROBOT MODEL', "the mass of the robot's arm bodies (the gravity feedforward's own list)", 1),
        ('ArmGravityFeedforward.__init__', 'self.hi = np.array([model.jnt_range[model.actuator_trnid[a, 0]][1] for a in ids])', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('ArmGravityFeedforward.__init__', 'self.lo = np.array([model.jnt_range[model.actuator_trnid[a, 0]][0] for a in ids])', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('ArmGravityFeedforward.__init__', 'self.scratch = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'the private scratch MjData of the gravity feedforward', 1),
        ('ArmGravityFeedforward.__init__', 'self.scratch.qpos[:] = model.qpos0', 'model.qpos0', 'ROBOT MODEL', 'the model’s own default pose, the robot’s fixed description', 1),
        ('ArmGravityFeedforward.__init__', 'self.scratch.qpos[:] = model.qpos0', 'scratch.qpos', 'SCRATCH', 'writes the scratch copy only', 1),
        ('ArmGravityFeedforward._sensed_pose', 'd.qpos[0:7] = np.asarray(data.qpos[0:7], float)', 'd.qpos', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmGravityFeedforward._sensed_pose', 'd.qpos[0:7] = np.asarray(data.qpos[0:7], float)', 'data.qpos', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmGravityFeedforward._sensed_pose', 'd.qpos[self.robot_qadr] = joint_angles(data, self.robot_qadr)', 'd.qpos', 'SENSORS', 'the robot’s own joint angles through robot_sensors.joint_angles', 1),
        ('ArmGravityFeedforward.from_model', 'arm_act = {s: [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_joint{i}_ctrl") for i in range(1, 8)] for s in sides}', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's arm actuators (<side>_joint<i>_ctrl)", 1),
        ('ArmGravityFeedforward.from_model', 'fing_act = {s: [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_gripper_ctrl")] for s in sides}', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's gripper actuator (<side>_gripper_ctrl)", 1),
        ('ArmGravityFeedforward.torques', 'point = d.xpos[tcp] + d.xmat[tcp].reshape(3, 3) @ pad', 'd.xmat', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmGravityFeedforward.torques', 'point = d.xpos[tcp] + d.xmat[tcp].reshape(3, 3) @ pad', 'd.xpos', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
    ],
    'src/gripper_geometry.py': [
        ('_geom_vertices_world', 'mid = model.geom_dataid[geom]', 'model.geom_dataid', 'ROBOT MODEL', 'Mesh id of the robot’s own finger geoms from the model file; no world data.', 1),
        ('_geom_vertices_world', 's = model.geom_size[geom]', 'model.geom_size', 'ROBOT MODEL', 'Box size of the robot’s own finger geoms from the model file; no world data.', 1),
        ('_geom_vertices_world', 't = int(model.geom_type[geom])', 'model.geom_type', 'ROBOT MODEL', 'Type of the robot’s own finger collision geoms (the geoms are selected by finger body); a fixed model description.', 1),
        ('gripper_frame', '"finger_open_max": float(max(model.jnt_range[j, 1] for j in joints)),', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('gripper_frame', 'Rt, pt = d.xmat[tcp].reshape(3, 3), d.xpos[tcp]', 'd.xmat', 'ROBOT MODEL', 'Pose of the robot’s hand_tcp body from the fresh default-pose MjData (line 57), not live state; only the tool frame, a robot constant.', 1),
        ('gripper_frame', 'Rt, pt = d.xmat[tcp].reshape(3, 3), d.xpos[tcp]', 'd.xpos', 'ROBOT MODEL', 'Pose of the robot’s hand_tcp body from the fresh default-pose MjData (line 57), not live state; only the tool frame, a robot constant.', 1),
        ('gripper_frame', 'a1, a2 = d.xaxis[joints[0]].copy(), d.xaxis[joints[1]].copy()', 'd.xaxis', 'ROBOT MODEL', 'Finger joint axes from the fresh default-pose MjData (line 57), not live state; the robot’s own finger geometry.', 2),
        ('gripper_frame', 'd = mujoco.MjData(model)', 'MjData(...)', 'ROBOT MODEL', 'A fresh MjData run through mj_kinematics at the model’s default pose (lines 57-58), not the live simulation; it yields only the robot’s own gripper fr', 1),
        ('gripper_frame', 'geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_bodyid', 'ROBOT MODEL', "the collision geoms of the robot's finger body", 1),
        ('gripper_frame', 'geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_conaffinity', 'ROBOT MODEL', "the collision geoms of the robot's finger body", 1),
        ('gripper_frame', 'geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and (model.geom_contype[g] or model.geom_conaffinity[g])]', 'model.geom_contype', 'ROBOT MODEL', "the collision geoms of the robot's finger body", 1),
        ('gripper_frame', 'mid = 0.5 * (d.xanchor[joints[0]] + d.xanchor[joints[1]])', 'd.xanchor', 'ROBOT MODEL', 'Finger joint anchors from the fresh default-pose MjData (line 57), not live state; the robot’s own finger geometry.', 2),
    ],
    'src/home_clearance_map.py': [
        ('HomeClearanceMap.held_points', 'pad = d.xpos[m.body("openarm_left_hand_tcp").id] + d.xmat[m.body("openarm_left_hand_tcp").id].reshape(3, 3) @ np.asarray(gripper_frame(m, "left")["pad_center_in_tcp"], float)', 'd.xmat', 'ROBOT MODEL', 'Hand TCP rotation at the zombie pose comes from the robot’s own kinematics after StanceChecks.place sets the home joints, with no object or world stat', 1),
        ('HomeClearanceMap.held_points', 'pad = d.xpos[m.body("openarm_left_hand_tcp").id] + d.xmat[m.body("openarm_left_hand_tcp").id].reshape(3, 3) @ np.asarray(gripper_frame(m, "left")["pad_center_in_tcp"], float)', 'd.xpos', 'ROBOT MODEL', 'Hand TCP pose at the zombie pose comes from the robot’s own kinematics after StanceChecks.place sets the home joints, with no object or world state.', 1),
        ('HomeClearanceMap.held_points', 'pad = d.xpos[m.body("openarm_left_hand_tcp").id] + d.xmat[m.body("openarm_left_hand_tcp").id].reshape(3, 3) @ np.asarray(gripper_frame(m, "left")["pad_center_in_tcp"], float)', "m.body('openarm_left_hand_tcp')", 'ROBOT MODEL', "the robot's hand tool-centre body (openarm_left_hand_tcp)", 2),
        ('furniture_primitives', 'b = int(model.geom_bodyid[g])', 'model.geom_bodyid', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 'if not (model.geom_contype[g] or model.geom_conaffinity[g]):', 'model.geom_conaffinity', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 'if not (model.geom_contype[g] or model.geom_conaffinity[g]):', 'model.geom_contype', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 'out.append((t, data.geom_xpos[g].copy(), data.geom_xmat[g].reshape(3, 3).copy(), model.geom_size[g].copy()))', 'data.geom_xmat', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 'out.append((t, data.geom_xpos[g].copy(), data.geom_xmat[g].reshape(3, 3).copy(), model.geom_size[g].copy()))', 'data.geom_xpos', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 'out.append((t, data.geom_xpos[g].copy(), data.geom_xmat[g].reshape(3, 3).copy(), model.geom_size[g].copy()))', 'model.geom_size', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
        ('furniture_primitives', 't = int(model.geom_type[g])', 'model.geom_type', 'ORACLE', 'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), which only experiment checks build; a robot stance choice wo', 1),
    ],
    'src/keyboard_source.py': [
        ('build_jog_tables.jrange', 'return tuple(model.jnt_range[model.actuator_trnid[a, 0]])', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
    ],
    'src/localizer_log.py': [
        ('make_localizer_monitor.step', 'tx, ty, th = oracle.base_pose(model, data)', 'oracle door: base_pose(...)', 'ORACLE', "Log only: the true pose every tick fills the true columns of the localizer log and the summary error numbers; the filter never sees it here. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_localizer_monitor.step', 'state["loose"] = oracle.loose_furniture_geom_mask(model)', 'oracle door: loose_furniture_geom_mask(...)', 'ORACLE', "Log only: marks which geoms are loose furniture, to label the logged loose_share column. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/mink_arm.py': [
        ('MinkArm.__init__', 'q_post = data.qpos.copy()', 'data.qpos', 'SCRATCH', 'The posture target is copied from the same sensed-joint scratch; only the arm’s own joints carry cost.', 1),
        ('MinkArm.__init__', 'rng = model.jnt_range[ids["jnt"]]', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('MinkArm.__init__', 'self.config = mink.Configuration(model, q=data.qpos.copy())', 'data.qpos', 'SCRATCH', 'The caller passes the sense() scratch built from sensed joints and the world-model base (mpvi_modules.py:212-217), not the live MjData.', 1),
        ('MinkArm._collision_limits', 'body = lambda g: model.body(int(model.geom_bodyid[g])).name', 'model.geom_bodyid', 'ALLOWED TO CHEAT (VLA stand-in)', 'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like mock_policy; bench/hotplate collision limit from the model fi', 1),
        ('MinkArm._collision_limits', 'col = [g for g in range(model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]', 'model.geom_conaffinity', 'ALLOWED TO CHEAT (VLA stand-in)', 'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like mock_policy; bench/hotplate collision limit from the model fi', 1),
        ('MinkArm._collision_limits', 'col = [g for g in range(model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]', 'model.geom_contype', 'ALLOWED TO CHEAT (VLA stand-in)', 'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like mock_policy; bench/hotplate collision limit from the model fi', 1),
        ('MinkArm.joint_arc', 'q = data.qpos.copy()', 'data.qpos', 'SCRATCH', 'joint_arc starts from the caller’s sense() scratch (mpvi_modules.py:525), so the dry run uses sensed joints and the world-model base.', 1),
        ('MinkArm.step', 'q = data.qpos.copy()', 'data.qpos', 'SCRATCH', 'step() copies the caller’s state, which is the sense() scratch (mpvi_modules.py:561), not the live MjData.', 1),
    ],
    'src/true_pose_angles.py': [
        ('make_true_pose_angles.run_check', 'x, y, yaw = true_base_pose(model, data)', 'oracle door: base_pose(...)', 'ALLOWED TO CHEAT (VLA stand-in)', "M1084 (David's rule, 2026-12-28): the scripted pick and place stands in for the VLA, which carries no localizer error, so its approach angles are checked again at the robot's TRUE base pose, read through the oracle door; navigation, the world model, the safety filter and the locator do not use it.", 1),
    ],
    'src/mpvi_modules.py': [
        ('make_scripted_manipulation.obj_pose', 'return {"position": beaker_position(model, data), "axis": world.object_pose(obj)["axis"]}', 'oracle door: beaker_position(...)', 'ALLOWED TO CHEAT (VLA stand-in)', "M861 (David, 2026-12-15): the scripted manipulation stands in for the VLA, so its pick approach, grasp, lift, place and recovery targets come from the sim's TRUE beaker, read through the oracle door; the stance and navigation keep the perception estimate. Added 2026-12-22.", 1),
        ('make_scripted_manipulation.plate_top_true', 'return float(hotplate_top_position(model, data)[2])', 'oracle door: hotplate_top_position(...)', 'ALLOWED TO CHEAT (VLA stand-in)', "M1080 (David's rule, 2026-12-28): the scripted pick and place stands in for the VLA, so its place target and the plate height come from the sim's TRUE hotplate, read through the oracle door; the world model, the safety filter and the locator do not read it.", 1),
        ('make_scripted_manipulation.plan_place', 'hp = hotplate_top_position(model, data) if dest == HOTPLATE_ID else world.object_pose(dest)["position"]', 'oracle door: hotplate_top_position(...)', 'ALLOWED TO CHEAT (VLA stand-in)', "M1080 (David's rule, 2026-12-28): the scripted pick and place stands in for the VLA, so its place target and the plate height come from the sim's TRUE hotplate, read through the oracle door; the world model, the safety filter and the locator do not read it.", 1),
        ('make_scripted_manipulation.plan_pick', 'true = beaker_position(model, data) if obj == BEAKER_ID else None', 'oracle door: beaker_position(...)', 'ORACLE', 'log only: the pick gap chart (M930, night-run brief step 1e); the pick aims at the same truth unchanged (M861); no robot decision reads it', 1),
        ('make_scripted_manipulation.step_inner', 'TRACE[side]["live_tcp"] = np.array(data.xpos[arm.tcp], float).copy()', 'data.xpos', 'ORACLE', 'logging only (commit 0fac122a, Dec 16): the TRACE record of the live tick, kept to compare with the scratch state; nothing in src reads TRACE (only experiments/pick_contact_debug.py does). Added 2026-12-22.', 1),
        ('make_scripted_manipulation.step_inner', 'TRACE[side]["live_base"] = np.array(data.qpos[_free:_free + 3], float).copy()', 'data.qpos', 'ORACLE', 'logging only (commit 0fac122a, Dec 16): the TRACE record of the live tick, kept to compare with the scratch state; nothing in src reads TRACE (only experiments/pick_contact_debug.py does). Added 2026-12-22.', 1),
        ('make_scripted_manipulation.commanded_pad_pose', 'd2 = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'd2 is a fresh MjData seeded from sense(), not the live state.', 1),
        ('make_scripted_manipulation.commanded_pad_pose', 'd2.qpos[:] = sense().qpos', 'd2.qpos', 'SCRATCH', 'sense() scratch of sensed joints and the world-model base.', 1),
        ('make_scripted_manipulation.commanded_pad_pose', 'd2.qpos[arm.qadr] = arm.q_cmd', 'd2.qpos', 'SCRATCH', 'Writes the arm’s own commanded joints into the sensed-joint scratch.', 1),
        ('make_scripted_manipulation.home_pad_pose', 'd2 = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'd2 is a fresh MjData seeded from sense(), the sensed-joint and world-model scratch, so the pad pose comes from sensed joints.', 1),
        ('make_scripted_manipulation.home_pad_pose', 'd2.qpos[:] = sense().qpos', 'd2.qpos', 'SCRATCH', 'sense() is the scratch of sensed joints and the world-model base (mpvi_modules.py:212-214), not live state.', 1),
        ('make_scripted_manipulation.home_pad_pose', 'd2.qpos[arm.qadr] = home_q', 'd2.qpos', 'SCRATCH', 'Writes the arm’s home joints from the robot’s own config into the sensed-joint scratch.', 1),
    ],
    'src/mpvi_monitors.py': [
        ('make_carry_slice_monitor.emit', 'moved = float(np.hypot(*(data.xanchor[jan[0]][:2] - S["apex"])))', 'data.xanchor', 'ORACLE', 'The carry-slice monitor only logs; the orchestrator fails a step only for a dropped entry with decides set (orchestrator.py:226).', 1),
        ('make_carry_slice_monitor.tick', 'S.update(on=True, rows=[], p0=bxy, apex=data.xanchor[jan[0]][:2].copy(), off=pad[:2] - bxy)', 'data.xanchor', 'ORACLE', 'Records the true shoulder anchor for the logged carry slice only; the entry carries no decides flag.', 1),
        ('make_carry_slice_monitor.tick', 'S["rows"].append((pad[:2].copy(), beaker_qpos(data, bj, 2), data.xanchor[jan[1]][:2].copy(), data.xanchor[jan[2]][:2].copy()))', 'data.xanchor', 'ORACLE', 'Logs the true elbow and wrist anchors in the carry rows; the monitor output is never a robot input.', 2),
        ('make_carry_slice_monitor', 'bj = beaker_free_qadr(model)', 'oracle door: beaker_free_qadr(...)', 'ORACLE', "Log only: where the beaker's free joint sits in qpos is a number fixed by the model; it is the address for the carry-slice log reads. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_carry_slice_monitor.tick', 'bxy = beaker_qpos(data, bj, 2)', 'oracle door: beaker_qpos(...)', 'ORACLE', "Log only: the true beaker xy at the grasp starts the carry-slice reference line and the hand-to-beaker offset of the logged carry_slice entry. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_carry_slice_monitor.tick', 'S["rows"].append((pad[:2].copy(), beaker_qpos(data, bj, 2), data.xanchor[jan[1]][:2].copy(), data.xanchor[jan[2]][:2].copy()))', 'oracle door: beaker_qpos(...)', 'ORACLE', "Log only: the true beaker xy every carry tick gives the logged distances of the beaker rim to the slice. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/mpvi_pipeline.py': [
        ('make_pipeline_task.make_policy', 'oracle = make_oracle_checker(model, data, world, manip["pad_pose"], arm, task_cfg, success_cfg)', 'oracle door: make_oracle_checker(...)', 'ORACLE', "SUCCESS CHECK, the one allowed exception to the no-peeking rule: the simulator's truth stands in for the VLM judge, which will make this call later. It builds the oracle checker whose verdict is the end-of-step check of every pick and place (M860, M861). [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/nav_footprint.py': [
        ('obstacles_from_model', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('robot_footprint', 'if (model.geom_contype[g] or model.geom_conaffinity[g]) and under(int(model.geom_bodyid[g]))]', 'model.geom_bodyid', 'ROBOT MODEL', 'Body ids are compared only against the robot’s own base_link subtree.', 1),
        ('robot_footprint', 'if (model.geom_contype[g] or model.geom_conaffinity[g]) and under(int(model.geom_bodyid[g]))]', 'model.geom_conaffinity', 'ROBOT MODEL', 'Collision flags of the robot’s own geoms under base_link define the robot outline.', 1),
        ('robot_footprint', 'if (model.geom_contype[g] or model.geom_conaffinity[g]) and under(int(model.geom_bodyid[g]))]', 'model.geom_contype', 'ROBOT MODEL', 'Collision flags of the robot’s own geoms under base_link define the robot outline.', 1),
        ('robot_footprint', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
    ],
    'src/odometry_log.py': [
        ('make_odometry_monitor.step', 'true_x, true_y, true_heading = oracle.base_pose(model, data)', 'oracle door: base_pose(...)', 'ORACLE', "Log only: the true pose every tick fills the true columns of the odometry log; the sensor is passive and commands nothing. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/pedestal.py': [
        ('pedestal_load', 'carried += float(model.body_mass[b]) * (1.0 - float(model.body_gravcomp[b]))', 'model.body_mass', 'ROBOT MODEL', "the masses of the robot's pedestal and arm bodies (carried mass)", 1),
        ('pedestal_load', 'm = float(model.body_subtreemass[root])', 'model.body_subtreemass', 'ROBOT MODEL', "the pedestal joint's body (the robot's pedestal)", 1),
    ],
    'src/perception/log.py': [
        ('make_kinds_log.step', 'p = oracle.body_position(model, data, bodies[rec["kind"]])', 'oracle door: body_position(...)', 'ORACLE', "Log only: the true position of a detected object's body goes into the CSV columns and the error beside the detector's estimate (chart only). [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_perception_log.step', 'ox, oy, oz = (float(v) for v in oracle.beaker_position(model, data))', 'oracle door: beaker_position(...)', 'ORACLE', "Log only: the true beaker position goes into the CSV columns and the estimate error of the perception log. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/pour_scene.py': [
        ('_beaker_pos', 'return data.xpos[model.body(body).id].copy()', 'data.xpos', 'ORACLE', '_beaker_pos has no caller in src or experiments, so it feeds no decision.', 1),
        ('apply_pour_poses', 'top = float(data.xpos[model.body(HOTPLATE_BODY).id][2])', 'data.xpos', 'SIMULATOR TOOLS', 'apply_pour_poses places the pour objects once at episode setup, which is simulator setup. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('apply_pour_poses', 'top = float(data.xpos[model.body(HOTPLATE_BODY).id][2])', 'model.body(HOTPLATE_BODY)', 'SIMULATOR TOOLS', 'The hotplate top is read once at setup to place the pour objects. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('ball_counts', 'pos = np.array([data.xpos[model.body(f"{BALL_PREFIX}{i}").id] for i in range(n)]).reshape(-1, 3)', 'data.xpos', 'ORACLE', 'ball_counts is a scoring function called only by experiments (pour_scene_test.py:89, pour_timing_test.py:54).', 1),
        ('ball_counts.inside', 'R = data.xmat[model.body(body).id].reshape(3, 3)', 'data.xmat', 'ORACLE', 'Part of the scoring function ball_counts, used only by experiments.', 1),
        ('ball_counts.inside', 'loc = (pos - data.xpos[model.body(body).id]) @ R', 'data.xpos', 'ORACLE', 'Part of the scoring function ball_counts, used only by experiments.', 1),
    ],
    'src/robot_helpers.py': [
        ('make_contact_monitor', 'floor = np.array([int(model.geom_bodyid[g]) == 0 for g in range(model.ngeom)])', 'model.geom_bodyid', 'ORACLE', 'marks the world-body geoms as floor inside the contact monitor; the monitor’s pairs go only into the episode summary contacts_by_phase (episode_runner', 1),
        ('make_contact_monitor', 'in_robot[g] = int(model.geom_bodyid[g]) in robot_bodies', 'model.geom_bodyid', 'ROBOT MODEL', "the robot's body membership (base_link subtree)", 1),
        ('make_contact_monitor', 'is_finger = np.array([finger_marker in model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)])', 'model.geom_bodyid', 'ROBOT MODEL', 'the finger body names (openarm fingers)', 1),
        ('make_contact_monitor.contacts_now', 'model.geom(int(b)).name or model.body(int(model.geom_bodyid[b])).name) for a, b in zip(g1[mask], g2[mask])]', 'model.geom_bodyid', 'ORACLE', 'gives the body name of a contact geom in the contact monitor’s name pairs; the monitor’s pairs go only into the episode summary contacts_by_phase (epi', 1),
        ('make_contact_monitor.contacts_now', 'return [(model.geom(int(a)).name or model.body(int(model.geom_bodyid[a])).name,', 'model.geom_bodyid', 'ORACLE', 'gives the body name of a contact geom in the contact monitor’s name pairs; the monitor’s pairs go only into the episode summary contacts_by_phase (epi', 1),
        ('make_contact_monitor.contacts_now', 'g1, g2, dist = oracle.contact_geoms(data)', 'oracle door: contact_geoms(...)', 'ORACLE', "Log only: the live contacts' geoms and depths give names of unexpected contacts, counted per phase into the episode summary (episode_runner.py:231, :318). [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/safety_filter/arm_conversion.py': [
        ('ArmKinematics.__init__', 'bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's body ids (openarm_<side>_link7 and openarm_body_link0)", 1),
        ('ArmKinematics.__init__', 'self.limits = {s: np.array([m.jnt_range[j] for j in self.jids[s]]) for s in SIDES}', 'm.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('ArmKinematics.convert_directions', 'l = self.data.xaxis[self.jids[s][4]].copy()', 'data.xaxis', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.convert_directions', 'rb = self.data.xmat[self.body0].reshape(3, 3).copy()', 'data.xmat', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.convert_directions', 'rh = self.data.xmat[self.hand_body[s]].reshape(3, 3).copy()', 'data.xmat', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.convert_directions', 'u = self.data.xaxis[self.jids[s][2]].copy()', 'data.xaxis', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.hand_pose_now', 'return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()', 'data.xmat', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.hand_pose_now', 'return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()', 'data.xpos', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('ArmKinematics.sew_now', 'a1, a2 = d.xaxis[self.jids[side][0]], d.xaxis[self.jids[side][1]]', 'd.xaxis', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 2),
        ('ArmKinematics.sew_now', 'p1, p2 = d.xanchor[self.jids[side][0]], d.xanchor[self.jids[side][1]]', 'd.xanchor', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 2),
        ('ArmKinematics.sew_now', 'u, l = d.xaxis[self.jids[side][2]].copy(), d.xaxis[self.jids[side][4]].copy()', 'd.xaxis', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 2),
        ('ArmKinematics.sew_now', 'w = d.xanchor[self.jids[side][6]].copy()', 'd.xanchor', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
    ],
    'src/safety_filter/arm_fk.py': [
        ('RobotKinematics.__init__', 'quat_to_mat(np.asarray(model.body_quat[b], float), self.bmat[b])', 'model.body_quat', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (body orientations of the robot’s own kinematic tree); no world data.', 1),
        ('RobotKinematics.__init__', 'self.bpos = np.asarray(model.body_pos, float).copy()', 'model.body_pos', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (body offsets of the robot’s own kinematic tree); no world data.', 1),
        ('RobotKinematics.__init__', 'self.ipos = np.asarray(model.body_ipos, float).copy()', 'model.body_ipos', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (body centre-of-mass offsets of the robot’s own bodies); no world data.', 1),
        ('RobotKinematics.__init__', 'self.jaxis = np.asarray(model.jnt_axis, float).copy()', 'model.jnt_axis', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (joint axes of the robot’s own kinematic tree); no world data.', 1),
        ('RobotKinematics.__init__', 'self.jpos = np.asarray(model.jnt_pos, float).copy()', 'model.jnt_pos', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (joint offsets of the robot’s own kinematic tree); no world data.', 1),
        ('RobotKinematics.__init__', 'self.qpos0 = np.asarray(model.qpos0, float).copy()', 'model.qpos0', 'ROBOT MODEL', 'Fixed parameter copied from the robot-only model file (default joint configuration of the robot-only model); no world data.', 1),
    ],
    'src/safety_filter/robot_model.py': [
        ('robot_fingerprint', 'arrays = [model.geom_type, model.geom_size, model.geom_pos, model.geom_quat, model.geom_bodyid,', 'model.geom_bodyid', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'arrays = [model.geom_type, model.geom_size, model.geom_pos, model.geom_quat, model.geom_bodyid,', 'model.geom_pos', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'arrays = [model.geom_type, model.geom_size, model.geom_pos, model.geom_quat, model.geom_bodyid,', 'model.geom_quat', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'arrays = [model.geom_type, model.geom_size, model.geom_pos, model.geom_quat, model.geom_bodyid,', 'model.geom_size', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'arrays = [model.geom_type, model.geom_size, model.geom_pos, model.geom_quat, model.geom_bodyid,', 'model.geom_type', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'h.update((mujoco.mj_id2name(model, kind, i) or "").encode() + b"\\0")', 'mj_id2name(...)', 'ROBOT MODEL', 'Names of the robot-only model’s geoms, bodies and joints hashed into the stamp; robot names only.', 1),
        ('robot_fingerprint', 'model.body_parentid, model.body_pos, model.body_quat,', 'model.body_pos', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'model.body_parentid, model.body_pos, model.body_quat,', 'model.body_quat', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'model.geom_contype, model.geom_conaffinity, model.geom_dataid,', 'model.geom_conaffinity', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'model.geom_contype, model.geom_conaffinity, model.geom_dataid,', 'model.geom_contype', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'model.geom_contype, model.geom_conaffinity, model.geom_dataid,', 'model.geom_dataid', 'ROBOT MODEL', 'Geometry of the robot-only model (robot parts, with the battery and eagle body added as robot parts) hashed into the shapes stamp; no world data.', 1),
        ('robot_fingerprint', 'model.jnt_type, model.jnt_axis, model.jnt_pos, model.jnt_range, model.jnt_bodyid]', 'model.jnt_axis', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('robot_fingerprint', 'model.jnt_type, model.jnt_axis, model.jnt_pos, model.jnt_range, model.jnt_bodyid]', 'model.jnt_pos', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('robot_fingerprint', 'model.jnt_type, model.jnt_axis, model.jnt_pos, model.jnt_range, model.jnt_bodyid]', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
    ],
    'src/safety_filter/shapes.py': [
        ('RobotShapes.__init__', 'self._body = {s["id"]: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, s["frame"]) for s in self.specs}', 'mj_name2id(...)', 'ROBOT MODEL', 'the robot body frames from the robot specs', 1),
        ('RobotShapes.__init__', 'self._body_ends[s["id"]] = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n)', 'mj_name2id(...)', 'ROBOT MODEL', 'the robot body ends from the robot specs', 1),
        ('RobotShapes.__init__', 'self._qbuf, self._kin_q, self._kin_done = np.array(model.qpos0, float), np.array(model.qpos0, float), False', 'model.qpos0', 'ROBOT MODEL', 'Default joint configuration of the robot-only model, used as the starting buffer; a model-file constant.', 2),
        ('RobotShapes.__init__', 'self.data = mujoco.MjData(model)', 'MjData(...)', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes._jid', 'j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's joint by name (the filter's own joint table)", 1),
        ('RobotShapes._prepare_arrays', 'mb = lambda n: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, n)', 'mj_name2id(...)', 'ROBOT MODEL', 'the robot body names of the capsule and box ends (robot specs)', 1),
        ('RobotShapes.hand_frame', 'b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_{side}_link7")', 'mj_name2id(...)', 'ROBOT MODEL', "openarm_<side>_link7, the robot's hand body", 1),
        ('RobotShapes.hand_frame', 'return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()', 'data.xmat', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.hand_frame', 'return self.data.xpos[b].copy(), self.data.xmat[b].reshape(3, 3).copy()', 'data.xpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.place_arrays', 'xmat = d.xmat.reshape(-1, 3, 3)', 'd.xmat', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.place_arrays', 'xpos = d.xpos', 'd.xpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.set_arms', 'd.qpos[:] = q_buf', 'd.qpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.set_arms', 'if self._kin_done and np.array_equal(q_buf, self._kin_q) and np.array_equal(d.qpos, q_buf):', 'd.qpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.set_arms', 'q_buf[:] = m.qpos0', 'm.qpos0', 'ROBOT MODEL', 'Default joint configuration of the robot-only model, used as the buffer before the state is written; a model-file constant.', 1),
        ('RobotShapes.set_state', 'd.qpos[:] = q', 'd.qpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.set_state', 'if self._kin_done and np.array_equal(q, self._kin_q) and np.array_equal(d.qpos, q):', 'd.qpos', 'ROBOT MODEL', "robot's own shapes: the robot-only model (load_robot_only_model) in a scratch MjData; no objects, no live simulation (David's decision on the guard test)", 1),
        ('RobotShapes.set_state', 'q[:] = m.qpos0', 'm.qpos0', 'ROBOT MODEL', 'Default joint configuration of the robot-only model, used as the buffer before the state is written; a model-file constant.', 1),
    ],
    'src/safety_filter/tick.py': [
        ('SleepTimers._static_lever', 'anc = np.stack([d.xanchor[st.jids[side]].copy() for side in SIDES])', 'd.xanchor', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('Statics.__init__.n_joints', 'b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body_name)', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's body by name (joints per arm, the filter's own count)", 1),
        ('_Tick._build', 'P.anchors = np.stack([d.xanchor[st.jids[side]] for side in SIDES]).copy()', 'd.xanchor', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
    ],
    'src/sag_layer.py': [
        ('SagLayer._pose', 'self._scratch = mujoco.MjData(self.model)', 'MjData(...)', 'ORACLE', 'The measurement helper _pose has no caller in src or experiments, so this copy feeds no decision.', 1),
    ],
    'src/self_orientation.py': [
        ('base_half_length_m', 'corners = model.geom_pos[g] + (model.geom_aabb[g, :3] + signs * model.geom_aabb[g, 3:]) @ rot.T', 'model.geom_aabb', 'ROBOT MODEL', "the chassis geom box (base_link_geom: the robot's own footprint)", 2),
        ('base_half_length_m', 'corners = model.geom_pos[g] + (model.geom_aabb[g, :3] + signs * model.geom_aabb[g, 3:]) @ rot.T', 'model.geom_pos', 'ROBOT MODEL', "the chassis geom position (base_link_geom: the robot's own footprint)", 1),
        ('base_half_length_m', 'mujoco.mju_quat2Mat(rot, model.geom_quat[g])', 'model.geom_quat', 'ROBOT MODEL', "the chassis geom orientation (base_link_geom: the robot's own footprint)", 1),
        ('home_sweep_radius_m', 'axis = d.xpos[base][:2].copy()', 'd.xpos', 'ROBOT MODEL', "forward kinematics of the private copy at the home pose: the robot's own part positions", 1),
        ('home_sweep_radius_m', 'base = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body (the turning centre)", 1),
        ('home_sweep_radius_m', 'c = d.geom_xpos[g][:2]', 'd.geom_xpos', 'ROBOT MODEL', "the robot's own other geom centres at the home pose (private copy)", 1),
        ('home_sweep_radius_m', 'd = mujoco.MjData(model)', 'MjData(...)', 'ROBOT MODEL', 'a private MjData copy of the robot model (never the running simulation), for the home sweep radius', 1),
        ('home_sweep_radius_m', 'd.qpos[ids["qadr"][i]] = q', 'd.qpos', 'ROBOT MODEL', 'sets the arms to their home pose on the private copy (TASK_CFG home_q_left and home_q_right)', 1),
        ('home_sweep_radius_m', 'd.qpos[model.joint("base_float").qposadr[0]:model.joint("base_float").qposadr[0] + 7] = [0.0, 0.0, z, 1.0, 0.0, 0.0, 0.0]', 'd.qpos', 'ROBOT MODEL', "sets the base's free joint on the private copy (the base at the origin, at its rest height)", 1),
        ('home_sweep_radius_m', 'd.qpos[model.joint("base_float").qposadr[0]:model.joint("base_float").qposadr[0] + 7] = [0.0, 0.0, z, 1.0, 0.0, 0.0, 0.0]', "model.joint('base_float')", 'ROBOT MODEL', "name lookup of the base's free joint", 2),
        ('home_sweep_radius_m', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = TASK_CFG["pedestal_q"]', 'd.qpos', 'ROBOT MODEL', 'sets the pedestal joint to its task pose on the private copy (TASK_CFG pedestal_q)', 1),
        ('home_sweep_radius_m', 'd.qpos[model.joint("pedestal_joint").qposadr[0]] = TASK_CFG["pedestal_q"]', "model.joint('pedestal_joint')", 'ROBOT MODEL', 'name lookup of the pedestal joint', 1),
        ('home_sweep_radius_m', 'gt = int(model.geom_type[g])', 'model.geom_type', 'ROBOT MODEL', "the robot's own geom types (mesh, box, other)", 1),
        ('home_sweep_radius_m', 'half = model.geom_size[g]', 'model.geom_size', 'ROBOT MODEL', "the robot's own box half sizes", 1),
        ('home_sweep_radius_m', 'if int(model.geom_bodyid[g]) not in bodies:', 'model.geom_bodyid', 'ROBOT MODEL', "the robot's own geoms (the base subtree)", 1),
        ('home_sweep_radius_m', 'mid = int(model.geom_dataid[g])', 'model.geom_dataid', 'ROBOT MODEL', 'the mesh id of a robot geom', 1),
        ('home_sweep_radius_m', 'name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom {g}"', 'mj_id2name(...)', 'ROBOT MODEL', 'geom name lookup, for the label of the limiting geom', 1),
        ('home_sweep_radius_m', 'pts = d.geom_xpos[g] + corners @ rot.T', 'd.geom_xpos', 'ROBOT MODEL', "the robot's own box centres at the home pose (private copy)", 1),
        ('home_sweep_radius_m', 'pts = d.geom_xpos[g] + model.mesh_vert[va:va + vn] @ rot.T', 'd.geom_xpos', 'ROBOT MODEL', "the robot's own mesh geom positions at the home pose (private copy)", 1),
        ('home_sweep_radius_m', 'reach = float(np.hypot(*(c - axis))) + float(model.geom_rbound[g])', 'model.geom_rbound', 'ROBOT MODEL', "the robot's own geom bounding radius", 1),
        ('home_sweep_radius_m', 'rot = d.geom_xmat[g].reshape(3, 3)', 'd.geom_xmat', 'ROBOT MODEL', "the robot's own geom orientations at the home pose (private copy)", 1),
    ],
    'src/staging_source.py': [
        ('make_staging_source', 'and not model.body(int(model.geom_bodyid[g])).name.endswith("link0")]', 'model.geom_bodyid', 'ROBOT MODEL', 'Selects the robot’s own openarm_ arm geoms (not link0) by body name from the model, the robot’s fixed description.', 1),
        ('make_staging_source', 'arm_geoms = [g for g in range(model.ngeom) if model.geom_group[g] == 3 and model.body(int(model.geom_bodyid[g])).name.startswith("openarm_")', 'model.geom_bodyid', 'ROBOT MODEL', 'the arm geoms (openarm_ bodies, group 3, both arms)', 1),
        ('make_staging_source', 'arm_geoms = [g for g in range(model.ngeom) if model.geom_group[g] == 3 and model.body(int(model.geom_bodyid[g])).name.startswith("openarm_")', 'model.geom_group', 'ROBOT MODEL', 'the arm geoms (openarm_ bodies, group 3, both arms)', 1),
        ('make_staging_source', 'base_geoms = [g for g in range(model.ngeom) if model.body(int(model.geom_bodyid[g])).name in base_names]', 'model.geom_bodyid', 'ROBOT MODEL', "the robot base's bodies (base_names)", 1),
        ('make_staging_source', 'bench_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) == model.body(BENCH_BODY).id]', 'model.body(BENCH_BODY)', 'ORACLE', 'bench_geoms only feeds M min_clearance, which goes to the report (src/staging_source.py:980) and is read by no decision. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_staging_source', 'bench_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) == model.body(BENCH_BODY).id]', 'model.geom_bodyid', 'ORACLE', 'bench_geoms only feeds M min_clearance, which goes to the report (src/staging_source.py:980) and is read by no decision. [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_staging_source', 'root_id = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('make_staging_source.drive', 'xt, yt, yawt = oracle.base_pose(model, data)', 'oracle door: base_pose(...)', 'ORACLE', "Log only: the true pose when the drive fails is kept in state['arrival_true'] for the report. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_staging_source.observe', 'M["handoff_true"] = oracle.base_pose(model, data)', 'oracle door: base_pose(...)', 'ORACLE', "Log only: the true pose at the handoff goes into M['handoff_true'], then the base_pose_error_at_handoff_ORACLE_true entry of the report. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_staging_source.drive', 'e_t = pose_err({"base_pose": oracle.base_pose(model, data)})', 'oracle door: base_pose(...)', 'ORACLE', "Log only: the true pose on arrival is kept in state['arrival_true'] for the report. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_staging_source.observe', 'ct = min(oracle.geom_gap(model, data, a, b, 2.0, ft) for a in base_geoms for b in bench_geoms)', 'oracle door: geom_gap(...)', 'ORACLE', "Log only: the true base-to-bench clearance each drive tick goes into M['min_clearance_true'], then the ..._ORACLE_true_mm entry of the report. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/stance_checks.py': [
        ('OcclusionMeter.__init__', 'bname = lambda g: model.body(int(model.geom_bodyid[g])).name', 'model.geom_bodyid', 'ROBOT MODEL', 'Names the robot’s own arm geoms by their body names; their pixel share is only written to the row log.', 1),
        ('OcclusionMeter._renderer', 'if under_root(int(m.geom_bodyid[g])) or (self.occluders == "all" and g in self.extra_geoms):', 'm.geom_bodyid', 'ROBOT MODEL', "the geoms under base_link, the robot's own parts", 1),
        ('OcclusionMeter._renderer', 'root = m.body("base_link").id', "m.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('StanceChecks.__init__', 'and not under_root(int(model.geom_bodyid[g]))]', 'model.geom_bodyid', 'ROBOT MODEL', 'Tests whether a geom belongs to the robot’s base subtree (the robot’s own structure) to keep it out of the world set.', 1),
        ('StanceChecks.__init__', 'bname = lambda g: model.body(int(model.geom_bodyid[g])).name', 'model.geom_bodyid', 'ROBOT MODEL', 'the body names of the openarm_ geoms (the arm under test)', 1),
        ('StanceChecks.__init__', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('StanceChecks.__init__', 'self.arm_geoms = [g for g in range(model.ngeom) if model.geom_group[g] == 3 and bname(g).startswith("openarm_") and not bname(g).endswith("link0")]', 'model.geom_group', 'ROBOT MODEL', 'the openarm_ geoms in group 3 (the arm under test)', 1),
        ('StanceChecks.__init__', 'self.d = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'Allocates the check’s own scratch MjData; src decision callers give it a world-model scratch state or None (full_check.py:292, staging_source.py:475),', 1),
        ('StanceChecks.__init__', 'self.d.qpos[:] = data.qpos', 'd.qpos', 'SCRATCH', 'Same copy as line 189: every src decision caller passes a scratch state, live-state callers are experiments only.', 1),
        ('StanceChecks.__init__', 'self.d.qpos[:] = data.qpos', 'data.qpos', 'SCRATCH', 'Copies the state the caller passes; every src decision caller passes a scratch state (scene_now via staging_source.py:475, None via full_check.py:292)', 1),
        ('StanceChecks.__init__', 'self.d.qpos[:] = model.qpos0', 'd.qpos', 'SCRATCH', 'Same copy as line 187 (model.qpos0), overwritten by sync before any decision.', 1),
        ('StanceChecks.__init__', 'self.d.qpos[:] = model.qpos0', 'model.qpos0', 'SCRATCH', 'The scene-file copy is overwritten by sync (scratch_state from the world model) before any check, and only the fixed scene keeps the file pose; no dec', 1),
        ('StanceChecks.__init__', 'self.q_scene = self.d.qpos.copy()', 'd.qpos', 'SCRATCH', 'Copies the scratch start state the caller gave (see line 189); no src decision path gives live data.', 1),
        ('StanceChecks.beaker_on_hotplate_clearance', 'd.qpos[jq:jq + 7] = [d.geom_xpos[plate.id][0], d.geom_xpos[plate.id][1], top + 0.002, 1, 0, 0, 0]', 'd.geom_xpos', 'SCRATCH', 'Reads the hotplate’s pose from the check’s scratch data (scratch_state keeps the scene-file pose of the fixed hotplate, the fixed-scene MAP), no live ', 2),
        ('StanceChecks.beaker_on_hotplate_clearance', 'top = float(d.geom_xpos[plate.id][2] + m.geom_size[plate.id][2])', 'd.geom_xpos', 'SCRATCH', 'Reads the hotplate’s height from the check’s scratch data (fixed-scene MAP via scratch_state); the model-file half height that completes the top is fl', 1),
        ('StanceChecks.home_clearance', 'if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > best:', 'd.geom_xpos', 'SCRATCH', 'Reads the geoms’ poses from the check’s scratch data (arms from the commanded home pose, world objects from scratch_state); no live state.', 2),
        ('StanceChecks.place', 'd.qacc[:] = 0.0', 'd.qacc', 'SCRATCH', 'Writes zero accelerations into the check’s own scratch data; reads no simulator value.', 1),
        ('StanceChecks.place', 'd.qacc_warmstart[:] = 0.0', 'd.qacc_warmstart', 'SCRATCH', 'Writes zero warm-start accelerations into the check’s own scratch data; reads no simulator value.', 1),
        ('StanceChecks.place', 'd.qpos[0:7] = [x, y, self.base_z, *yaw_to_quat(yaw)]', 'd.qpos', 'SCRATCH', 'Writes the candidate stance (the robot’s own planned base pose and heading) into the scratch data.', 1),
        ('StanceChecks.place', 'd.qpos[:] = self.q_scene', 'd.qpos', 'SCRATCH', 'Copies the check’s own synced scene (q_scene) into its scratch data; no simulator value is read.', 1),
        ('StanceChecks.place', 'd.qpos[a] = v', 'd.qpos', 'SCRATCH', 'Writes the zombie pose (the robot’s own configured home joints) into the scratch data.', 1),
        ('StanceChecks.place', 'd.qpos[m.jnt_qposadr[j]] = self.finger_open', 'd.qpos', 'SCRATCH', 'Writes the configured finger opening (the robot’s own command) into the scratch data.', 1),
        ('StanceChecks.place', 'd.qpos[m.joint(jn).qposadr[0]] = q', 'd.qpos', 'SCRATCH', 'Writes the candidate pedestal command (the robot’s own commanded value) into the scratch data.', 1),
        ('StanceChecks.place', 'd.qvel[:] = 0.0', 'd.qvel', 'SCRATCH', 'Writes zero velocities into the check’s own scratch data; reads no simulator value.', 1),
    ],
    'src/stance_finder.py': [
        ('column_polygon_fn', 'd = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'Fresh MjData copy of the model, used only for the robot’s torso and pedestal parts.', 1),
        ('column_polygon_fn', 'names = {g: model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)}', 'model.geom_bodyid', 'ROBOT MODEL', "the geom body names, to pick the robot's own parts", 1),
        ('column_polygon_fn', 'parts = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g]) and (names[g] == "openarm_body_link0" or names[g].startswith("pedestal_"))]', 'model.geom_conaffinity', 'ROBOT MODEL', "the robot's collidable parts (openarm_body_link0 and openarm_ bodies)", 1),
        ('column_polygon_fn', 'parts = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g]) and (names[g] == "openarm_body_link0" or names[g].startswith("pedestal_"))]', 'model.geom_contype', 'ROBOT MODEL', "the robot's collidable parts (openarm_body_link0 and openarm_ bodies)", 1),
        ('column_polygon_fn', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
        ('column_polygon_fn.polygon', 'R, o = d.xmat[root].reshape(3, 3), d.xpos[root]', 'd.xmat', 'ROBOT MODEL', 'Base link orientation from the fresh copy’s kinematics, i.e. the robot’s own geometry.', 1),
        ('column_polygon_fn.polygon', 'R, o = d.xmat[root].reshape(3, 3), d.xpos[root]', 'd.xpos', 'ROBOT MODEL', 'Robot base and torso poses from the fresh copy’s kinematics, i.e. the robot’s own geometry.', 1),
        ('column_polygon_fn.polygon', 'd.qpos[model.joint(jn).qposadr[0]] = q', 'd.qpos', 'SENSORS', 'Sets the pedestal joint to the commanded pedestal value.', 1),
        ('robot_geometry', 'bodies = [root] + ([model.body("battery").id] if any(model.body(b).name == "battery" for b in range(model.nbody)) else [])', "model.body('battery')", 'ROBOT MODEL', "the battery pack (the robot's own body)", 1),
        ('robot_geometry', 'd = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'Fresh MjData copy of the model file; only robot kinematics are computed from it.', 1),
        ('robot_geometry', 'd.qpos[model.joint(jn).qposadr[0]] = 0.0', 'd.qpos', 'SENSORS', 'Sets the pedestal to command 0 (a commanded value) on the fresh copy.', 1),
        ('robot_geometry', 'root, torso = model.body("base_link").id, model.body("openarm_body_link0").id', "model.body('base_link')", 'ROBOT MODEL', "base_link and openarm_body_link0 (the robot's root and torso)", 1),
        ('robot_geometry', 'root, torso = model.body("base_link").id, model.body("openarm_body_link0").id', "model.body('openarm_body_link0')", 'ROBOT MODEL', "base_link and openarm_body_link0 (the robot's root and torso)", 1),
        ('robot_geometry.torso_height', 'd.qpos[model.joint(jn).qposadr[0]] = q', 'd.qpos', 'SENSORS', 'Sets the pedestal joint to the commanded pedestal value.', 1),
        ('robot_geometry.torso_height', 'return float(d.xpos[torso][2] - d.xpos[root][2])', 'd.xpos', 'ROBOT MODEL', 'Torso and base link heights from the robot’s own kinematics on a fresh copy.', 2),
    ],
    'src/stance_twins.py': [
        ('_robot_points', 'dz = d.geom_xpos[list(geoms)][:, 2] - z0[:, 2]', 'd.geom_xpos', 'ROBOT MODEL', "the robot's own body surfaces at home (rigid per geom; the robot's geoms in the checker's data, placed at zero pedestal)", 1),
        ('_robot_points', 'z0 = d.geom_xpos[list(geoms)].copy()', 'd.geom_xpos', 'ROBOT MODEL', "the robot's own body surfaces at home (rigid per geom; the robot's geoms in the checker's data, placed at zero pedestal)", 1),
    ],
    'src/task_beaker_hotplate.py': [
        ('home_targets', 'lim = model.jnt_range[arm_ids(model, side)["jnt"]]', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('view_points', 'bpos = data.body(BEAKER_BODY).xpos', 'data.body(BEAKER_BODY)', 'SCRATCH', 'The full check passes its world-model scratch (full_check.py:292, sync at 355-361), so the beaker pose is the world model’s; a live MjData passed here [carried over 2026-12-22 (M869): the same lookup, its literal body name is now the config constant; the read is unchanged]', 1),
        ('make_task.log_extras', 'adr = oracle_door.beaker_free_qadr(model)', 'oracle door: beaker_free_qadr(...)', 'ORACLE', "Log only: the beaker's free-joint address in qpos (a number fixed by the model) for the extra log columns of the next read. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_task', '"check_success": lambda model, data: check_success(model, data, success_cfg),', 'oracle door: check_success(...)', 'ORACLE', "SUCCESS CHECK, the one allowed exception to the no-peeking rule: the simulator's truth stands in for the VLM judge, which will make this call later. Its exact check is run every tick after the handoff (episode_runner.py:257); a success ends the episode and sets its outcome; it scores the episode and does not change the robot's motion. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
        ('make_task.log_extras', 'return ["beaker_x", "beaker_y", "beaker_z"], lambda data: [f"{v:.9f}" for v in oracle_door.beaker_qpos(data, adr, 3)]', 'oracle door: beaker_qpos(...)', 'ORACLE', "Log only: the true beaker position becomes the three extra columns beaker_x/y/z of the episode CSV; nothing in src/ reads them. [Added 2026-12-23 (David's close-out of main-test-fixes, report 20261222_2355 section 5a)]", 1),
    ],
    'src/teleop_source.py': [
        ('make_teleop_source.start', 'arm_hi[side] = np.array([model.jnt_range[j, 1] for j in jids])', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('make_teleop_source.start', 'arm_lo[side] = np.array([model.jnt_range[j, 0] for j in jids])', 'model.jnt_range', 'ROBOT MODEL', "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 1),
        ('make_teleop_source.start', 'ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR,', 'mj_name2id(...)', 'ROBOT MODEL', "the robot's arm actuators (<side>_joint<i>_ctrl)", 1),
    ],
    'src/trajectory_dryrun.py': [
        ('_commanded_pad', 'd2 = _SCRATCH[id(model)] = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'The dry run’s copy is built here, and the state it copies is chk.d, seeded from the world-model scratch (stance_checks.py:219), never the live MjData.', 1),
        ('_commanded_pad', 'd2.qpos[:] = d.qpos', 'd.qpos', 'SCRATCH', 'Copies chk.d, the check’s scratch built from the world model and sensed joints (stance_checks.py:219).', 1),
        ('_commanded_pad', 'd2.qpos[:] = d.qpos', 'd2.qpos', 'SCRATCH', 'Writes chk.d into the dry-run scratch; chk.d is not the live state.', 1),
        ('_commanded_pad', 'd2.qpos[arm.qadr] = q', 'd2.qpos', 'SCRATCH', 'Writes the solver’s own commanded joints into the dry-run scratch.', 1),
        ('_track', 'd.qpos[arm.qadr] = arm.q_cmd', 'd.qpos', 'SCRATCH', '_track writes the command into the check’s scratch, never the live state.', 1),
    ],
    'src/usable_edges.py': [
        ('base_length', 'if int(model.geom_bodyid[g]) != root:', 'model.geom_bodyid', 'ROBOT MODEL', "the base's own geoms (body is the robot's root)", 1),
        ('base_length', 'name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""', 'mj_id2name(...)', 'ROBOT MODEL', "the geom names, to pick the base's own geoms (base_link_geom and the base prefix)", 1),
        ('base_length', 'root = model.body("base_link").id', "model.body('base_link')", 'ROBOT MODEL', "base_link, the robot's root body", 1),
    ],
    'src/weight_estimate.py': [
        ('_robot_scratch', 'd = mujoco.MjData(model)', 'MjData(...)', 'SCRATCH', 'the private scratch MjData of the load estimate', 1),
        ('_robot_scratch', 'd.qpos[0:7] = q[0:7]', 'd.qpos', 'WORLD MODEL', 'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth now, localizer later); the scratch is seede', 1),
        ('_robot_scratch', 'd.qpos[:] = model.qpos0', 'd.qpos', 'SCRATCH', 'writes the scratch copy only', 1),
        ('_robot_scratch', 'd.qpos[:] = model.qpos0', 'model.qpos0', 'ROBOT MODEL', 'the model’s own default pose', 1),
        ('_robot_scratch', 'd.qpos[idx] = q[idx]', 'd.qpos', 'SENSORS', 'the robot’s own measured joint angles', 1),
    ],
    'src/world_collision.py': [
        ('_local_vertices', 'did = model.geom_dataid[g]', 'model.geom_dataid', 'ROBOT MODEL', 'Mesh id of a robot-part geom, so the robot’s own mesh.', 1),
        ('_local_vertices', 't, size = model.geom_type[g], model.geom_size[g]', 'model.geom_size', 'ROBOT MODEL', 'Read only for robot-part geoms (_local_vertices; its only caller, robot_group_points, was deleted in stance step 1, U3), so it is the robot’s own shape.', 1),
        ('_local_vertices', 't, size = model.geom_type[g], model.geom_size[g]', 'model.geom_type', 'ROBOT MODEL', 'Read only for robot-part geoms (_local_vertices; its only caller, robot_group_points, was deleted in stance step 1, U3), so it is the robot’s own shape.', 1),
    ],
}


# KNOWN UNSCANNED reads: the scan sees only literal names and the object-name constants, so a lookup with another variable name is listed by hand.
# module -> [(function, code line, what, reason)]. Each is checked to be still a .body(<variable>) call in that function on that line of code (a stale entry fails the test).
KNOWN_UNSCANNED = {
    'src/stance_checks.py': [
        ('OcclusionMeter.__init__', 'self.targets = {name: model.body(body).id for name, body in targets}', 'model.body(<variable name>)', "STAND-IN, OPEN (Dec 8 handoff section 4, stance plan S7/S9): maps the task body names (beaker, hotplate) to body ids. The ids are names only; the poses are then read from the check's scratch. Counted when the stance reads move (step 6)."),
    ],
}


# STAND-IN helpers (navigation plan step 1): calls of these read simulator truth. Each call site is listed in KNOWN_STANDIN with its count and label.
STANDIN_CALLS = {"base_yaw", "robot_base_pose", "make_sim_world_model", "SimGroundTruthSource", "simulated_drive_velocity"}
# Modules that DEFINE the helpers or ARE the stand-in: skipped by the scan (a call inside them is not a call site).
STANDIN_HOME = {
    'src/world_model.py': "defines robot_base_pose, SimGroundTruthSource, make_sim_world_model (door 2, the stand-in itself)",
    'src/base_control.py': "defines base_yaw, the true-heading helper",
}
# KNOWN_STANDIN: module -> [(function, code line, helper name, LABEL, reason, count)], keyed like APPROVED_READS (by function and code text, never by line number; a row covers
# exactly `count` calls). A call not covered fails the test, and a row with more calls than the code has is stale.
KNOWN_STANDIN = {
    'src/cat_demo.py': [
        ('make_info_hook.hook', 'info["ghost2"] = ({"x": float(data.qpos[0]), "y": float(data.qpos[1]), "yaw": float(base_yaw(data)), "pedestal": float(data.qpos[ped[0]]),', 'base_yaw', 'ALLOWED TO CHEAT', 'nav plan T1: scripted demo', 1),
    ],
    'src/control_loop.py': [
        ('run_loop', 'base_vx, base_vy, base_wz = simulated_drive_velocity(data, *st["twist"])', 'simulated_drive_velocity', 'SIMULATOR TOOLS', 'nav plan D1 / N1 (NAV-13): the drive actuator stand-in moves the simulated base along its TRUE heading; the robot gives only the body twist', 1),
    ],
    'src/full_check.py': [
        ('FullCheck._scene_world', 'self._world_cache = WorldModel([SimGroundTruthSource(self.model, self.scene_data, self.task_cfg)])', 'SimGroundTruthSource', 'OPEN', "stance side: the full check's world model over its own scene copy (Dec 8 handoff)", 1),
    ],
    'src/mpvi_modules.py': [
        ('make_scripted_manipulation', 'kin = SensedKinematics(model, world, base_fn=lambda: robot_base_pose(model, data))', 'robot_base_pose', 'ALLOWED TO CHEAT', 'M863 (David, 2026-12-15: "the manipulation is peeking, as I said it should"): the scripted manipulation\'s arm kinematics and approach heading use the sim\'s TRUE base pose; the stance and navigation keep the robot\'s estimate (M861). Added 2026-12-22.', 1),
        ('make_scripted_manipulation.forward', 'yaw = robot_base_pose(model, data).yaw', 'robot_base_pose', 'ALLOWED TO CHEAT', 'M863 (David, 2026-12-15: "the manipulation is peeking, as I said it should"): the scripted manipulation\'s arm kinematics and approach heading use the sim\'s TRUE base pose; the stance and navigation keep the robot\'s estimate (M861). Added 2026-12-22.', 1),
        ('make_sim_world_model', 'return _make(model, data, task_cfg, beaker_cfg)', 'make_sim_world_model', 'WORLD MODEL STAND-IN FILL', 'objects and base from sim truth until perception (stage 7) and the localizer path; decided stand-in (called as _make, re-exported)', 1),
    ],
    'src/mpvi_pipeline.py': [
        ('make_pipeline_task.make_policy', 'world = make_sim_world_model(model, data, task_cfg)', 'make_sim_world_model', 'WORLD MODEL STAND-IN FILL', 'objects and base from sim truth until perception (stage 7) and the localizer path; decided stand-in', 1),
    ],
    'src/replay.py': [
        ('replay_run.composite_info', 'yaw = base_yaw(data_)', 'base_yaw', 'SIMULATOR TOOLS', 'nav plan T1: viewer/replay HUD shows the true heading for people to watch', 1),
    ],
    'src/safety_filter_plugin.py': [
        ('make_sim_plugin', 'world_model = make_sim_world_model(model, data)', 'make_sim_world_model', 'WORLD MODEL STAND-IN FILL', 'objects and base from sim truth until perception (stage 7) and the localizer path; decided stand-in', 1),
    ],
    'src/staging_source.py': [
        ('make_staging_source', 'world = make_sim_world_model(model, data, task_cfg)', 'make_sim_world_model', 'OPEN', 'nav plan D2/D3/D4: staging clearance watch, lean check and planner grid read the sim-truth world model (loose furniture, tilt); fix in nav no-peeking steps 3-6', 1),
    ],
    'src/stance_checks.py': [
        ('StanceChecks.occlusion_ray', 'self.ray_world = WorldModel([SimGroundTruthSource(self.model, self.d, self.task_cfg)])', 'SimGroundTruthSource', 'OPEN', "stance side: the ray-occlusion world over the check's scene copy (Dec 8 handoff)", 1),
    ],
    'src/stance_select.py': [
        ('StanceContext.__init__', 'self.world = WorldModel([SimGroundTruthSource(model, data, task_cfg)])', 'SimGroundTruthSource', 'OPEN', "stance side D7/D8/D9 (nav plan) and the Dec 8 handoff: stance search reads the check's scene copy through the stand-in; stance-side no-peeking plan", 1),
        ('apply_stance_selection', 'dry_world = make_sim_world_model(fc.model, fc.scene_data, task_cfg, source="sim_truth")', 'make_sim_world_model', 'OPEN', "stance side D7/D8/D9 (nav plan) and the Dec 8 handoff: stance search reads the check's scene copy through the stand-in; stance-side no-peeking plan", 1),
        ('apply_stance_selection', 'dry_world = make_sim_world_model(fc.model, fc.scene_data, task_cfg, source=None)', 'make_sim_world_model', 'OPEN', 'world_model stance-source mode (M931, M932): the stance search reads the world model as the perception switch builds it; the default oracle mode keeps the rows above', 1),
        ('apply_stance_selection', 'world = make_sim_world_model(fc.model, fc.scene_data, task_cfg)', 'make_sim_world_model', 'OPEN', 'world_model stance-source mode (M931, M932): the stance search reads the world model as the perception switch builds it; the default oracle mode keeps the rows above', 1),
        ('apply_stance_selection', 'world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, task_cfg)])', 'SimGroundTruthSource', 'OPEN', "stance side D7/D8/D9 (nav plan) and the Dec 8 handoff: stance search reads the check's scene copy through the stand-in; stance-side no-peeking plan", 1),
    ],
    'src/task_beaker_hotplate.py': [
        ('_view_points_for', 'return view_points_world(make_sim_world_model(model, data, task_cfg, beaker_cfg), model, data, task_cfg, beaker_cfg)', 'make_sim_world_model', 'OPEN', 'stance side: legacy view_points from the sim-truth world model (DEPRECATED path)', 1),
    ],
    'src/true_pose_angles.py': [
        ('make_true_pose_angles.run_check', 'world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, task_cfg)])', 'SimGroundTruthSource', 'ALLOWED TO CHEAT', "M1084 (David, 2026-12-28): the stand-in's own full-check scene copy is filled from the simulator's truth (the same source the stance selection's oracle mode uses), only to check the stand-in's approach angles at the true pose", 1),
    ],
    'src/viewer_layout.py': [
        ('update_follow_camera', 'yaw_deg = math.degrees(base_yaw(data))', 'base_yaw', 'SIMULATOR TOOLS', 'nav plan T1: viewer/replay HUD shows the true heading for people to watch', 1),
    ],
}


# The names of the lab objects' scene bodies, held in constants (src/task_config.py, M869). A lookup with one of them (model.body(BEAKER_BODY)) is the same read as a lookup
# with the literal name ("task_beaker"), so it is scanned the same way. (Closes the blind spot found in the Dec 22 diagnosis: the scan saw only literal names.)
OBJECT_NAME_CONSTANTS = {"BEAKER_BODY", "HOTPLATE_BODY", "BENCH_BODY"}
# The oracle door (door 3): every public function of this module reads the simulator's truth for the success check or for logs. A call of one from a module that is not a
# door is a read of simulator state, however the function was imported (directly, under another name, through a module that re-exports it, or as oracle.NAME).
ORACLE_DOOR = "src/oracle.py"


def _base_name(node):
    """The last identifier of an attribute's base: "data" for data, self.data and d.xx; "" when there is none."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    return ""


def _is_data_attr(attr):
    return attr in DATA_ATTRS or attr.startswith(DATA_PREFIXES)


def _code_lines(src):
    """The source lines of a module, each stripped and without its trailing comment (so an edited comment does not unpin an approval)."""
    lines = src.splitlines()
    cut = {}
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type == tokenize.COMMENT:
            cut[tok.start[0]] = tok.start[1]
    return [(ln[:cut[i + 1]] if (i + 1) in cut else ln).strip() for i, ln in enumerate(lines)]


def _scopes(tree):
    """[(first line, last line, qualified name)] of every class and function in a module ("Class.method", "outer.inner")."""
    out = []

    def visit(node, chain):
        for ch in ast.iter_child_nodes(node):
            if isinstance(ch, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                q = chain + [ch.name]
                out.append((ch.lineno, ch.end_lineno, ".".join(q)))
                visit(ch, q)
            else:
                visit(ch, chain)
    visit(tree, [])
    return out


def _scope_at(scopes, line):
    """The qualified name of the innermost class or function that holds the line, "<module>" outside any."""
    best = None
    for start, end, name in scopes:
        if start <= line <= end and (best is None or start >= best[0]):
            best = (start, end, name)
    return best[2] if best else "<module>"


def _dotted(rel, level=0, module=None):
    """The dotted module name of a file ("src/oracle.py" -> "src.oracle"), or of the module an import names (`module`, with its relative `level`, seen from file `rel`)."""
    parts = rel[:-3].split("/")
    if level == 0:
        return module if module else ".".join(parts[:-1] if parts[-1] == "__init__" else parts)
    return ".".join(parts[:-level] + ([module] if module else []))


_ORACLE_INFO = {}


def oracle_info():
    """(the oracle door's public function names, {dotted module: {name it exposes: oracle function}}): the second part lists the modules that import oracle-door functions
    (and so re-export them to the modules that import from them)."""
    if _ORACLE_INFO:
        return _ORACLE_INFO["v"]
    names = {n.name for n in ast.parse((ROOT / ORACLE_DOOR).read_text()).body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and not n.name.startswith("_")}
    reexports = {}
    for path in sorted(SRC.rglob("*.py")):
        rel = path.relative_to(ROOT).as_posix()
        if "__pycache__" in rel:
            continue
        for node in ast.walk(ast.parse(path.read_text(), filename=rel)):
            if isinstance(node, ast.ImportFrom) and _dotted(rel, node.level, node.module) == "src.oracle":
                for a in node.names:
                    if a.name in names:
                        reexports.setdefault(_dotted(rel), {})[a.asname or a.name] = a.name
    _ORACLE_INFO["v"] = (names, reexports)
    return _ORACLE_INFO["v"]


def _oracle_aliases(tree, rel):
    """For one module: ({local name: oracle function} for the oracle-door functions it imported, {local names of the oracle module itself})."""
    names, reexports = oracle_info()
    funcs, mods = {}, {"oracle"}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            src_mod = _dotted(rel, node.level, node.module)
            for a in node.names:
                if src_mod == "src.oracle" and a.name in names:
                    funcs[a.asname or a.name] = a.name
                elif a.name in reexports.get(src_mod, {}):
                    funcs[a.asname or a.name] = reexports[src_mod][a.name]
                elif a.name == "oracle" and src_mod in ("src", ""):
                    mods.add(a.asname or a.name)
        elif isinstance(node, ast.Import):
            for a in node.names:
                if a.name == "src.oracle" and a.asname:
                    mods.add(a.asname)
    return funcs, mods


def scan_module(path):
    """Lists the reads of simulator state in one module: (line, kind, text, function, code), the function being the qualified name of the def that holds the read and the code
    being the stripped source line without its comment, so an approval names the read by its text and place and not by a line number."""
    src = path.read_text()
    tree = ast.parse(src, filename=str(path))
    lines = _code_lines(src)
    scopes = _scopes(tree)
    rel = path.relative_to(ROOT).as_posix()
    oracle_names, _ = oracle_info()
    o_funcs, o_mods = _oracle_aliases(tree, rel)
    const_names = set(OBJECT_NAME_CONSTANTS)                  # the constants, and the names this module imports them under (from src.task_config import BEAKER_BODY as X)
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            const_names |= {a.asname for a in node.names if a.asname and a.name in OBJECT_NAME_CONSTANTS}
    raw = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            base = _base_name(node.value)
            if base in DATA_NAMES and _is_data_attr(node.attr):
                raw.append((node.lineno, "sim state", f"{base}.{node.attr}"))
            elif base in MODEL_NAMES and (node.attr.startswith(MODEL_ATTR_PREFIXES) or node.attr in MODEL_ATTRS):
                raw.append((node.lineno, "model geometry", f"{base}.{node.attr}"))
            elif node.attr == "enable_segmentation_rendering":
                raw.append((node.lineno, "segmentation render", node.attr))
        elif isinstance(node, ast.Call):
            f = node.func
            arg0 = node.args[0] if node.args else None
            if isinstance(f, ast.Attribute) and f.attr in LOOKUP_METHODS and _base_name(f.value) in (DATA_NAMES | MODEL_NAMES | {"self"}) and arg0 is not None \
                    and isinstance(arg0, ast.Constant) and isinstance(arg0.value, str):
                raw.append((node.lineno, "name lookup", f"{_base_name(f.value)}.{f.attr}({arg0.value!r})"))
            elif isinstance(f, ast.Attribute) and f.attr in LOOKUP_METHODS and _base_name(f.value) in (DATA_NAMES | MODEL_NAMES | {"self"}) and arg0 is not None \
                    and _base_name(arg0) in const_names:
                raw.append((node.lineno, "name lookup", f"{_base_name(f.value)}.{f.attr}({_base_name(arg0)})"))      # a lab object's body name held in a constant
            elif (isinstance(f, ast.Attribute) and f.attr in LOOKUP_FUNCS) or (isinstance(f, ast.Name) and f.id in LOOKUP_FUNCS):
                raw.append((node.lineno, "name lookup", (f.attr if isinstance(f, ast.Attribute) else f.id) + "(...)"))
            elif (isinstance(f, ast.Attribute) and f.attr == "MjData") or (isinstance(f, ast.Name) and f.id == "MjData"):
                raw.append((node.lineno, "MjData copy", "MjData(...)"))
            elif (isinstance(f, ast.Attribute) and f.attr == "mj_copyData") or (isinstance(f, ast.Name) and f.id == "mj_copyData"):
                raw.append((node.lineno, "MjData copy", "mj_copyData(...)"))
            if isinstance(f, ast.Name) and f.id in o_funcs:
                raw.append((node.lineno, "oracle door call", f"oracle door: {o_funcs[f.id]}(...)"))
            elif isinstance(f, ast.Attribute) and f.attr in oracle_names and _base_name(f.value) in o_mods:
                raw.append((node.lineno, "oracle door call", f"oracle door: {f.attr}(...)"))
            for kw in node.keywords:
                if kw.arg == "segmentation" and isinstance(kw.value, ast.Constant) and kw.value.value is True:
                    raw.append((node.lineno, "segmentation render", "segmentation=True"))
    return [(line, kind, text, _scope_at(scopes, line), lines[line - 1]) for line, kind, text in raw]


def scan_all():
    """Scans src/ and returns {relative path: [(line, kind, text, function, code)]} for the non-door modules and the door modules alike (doors listed with their reads)."""
    found = {}
    for path in sorted(SRC.rglob("*.py")):
        rel = path.relative_to(ROOT).as_posix()
        if "__pycache__" in rel:
            continue
        reads = scan_module(path)
        if reads:
            found[rel] = reads
    return found


def scan_standin(path):
    """Lists the calls of the stand-in helpers in one module: (line, name, function, code), sorted by line. Only ast.Call counts, not definitions.
    `from X import NAME as ALIAS` makes calls of ALIAS count as NAME."""
    src = path.read_text()
    tree = ast.parse(src, filename=str(path))
    lines = _code_lines(src)
    scopes = _scopes(tree)
    aliases = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            for a in node.names:
                if a.asname and a.name in STANDIN_CALLS:
                    aliases[a.asname] = a.name
    out = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        f = node.func
        if isinstance(f, ast.Name):
            name = aliases.get(f.id, f.id)
        elif isinstance(f, ast.Attribute):
            name = f.attr
        else:
            continue
        if name in STANDIN_CALLS:
            out.append((node.lineno, name, _scope_at(scopes, node.lineno), lines[node.lineno - 1]))
    return sorted(out)


def scan_standin_all():
    """Returns {relative path: [(line, name, function, code)]} for every src/ module with a stand-in call (the STANDIN_HOME modules are skipped)."""
    found = {}
    for path in sorted(SRC.rglob("*.py")):
        rel = path.relative_to(ROOT).as_posix()
        if "__pycache__" in rel or rel in STANDIN_HOME:
            continue
        calls = scan_standin(path)
        if calls:
            found[rel] = calls
    return found


def unscanned_call_present(rel, func, code):
    """True when the file has a `.body(...)` call with a variable (not a literal name) in function `func` on a line reading `code`, the read KNOWN_UNSCANNED lists."""
    src = (ROOT / rel).read_text()
    tree = ast.parse(src, filename=rel)
    lines, scopes = _code_lines(src), _scopes(tree)
    return any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "body" and n.args and not isinstance(n.args[0], ast.Constant)
               and _scope_at(scopes, n.lineno) == func and lines[n.lineno - 1] == code for n in ast.walk(tree))


def match_approvals(entries, reads, key_of):
    """Matches reads against approvals keyed (function, code text, what). Each approval covers `count` reads and no more: a further read with the same key (a second copy of an
    approved read) is not covered. Returns (matched approval rows, reads left over, stale messages for approvals that found fewer reads than they list)."""
    slots = {}
    for entry in entries:
        slots[(entry[0], entry[1], entry[2])] = [entry, 0]
    matched, left = [], []
    for r in reads:
        slot = slots.get(key_of(r))
        if slot is not None and slot[1] < slot[0][-1]:
            slot[1] += 1
            matched.append(slot[0])
        else:
            left.append(r)
    stale = [f"approved read listed {s[0][-1]}, found {s[1]}: in {key[0]}: {key[1]!r} ({key[2]})" for key, s in slots.items() if s[1] < s[0][-1]]
    return matched, left, stale


def main(argv):
    found = scan_all()
    stale = []
    labelled = {}
    for rel, entries in APPROVED_READS.items():
        matched, found[rel], stale_rel = match_approvals(entries, found.get(rel, []), lambda r: (r[3], r[4], r[2]))
        stale += [f"{rel}: {m}" for m in stale_rel]
        for e in matched:
            labelled[e[3]] = labelled.get(e[3], 0) + 1
    open_reads = {rel: reads for rel, reads in found.items() if reads and rel not in ALLOWED_DOORS and rel not in ALLOWED_CATEGORIES}
    allowed_reads = {rel: reads for rel, reads in found.items() if rel in ALLOWED_CATEGORIES}
    print('  INFO  approved reads (not open): ' + ', '.join(f'{k} {v}' for k, v in sorted(labelled.items())))
    standin_found = scan_standin_all()
    if "--print-standin" in argv:
        for rel, calls in sorted(standin_found.items()):
            for line, name, func, code in calls:
                print(f"    {rel}:{line}: {name} in {func}: {code}")
        print(f"stand-in calls: {sum(len(c) for c in standin_found.values())} call(s) in {len(standin_found)} module(s)")
        return True
    if "--print-counts" in argv:
        for rel in sorted(open_reads):
            print(f"    {rel!r}: ({len(open_reads[rel])}, ''),   # {sorted({k for _, k, *_ in open_reads[rel]})}")
        print(f"files {len(open_reads)}, reads {sum(len(v) for v in open_reads.values())}; door modules with reads: {sorted(r for r in found if r in ALLOWED_DOORS)}")
        return True
    if "--print-open" in argv:
        for rel in sorted(open_reads):
            for line, kind, text, func, code in open_reads[rel]:
                print(f"    {rel}:{line}: [{kind}] {text} in {func}: {code}")
        return True
    fails = []
    for rel, reads in sorted(open_reads.items()):
        listed = KNOWN_OPEN.get(rel)
        if listed is None:
            fails.append(f"{rel}: {len(reads)} read(s) of simulator state, not listed; first at line {reads[0][0]} in {reads[0][3]} ({reads[0][2]})")
        elif listed[0] != len(reads):
            stale.append(f"{rel}: listed {listed[0]}, found {len(reads)}")
    for rel in sorted(KNOWN_OPEN):
        if rel not in open_reads:
            stale.append(f"{rel}: listed but no reads found (remove the entry)")
    for rel in sorted(ROBOT_CODE_NO_SIMULATOR_READS):
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: robot-code module listed but missing")
        if rel in ALLOWED_DOORS or rel in ALLOWED_CATEGORIES or rel in KNOWN_OPEN or rel in APPROVED_READS:
            stale.append(f"{rel}: listed as robot code and also as a door, an allowed category, known open or approved")
        if found.get(rel):
            fails.append(f"{rel}: robot code with {len(found[rel])} read(s) of simulator state (first at line {found[rel][0][0]})")
    print(f"  INFO  robot code with no simulator reads: {', '.join(sorted(ROBOT_CODE_NO_SIMULATOR_READS))}: "
          f"{sum(len(found.get(rel, [])) for rel in ROBOT_CODE_NO_SIMULATOR_READS)} read(s)")
    for rel in sorted(ALLOWED_DOORS):
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: door module listed but missing")
    for rel in sorted(ALLOWED_CATEGORIES):
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: allowed-category module listed but missing")
        if rel in KNOWN_OPEN:
            stale.append(f"{rel}: listed both as known open and as an allowed category")
        if rel not in found:
            stale.append(f"{rel}: allowed category listed but no reads found (remove the entry)")
    n_reads = sum(len(v) for v in open_reads.values())
    n_open = sum(v[0] for v in KNOWN_OPEN.values())
    print(f"  INFO  {len(open_reads)} module(s) outside the doors read simulator state: {n_reads} read(s), {n_open} listed as known open")
    for cat in sorted({c for c, _ in ALLOWED_CATEGORIES.values()}):
        mods = [rel for rel, (c, _) in ALLOWED_CATEGORIES.items() if c == cat]
        n_cat = sum(len(allowed_reads.get(rel, [])) for rel in mods)
        print(f"  INFO  allowed category {cat}: {len(mods)} module(s), {n_cat} read(s): {', '.join(rel[4:] for rel in sorted(mods))}")
    print(f"  INFO  door modules: {', '.join(sorted(ALLOWED_DOORS))}")
    # the object-name constants must still exist (the lookup scan keys on them), and the oracle door must exist
    tc = ast.parse((SRC / "task_config.py").read_text())
    defined = {t.id for n in tc.body if isinstance(n, ast.Assign) for t in n.targets if isinstance(t, ast.Name)}
    for name in sorted(OBJECT_NAME_CONSTANTS - defined):
        stale.append(f"src/task_config.py: object-name constant {name} is listed in OBJECT_NAME_CONSTANTS but not defined (remove or fix the entry)")
    if not (ROOT / ORACLE_DOOR).exists():
        stale.append(f"{ORACLE_DOOR}: the oracle door is missing")
    standin_labels = {}
    for rel, calls in standin_found.items():
        matched, left, stale_rel = match_approvals(KNOWN_STANDIN.get(rel, []), calls, lambda c: (c[2], c[3], c[1]))
        for e in matched:
            standin_labels[e[3]] = standin_labels.get(e[3], 0) + 1
        for c in left:
            fails.append(f"{rel}:{c[0]}: stand-in call {c[1]} in {c[2]} not in KNOWN_STANDIN (or a further copy of a listed one): {c[3]}")
            standin_labels["UNLISTED"] = standin_labels.get("UNLISTED", 0) + 1
    for rel, entries in sorted(KNOWN_STANDIN.items()):
        if rel in STANDIN_HOME:
            stale.append(f"{rel}: listed in KNOWN_STANDIN and in STANDIN_HOME (remove the entry)")
            continue
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: stand-in module listed but missing")
            continue
        _, _, stale_rel = match_approvals(entries, standin_found.get(rel, []), lambda c: (c[2], c[3], c[1]))
        stale += [f"{rel}: stand-in {m}" for m in stale_rel]
    n_standin = sum(len(c) for c in standin_found.values())
    print(f"  INFO  stand-in helper calls (base_yaw, robot_base_pose, make_sim_world_model, SimGroundTruthSource, simulated_drive_velocity): {n_standin} call(s) in "
          f"{len(standin_found)} module(s), labelled: " + ', '.join(f'{k} {v}' for k, v in sorted(standin_labels.items())))
    for rel, entries in sorted(KNOWN_UNSCANNED.items()):
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: unscanned read listed but module missing")
            continue
        for func, code, what, _ in entries:
            if not unscanned_call_present(rel, func, code):
                stale.append(f"{rel}: KNOWN_UNSCANNED entry '{what}' has no variable-name .body() call in {func} on the line {code!r} (remove or fix the entry)")
    print(f"  INFO  KNOWN_UNSCANNED: {sum(len(v) for v in KNOWN_UNSCANNED.values())} read(s) listed by hand: "
          + ', '.join(f"{rel[4:]} in {func}" for rel, entries in sorted(KNOWN_UNSCANNED.items()) for func, *_ in entries))
    ok = not fails and not stale
    print(f"  {'PASS' if not fails else 'FAIL'}  no unlisted read of simulator state outside the doors" + ("" if not fails else "; " + " | ".join(fails)))
    print(f"  {'PASS' if not stale else 'FAIL'}  the known-open counts match the code" + ("" if not stale else "; " + " | ".join(stale)))
    return ok


if __name__ == "__main__":
    sys.exit(0 if main(sys.argv[1:]) else 1)
