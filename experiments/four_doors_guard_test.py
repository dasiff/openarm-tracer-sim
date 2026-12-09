"""Guard of the four-doors rule (DECIDED 2026-12-02, task aa62, Part 6): the runtime modules read the robot's own state only through the sensors, the
world model, the oracle or the map. A fast static test: no simulation, no MuJoCo run.

    python experiments/four_doors_guard_test.py [--print-counts]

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
  * a segmentation render: enable_segmentation_rendering, or a segmentation=True keyword;
  * a new MjData made from a live state: mujoco.MjData(...) with an argument, or mj_copyData(...). MjData(model) with only the model is a blank
    scratch and is counted in the same way (a scratch is only allowed in a door module, see scratch_state).
EXCEPTIONS (one place): KNOWN_OPEN below lists, per module, how many reads are still open and why. The count must match exactly: a new read
fails the test, and so does a removed read (lower the number then). The aim is zero; each entry says what it is and what replaces it.
"""

import ast
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
SRC = ROOT / "src"

# The doors: their modules are allowed to read simulator state (each says why in its docstring; the labels are the four-doors names).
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

# KNOWN OPEN reads: module -> (count, reason). A module not listed must have zero reads. The count must match exactly.
# ROBOT MODEL (task aa62 Part 3, David's rule 2026-12-06): model geometry and name lookups that describe the robot's OWN parts (its base, arms, hands, fingers, pedestal,
# battery, wheels and actuators), read per line with a one-line reason. Only the geometry and name-lookup reads on the listed line are exempt; a line that also reads the
# bench, the hotplate, the beaker or any other fixture or object stays listed in KNOWN_OPEN. A listed line with no such read fails the test (stale).
GEOMETRY_KINDS = {"model geometry", "name lookup"}
ROBOT_MODEL = {
    'src/bench_stance.py': {178: "base_link, the robot's root body", 188: "the geoms of the robot's own subtree (under base_link)"},
    'src/control_loop.py': {415: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 448: "base_link, the robot's root body (base body id for the base velocity)"},
    'src/elbow_clearance_log.py': {40: "the arm links' geoms (openarm_<side>_<link>), the robot's own parts"},
    'src/full_check.py': {91: "base_link, the robot's root body", 105: "the geoms under base_link, the robot's own parts"},
    'src/ghost_robot.py': {26: "base_link, the robot's root body (default root_name)", 58: "the bodies below base_link, the robot's own parts"},
    'src/gravity_ff.py': {85: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 86: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 69: "the arm's own body names (openarm_<side>_<link>)", 72: "the mass of the robot's arm bodies (the gravity feedforward's own list)",
                          73: "the mass of the robot's arm bodies (the gravity feedforward's own list)", 93: "the robot's arm actuators (<side>_joint<i>_ctrl)",
                          94: "the robot's gripper actuator (<side>_gripper_ctrl)"},
    'src/gripper_geometry.py': {88: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 73: "the collision geoms of the robot's finger body"},
    'src/home_clearance_map.py': {256: "the robot's hand tool-centre body (openarm_left_hand_tcp)"},
    'src/nav_footprint.py': {38: "base_link, the robot's root body", 71: "base_link, the robot's root body"},
    'src/pedestal.py': {46: "the pedestal joint's body (the robot's pedestal)", 53: "the masses of the robot's pedestal and arm bodies (carried mass)"},
    'src/robot_helpers.py': {84: "the robot's body membership (base_link subtree)", 86: "the finger body names (openarm fingers)"},
    'src/safety_filter/arm_conversion.py': {61: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 56: "the robot's body ids (openarm_<side>_link7 and openarm_body_link0)"},
    'src/safety_filter/shapes.py': {143: "the robot body frames from the robot specs", 147: "the robot body ends from the robot specs",
                                    163: "the robot's joint by name (the filter's own joint table)", 219: "the robot body names of the capsule and box ends (robot specs)",
                                    273: "openarm_<side>_link7, the robot's hand body"},
    'src/safety_filter/tick.py': {61: "the robot's body by name (joints per arm, the filter's own count)"},
    'src/stance_checks.py': {95: "base_link, the robot's root body", 106: "the geoms under base_link, the robot's own parts",
                             192: "base_link, the robot's root body", 201: "the body names of the openarm_ geoms (the arm under test)",
                             202: "the openarm_ geoms in group 3 (the arm under test)"},
    'src/stance_finder.py': {71: "base_link, the robot's root body", 72: "the geom body names, to pick the robot's own parts",
                             73: "the robot's collidable parts (openarm_body_link0 and openarm_ bodies)", 112: "base_link and openarm_body_link0 (the robot's root and torso)",
                             124: "the battery pack (the robot's own body)"},
    'src/teleop_source.py': {246: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 247: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 241: "the robot's arm actuators (<side>_joint<i>_ctrl)"},
    'src/usable_edges.py': {44: "base_link, the robot's root body", 47: "the geom names, to pick the base's own geoms (base_link_geom and the base prefix)",
                            50: "the base's own geoms (body is the robot's root)"},
    'src/staging_source.py': {500: "base_link, the robot's root body", 521: "the robot base's bodies (base_names)",
                              522: "the arm geoms (openarm_ bodies, group 3, both arms)"},
    'src/arm_collision.py': {95: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
    'src/grasp_rules.py': {110: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
    'src/keyboard_source.py': {111: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
    'src/mink_arm.py': {93: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
    'src/safety_filter/robot_model.py': {75: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
    'src/task_beaker_hotplate.py': {325: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
}

KNOWN_OPEN = {'src/arm_collision.py': (3, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/bench_stance.py': (1, 'stance/nav: unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/full_check.py': (11, 'stance/nav: cheating, unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/furniture_map.py': (8, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/home_clearance_map.py': (5, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/nav_footprint.py': (6, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/staging_source.py': (12, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/stance_checks.py': (15, 'stance/nav: cheating read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/stance_passes.py': (1, 'stance/nav: unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/task_beaker_hotplate.py': (10,
                                 'stance/nav (legacy plate_top_z, view_points: DEPRECATED, callers in stance/nav): cheating read(s) left open (see '
                                 'docs/reports/*_audit_closeout.md and the handoff)'),
 'src/task_points.py': (4, 'stance/nav: unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)'),
 'src/world_collision.py': (7, 'stance/nav: unsure read(s) left open (see docs/reports/*_audit_closeout.md and the handoff)')}


# Per-read labels (task aa62 closeout, Dec 8): (line, read text) -> (label, reason). A labelled read is NOT open. Labels: SENSORS, ROBOT MODEL, SCRATCH, ORACLE,
# SIMULATOR TOOLS (not cheating); WORLD MODEL (the base pose through the world model, decision 1); NAME ONLY (object name as identity only, decision 2);
# ALLOWED TO CHEAT (VLA stand-in, decision 6); WORLD MODEL STAND-IN FILL (setup fills the world model with the simulator's truth until perception exists;
# episode_start.py:139, David Dec 8). Every label must match a read in the code (checked in main).
LABELS = {'src/self_orientation.py': {(275, 'MjData(...)'): ('ROBOT MODEL', 'a private MjData copy of the robot model (never the running simulation), for the home sweep radius'),
                        (276, "model.body('base_link')"): ('ROBOT MODEL', "base_link, the robot's root body (the turning centre)"),
                        (278, 'd.qpos'): ('ROBOT MODEL', "sets the base's free joint on the private copy (the base at the origin, at its rest height)"),
                        (278, "model.joint('base_float')"): ('ROBOT MODEL', "name lookup of the base's free joint"),
                        (279, 'd.qpos'): ('ROBOT MODEL', 'sets the pedestal joint to its task pose on the private copy (TASK_CFG pedestal_q)'),
                        (279, "model.joint('pedestal_joint')"): ('ROBOT MODEL', 'name lookup of the pedestal joint'),
                        (283, 'd.qpos'): ('ROBOT MODEL', 'sets the arms to their home pose on the private copy (TASK_CFG home_q_left and home_q_right)'),
                        (285, 'd.xpos'): ('ROBOT MODEL', "forward kinematics of the private copy at the home pose: the robot's own part positions"),
                        (290, 'model.geom_bodyid'): ('ROBOT MODEL', "the robot's own geoms (the base subtree)"),
                        (292, 'model.geom_type'): ('ROBOT MODEL', "the robot's own geom types (mesh, box, other)"),
                        (295, 'd.geom_xmat'): ('ROBOT MODEL', "the robot's own geom orientations at the home pose (private copy)"),
                        (296, 'mj_id2name(...)'): ('ROBOT MODEL', 'geom name lookup, for the label of the limiting geom'),
                        (299, 'model.geom_dataid'): ('ROBOT MODEL', 'the mesh id of a robot geom'),
                        (301, 'd.geom_xpos'): ('ROBOT MODEL', "the robot's own mesh geom positions at the home pose (private copy)"),
                        (304, 'model.geom_size'): ('ROBOT MODEL', "the robot's own box half sizes"),
                        (306, 'd.geom_xpos'): ('ROBOT MODEL', "the robot's own box centres at the home pose (private copy)"),
                        (309, 'd.geom_xpos'): ('ROBOT MODEL', "the robot's own other geom centres at the home pose (private copy)"),
                        (310, 'model.geom_rbound'): ('ROBOT MODEL', "the robot's own geom bounding radius"),
                        (325, 'model.geom_quat'): ('ROBOT MODEL', "the chassis geom orientation (base_link_geom: the robot's own footprint)"),
                        (328, 'model.geom_aabb'): ('ROBOT MODEL', "the chassis geom box (base_link_geom: the robot's own footprint)"),
                        (328, 'model.geom_pos'): ('ROBOT MODEL', "the chassis geom position (base_link_geom: the robot's own footprint)")},
 'src/episode_start.py': {(139, "data.site('beaker_base')"): ('WORLD MODEL STAND-IN FILL',
                                                'Setup fills the world model with the simulator truth (the beaker base height, the task heights) until perception exists. '
                                                'Not a robot decision reading the simulator.')},
          'src/arm_collision.py': {(85, 'MjData(...)'): ('SCRATCH',
                                                'Fresh MjData built from a copy of the check’s own model, not from live data, with only the robot’s '
                                                'parts placed at the candidate pose.'),
                          (84, 'm.geom_margin'): ('SCRATCH',
                                                  'Writes the filter copy’s contact margin from the caller’s configured margin; no world state is '
                                                  'read.'),
                          (87, 'd.qpos'): ('SCRATCH', 'Base pose is the candidate stance the caller passes (or the origin), not the true base pose.'),
                          (90, 'd.qpos'): ('SENSORS', 'Pedestal joints are set to the stance’s commanded pedestal value.'),
                          (92, 'd.qpos'): ('SENSORS', 'The other arm is held at the configured home pose, a commanded value.'),
                          (112, 'd.qpos'): ('SENSORS', 'Sets the robot’s own candidate joint vector (IK output) into the filter copy.'),
                          (82, 'm.geom_contype'): ('SCRATCH',
                                                   'Zeroes the copy’s contact type for every geom that is not a robot part or a chosen bench geom, '
                                                   'so objects are left out of the filter.'),
                          (83, 'm.geom_conaffinity'): ('SCRATCH',
                                                       'Zeroes the copy’s contact affinity for every geom that is not a robot part or a chosen bench '
                                                       'geom, so objects are left out of the filter.'),
                          (95, 'd.qpos'): ('ROBOT MODEL',
                                           'Finger opening is the robot’s own finger joint limit from the model file, or the configured '
                                           'finger_open.'),
                          (67, 'm.geom_bodyid'): ('ROBOT MODEL',
                                                  'Body names are used only to classify the arm’s own links and the other robot parts, never bench '
                                                  'or objects.'),
                          (68, 'm.geom_contype'): ('ROBOT MODEL',
                                                   'Collision flags of all geoms are read, but only geoms named as robot parts are kept in moving or '
                                                   'static (objects are excluded).'),
                          (68, 'm.geom_conaffinity'): ('ROBOT MODEL',
                                                       'Collision flags of all geoms are read, but only geoms named as robot parts are kept in '
                                                       'moving or static (objects are excluded).')},
 'src/arm_kinematics.py': {(55, 'model.jnt_pos'): ('ROBOT MODEL',
                                                   'hinge joint offsets of the robot’s own openarm_<side> bodies (an assert on the model file); a '
                                                   'fixed robot description with no world data.'),
                           (56, 'model.jnt_axis'): ('ROBOT MODEL',
                                                    'hinge axes of the robot’s own openarm_<side> joints from the model file; a fixed robot '
                                                    'description with no world data.'),
                           (57, 'model.body_quat'): ('ROBOT MODEL',
                                                     'body orientations of the robot’s own arm links from the model file; a fixed robot description '
                                                     'with no world data.'),
                           (57, 'model.body_pos'): ('ROBOT MODEL',
                                                    'body offsets of the robot’s own arm links from the model file; a fixed robot description with '
                                                    'no world data.')},
 'src/bench_stance.py': {(78, 'MjData(...)'): ('SCRATCH', 'Fresh MjData copy of the model file, used only for the robot’s own camera kinematics.'),
                         (79, "model.body('base_link')"): ('ROBOT MODEL', 'Name lookups of the robot’s own base link and its eagle camera.'),
                         (189, 'model.geom_rgba'): ('SCRATCH',
                                                    'Render-only copy of colours used to hide non-robot geoms; the scene-render question is on the '
                                                    '195 row.'),
                         (83, 'd.qpos'): ('SENSORS', 'Sets the pedestal joint to the commanded stage value.'),
                         (86, 'd.xpos'): ('SENSORS',
                                          'Base link pose from the fresh copy’s kinematics, used only relative to the camera (the robot’s own sensor '
                                          'mount).'),
                         (86, 'd.xmat'): ('SENSORS',
                                          'Base link orientation from the fresh copy’s kinematics, used only relative to the camera (the robot’s own '
                                          'sensor mount).'),
                         (87, 'd.cam_xpos'): ('SENSORS',
                                              'The eagle camera is fixed to the torso, so its pose follows from the robot’s own kinematics.'),
                         (88, 'd.cam_xmat'): ('SENSORS',
                                              'The eagle camera is fixed to the torso, so its orientation follows from the robot’s own kinematics.'),
                         (169, 'model.cam_pos'): ('ROBOT MODEL', 'The eagle camera mount from the robot’s model, used only to name the cache file.'),
                         (169, 'model.cam_quat'): ('ROBOT MODEL',
                                                   'The eagle camera mount from the robot’s model, used only to name the cache file.')},
 'src/control_loop.py': {(387, 'mj_name2id(...)'): ('ROBOT MODEL',
                                                    'Looks up the robot’s own actuators (wheel motors, arms, grippers, pedestal) by name.'),
                         (435, 'data.qvel'): ('SENSORS',
                                              'The velocities are read through rs.joint_velocities (the encoders); the flagged name is the kinematic '
                                              'scratch being written.'),
                         (702, 'data.xpos'): ('SCRATCH',
                                              'pad_point reads the kinematic scratch built from sensed joints and the world-model base, not the live '
                                              'MjData.'),
                         (702, 'data.xmat'): ('SCRATCH',
                                              'pad_point reads the kinematic scratch built from sensed joints and the world-model base, not the live '
                                              'MjData.')},
 'src/eagle_view.py': {(37, 'data.cam_xpos'): ('SCRATCH',
                                               'view_margins is called only on the stance checks’ scratch state (stance_checks.py:302); the camera '
                                               'is fixed to the robot’s torso.'),
                       (37, 'data.cam_xmat'): ('SCRATCH',
                                               'view_margins is called only on the stance checks’ scratch state (stance_checks.py:302); the camera '
                                               'is fixed to the robot’s torso.')},
 'src/elbow_clearance_log.py': {(32, 'model.geom_bodyid'): ('ORACLE',
                                                            'Selects bench geoms from the model file for a logged gap and contact record that no '
                                                            'robot decision reads.'),
                                (32, "model.body('bench')"): ('ORACLE', 'Looks up the bench body for the logged gap and contact record only.'),
                                (32, 'model.geom_contype'): ('ORACLE',
                                                             'Collision flags select the logged bench geoms only; the record is written to JSON.'),
                                (32, 'model.geom_conaffinity'): ('ORACLE',
                                                                 'Collision flags select the logged bench geoms only; the record is written to '
                                                                 'JSON.')},
 'src/elbow_guard.py': {(43, 'MjData(...)'): ('SCRATCH',
                                              'The guard’s own scratch, fed the sense_kin() qpos by control_loop.py:518, not the live state.'),
                        (61, 'd.qpos'): ('SCRATCH', 'Copies the qpos that control_loop.py:518 passes in from the sense_kin() scratch.'),
                        (62, 'd.qpos'): ('SCRATCH', 'Writes the pedestal command into the sense_kin() scratch copy.'),
                        (63, 'd.qpos'): ('SCRATCH', 'Writes the candidate arm joints into the sense_kin() scratch copy.'),
                        (65, 'd.xanchor'): ('SCRATCH',
                                            'The elbow joint centre is kinematics of the scratch (sensed joints and world-model base), not the live '
                                            'state.')},
 'src/full_check.py': {(666, 'MjData(...)'): ('ORACLE',
                                              'Snapshot of the check’s own scene data (not the live simulation) written only to the failure log and '
                                              'used to restore state after logged diagnostic re-'),
                       (667, 'mj_copyData(...)'): ('ORACLE',
                                                   'Snapshot of the check’s own scene data (not the live simulation) written only to the failure log '
                                                   'and used to restore state after logged diagnostic re-'),
                       (673, 'mj_copyData(...)'): ('ORACLE',
                                                   'Restores the check’s own scene copy after logged diagnostic group re-runs; the answer is already '
                                                   'cached and returned before this runs.'),
                       (101, "m.body('task_beaker')"): ('NAME ONLY',
                                                        'object name used only as identity (decision 2, Dec 8): no position, shape or state'),
                       (120, 'd.qpos'): ('SCRATCH',
                                         'Writes the candidate stance (the robot’s own planned base pose) into the check’s scratch copy before its '
                                         'clearance tests; reads no true pose.'),
                       (123, 'd.qvel'): ('SCRATCH', 'Writes zeros into the scratch copy so each check starts from rest; no world state is read.'),
                       (124, 'd.qacc'): ('SCRATCH', 'Writes zeros into the scratch copy’s accelerations; no world state is read.'),
                       (125, 'd.qacc_warmstart'): ('SCRATCH',
                                                   'Writes zeros into the scratch copy’s warm-start accelerations; no world state is read.'),
                       (156, 'd.qpos'): ('SCRATCH',
                                         'Writes the robot’s own commanded home pose (TASK_CFG home_q_left) into the scratch copy; no true state is '
                                         'read.'),
                       (401, "model.body('task_hotplate')"): ('NAME ONLY',
                                                              'object name used only as identity (decision 2, Dec 8): no position, shape or state'),
                       (686, "model.body('task_hotplate')"): ('ORACLE',
                                                              'Name lookup used only to write the hotplate’s pose into the failure log record.'),
                       (122, 'd.qpos'): ('SCRATCH',
                                         'Writes the candidate pedestal command (the robot’s own planned value) into the scratch copy; no true state '
                                         'is read.'),
                       (146, 'd.qpos'): ('SCRATCH',
                                         'Writes candidate joint vectors (the robot’s own IK solutions) into the scratch copy; no true state is '
                                         'read.'),
                       (331, "m.joint('task_beaker_free')"): ('SCRATCH',
                                                              'Index of the beaker’s free joint into the scratch state built from the world model '
                                                              '(sync), not into the live simulation.'),
                       (382, 'm.geom_rbound'): ('SCRATCH',
                                                'Writes the bounding radius of a slot geom sized from the world model’s unknown-object outline into '
                                                'the check’s own model.'),
                       (111, 'd.qpos'): ('SCRATCH', 'Writes the robot’s own commanded home joints into the scratch copy; no true state is read.'),
                       (113, 'd.qpos'): ('SCRATCH',
                                         'Writes the robot’s own commanded finger opening (STAGING_CFG) into the scratch copy; no true state is '
                                         'read.'),
                       (377, 'm.geom_pos'): ('SCRATCH',
                                             'Places an unknown-object slot from the world model’s outline centre; the value comes from the world '
                                             'model, not the live simulation.'),
                       (378, 'm.geom_size'): ('SCRATCH', 'Sizes an unknown-object slot from the world model’s outline and height range.'),
                       (379, 'm.geom_rgba'): ('SCRATCH', 'Sets the alpha of a used slot to 1; a render setting with no pose or shape truth read.'),
                       (692, 'model.body_pos'): ('ORACLE', 'Writes the hotplate’s model-file body position into the failure log record only.'),
                       (381, 'm.geom_pos'): ('SCRATCH', 'Parks unused slot geoms at a constant position, invisible; no world state is read.'),
                       (381, 'm.geom_size'): ('SCRATCH', 'Parks unused slot geoms with a constant size; no world state is read.'),
                       (381, 'm.geom_rgba'): ('SCRATCH', 'Parks unused slot geoms with alpha 0; no world state is read.'),
                       (382, 'm.geom_size'): ('SCRATCH', 'Reads the size of a slot geom that was itself sized from the world model’s outline.'),
                       (100, 'm.geom_bodyid'): ('ROBOT MODEL',
                                                'Reads the body names of geoms to pick the robot’s own hand and openarm_left links; robot names '
                                                'only.')},
 'src/furniture_map.py': {(87, 'data.xpos'): ('ROBOT MODEL',
                                              'Base frame of the robot’s own base_link in a private zero-pedestal kinematics copy made in '
                                              'robot_geometry, with no world state involved.'),
                          (82, 'model.geom_contype'): ('ROBOT MODEL',
                                                       'Collision flags of only the robot’s own base_link and battery geoms (the bodies passed by '
                                                       'robot_geometry) are read.'),
                          (82, 'model.geom_conaffinity'): ('ROBOT MODEL',
                                                           'Collision flags of only the robot’s own base_link and battery geoms (the bodies passed '
                                                           'by robot_geometry) are read.'),
                          (87, 'data.xmat'): ('ROBOT MODEL',
                                              'Base rotation of the robot’s own base_link in a private zero-pedestal kinematics copy made in '
                                              'robot_geometry, with no world state involved.'),
                          (82, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                      'Body ids are compared only against the robot’s own base_link and battery bodies.')},
 'src/ghost_robot.py': {(51, 'MjData(...)'): ('SIMULATOR TOOLS',
                                              'The ghost is a second MjData used only to draw a see-through copy of the robot in the viewer.'),
                        (52, 'data.qpos'): ('SIMULATOR TOOLS', 'The live qpos is copied into the ghost copy, which is only drawn in the viewer.'),
                        (52, 'd.qpos'): ('SIMULATOR TOOLS', 'The ghost’s own qpos is copied from the live state for drawing only.'),
                        (73, 'd.qpos'): ('SIMULATOR TOOLS', 'Writes the requested stance into the ghost copy for drawing only.'),
                        (57, 'data.qpos'): ('SIMULATOR TOOLS',
                                            'The live base height only places the drawn ghost; nothing in the robot decides from it.'),
                        (75, 'd.qpos'): ('SIMULATOR TOOLS', 'Writes the pedestal value into the ghost copy for drawing only.'),
                        (78, 'd.qpos'): ('SIMULATOR TOOLS', 'Writes the arm joint values into the ghost copy for drawing only.'),
                        (56, 'd.qpos'): ('SIMULATOR TOOLS', 'Reads the ghost’s home arm joints for drawing only.')},
 'src/gravity_ff.py': {(62, 'MjData(...)'): ('SCRATCH', 'the private scratch MjData of the gravity feedforward'),
                       (63, 'model.qpos0'): ('ROBOT MODEL', 'the model’s own default pose, the robot’s fixed description'),
                       (63, 'scratch.qpos'): ('SCRATCH', 'writes the scratch copy only'),
                       (101, 'd.qpos'): ('WORLD MODEL',
                                         'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth '
                                         'now, localizer later); the scratch is seede'),
                       (102, 'd.qpos'): ('SENSORS', 'the robot’s own joint angles through robot_sensors.joint_angles'),
                       (101, 'data.qpos'): ('WORLD MODEL',
                                            'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, '
                                            'truth now, localizer later); the scratch is seede'),
                       (134, 'd.xpos'): ('WORLD MODEL',
                                         'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth '
                                         'now, localizer later); the scratch is seede'),
                       (134, 'd.xmat'): ('WORLD MODEL',
                                         'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, truth '
                                         'now, localizer later); the scratch is seede')},
 'src/gripper_geometry.py': {(57, 'MjData(...)'): ('ROBOT MODEL',
                                                   'A fresh MjData run through mj_kinematics at the model’s default pose (lines 57-58), not the live '
                                                   'simulation; it yields only the robot’s own gripper fr'),
                             (25, 'model.geom_type'): ('ROBOT MODEL',
                                                       'Type of the robot’s own finger collision geoms (the geoms are selected by finger body); a '
                                                       'fixed model description.'),
                             (28, 'model.geom_dataid'): ('ROBOT MODEL',
                                                         'Mesh id of the robot’s own finger geoms from the model file; no world data.'),
                             (59, 'd.xpos'): ('ROBOT MODEL',
                                              'Pose of the robot’s hand_tcp body from the fresh default-pose MjData (line 57), not live state; only '
                                              'the tool frame, a robot constant.'),
                             (31, 'model.geom_size'): ('ROBOT MODEL', 'Box size of the robot’s own finger geoms from the model file; no world data.'),
                             (64, 'd.xanchor'): ('ROBOT MODEL',
                                                 'Finger joint anchors from the fresh default-pose MjData (line 57), not live state; the robot’s own '
                                                 'finger geometry.'),
                             (59, 'd.xmat'): ('ROBOT MODEL',
                                              'Pose of the robot’s hand_tcp body from the fresh default-pose MjData (line 57), not live state; only '
                                              'the tool frame, a robot constant.'),
                             (60, 'd.xaxis'): ('ROBOT MODEL',
                                               'Finger joint axes from the fresh default-pose MjData (line 57), not live state; the robot’s own '
                                               'finger geometry.')},
 'src/home_clearance_map.py': {(60, 'model.geom_bodyid'): ('ORACLE',
                                                           'furniture_primitives is reached only through StanceContext '
                                                           '(src/stance_select.py:97-100), which only experiment checks build; a robot stance choice '
                                                           'wo'),
                               (63, 'model.geom_type'): ('ORACLE',
                                                         'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), '
                                                         'which only experiment checks build; a robot stance choice wo'),
                               (58, 'model.geom_contype'): ('ORACLE',
                                                            'furniture_primitives is reached only through StanceContext '
                                                            '(src/stance_select.py:97-100), which only experiment checks build; a robot stance '
                                                            'choice wo'),
                               (58, 'model.geom_conaffinity'): ('ORACLE',
                                                                'furniture_primitives is reached only through StanceContext '
                                                                '(src/stance_select.py:97-100), which only experiment checks build; a robot stance '
                                                                'choice wo'),
                               (256, 'd.xpos'): ('ROBOT MODEL',
                                                 'Hand TCP pose at the zombie pose comes from the robot’s own kinematics after StanceChecks.place '
                                                 'sets the home joints, with no object or world state.'),
                               (68, 'data.geom_xpos'): ('ORACLE',
                                                        'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), '
                                                        'which only experiment checks build; a robot stance choice wo'),
                               (68, 'model.geom_size'): ('ORACLE',
                                                         'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), '
                                                         'which only experiment checks build; a robot stance choice wo'),
                               (256, 'd.xmat'): ('ROBOT MODEL',
                                                 'Hand TCP rotation at the zombie pose comes from the robot’s own kinematics after '
                                                 'StanceChecks.place sets the home joints, with no object or world stat'),
                               (68, 'data.geom_xmat'): ('ORACLE',
                                                        'furniture_primitives is reached only through StanceContext (src/stance_select.py:97-100), '
                                                        'which only experiment checks build; a robot stance choice wo')},
 'src/mink_arm.py': {(86, 'data.qpos'): ('SCRATCH',
                                         'The posture target is copied from the same sensed-joint scratch; only the arm’s own joints carry cost.'),
                     (142, 'data.qpos'): ('SCRATCH',
                                          'joint_arc starts from the caller’s sense() scratch (mpvi_modules.py:525), so the dry run uses sensed '
                                          'joints and the world-model base.'),
                     (193, 'data.qpos'): ('SCRATCH',
                                          'step() copies the caller’s state, which is the sense() scratch (mpvi_modules.py:561), not the live '
                                          'MjData.'),
                     (81, 'data.qpos'): ('SCRATCH',
                                         'The caller passes the sense() scratch built from sensed joints and the world-model base '
                                         '(mpvi_modules.py:212-217), not the live MjData.'),
                     (108, 'model.geom_contype'): ('ALLOWED TO CHEAT (VLA stand-in)',
                                                   'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like '
                                                   'mock_policy; bench/hotplate collision limit from the model fi'),
                     (108, 'model.geom_conaffinity'): ('ALLOWED TO CHEAT (VLA stand-in)',
                                                       'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like '
                                                       'mock_policy; bench/hotplate collision limit from the model fi'),
                     (107, 'model.geom_bodyid'): ('ALLOWED TO CHEAT (VLA stand-in)',
                                                  'the scripted routine’s IK is the VLA stand-in (decision 6, Dec 8): allowed to cheat like '
                                                  'mock_policy; bench/hotplate collision limit from the model fi')},
 'src/mpvi_modules.py': {(230, 'MjData(...)'): ('SCRATCH',
                                                'd2 is a fresh MjData seeded from sense(), the sensed-joint and world-model scratch, so the pad pose '
                                                'comes from sensed joints.'),
                         (238, 'MjData(...)'): ('SCRATCH', 'd2 is a fresh MjData seeded from sense(), not the live state.'),
                         (231, 'd2.qpos'): ('SCRATCH',
                                            'sense() is the scratch of sensed joints and the world-model base (mpvi_modules.py:212-214), not live '
                                            'state.'),
                         (232, 'd2.qpos'): ('SCRATCH', 'Writes the arm’s home joints from the robot’s own config into the sensed-joint scratch.'),
                         (239, 'd2.qpos'): ('SCRATCH', 'sense() scratch of sensed joints and the world-model base.'),
                         (240, 'd2.qpos'): ('SCRATCH', 'Writes the arm’s own commanded joints into the sensed-joint scratch.')},
 'src/mpvi_monitors.py': {(104, 'data.xanchor'): ('ORACLE',
                                                  'The carry-slice monitor only logs; the orchestrator fails a step only for a dropped entry with '
                                                  'decides set (orchestrator.py:226).'),
                          (139, 'data.xanchor'): ('ORACLE',
                                                  'Logs the true elbow and wrist anchors in the carry rows; the monitor output is never a robot '
                                                  'input.'),
                          (134, 'data.xanchor'): ('ORACLE',
                                                  'Records the true shoulder anchor for the logged carry slice only; the entry carries no decides '
                                                  'flag.')},
 'src/nav_footprint.py': {(47, 'model.geom_contype'): ('ROBOT MODEL',
                                                       'Collision flags of the robot’s own geoms under base_link define the robot outline.'),
                          (47, 'model.geom_conaffinity'): ('ROBOT MODEL',
                                                           'Collision flags of the robot’s own geoms under base_link define the robot outline.'),
                          (47, 'model.geom_bodyid'): ('ROBOT MODEL', 'Body ids are compared only against the robot’s own base_link subtree.')},
 'src/pour_scene.py': {(118, 'data.xpos'): ('ORACLE', '_beaker_pos has no caller in src or experiments, so it feeds no decision.'),
                       (133, 'data.xpos'): ('SIMULATOR TOOLS',
                                            'apply_pour_poses places the pour objects once at episode setup, which is simulator setup.'),
                       (133, "model.body('task_hotplate')"): ('SIMULATOR TOOLS', 'The hotplate top is read once at setup to place the pour objects.'),
                       (172, 'data.xmat'): ('ORACLE', 'Part of the scoring function ball_counts, used only by experiments.'),
                       (173, 'data.xpos'): ('ORACLE', 'Part of the scoring function ball_counts, used only by experiments.'),
                       (169, 'data.xpos'): ('ORACLE',
                                            'ball_counts is a scoring function called only by experiments (pour_scene_test.py:89, '
                                            'pour_timing_test.py:54).')},
 'src/robot_helpers.py': {(85, 'model.geom_bodyid'): ('ORACLE',
                                                      'marks the world-body geoms as floor inside the contact monitor; the monitor’s pairs go only '
                                                      'into the episode summary contacts_by_phase (episode_runner'),
                          (103, 'model.geom_bodyid'): ('ORACLE',
                                                       'gives the body name of a contact geom in the contact monitor’s name pairs; the monitor’s '
                                                       'pairs go only into the episode summary contacts_by_phase (epi'),
                          (104, 'model.geom_bodyid'): ('ORACLE',
                                                       'gives the body name of a contact geom in the contact monitor’s name pairs; the monitor’s '
                                                       'pairs go only into the episode summary contacts_by_phase (epi')},
 'src/safety_filter/arm_conversion.py': {(79, 'd.xaxis'): ('WORLD MODEL',
                                                           'reads the base pose through the world model (decision 1, Dec 8: the base comes from the '
                                                           'world model, truth now, localizer later); the scratch is seede'),
                                         (80, 'd.xanchor'): ('WORLD MODEL',
                                                             'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                             'the world model, truth now, localizer later); the scratch is seede'),
                                         (82, 'd.xanchor'): ('WORLD MODEL',
                                                             'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                             'the world model, truth now, localizer later); the scratch is seede'),
                                         (70, 'data.xpos'): ('WORLD MODEL',
                                                             'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                             'the world model, truth now, localizer later); the scratch is seede'),
                                         (83, 'd.xaxis'): ('WORLD MODEL',
                                                           'reads the base pose through the world model (decision 1, Dec 8: the base comes from the '
                                                           'world model, truth now, localizer later); the scratch is seede'),
                                         (122, 'data.xaxis'): ('WORLD MODEL',
                                                               'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                               'the world model, truth now, localizer later); the scratch is seede'),
                                         (123, 'data.xaxis'): ('WORLD MODEL',
                                                               'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                               'the world model, truth now, localizer later); the scratch is seede'),
                                         (118, 'data.xmat'): ('WORLD MODEL',
                                                              'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                              'the world model, truth now, localizer later); the scratch is seede'),
                                         (70, 'data.xmat'): ('WORLD MODEL',
                                                             'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                             'the world model, truth now, localizer later); the scratch is seede'),
                                         (124, 'data.xmat'): ('WORLD MODEL',
                                                              'reads the base pose through the world model (decision 1, Dec 8: the base comes from '
                                                              'the world model, truth now, localizer later); the scratch is seede')},
 'src/safety_filter/arm_fk.py': {(160, 'model.jnt_pos'): ('ROBOT MODEL',
                                                          'Fixed parameter copied from the robot-only model file (joint offsets of the robot’s own '
                                                          'kinematic tree); no world data.'),
                                 (161, 'model.jnt_axis'): ('ROBOT MODEL',
                                                           'Fixed parameter copied from the robot-only model file (joint axes of the robot’s own '
                                                           'kinematic tree); no world data.'),
                                 (162, 'model.body_pos'): ('ROBOT MODEL',
                                                           'Fixed parameter copied from the robot-only model file (body offsets of the robot’s own '
                                                           'kinematic tree); no world data.'),
                                 (163, 'model.body_ipos'): ('ROBOT MODEL',
                                                            'Fixed parameter copied from the robot-only model file (body centre-of-mass offsets of '
                                                            'the robot’s own bodies); no world data.'),
                                 (167, 'model.qpos0'): ('ROBOT MODEL',
                                                        'Fixed parameter copied from the robot-only model file (default joint configuration of the '
                                                        'robot-only model); no world data.'),
                                 (166, 'model.body_quat'): ('ROBOT MODEL',
                                                            'Fixed parameter copied from the robot-only model file (body orientations of the robot’s '
                                                            'own kinematic tree); no world data.')},
 'src/safety_filter/robot_model.py': {(71, 'model.geom_type'): ('ROBOT MODEL',
                                                                'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (71, 'model.geom_size'): ('ROBOT MODEL',
                                                                'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (71, 'model.geom_pos'): ('ROBOT MODEL',
                                                               'Geometry of the robot-only model (robot parts, with the battery and eagle body added '
                                                               'as robot parts) hashed into the shapes stamp; no world data.'),
                                      (71, 'model.geom_quat'): ('ROBOT MODEL',
                                                                'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (71, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                                  'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                  'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (72, 'model.geom_contype'): ('ROBOT MODEL',
                                                                   'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                   'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (72, 'model.geom_conaffinity'): ('ROBOT MODEL',
                                                                       'Geometry of the robot-only model (robot parts, with the battery and eagle '
                                                                       'body added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (72, 'model.geom_dataid'): ('ROBOT MODEL',
                                                                  'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                  'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (74, 'model.body_pos'): ('ROBOT MODEL',
                                                               'Geometry of the robot-only model (robot parts, with the battery and eagle body added '
                                                               'as robot parts) hashed into the shapes stamp; no world data.'),
                                      (74, 'model.body_quat'): ('ROBOT MODEL',
                                                                'Geometry of the robot-only model (robot parts, with the battery and eagle body '
                                                                'added as robot parts) hashed into the shapes stamp; no world data.'),
                                      (81, 'mj_id2name(...)'): ('ROBOT MODEL',
                                                                'Names of the robot-only model’s geoms, bodies and joints hashed into the stamp; '
                                                                'robot names only.')},
 'src/safety_filter/shapes.py': {(117, 'MjData(...)'): ('SCRATCH',
                                                        'A new, empty MjData on the robot-only model: nothing is copied from the live simulation '
                                                        'here (the values come later from RobotState, see lines 186 and'),
                                 (173, 'm.qpos0'): ('ROBOT MODEL',
                                                    'Default joint configuration of the robot-only model, used as the buffer before the state is '
                                                    'written; a model-file constant.'),
                                 (196, 'm.qpos0'): ('ROBOT MODEL',
                                                    'Default joint configuration of the robot-only model, used as the buffer before the state is '
                                                    'written; a model-file constant.'),
                                 (239, 'd.xpos'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (186, 'd.qpos'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (208, 'd.qpos'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (159, 'model.qpos0'): ('ROBOT MODEL',
                                                        'Default joint configuration of the robot-only model, used as the starting buffer; a '
                                                        'model-file constant.'),
                                 (184, 'd.qpos'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (206, 'd.qpos'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (240, 'd.xmat'): ('WORLD MODEL',
                                                   'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                   'model, truth now, localizer later); the scratch is seede'),
                                 (274, 'data.xpos'): ('WORLD MODEL',
                                                      'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                      'model, truth now, localizer later); the scratch is seede'),
                                 (274, 'data.xmat'): ('WORLD MODEL',
                                                      'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                      'model, truth now, localizer later); the scratch is seede')},
 'src/safety_filter/tick.py': {(200, 'd.xanchor'): ('WORLD MODEL',
                                                    'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                    'model, truth now, localizer later); the scratch is seede'),
                               (530, 'd.xanchor'): ('WORLD MODEL',
                                                    'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world '
                                                    'model, truth now, localizer later); the scratch is seede')},
 'src/sag_layer.py': {(156, 'MjData(...)'): ('ORACLE',
                                             'The measurement helper _pose has no caller in src or experiments, so this copy feeds no decision.')},
 'src/staging_source.py': {(526, "model.body('bench')"): ('ORACLE',
                                                          'bench_geoms only feeds M min_clearance, which goes to the report '
                                                          '(src/staging_source.py:980) and is read by no decision.'),
                           (526, 'model.geom_bodyid'): ('ORACLE',
                                                        'bench_geoms only feeds M min_clearance, which goes to the report '
                                                        '(src/staging_source.py:980) and is read by no decision.'),
                           (523, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                        'Selects the robot’s own openarm_ arm geoms (not link0) by body name from the model, the '
                                                        'robot’s fixed description.')},
 'src/stance_checks.py': {(185, 'MjData(...)'): ('SCRATCH',
                                                 'Allocates the check’s own scratch MjData; src decision callers give it a world-model scratch state '
                                                 'or None (full_check.py:292, staging_source.py:475),'),
                          (187, 'model.qpos0'): ('SCRATCH',
                                                 'The scene-file copy is overwritten by sync (scratch_state from the world model) before any check, '
                                                 'and only the fixed scene keeps the file pose; no dec'),
                          (189, 'data.qpos'): ('SCRATCH',
                                               'Copies the state the caller passes; every src decision caller passes a scratch state (scene_now via '
                                               'staging_source.py:475, None via full_check.py:292)'),
                          (219, 'd.qpos'): ('SCRATCH',
                                            'Copies the check’s own synced scene (q_scene) into its scratch data; no simulator value is read.'),
                          (220, 'd.qvel'): ('SCRATCH', 'Writes zero velocities into the check’s own scratch data; reads no simulator value.'),
                          (221, 'd.qacc'): ('SCRATCH', 'Writes zero accelerations into the check’s own scratch data; reads no simulator value.'),
                          (222, 'd.qacc_warmstart'): ('SCRATCH',
                                                      'Writes zero warm-start accelerations into the check’s own scratch data; reads no simulator '
                                                      'value.'),
                          (223, 'd.qpos'): ('SCRATCH',
                                            'Writes the candidate stance (the robot’s own planned base pose and heading) into the scratch data.'),
                          (187, 'd.qpos'): ('SCRATCH', 'Same copy as line 187 (model.qpos0), overwritten by sync before any decision.'),
                          (189, 'd.qpos'): ('SCRATCH',
                                            'Same copy as line 189: every src decision caller passes a scratch state, live-state callers are '
                                            'experiments only.'),
                          (191, 'd.qpos'): ('SCRATCH',
                                            'Copies the scratch start state the caller gave (see line 189); no src decision path gives live data.'),
                          (225, 'd.qpos'): ('SCRATCH',
                                            'Writes the candidate pedestal command (the robot’s own commanded value) into the scratch data.'),
                          (229, 'd.qpos'): ('SCRATCH', 'Writes the zombie pose (the robot’s own configured home joints) into the scratch data.'),
                          (231, 'd.qpos'): ('SCRATCH', 'Writes the configured finger opening (the robot’s own command) into the scratch data.'),
                          (279, 'd.geom_xpos'): ('SCRATCH',
                                                 'Reads the hotplate’s pose from the check’s scratch data (scratch_state keeps the scene-file pose '
                                                 'of the fixed hotplate, the fixed-scene MAP), no live '),
                          (277, 'd.geom_xpos'): ('SCRATCH',
                                                 'Reads the hotplate’s height from the check’s scratch data (fixed-scene MAP via scratch_state); the '
                                                 'model-file half height that completes the top is fl'),
                          (84, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                      'Names the robot’s own arm geoms by their body names; their pixel share is only written to the '
                                                      'row log.'),
                          (205, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                       'Tests whether a geom belongs to the robot’s base subtree (the robot’s own structure) to keep '
                                                       'it out of the world set.'),
                          (253, 'd.geom_xpos'): ('SCRATCH',
                                                 'Reads the geoms’ poses from the check’s scratch data (arms from the commanded home pose, world '
                                                 'objects from scratch_state); no live state.')},
 'src/stance_finder.py': {(70, 'MjData(...)'): ('SCRATCH', 'Fresh MjData copy of the model, used only for the robot’s torso and pedestal parts.'),
                          (111, 'MjData(...)'): ('SCRATCH', 'Fresh MjData copy of the model file; only robot kinematics are computed from it.'),
                          (122, 'd.qpos'): ('SENSORS', 'Sets the pedestal to command 0 (a commanded value) on the fresh copy.'),
                          (78, 'd.qpos'): ('SENSORS', 'Sets the pedestal joint to the commanded pedestal value.'),
                          (80, 'd.xpos'): ('ROBOT MODEL',
                                           'Robot base and torso poses from the fresh copy’s kinematics, i.e. the robot’s own geometry.'),
                          (116, 'd.qpos'): ('SENSORS', 'Sets the pedestal joint to the commanded pedestal value.'),
                          (80, 'd.xmat'): ('ROBOT MODEL', 'Base link orientation from the fresh copy’s kinematics, i.e. the robot’s own geometry.'),
                          (118, 'd.xpos'): ('ROBOT MODEL', 'Torso and base link heights from the robot’s own kinematics on a fresh copy.')},
 'src/task_beaker_hotplate.py': {(245, "data.body('task_beaker')"): ('SCRATCH',
                                                                     'The full check passes its world-model scratch (full_check.py:292, sync at '
                                                                     '355-361), so the beaker pose is the world model’s; a live MjData passed here')},
 'src/trajectory_dryrun.py': {(51, 'd.qpos'): ('SCRATCH',
                                               'Copies chk.d, the check’s scratch built from the world model and sensed joints '
                                               '(stance_checks.py:219).'),
                              (50, 'MjData(...)'): ('SCRATCH',
                                                    'The dry run’s copy is built here, and the state it copies is chk.d, seeded from the world-model '
                                                    'scratch (stance_checks.py:219), never the live MjData.'),
                              (51, 'd2.qpos'): ('SCRATCH', 'Writes chk.d into the dry-run scratch; chk.d is not the live state.'),
                              (52, 'd2.qpos'): ('SCRATCH', 'Writes the solver’s own commanded joints into the dry-run scratch.'),
                              (59, 'd.qpos'): ('SCRATCH', '_track writes the command into the check’s scratch, never the live state.')},
 'src/weight_estimate.py': {(27, 'MjData(...)'): ('SCRATCH', 'the private scratch MjData of the load estimate'),
                            (28, 'model.qpos0'): ('ROBOT MODEL', 'the model’s own default pose'),
                            (28, 'd.qpos'): ('SCRATCH', 'writes the scratch copy only'),
                            (30, 'd.qpos'): ('WORLD MODEL',
                                             'reads the base pose through the world model (decision 1, Dec 8: the base comes from the world model, '
                                             'truth now, localizer later); the scratch is seede'),
                            (32, 'd.qpos'): ('SENSORS', 'the robot’s own measured joint angles')},
 'src/world_collision.py': {(65, 'model.geom_type'): ('ROBOT MODEL',
                                                      'Read only for robot-part geoms (robot_group_points filters by robot body first), so it is the '
                                                      'robot’s own shape.'),
                            (65, 'model.geom_size'): ('ROBOT MODEL',
                                                      'Read only for robot-part geoms (robot_group_points filters by robot body first), so it is the '
                                                      'robot’s own shape.'),
                            (75, 'model.geom_dataid'): ('ROBOT MODEL', 'Mesh id of a robot-part geom, so the robot’s own mesh.'),
                            (103, 'model.geom_bodyid'): ('ROBOT MODEL',
                                                         'Selects only geoms of the robot’s hand, fingers and forearm bodies by body id.'),
                            (103, 'model.geom_contype'): ('ROBOT MODEL',
                                                          'Collision flags are read only for geoms already selected as robot-part geoms (the ’or’ '
                                                          'short-circuits on the body test).'),
                            (103, 'model.geom_conaffinity'): ('ROBOT MODEL',
                                                              'Collision flags are read only for geoms already selected as robot-part geoms (the '
                                                              '’or’ short-circuits on the body test).')}}


def _base_name(node):
    """The last identifier of an attribute's base: "data" for data, self.data and d.xx; "" when there is none."""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return node.attr
    return ""


def _is_data_attr(attr):
    return attr in DATA_ATTRS or attr.startswith(DATA_PREFIXES)


def scan_module(path):
    """Lists the reads of simulator state in one module: (line, kind, text)."""
    tree = ast.parse(path.read_text(), filename=str(path))
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            base = _base_name(node.value)
            if base in DATA_NAMES and _is_data_attr(node.attr):
                out.append((node.lineno, "sim state", f"{base}.{node.attr}"))
            elif base in MODEL_NAMES and (node.attr.startswith(MODEL_ATTR_PREFIXES) or node.attr in MODEL_ATTRS):
                out.append((node.lineno, "model geometry", f"{base}.{node.attr}"))
            elif node.attr == "enable_segmentation_rendering":
                out.append((node.lineno, "segmentation render", node.attr))
        elif isinstance(node, ast.Call):
            f = node.func
            if isinstance(f, ast.Attribute) and f.attr in LOOKUP_METHODS and _base_name(f.value) in (DATA_NAMES | MODEL_NAMES | {"self"}) \
                    and node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
                out.append((node.lineno, "name lookup", f"{_base_name(f.value)}.{f.attr}({node.args[0].value!r})"))
            elif (isinstance(f, ast.Attribute) and f.attr in LOOKUP_FUNCS) or (isinstance(f, ast.Name) and f.id in LOOKUP_FUNCS):
                out.append((node.lineno, "name lookup", (f.attr if isinstance(f, ast.Attribute) else f.id) + "(...)"))
            elif (isinstance(f, ast.Attribute) and f.attr == "MjData") or (isinstance(f, ast.Name) and f.id == "MjData"):
                out.append((node.lineno, "MjData copy", "MjData(...)"))
            elif (isinstance(f, ast.Attribute) and f.attr == "mj_copyData") or (isinstance(f, ast.Name) and f.id == "mj_copyData"):
                out.append((node.lineno, "MjData copy", "mj_copyData(...)"))
            for kw in node.keywords:
                if kw.arg == "segmentation" and isinstance(kw.value, ast.Constant) and kw.value.value is True:
                    out.append((node.lineno, "segmentation render", "segmentation=True"))
    return out


def scan_all():
    """Scans src/ and returns {relative path: [(line, kind, text)]} for the non-door modules and the door modules alike (doors listed with their reads)."""
    found = {}
    for path in sorted(SRC.rglob("*.py")):
        rel = path.relative_to(ROOT).as_posix()
        if "__pycache__" in rel:
            continue
        reads = scan_module(path)
        if reads:
            found[rel] = reads
    return found


def main(argv):
    found = scan_all()
    stale = []
    labelled = {}
    for rel, items in LABELS.items():
        present = {(r[0], r[2]) for r in found.get(rel, [])}
        for (line, text), (label, _) in items.items():
            if (line, text) not in present:
                stale.append(f"{rel}:{line}: LABELS entry '{text}' has no such read (remove or fix the entry)")
        keep = []
        for r in found.get(rel, []):
            if (r[0], r[2]) in items:
                labelled.setdefault(items[(r[0], r[2])][0], 0)
                labelled[items[(r[0], r[2])][0]] += 1
            else:
                keep.append(r)
        found[rel] = keep
    robot_reads = {}
    for rel, lines in ROBOT_MODEL.items():
        if rel not in found:
            stale.append(f"{rel}: ROBOT MODEL entry but no reads found (remove the entry)")
            continue
        for line in lines:
            if not any(r[0] == line and r[1] in GEOMETRY_KINDS for r in found[rel]):
                stale.append(f"{rel}:{line}: ROBOT MODEL line with no geometry or name read (remove the entry)")
        kept = []
        for r in found[rel]:
            (robot_reads.setdefault(rel, []) if (r[1] in GEOMETRY_KINDS and r[0] in lines) else kept).append(r)
        found[rel] = kept
    open_reads = {rel: reads for rel, reads in found.items() if reads and rel not in ALLOWED_DOORS and rel not in ALLOWED_CATEGORIES}
    allowed_reads = {rel: reads for rel, reads in found.items() if rel in ALLOWED_CATEGORIES}
    print('  INFO  labelled reads (not open): ' + ', '.join(f'{k} {v}' for k, v in sorted(labelled.items())))
    if "--print-counts" in argv:
        for rel in sorted(open_reads):
            print(f"    {rel!r}: ({len(open_reads[rel])}, ''),   # {sorted({k for _, k, _ in open_reads[rel]})}")
        print(f"files {len(open_reads)}, reads {sum(len(v) for v in open_reads.values())}; door modules with reads: {sorted(r for r in found if r in ALLOWED_DOORS)}")
        return True
    fails = []
    for rel, reads in sorted(open_reads.items()):
        listed = KNOWN_OPEN.get(rel)
        if listed is None:
            fails.append(f"{rel}: {len(reads)} read(s) of simulator state, not listed; first at line {reads[0][0]} ({reads[0][2]})")
        elif listed[0] != len(reads):
            stale.append(f"{rel}: listed {listed[0]}, found {len(reads)}")
    for rel in sorted(KNOWN_OPEN):
        if rel not in open_reads:
            stale.append(f"{rel}: listed but no reads found (remove the entry)")
    for rel in sorted(ROBOT_CODE_NO_SIMULATOR_READS):
        if not (ROOT / rel).exists():
            stale.append(f"{rel}: robot-code module listed but missing")
        if rel in ALLOWED_DOORS or rel in ALLOWED_CATEGORIES or rel in KNOWN_OPEN or rel in ROBOT_MODEL:
            stale.append(f"{rel}: listed as robot code and also as a door, an allowed category, known open or robot model")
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
    n_robot = sum(len(v) for v in robot_reads.values())
    print(f"  INFO  ROBOT MODEL: {len(robot_reads)} module(s), {n_robot} read(s) labelled per line in ROBOT_MODEL (the robot's own parts)")
    for cat in sorted({c for c, _ in ALLOWED_CATEGORIES.values()}):
        mods = [rel for rel, (c, _) in ALLOWED_CATEGORIES.items() if c == cat]
        n_cat = sum(len(allowed_reads.get(rel, [])) for rel in mods)
        print(f"  INFO  allowed category {cat}: {len(mods)} module(s), {n_cat} read(s): {', '.join(rel[4:] for rel in sorted(mods))}")
    print(f"  INFO  door modules: {', '.join(sorted(ALLOWED_DOORS))}")
    ok = not fails and not stale
    print(f"  {'PASS' if not fails else 'FAIL'}  no unlisted read of simulator state outside the doors" + ("" if not fails else "; " + " | ".join(fails)))
    print(f"  {'PASS' if not stale else 'FAIL'}  the known-open counts match the code" + ("" if not stale else "; " + " | ".join(stale)))
    return ok


if __name__ == "__main__":
    sys.exit(0 if main(sys.argv[1:]) else 1)
