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
    'src/cat_demo.py': ('ALLOWED TO CHEAT', 'the cat demo: a scripted scene that is allowed to read the simulator'),
    'src/face.py': ('ALLOWED TO CHEAT', 'the face demo: a scripted scene that is allowed to read the simulator'),
    'src/keyboard_source.py': ('ALLOWED TO CHEAT', 'the keyboard command source: a test input that is allowed to read the simulator'),
    'src/mock_policy.py': ('ALLOWED TO CHEAT', 'the mock policy: a stand-in policy for tests that is allowed to read the simulator'),
    'src/command_channel.py': ('COMMANDS', 'the one command channel: arm and gripper targets, the feedforward offset and the base velocity are written here only (task aa62 Part 3)'),
    'src/episode_start.py': ('SIMULATOR TOOLS', "the episode start, spawn and scene setup: writes the simulator's initial state, not a robot decision (task aa62 Part 3)"),
    'src/safety_filter/config.py': ('ALLOWED TO CHEAT', "the filter's config: its scene and geometry lookups are allowed (the config is not a runtime decision)"),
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
    'src/gravity_ff.py': {64: "the model's default pose (qpos0): the robot's own level base, the scratch's start (task aa62 audit-final Part 2, M442)", 65: "the model's default pose (qpos0): the robot's own level base, checked to be level (M442)",
                          72: "the arm's own body names (openarm_<side>_<link>)", 75: "the mass of the robot's arm bodies (the gravity feedforward's own list)",
                          76: "the mass of the robot's arm bodies (the gravity feedforward's own list)", 88: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)", 89: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)",
                          96: "the robot's arm actuators (<side>_joint<i>_ctrl)",
                          97: "the robot's gripper actuator (<side>_gripper_ctrl)"},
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
    'src/task_beaker_hotplate.py': {321: "ROBOT MODEL: the robot's joint limits (the arm or gripper joints; the robot's own geometry, not the world)"},
}

KNOWN_OPEN = {
    'src/arm_collision.py': (15, 'the stance check\'s arm filter (full_check.py:420). Its contact test moved behind the scratch door (scratch_state.scratch_collision_hit, task aa62 Part 5); the checker\'s own copy of the task model is built from the stance pose, not the live state. The 15 reads left: geometry and name lookups on that copy and its pose writes (qpos, geom_pos, contype, margin), not the live simulation'),
    'src/bench_stance.py': (11, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; uses segmentation renders; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/control_loop.py': (4, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/elbow_clearance_log.py': (4, 'the live heights, gaps and contacts are read through the oracle door (task aa62 Part 3 and 4, logs only); reads the bench geoms from the model file and looks the bench body up by name (furniture, not the robot); not migrated yet (report section 1)'),
    'src/elbow_guard.py': (5, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/full_check.py': (37, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/furniture_map.py': (13, 'reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/ghost_robot.py': (8, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/arm_kinematics.py': (4, 'reads the arm joints\' positions, axes and body offsets from the model file (the kinematic chain); not migrated yet (report section 1, follow-up 4)'),
    'src/eagle_view.py': (2, 'reads the eagle camera\'s live pose (cam_xpos, cam_xmat); not migrated yet (report section 1, follow-up 4)'),
    'src/mpvi_monitors.py': (4, 'reads the live joint anchors (xanchor) for the monitor; not migrated yet (report section 1, follow-up 4)'),
    'src/safety_filter/tick.py': (4, 'reads the live joint anchors (xanchor) for the filter\'s arm model; not migrated yet (report section 1, follow-up 4)'),
    'src/gravity_ff.py': (5, 'copies the robot joints (through the sensors door) into a scratch whose base stays level; the base is not read any more (task aa62 audit-final Part 2, M442: only the base tilt, through robot_sensors.base_tilt); reads simulator state (MjData fields) of the scratch for the pad bodies (d.xpos, d.xmat: the scratch\'s own poses); makes its scratch MjData; not migrated yet (report section 1)'),
    'src/gripper_geometry.py': (10, 'copies the live state into a scratch; reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/home_clearance_map.py': (14, 'reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/mink_arm.py': (7, 'reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/mpvi_modules.py': (6, 'NOT ORACLE: copies the sensed state into a blank scratch for the home and commanded pad poses (robot motion decisions); reads simulator state (MjData fields) on the scratch; not migrated yet (report section 1)'),
    'src/nav_footprint.py': (9, 'reads geometry from the model file; looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/pour_scene.py': (6, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/robot_helpers.py': (3, 'the contacts are read through the oracle door (task aa62 Part 4); reads geometry from the model file; not migrated yet (report section 1)'),
    'src/safety_filter/arm_conversion.py': (13, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/safety_filter/arm_fk.py': (6, 'reads geometry from the model file; not migrated yet (report section 1)'),
    'src/safety_filter/robot_model.py': (11, 'reads geometry from the model file; looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/safety_filter/shapes.py': (13, 'copies the live state into a scratch; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/sag_layer.py': (1, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/staging_source.py': (15, 'reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_checks.py': (36, 'copies a state the caller gives (the full check gives none: M425); reads geometry from the model file; looks geoms or bodies up by name; uses segmentation renders; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_finder.py': (9, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_passes.py': (1, 'reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/task_beaker_hotplate.py': (11, 'LEGACY, LISTED (task aa62 harness leftovers, Part 1): plate_top_z and view_points read the hotplate, beaker and gripper poses from the simulator; kept only for callers outside this task (stance_select, task_points, stance_checks, camera_mount_search: owner stance/nav and camera). The task\'s own code uses plate_top_z_world and view_points_world (no open reads); owner stance/nav and camera; not migrated yet'),
    'src/task_points.py': (4, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/trajectory_dryrun.py': (5, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/weight_estimate.py': (7, 'copies the robot joints and the base pose (from the qpos passed in) into a scratch; reads simulator state (MjData fields) for the pad bodies; not migrated yet (report section 1)'),
    'src/world_collision.py': (13, 'copies the live state into a scratch; reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
}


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
