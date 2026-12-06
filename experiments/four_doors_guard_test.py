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
}
DATA_PREFIXES = ("efc_", "qfrc_")
MODEL_ATTR_PREFIXES = ("geom_",)
MODEL_ATTRS = {"body_mass", "body_inertia", "body_ipos", "body_subtreemass"}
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
KNOWN_OPEN = {
    'src/arm_collision.py': (15, 'the stance check\'s arm filter (full_check.py:420). Its contact test moved behind the scratch door (scratch_state.scratch_collision_hit, task aa62 Part 5); the checker\'s own copy of the task model is built from the stance pose, not the live state. The 15 reads left: geometry and name lookups on that copy and its pose writes (qpos, geom_pos, contype, margin), not the live simulation'),
    'src/bench_stance.py': (9, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; uses segmentation renders; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/control_loop.py': (5, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/elbow_clearance_log.py': (7, 'the contacts are read through the oracle door (task aa62 Part 4); reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/elbow_guard.py': (4, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/full_check.py': (37, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/furniture_map.py': (13, 'reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/ghost_robot.py': (10, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/gravity_ff.py': (12, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/gripper_geometry.py': (9, 'copies the live state into a scratch; reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/home_clearance_map.py': (16, 'reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/mink_arm.py': (7, 'reads geometry from the model file; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/mpvi_modules.py': (6, 'NOT ORACLE: copies the sensed state into a blank scratch for the home and commanded pad poses (robot motion decisions); reads simulator state (MjData fields) on the scratch; not migrated yet (report section 1)'),
    'src/nav_footprint.py': (11, 'reads geometry from the model file; looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/pedestal.py': (2, 'reads geometry from the model file; not migrated yet (report section 1)'),
    'src/pour_scene.py': (6, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/robot_helpers.py': (5, 'the contacts are read through the oracle door (task aa62 Part 4); reads geometry from the model file; not migrated yet (report section 1)'),
    'src/safety_filter/arm_conversion.py': (5, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/safety_filter/arm_fk.py': (1, 'reads geometry from the model file; not migrated yet (report section 1)'),
    'src/safety_filter/robot_model.py': (9, 'reads geometry from the model file; looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/safety_filter/shapes.py': (14, 'copies the live state into a scratch; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/safety_filter/tick.py': (1, 'looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/sag_layer.py': (1, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/staging_source.py': (19, 'reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_checks.py': (40, 'copies a state the caller gives (the full check gives none: M425); reads geometry from the model file; looks geoms or bodies up by name; uses segmentation renders; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_finder.py': (21, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_passes.py': (1, 'reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/stance_select.py': (9, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/task_beaker_hotplate.py': (24, 'ORACLE (check_success): the judge of the episode and the oracle door place verdict, which the orchestrator acts on (a robot decision input, kept here; report); looks geoms or bodies up by name; reads geometry from the model file (world heights); reads the live beaker and hotplate poses (world reads, for the world batch); view points for the stance camera check (a robot decision input); not migrated yet'),
    'src/task_points.py': (4, 'copies the live state into a scratch; reads geometry from the model file; looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/teleop_source.py': (1, 'looks geoms or bodies up by name; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/trajectory_dryrun.py': (5, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
    'src/usable_edges.py': (3, 'reads geometry from the model file; looks geoms or bodies up by name; not migrated yet (report section 1)'),
    'src/weight_estimate.py': (6, 'copies the live state into a scratch; reads simulator state (MjData fields); not migrated yet (report section 1)'),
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
    open_reads = {rel: reads for rel, reads in found.items() if rel not in ALLOWED_DOORS and rel not in ALLOWED_CATEGORIES}
    allowed_reads = {rel: reads for rel, reads in found.items() if rel in ALLOWED_CATEGORIES}
    if "--print-counts" in argv:
        for rel in sorted(open_reads):
            print(f"    {rel!r}: ({len(open_reads[rel])}, ''),   # {sorted({k for _, k, _ in open_reads[rel]})}")
        print(f"files {len(open_reads)}, reads {sum(len(v) for v in open_reads.values())}; door modules with reads: {sorted(r for r in found if r in ALLOWED_DOORS)}")
        return True
    fails = []
    stale = []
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
