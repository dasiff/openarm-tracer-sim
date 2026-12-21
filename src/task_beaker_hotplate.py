"""Beaker-on-hotplate task: scene loading, start-up settle, the success check and the points the fixed eagle camera must see.

Plain functions and flat dicts (src/task_config.py), no classes. The arms -> pedestal -> drive -> creep-in staging sequence is NOT
here: it is the scripted source in src/staging_source.py, which uses the helpers of this file (view_points, wrap).

make_task() packages the task for the generic episode runner (src/episode_runner.py): a dictionary that says how to reset the scene, which policy
to run, how to check success and what the time limits are (see the runner's docstring for the keys). rebuild_task() is what replay calls (from the
recipe stored in a recording) to rebuild the model. run_beaker_episode() is a shorthand for tests that builds the task and runs one episode.

Reused from the repo: src.simulator.RobotSimulator (scene load, arm / finger position actuators, cameras, the
placeholder pedestal lift, the eagle camera's body) and the start-up of experiments/combined_controller.py / pedestal_lift_test.py (warm-up
with the arms held at zero, capture of the drooped pose as the resting pose, short re-settle with it held).
"""

import math
from pathlib import Path

import mujoco
import numpy as np

from src import command_channel, episode_start, robot_specs
from src import robot_sensors as rs
from src.robot_helpers import arm_ids  # noqa: F401  (the experiments import it from here)
from src.beaker import add_hollow_beaker
from src.simulator import RobotSimulator
from src.task_config import BEAKER_BODY, BEAKER_CFG, BEAKER_ID, EPISODE_CFG, HOTPLATE_BODY, HOTPLATE_ID, STAGING_CFG, SUCCESS_CFG, TASK_CFG
from src.episode_start import apply_task_poses, spawn_and_settle  # noqa: F401  (moved to src/episode_start.py, task aa62 harness leftovers, Part 5; callers import them from here)
from src.oracle import check_success  # noqa: F401  (moved to src/oracle.py: the ORACLE door, task aa62 harness leftovers, Part 5; callers import it from here)

PROJECT_ROOT = Path(__file__).resolve().parent.parent


# ----------------------------------------------------------------------------------------------------------
# Small helpers
# ----------------------------------------------------------------------------------------------------------
def wrap(a):
    """Wraps an angle to the interval (-pi, pi].

    Args:
        a (float): Angle in radians.

    Returns:
        float: The same angle in radians, wrapped to (-pi, pi].
    """
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quat(yaw):
    """Converts a rotation about the world z axis to a quaternion.

    Args:
        yaw (float): Rotation about z in radians.

    Returns:
        numpy.ndarray: Unit quaternion (w, x, y, z) of 4 values, MuJoCo's order.
    """
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def bench_top_z(model):
    """Returns the height of the top surface of the bench.

    Args:
        model (mujoco.MjModel): A model with a box geom named "bench_top".

    Returns:
        float: World z of the top face of the geom "bench_top", in metres (its centre height plus its half height).
    """
    from src.fixture_map import fixtures         # Part 2 (task aa62 follow-up): the bench top is a fixed fixture; read from the lab map (the model argument is kept for the callers)
    return fixtures().top_z("bench_top")


# DEPRECATED (task aa62 closeout, decision 3, Dec 8): use plate_top_z_world(world) instead. Kept until the stance/nav conversation moves its callers
# (src/stance_select.py:215, src/task_points.py, src/stance_checks.py, experiments/camera_mount_search.py). Reads the simulator: CHEATING if used by a decision.
def plate_top_z(model, data):
    """LEGACY (task aa62 harness leftovers, Part 1): the hotplate's top surface height read from the simulator. Kept only for callers outside
    the task module that are not yet switched (src/stance_select.py, src/task_points.py re-export); the task's own code uses plate_top_z_world().
    Reads simulator state: listed in the guard, owner stance/nav conversation (report docs/reports, Part 3).

    Args:
        model (mujoco.MjModel): The task model with the geom "task_hotplate_top_plate".
        data (mujoco.MjData): Its data, after a forward pass (the geom's world position).

    Returns:
        float: World z of the top face of the hotplate's plate, in metres.
    """
    g = model.geom("task_hotplate_top_plate").id
    return float(data.geom_xpos[g][2] + model.geom_size[g][2])


def plate_top_z_world(world):
    """The hotplate's top surface height (world, metres) from the world model: the hotplate entry's stored catalog shape and pose (the shape's centre
    plus its half height is the top face; no simulator read). Required argument: there is no fallback to the simulator.

    Args:
        world (WorldModel): A world model with the entry "hotplate" (src/world_model.py), refreshed.

    Returns:
        float: World z of the top face of the hotplate, in metres.
    """
    g = world.get(HOTPLATE_ID).properties["catalog_geometry"]
    return float(g["centre"][2] + g["size"][2])


def scene_heights(world, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """The task's heights (world z, metres) from the WORLD MODEL (task aa62 harness leftovers, Part 1; required world argument, no simulator read).

    The bench top comes from the lab map (fixture_map, through the world's "bench" entry), the hotplate from its stored shape and pose, the beaker's
    base from its entry's position.

    Args:
        world (WorldModel): A refreshed world model with the entries "bench", "hotplate" and "beaker".
        task_cfg (dict): TASK_CFG (kept for the callers; not read here). Defaults to it.
        beaker_cfg (dict): BEAKER_CFG (the beaker's height). Defaults to it.

    Returns:
        dict: "bench_top" (the bench top's surface), "plate_top" (the hotplate's plate top), "beaker_z" (the beaker's base: the bottom centre)
            and "beaker_height" (the beaker's height above its bottom, from its configuration).
    """
    return {"bench_top": world.bench_top_z(), "plate_top": plate_top_z_world(world), "beaker_z": float(world.get(BEAKER_ID).position[2]),
            "beaker_height": float(beaker_cfg["height"])}


_HEIGHTS = {}


def task_heights(task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """The scene heights of a task layout (scene_heights), read once from the task model (no simulation step, no cameras) and kept for the process.

    Args:
        task_cfg (dict): TASK_CFG or a layout of the same scene. Defaults to TASK_CFG.
        beaker_cfg (dict): BEAKER_CFG. Defaults to it.

    Returns:
        dict: As scene_heights.
    """
    key = (task_cfg["scene"], tuple(task_cfg["beaker_xy"]), tuple(task_cfg["hotplate_xy"]), task_cfg["beaker_settle_clearance"], beaker_cfg["height"])
    if key not in _HEIGHTS:
        sim = load_task(task_cfg, cameras=False, beaker_cfg=beaker_cfg)
        _HEIGHTS[key] = episode_start.scene_heights_from_model(sim.model, sim.data, task_cfg, beaker_cfg)     # setup: the scene's heights read once, before any world model exists
    return dict(_HEIGHTS[key])


BENCH_RAIL_GEOMS = ("bench_frame_front", "bench_frame_back", "bench_frame_left", "bench_frame_right")


def remove_bench_rails(spec):
    """Spec hook for the open bench (design plan 4.1): deletes the four frame rails, so the bench is its top and its four legs only.

    Args:
        spec (mujoco.MjSpec): The scene, not yet compiled.
    """
    for name in BENCH_RAIL_GEOMS:
        spec.delete(spec.geom(name))


def load_task(cfg=TASK_CFG, cameras=True, beaker_cfg=BEAKER_CFG, pour=None, extra_hooks=None):
    """Creates a RobotSimulator on the task scene, with the pedestal lift, and places the objects.

    The eagle camera's body is on the torso, as RobotSimulator does.

    Args:
        cfg (dict): Task configuration; "scene" is the scene file relative to the project root, and the object poses are
            applied with apply_task_poses. Defaults to task_config.TASK_CFG.
        cameras (bool or list of dict or None): True means robot_specs.CAMERA_SPECS, False or None means no cameras, a list is
            used as the camera specification dictionaries. Defaults to True.
        beaker_cfg (dict): The hollow beaker's configuration (src/beaker.py builds it into the model before compiling). Defaults to
            task_config.BEAKER_CFG.
        pour (dict or None): The pouring scene configuration (task_config.POUR_CFG, src/pour_scene.py). If given, both beakers are built without the rigid liquid mass, the second
            beaker and the balls are added, and they are placed after the task poses. Defaults to None (the scene as it was).
        extra_hooks (list of callable or None): Functions hook(spec) that change the mujoco.MjSpec after the task's own hooks (the beaker, the pouring objects) and before it is compiled; for
            tests (experiments/episode_test_sources.add_beaker_weld). Defaults to None.

    Returns:
        RobotSimulator: The simulator with the pedestal lift (robot_specs.PEDESTAL_SPECS) and the objects placed.
    """
    cams = robot_specs.CAMERA_SPECS if cameras is True else (cameras or None)
    if pour:
        from src.pour_scene import add_pour_objects, apply_pour_poses, draw_setup
        beaker_cfg = {**beaker_cfg, "liquid_mass": 0.0}                       # the contents are the balls
        setup = draw_setup(pour)
        hooks = [lambda spec: add_hollow_beaker(spec, beaker_cfg), lambda spec: add_pour_objects(spec, pour, beaker_cfg, cfg, setup)]
    else:
        hooks = [lambda spec: add_hollow_beaker(spec, beaker_cfg)]
    if cfg.get("bench_open", False):
        hooks.insert(0, remove_bench_rails)
    hooks += list(extra_hooks or [])
    sim = RobotSimulator(model_path=str(PROJECT_ROOT / cfg["scene"]),
                         cameras=cams,
                         pedestal_lift=robot_specs.PEDESTAL_SPECS,
                         spec_hooks=hooks)
    apply_task_poses(sim.model, sim.data, cfg)
    if pour:
        apply_pour_poses(sim.model, sim.data, pour, cfg, setup)
        sim.pour_setup = setup
    return sim


# ----------------------------------------------------------------------------------------------------------
# Success check
# ----------------------------------------------------------------------------------------------------------
# ORACLE: test harness ends the episode early on success; the robot decides nothing from it
# ----------------------------------------------------------------------------------------------------------
# What the fixed eagle camera must see
# ----------------------------------------------------------------------------------------------------------
# DEPRECATED (task aa62 closeout, decision 3, Dec 8): use view_points_world(world, model, data, cfg, beaker_cfg) instead. Kept until the stance/nav conversation moves its callers
# (src/stance_select.py, src/stance_checks.py, src/task_points.py, experiments/camera_mount_search.py). Reads the simulator: CHEATING if used by a decision.
def view_points(model, data, cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """LEGACY (task aa62 harness leftovers, Part 1): the same points as view_points_world(), read from the simulator. Kept only for callers
    outside the task module not yet switched (src/stance_checks.py default, src/camera_mount_search.py: the stance and camera conversation). Listed in
    the guard, owner stance/nav and camera (report, Part 3). The task's own code uses view_points_world().

    Returns the world points the fixed eagle camera has to see for this task: the beaker, the hotplate and both grippers.

    Corners of the beaker's and the hotplate's bounding boxes (so their whole bodies fit, not just their centres) and, for each arm of
    cfg["view_arms"], the gripper's tool centre point (TCP), hand origin and finger tips (at whatever pose the arm is in).

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): Its current data (the points follow the current poses).
        cfg (dict): Task configuration; "view_arms" (tuple of "left" / "right"; both if missing) picks the grippers. Defaults to task_config.TASK_CFG.
        beaker_cfg (dict): The beaker's configuration, for its size (the box is outer_diameter wide and height tall). Defaults to task_config.BEAKER_CFG.

    Returns:
        dict: Maps a point name to its world position (numpy.ndarray of 3 values, metres): "beaker_corner0" to "beaker_corner7",
        "hotplate_corner0" to "hotplate_corner7", and for every side "<side>_gripper_tcp", "<side>_gripper_hand", "<side>_gripper_tip0" and
        "<side>_gripper_tip1". Empty if the scene has no body "task_beaker".
    """
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, BEAKER_BODY) < 0:
        return {}
    pts = {}

    def box(name, center, half):
        """Adds the 8 corners of a box to `pts` as "<name>_corner0" to "<name>_corner7".

        Args:
            name (str): Prefix of the point names.
            center (array-like): World position of the box centre, 3 values in metres.
            half (array-like): Half extents of the box along world x, y, z, 3 values in metres.
        """
        for i, (sx, sy, sz) in enumerate(((a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1))):
            pts[f"{name}_corner{i}"] = np.array(center) + np.array([sx, sy, sz]) * np.array(half)

    r, hh = beaker_cfg["outer_diameter"] / 2, beaker_cfg["height"] / 2
    bpos = data.body(BEAKER_BODY).xpos
    box(BEAKER_ID, bpos + [0, 0, hh], [r, r, hh])
    hot = data.body(HOTPLATE_BODY).xpos
    base = model.geom("task_hotplate_base")
    box(HOTPLATE_ID, hot + [0, 0, float(model.geom_size[base.id][2])], [float(model.geom_size[base.id][0]), float(model.geom_size[base.id][1]),
                                                                       float(model.geom_size[base.id][2])])
    for side in cfg.get("view_arms", ("left", "right")):
        hand = data.body(f"openarm_{side}_hand")
        R = hand.xmat.reshape(3, 3)
        tcp = data.body(f"openarm_{side}_hand_tcp").xpos
        pts[f"{side}_gripper_tcp"] = tcp.copy()
        pts[f"{side}_gripper_hand"] = hand.xpos.copy()
        for k, sgn in enumerate((-1, 1)):                                  # the finger tips: 1.5 cm past the TCP, +-4.5 cm across
            pts[f"{side}_gripper_tip{k}"] = tcp + R @ np.array([0.0, sgn * 0.045, 0.015])
    return pts


def view_points_world(world, model, data, cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """The world points the fixed eagle camera has to see for this task, with the beaker and the hotplate from the WORLD MODEL (task aa62 harness
    leftovers, Part 1; required world argument).

    The beaker's box: the entry "beaker"'s stored position (its base centre) raised by half its configured height; its half extents from
    beaker_cfg. The hotplate's box: the entry "hotplate"'s stored catalog shape (its centre and half extents). The grippers are the robot's own links,
    read through the sensors door (robot_sensors.link_pose): the robot's own state, not the world's.

    Args:
        world (WorldModel): A refreshed world model with the entries "beaker" and "hotplate".
        model (mujoco.MjModel): The model, for the robot's link ids (ROBOT MODEL: the body names of the arms).
        data (mujoco.MjData): The current state (the grippers' poses).
        cfg (dict): Task configuration; "view_arms" picks the grippers. Defaults to task_config.TASK_CFG.
        beaker_cfg (dict): The beaker's configuration, for its size. Defaults to task_config.BEAKER_CFG.

    Returns:
        dict: As view_points(): "beaker_corner0" to "beaker_corner7", "hotplate_corner0" to "hotplate_corner7", and per side "<side>_gripper_tcp",
        "<side>_gripper_hand", "<side>_gripper_tip0", "<side>_gripper_tip1". Empty if the world has no beaker.
    """
    try:
        beaker = world.get(BEAKER_ID)
    except KeyError:
        return {}
    pts = {}

    def box(name, center, half):
        """Adds the 8 corners of a box to `pts` as "<name>_corner0" to "<name>_corner7" (the same corners as view_points())."""
        for i, (sx, sy, sz) in enumerate(((a, b, c) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1))):
            pts[f"{name}_corner{i}"] = np.array(center) + np.array([sx, sy, sz]) * np.array(half)

    r, hh = beaker_cfg["outer_diameter"] / 2, beaker_cfg["height"] / 2
    box(BEAKER_ID, np.array(beaker.position, float) + [0, 0, hh], [r, r, hh])
    hp = world.get(HOTPLATE_ID).properties["catalog_geometry"]
    box(HOTPLATE_ID, np.array(hp["centre"], float), np.array(hp["size"], float))
    for side in cfg.get("view_arms", ("left", "right")):
        hand_pos, hand_R = rs.link_pose(data, model.body(f"openarm_{side}_hand").id)          # ROBOT MODEL: the robot's own link (labelled in the guard)
        tcp_pos, _ = rs.link_pose(data, model.body(f"openarm_{side}_hand_tcp").id)              # ROBOT MODEL: the robot's own tool point (labelled in the guard)
        pts[f"{side}_gripper_tcp"] = tcp_pos.copy()
        pts[f"{side}_gripper_hand"] = hand_pos.copy()
        for k, sgn in enumerate((-1, 1)):                                  # the finger tips: 1.5 cm past the TCP, +-4.5 cm across
            pts[f"{side}_gripper_tip{k}"] = tcp_pos + hand_R @ np.array([0.0, sgn * 0.045, 0.015])
    return pts


def home_targets(model, cfg=TASK_CFG):
    """Gives the joint targets of both arms' home pose, with the random variation applied.

    The values of cfg["home_q_left"] and cfg["home_q_right"] plus a uniform draw within +-cfg["home_variation_rad"] per joint (a separate draw for each arm,
    from a generator seeded with cfg["home_variation_seed"]), clipped to the joint limits. With the variation all zeros (the default) it returns the
    configured poses exactly.

    Args:
        model (mujoco.MjModel): The model, for the joint limits of the arms.
        cfg (dict): Task configuration. Defaults to task_config.TASK_CFG.

    Returns:
        dict: {"left": numpy.ndarray of 7 joint angles in radians, "right": the same}.
    """
    rng = np.random.default_rng(cfg.get("home_variation_seed", 0))
    spread = np.array(cfg.get("home_variation_rad", (0.0,) * 7), float)
    out = {}
    for side in ("left", "right"):
        q = np.array(cfg[f"home_q_{side}"], float) + rng.uniform(-spread, spread)
        lim = model.jnt_range[arm_ids(model, side)["jnt"]]     # ROBOT MODEL: the arm joints' limits, the robot's own geometry (home_targets is computed from the config home pose, the seeded spread and these limits; no bench or object input)
        out[side] = np.clip(q, lim[:, 0], lim[:, 1])
    return out


# ----------------------------------------------------------------------------------------------------------
# The task for the generic episode runner
# ----------------------------------------------------------------------------------------------------------
def _view_points_for(model, data, task_cfg, beaker_cfg):
    """view_points_world() with a world model built from the live state (the make_task "view_points" key): the world is built here, per call."""
    from src.world_model import make_sim_world_model          # lazy: src/world_model.py imports this module
    return view_points_world(make_sim_world_model(model, data, task_cfg, beaker_cfg), model, data, task_cfg, beaker_cfg)


def make_task(arm_stage=None, task_cfg=TASK_CFG, staging_cfg=STAGING_CFG, episode_cfg=EPISODE_CFG, success_cfg=SUCCESS_CFG, beaker_cfg=BEAKER_CFG):
    """Packages the beaker task for src/episode_runner.run_episode().

    Args:
        arm_stage (callable | None): Factory arm_stage(model, data) -> stage dictionary for the stage that owns the arms after the handoff (see
            src/sequential_policy.py). None means the hold stage. Defaults to None.
        task_cfg (dict): Task poses. Defaults to TASK_CFG.
        staging_cfg (dict): Staging speeds, ramps and tolerances. Defaults to STAGING_CFG.
        episode_cfg (dict): Time limits and run settings: "timeout_after_handoff" and "operator_timeout" (seconds), "log_hz", "exclusive"
            and "spawn_z" (metres). Defaults to EPISODE_CFG.
        success_cfg (dict): Success check thresholds. Defaults to SUCCESS_CFG.
        beaker_cfg (dict): The beaker configuration the model was built with (load_task); saved in the recipe so that replay builds the same one.
            Defaults to BEAKER_CFG.

    Returns:
        dict: The task, with the keys the runner reads: "name", "reset" (model, data -> spawn dict), "make_policy" (model, data -> policy source),
        "check_success" (model, data -> (bool, diagnostics)), "limits" (the time limits and run settings), "log_extras" (model -> (column names,
        row function of data)), "view_points" (model, data -> world points the camera must see), "handoff_camera" ("eagle_cam"), "handoff_label"
        ("DONE"), "recipe" (how replay rebuilds the model) and "meta" (configuration saved in a recording).
    """
    def reset(model, data):
        """Resets the simulation state, places the task objects and returns where the robot is to spawn."""
        mujoco.mj_resetData(model, data)
        apply_task_poses(model, data, task_cfg)
        return {"spawn_pos": [task_cfg["spawn_xy"][0], task_cfg["spawn_xy"][1], episode_cfg["spawn_z"]], "spawn_yaw": task_cfg["spawn_yaw"]}

    def make_policy(model, data):
        """Builds the staging stage followed by the arm stage (hold if none was given)."""
        from src.task_policy import make_task_policy         # imported here: task_policy imports staging_source, which imports this file
        return make_task_policy(model, data, task_cfg, staging_cfg, arm_stage(model, data) if arm_stage else None)

    def log_extras(model):
        """Gives the beaker's position as extra log columns (ORACLE, logs only: the reads are in src/oracle.py, imported here to avoid a cycle)."""
        from src import oracle as oracle_door
        adr = oracle_door.beaker_free_qadr(model)
        return ["beaker_x", "beaker_y", "beaker_z"], lambda data: [f"{v:.9f}" for v in oracle_door.beaker_qpos(data, adr, 3)]

    return {"name": "beaker_hotplate", "reset": reset, "make_policy": make_policy,
            "check_success": lambda model, data: check_success(model, data, success_cfg),
            "limits": dict(episode_cfg), "log_extras": log_extras,
            "view_points": lambda model, data: _view_points_for(model, data, task_cfg, beaker_cfg),
            "handoff_camera": "eagle_cam", "handoff_label": "DONE",
            "recipe": {"entry": "src.task_beaker_hotplate:rebuild_task", "cfg": {"task_cfg": task_cfg, "beaker_cfg": beaker_cfg},
                       "success": "src.task_beaker_hotplate:check_success"},       # replay: the success check that switches the face to the smile
            "meta": {"task_cfg": task_cfg, "staging_cfg": staging_cfg, "episode_cfg": episode_cfg}}


def rebuild_task(cfg, meta):
    """Rebuilds the model of a recorded beaker episode (called by src/replay.py from a recording's recipe).

    Args:
        cfg (dict): The recipe's configuration: {"task_cfg": the task poses used by the recorded run, "beaker_cfg": its beaker (BEAKER_CFG if missing:
            recordings made before the hollow beaker have none and cannot be replayed with this model)}.
        meta (dict): The recording's meta.json, whose "robot_specs"/"CAMERA_SPECS" gives the cameras the model was built with.

    Returns:
        tuple: (model, data, reset), where reset(model, data) repeats what the live run did to the state before the loop started.
    """
    task_cfg = cfg["task_cfg"]
    sim = load_task(cfg=task_cfg, cameras=meta["robot_specs"]["CAMERA_SPECS"], beaker_cfg=cfg.get("beaker_cfg", BEAKER_CFG))

    def reset(model, data):
        """Resets the state and places the task objects, as the task's reset does."""
        mujoco.mj_resetData(model, data)
        apply_task_poses(model, data, task_cfg)

    return sim.model, sim.data, reset


def run_beaker_episode(make_arm_stage, model, data, task_cfg=TASK_CFG, staging_cfg=STAGING_CFG, episode_cfg=EPISODE_CFG, **kwargs):
    """Runs one beaker episode: builds the task with make_task() and calls the generic runner.

    A shorthand for the tests, which vary the arm stage and the configuration.

    Args:
        make_arm_stage (callable | None): Arm stage factory, see make_task().
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): Simulation state.
        task_cfg (dict): Task poses. Defaults to TASK_CFG.
        staging_cfg (dict): Staging configuration. Defaults to STAGING_CFG.
        episode_cfg (dict): Time limits and run settings. Defaults to EPISODE_CFG.
        **kwargs: Passed to src/episode_runner.run_episode() (mode, viewer, out_dir, handoff_frame, held, loop_cfg, record_dir, extra_sources).

    Returns:
        dict: The episode summary of run_episode().
    """
    from src.episode_runner import run_episode
    return run_episode(make_task(make_arm_stage, task_cfg, staging_cfg, episode_cfg), model, data, **kwargs)
