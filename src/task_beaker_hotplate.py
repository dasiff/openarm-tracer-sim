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
from src.task_config import BEAKER_CFG, EPISODE_CFG, STAGING_CFG, SUCCESS_CFG, TASK_CFG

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


def plate_top_z(model, data):
    """The hotplate's top surface height (world, metres) from the scene: the carry reference of a pick (the surface the next place goes to) and the place's target height.

    Args:
        model (mujoco.MjModel): The task model with the geom "task_hotplate_top_plate".
        data (mujoco.MjData): Its data, after a forward pass (the geom's world position).

    Returns:
        float: World z of the top face of the hotplate's plate, in metres.
    """
    g = model.geom("task_hotplate_top_plate").id
    return float(data.geom_xpos[g][2] + model.geom_size[g][2])


def scene_heights(model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """THE source of the task's heights (world z, metres), read from the scene. Every reader of a height takes it from here or from the same model
    (the simulator's world model, the stance-time world model via task_heights, the pick path and the place target).

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): Its data, after the task poses are applied and a forward pass is done.
        task_cfg (dict): TASK_CFG (the beaker's settle clearance is read from it). Defaults to it.
        beaker_cfg (dict): BEAKER_CFG (the beaker's height). Defaults to it.

    Returns:
        dict: "bench_top" (the bench top's surface), "plate_top" (the hotplate's plate top), "beaker_z" (the beaker's base site: the beaker's bottom centre)
            and "beaker_height" (the beaker's height above its bottom, from its configuration).
    """
    return {"bench_top": bench_top_z(model), "plate_top": plate_top_z(model, data), "beaker_z": float(data.site("beaker_base").xpos[2]),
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
        _HEIGHTS[key] = scene_heights(sim.model, sim.data, task_cfg, beaker_cfg)
    return dict(_HEIGHTS[key])


def apply_task_poses(model, data, cfg=TASK_CFG):
    """Writes the object poses from the config into the model and data, without stepping.

    The hotplate is a static body, so moving it is a body_pos edit of the model; the beaker is a free joint, so its
    position and orientation go into qpos, with its velocity set to zero. Both rest on the bench top (see bench_top_z), the beaker
    starting beaker_settle_clearance above it. The kinematics are updated with mj_forward.

    Args:
        model (mujoco.MjModel): The task model; its body_pos for "task_hotplate" is changed.
        data (mujoco.MjData): Its data; the qpos and qvel of the joint "task_beaker_free" are changed.
        cfg (dict): Task configuration with the keys "hotplate_xy" and "beaker_xy" (world x, y in metres) and
            "beaker_settle_clearance" (metres). Defaults to task_config.TASK_CFG.
    """
    top = bench_top_z(model)
    hp = model.body("task_hotplate")
    model.body_pos[hp.id] = [cfg["hotplate_xy"][0], cfg["hotplate_xy"][1], top]
    jq = model.joint("task_beaker_free").qposadr[0]
    episode_start.set_qpos(data, slice(jq, jq + 7), [cfg["beaker_xy"][0], cfg["beaker_xy"][1], top + cfg["beaker_settle_clearance"], 1, 0, 0, 0])
    beaker_dof = model.joint("task_beaker_free").dofadr[0]
    episode_start.set_qvel(data, slice(beaker_dof, beaker_dof + 6), 0.0)           # SIMULATOR TOOLS: the beaker's start at rest (task aa62 Part 3)
    mujoco.mj_forward(model, data)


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


def spawn_and_settle(sim, cfg=TASK_CFG):
    """Places the robot at the spawn pose and brings it to rest like combined_controller.py does.

    The base is dropped from a height of 0.22 m at cfg["spawn_xy"] with yaw cfg["spawn_yaw"]. It is then simulated for
    cfg["warmup_s"] with all non-wheel actuators held at their start command (arms and fingers at zero, the pedestal at its default
    command) and the base held still except for its height. Then the arm and finger joint angles
    reached are captured as the resting pose and held for cfg["resettle_s"]. The data of `sim` is advanced.

    Args:
        sim (RobotSimulator): The simulator from load_task; its data is changed.
        cfg (dict): Task configuration with the keys "spawn_xy" (world x, y in metres), "spawn_yaw" (radians), "warmup_s" and
            "resettle_s" (seconds). Defaults to task_config.TASK_CFG.

    Returns:
        dict: With the keys
            "hold" (numpy.ndarray): The full ctrl vector that holds the resting pose: the captured arm and finger joint angles,
                the pedestal at its default command (robot_specs.PEDESTAL_SPECS["target_height"]);
                the wheel motors stay at ctrl 0.
            "ped" (int): Actuator id of the pedestal lift.
            "wheels" (set of int): Actuator ids of the two wheel motors.
            "base_dof" (int): Address in qvel of the base's free joint.
            "ff": the gravity feedforward (src/gravity_ff.for_tests): call ff.apply(data.ctrl, data) after writing `hold`, before each step (a no-op under the "physics" setting).
    """
    model, data = sim.model, sim.data
    episode_start.set_qpos(data, slice(0, 3), [cfg["spawn_xy"][0], cfg["spawn_xy"][1], 0.22])     # SIMULATOR TOOLS: the robot's spawn pose (task aa62 Part 3)
    episode_start.set_qpos(data, slice(3, 7), yaw_to_quat(cfg["spawn_yaw"]))
    mujoco.mj_forward(model, data)

    dof = int(model.jnt_dofadr[0])                   # the base's free joint (the first joint)
    ped = model.actuator(robot_specs.PEDESTAL_SPECS["actuator_name"]).id
    wheels = {model.actuator("left_motor").id, model.actuator("right_motor").id}
    unclaimed = [a for a in range(model.nu) if a not in wheels]
    hold = np.zeros(model.nu)
    hold[ped] = robot_specs.PEDESTAL_SPECS["target_height"]
    from src.gravity_ff import for_tests
    ff = for_tests(model)                            # M185: the arm's gravity feedforward under the "feedforward" setting (nothing under "physics"); callers that go on stepping with "hold" apply st["ff"] too

    def run(seconds):
        """Simulates `seconds` with ctrl set to `hold` and the base held still.

        It reads `hold`, `dof`, `model` and `data` of the enclosing function and steps `data`: each physics step writes `hold`
        into ctrl, sets the base's x and y velocity and its three angular velocities to zero (the height is left to physics so the
        robot settles onto its wheels) and then steps.

        Args:
            seconds (float): Simulated time, in seconds; rounded to a whole number of steps at robot_specs.PHYSICS_HZ.
        """
        for _ in range(int(round(seconds * robot_specs.PHYSICS_HZ))):
            command_channel.set_targets(data, hold)
            ff.apply(command_channel.live_targets(data), data)
            command_channel.set_base_velocity(data, dof, 0.0, 0.0, 0.0)     # base held still: xy, roll, pitch, yaw rate; z is left to physics so the robot settles onto its wheels
            mujoco.mj_step(model, data)

    run(cfg["warmup_s"])
    for a in unclaimed:                     # capture the drooped pose; kill any residual swing
        if a == ped:
            continue
        j = int(model.actuator_trnid[a, 0])
        hold[a] = rs.joint_angle(data, model.jnt_qposadr[j])                  # the sensed joint (door 1)
        episode_start.set_qvel(data, model.jnt_dofadr[j], 0.0)                 # SIMULATOR TOOLS: the rest setup
    mujoco.mj_forward(model, data)
    run(cfg["resettle_s"])

    return {"hold": hold, "ped": ped, "wheels": wheels, "base_dof": dof, "ff": ff}


# ----------------------------------------------------------------------------------------------------------
# Success check
# ----------------------------------------------------------------------------------------------------------
# ORACLE: test harness ends the episode early on success; the robot decides nothing from it
def check_success(model, data, cfg=SUCCESS_CFG):
    """ORACLE: checks whether the beaker is standing on the hotplate top and at rest (the judge of the episode, and the place verdict of
    the oracle door, which the orchestrator acts on: a robot decision input, left here; task aa62 Part 4).

    Checks whether the beaker is standing on the hotplate top and at rest.

    All of: (a) beaker_base xy inside the hotplate top footprint minus a margin, (b) beaker_base z within
    height_tol of hotplate_top z, (c) the beaker's z axis within upright_max_deg of world z, (d) linear speed
    below speed_max.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): Its current data.
        cfg (dict): Success configuration with the keys "beaker_site", "hotplate_site", "hotplate_plate_geom", "beaker_body",
            "footprint_margin" (m), "height_tol" (m), "upright_max_deg" (degrees) and "speed_max" (m/s). Defaults to
            task_config.SUCCESS_CFG.

    Returns:
        tuple: (success, diagnostics). success (bool) is True if all four conditions hold. diagnostics (dict) has one entry per
        condition, each a dict with "ok" (bool) and the measured value with its limit:
            "a_xy_in_footprint": "offset_xy_m" (beaker base x, y in the hotplate top frame, metres) and "allowed_half_extent_m"
                (half extent of the top plate less the margin, metres).
            "b_height": "dz_m" (beaker base height above the hotplate top, metres) and "tol_m".
            "c_upright": "tilt_deg" (angle between the beaker's z axis and world z, degrees) and "max_deg".
            "d_at_rest": "speed_m_s" (linear speed of the beaker's free joint, metres per second) and "max_m_s".
    """
    base = data.site(cfg["beaker_site"]).xpos
    top = data.site(cfg["hotplate_site"])
    top_pos, top_R = top.xpos, top.xmat.reshape(3, 3)
    half = model.geom_size[model.geom(cfg["hotplate_plate_geom"]).id][:2] - cfg["footprint_margin"]
    local = top_R.T @ (base - top_pos)                       # beaker_base in the hotplate top frame
    dz = float(base[2] - top_pos[2])
    body = model.body(cfg["beaker_body"])
    z_axis = data.xmat[body.id].reshape(3, 3)[:, 2]
    tilt = math.degrees(math.acos(float(np.clip(z_axis[2], -1.0, 1.0))))
    speed = float(np.linalg.norm(data.qvel[model.joint("task_beaker_free").dofadr[0]:][:3]))
    diag = {
        "a_xy_in_footprint": {"ok": bool(np.all(np.abs(local[:2]) <= half)), "offset_xy_m": local[:2].round(4).tolist(),
                              "allowed_half_extent_m": half.round(4).tolist()},
        "b_height": {"ok": abs(dz) <= cfg["height_tol"], "dz_m": round(dz, 4), "tol_m": cfg["height_tol"]},
        "c_upright": {"ok": tilt <= cfg["upright_max_deg"], "tilt_deg": round(tilt, 1), "max_deg": cfg["upright_max_deg"]},
        "d_at_rest": {"ok": speed < cfg["speed_max"], "speed_m_s": round(speed, 4), "max_m_s": cfg["speed_max"]},
    }
    return all(v["ok"] for v in diag.values()), diag


# ----------------------------------------------------------------------------------------------------------
# What the fixed eagle camera must see
# ----------------------------------------------------------------------------------------------------------
def view_points(model, data, cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """Returns the world points the fixed eagle camera has to see for this task: the beaker, the hotplate and both grippers.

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
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "task_beaker") < 0:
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
    bpos = data.body("task_beaker").xpos
    box("beaker", bpos + [0, 0, hh], [r, r, hh])
    hot = data.body("task_hotplate").xpos
    base = model.geom("task_hotplate_base")
    box("hotplate", hot + [0, 0, float(model.geom_size[base.id][2])], [float(model.geom_size[base.id][0]), float(model.geom_size[base.id][1]),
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
        lim = model.jnt_range[arm_ids(model, side)["jnt"]]
        out[side] = np.clip(q, lim[:, 0], lim[:, 1])
    return out


# ----------------------------------------------------------------------------------------------------------
# The task for the generic episode runner
# ----------------------------------------------------------------------------------------------------------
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
            "view_points": lambda model, data: view_points(model, data, task_cfg, beaker_cfg),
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
