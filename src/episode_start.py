"""The episode start, spawn and scene setup writes (no-peeking rule, DECIDED 2026-12-04, task aa62 Part 3).

These write the simulator's INITIAL state: where the robot and the beaker start, and zero velocities at rest before an episode begins. They are
not commands the robot sends and not robot decisions, so they sit in the SIMULATOR TOOLS category of the guard
(experiments/no_peeking_guard_test.py), with the reason written here. Each function does exactly the write the caller did before (values
unchanged).

Contents:
    set_qpos(data, index, values): the start pose of a body or the robot (positions and quaternions).
    set_qvel(data, index, value): zero velocities at rest before an episode, or during the settle.
    place_hotplate(model, data, xy, z): the hotplate's place (a free joint, Dec 24: its pose is qpos, no longer a body_pos edit).
    apply_task_poses(model, data, cfg): the beaker task's object poses at the start (moved here from src/task_beaker_hotplate.py, task aa62 harness leftovers, Part 5).
    spawn_and_settle(sim, cfg): the robot's spawn and rest (moved here from src/task_beaker_hotplate.py, Part 5).
The task module keeps both names as re-exports, so the callers do not change.
"""

import mujoco
import numpy as np

from src.task_config import BEAKER_CFG, HOTPLATE_JOINT, TASK_CFG


def set_qpos(data, index, values):
    """Sets the start positions: a slice or index of the generalised positions. SIMULATOR TOOLS (episode start, spawn, scene setup)."""
    data.qpos[index] = values


def set_qvel(data, index, value):
    """Sets the start velocities (usually zero): a slice or index of the generalised velocities. SIMULATOR TOOLS (episode start, scene setup)."""
    data.qvel[index] = value


def place_hotplate(model, data, xy, z):
    """Writes the hotplate's place as a free-joint pose: (x, y, z) of the body origin (the bottom centre of its base), unrotated. SIMULATOR TOOLS (scene setup).

    The hotplate used to be a static body placed by editing the model's body_pos. It is a free body now, so its place is qpos. The pose goes into
    model.qpos0 (the joint's reference pose, which every MjData made from this model afterwards starts from: the stance checkers, the scratch states and the
    task-point builder make their data that way) and, when data is given, into data.qpos with zero velocity (the live state).

    Args:
        model (mujoco.MjModel): The task model (its qpos0 is written).
        data (mujoco.MjData or None): The state to place it in; None writes only the model's reference pose.
        xy (sequence of float): World x, y of the hotplate's centre, metres.
        z (float): World z of the body origin, metres (the bench top height when it stands on the bench).
    """
    j = model.joint(HOTPLATE_JOINT)
    adr, dof = int(j.qposadr[0]), int(j.dofadr[0])
    pose = [float(xy[0]), float(xy[1]), float(z), 1.0, 0.0, 0.0, 0.0]
    model.qpos0[adr:adr + 7] = pose
    if data is not None:
        set_qpos(data, slice(adr, adr + 7), pose)
        set_qvel(data, slice(dof, dof + 6), 0.0)


def apply_task_poses(model, data, cfg=TASK_CFG):
    """Writes the object poses from the config into the model and data, without stepping.

    The hotplate and the beaker are both free joints, so their poses go into qpos (the hotplate's also into the model's reference pose qpos0, see
    place_hotplate), with velocities set to zero. Both rest on the bench top (see bench_top_z), the beaker
    starting beaker_settle_clearance above it. The kinematics are updated with mj_forward.

    Args:
        model (mujoco.MjModel): The task model; its qpos0 for the joint "task_hotplate_free" is changed.
        data (mujoco.MjData): Its data; the qpos and qvel of the joints "task_hotplate_free" and "task_beaker_free" are changed.
        cfg (dict): Task configuration with the keys "hotplate_xy" and "beaker_xy" (world x, y in metres) and
            "beaker_settle_clearance" (metres). Defaults to task_config.TASK_CFG.
    """
    from src.task_beaker_hotplate import bench_top_z      # lazy: the task module imports this module
    top = bench_top_z(model)
    place_hotplate(model, data, cfg["hotplate_xy"], top)                 # SIMULATOR TOOLS: the hotplate's start place (a free joint since Dec 24)
    jq = model.joint("task_beaker_free").qposadr[0]
    set_qpos(data, slice(jq, jq + 7), [cfg["beaker_xy"][0], cfg["beaker_xy"][1], top + cfg["beaker_settle_clearance"], 1, 0, 0, 0])
    beaker_dof = model.joint("task_beaker_free").dofadr[0]
    set_qvel(data, slice(beaker_dof, beaker_dof + 6), 0.0)           # SIMULATOR TOOLS: the beaker's start at rest (task aa62 Part 3)
    mujoco.mj_forward(model, data)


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
    from src import command_channel, robot_specs, robot_sensors as rs       # lazy: keeps this module's import light (the task module imports it)
    from src.task_beaker_hotplate import yaw_to_quat
    model, data = sim.model, sim.data
    set_qpos(data, slice(0, 3), [cfg["spawn_xy"][0], cfg["spawn_xy"][1], 0.22])     # SIMULATOR TOOLS: the robot's spawn pose (task aa62 Part 3)
    set_qpos(data, slice(3, 7), yaw_to_quat(cfg["spawn_yaw"]))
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
        set_qvel(data, model.jnt_dofadr[j], 0.0)                 # SIMULATOR TOOLS: the rest setup
    mujoco.mj_forward(model, data)
    run(cfg["resettle_s"])

    return {"hold": hold, "ped": ped, "wheels": wheels, "base_dof": dof, "ff": ff}


def scene_heights_from_model(model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """SIMULATOR TOOLS (task setup, task aa62 harness leftovers, Part 1): the task's heights read from the freshly loaded scene, once, before any
    world model exists (src/task_beaker_hotplate.task_heights uses it for the world model's config source). Moved here from scene_heights().
    The world model's own heights come from scene_heights(world) in src/task_beaker_hotplate.py.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): Its data, after the task poses are applied and a forward pass is done.
        task_cfg (dict): TASK_CFG. Defaults to it.
        beaker_cfg (dict): BEAKER_CFG. Defaults to it.

    Returns:
        dict: "bench_top", "plate_top", "beaker_z" and "beaker_height", as scene_heights(world).
    """
    from src.task_beaker_hotplate import bench_top_z, plate_top_z      # lazy: the task module imports this one
    return {"bench_top": bench_top_z(model), "plate_top": plate_top_z(model, data), "beaker_z": float(data.site("beaker_base").xpos[2]),
            "beaker_height": float(beaker_cfg["height"])}
