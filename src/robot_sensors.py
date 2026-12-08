"""Door 1 of the four-doors rule: the robot's own sensors (DECIDED 2026-12-02, David).

Every runtime or scripted read of the robot's own state goes through this module: the joint positions and velocities (encoders), the motor
effort (the applied actuator force, the current-based estimate on hardware), the finger positions, the pedestal height and the clock.
Nothing else in the runtime reads MjData directly for these. The base pose is NOT a sensor here: it comes from the world model
(src/world_model.robot_base_pose, STAND-IN until the localizer exists). Objects are not sensed here either (world model).

The functions take the live MjData (the simulator's state, which stands in for the robot's hardware) and an index array the caller has
looked up once from the model's joint and actuator tables (model metadata, which the robot's own description provides).

    qadr = [int(model.jnt_qposadr[j]) for j in ...]        # model metadata, read once
    angles = joint_angles(data, qadr)                      # encoder positions, radians
    efforts = actuator_efforts(data, act_ids)              # motor effort, newton metres (rotary) or newtons (slide)
"""

import numpy as np


def joint_angles(data, qadr):
    """Reads the encoder positions of some joints.

    Args:
        data (mujoco.MjData): The live state (the robot's hardware, in the sim).
        qadr (sequence of int): Positions of the joints in the generalised position vector.

    Returns:
        numpy.ndarray: Positions, radians (metres for slide joints). A copy.
    """
    return np.array(data.qpos[list(qadr)], dtype=float)


def joint_angle(data, qadr):
    """Reads one encoder position. Returns a float."""
    return float(data.qpos[int(qadr)])


def joint_velocities(data, dadr):
    """Reads the velocities of some joints (from encoder differences on hardware).

    Args:
        data (mujoco.MjData): The live state.
        dadr (sequence of int): Addresses of the joints' first degrees of freedom.

    Returns:
        numpy.ndarray: Velocities, radians or metres per second. A copy.
    """
    return np.array(data.qvel[list(dadr)], dtype=float)


def joint_velocity(data, dadr):
    """Reads one joint velocity. Returns a float."""
    return float(data.qvel[int(dadr)])


def actuator_efforts(data, act_ids):
    """Reads the motor effort of some actuators: the force each one applied (the current-based estimate on hardware).

    Args:
        data (mujoco.MjData): The live state.
        act_ids (sequence of int): Actuator ids.

    Returns:
        numpy.ndarray: Efforts (newton metres for rotary joints, newtons for slides). A copy.
    """
    return np.array(data.actuator_force[list(act_ids)], dtype=float)


def actuator_effort(data, act_id):
    """Reads one actuator's effort. Returns a float."""
    return float(data.actuator_force[int(act_id)])


def all_actuator_efforts(data):
    """Reads every actuator's effort (for the logs and the arm torque record). A copy."""
    return np.array(data.actuator_force, dtype=float)


def clock(data):
    """The robot's clock, seconds. In the sim it is the simulator's time."""
    return float(data.time)


def commanded(data):
    """Reads back the commands the robot itself sent (its own targets, one per actuator). A copy. Not a sensor, but the robot knows its own commands."""
    return np.array(data.ctrl, dtype=float)


def link_pose(data, body_id):
    """Reads the pose of one of the robot's own links (forward kinematics of the encoders on hardware; the simulator's body frame here).

    Args:
        data (mujoco.MjData): The state the kinematics are current for.
        body_id (int): The link's body id.

    Returns:
        tuple: (position (3,), rotation (3, 3)) of the link in the world. Copies.
    """
    b = int(body_id)
    return np.array(data.xpos[b], dtype=float), np.array(data.xmat[b], dtype=float).reshape(3, 3)


def geom_pose(data, geom_id):
    """Reads the pose of one of the robot's own collision geoms (the same as link_pose, for a geom frame).

    Returns:
        tuple: (position (3,), rotation (3, 3)) of the geom in the world. Copies.
    """
    g = int(geom_id)
    return np.array(data.geom_xpos[g], dtype=float), np.array(data.geom_xmat[g], dtype=float).reshape(3, 3)


def base_tilt(data):
    """Reads the roll and pitch of the robot base (what the base's inertial sensor would report, task aa62 Part 2). The heading (yaw) is left out on purpose:
    gravity has no horizontal part, so the heading does not change how gravity loads the arms. The base is level in the simulation today: (0, 0).

    Args:
        data (mujoco.MjData): The state (the base's free joint is qpos 0 to 6: position, then the orientation quaternion w, x, y, z).

    Returns:
        tuple: (roll, pitch) in radians.
    """
    w, x, y, z = (float(v) for v in data.qpos[3:7])
    roll = float(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch = float(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
    return roll, pitch

