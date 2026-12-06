"""The one command channel (four-doors rule, DECIDED 2026-12-04, task aa62 Part 3).

Every command the robot sends to the simulator goes through this module: the arm joint targets and the gripper targets (the position actuators'
data.ctrl), the gravity feedforward added to those targets, and the base velocity. The guard counts these writes under the COMMANDS category
(experiments/four_doors_guard_test.py), so no other runtime module writes data.ctrl or the base's velocity.

Behaviour is unchanged: each function does exactly the write that the caller did before (task aa62 Part 3).

Contents:
    set_target(data, a, value): one actuator's target.
    set_targets(data, values): the whole target vector.
    live_targets(data): the live target vector (the array the feedforward helper adds its offsets to, in place).
    offset_targets(ctrl, ids, lo, hi, off): the feedforward step: targets clipped to the joint range, plus the offset.
    set_base_velocity(data, base_dof, vx, vy, wz): the base's velocity command (x, y and yaw rate; roll and pitch zero; z left to physics).
"""

import numpy as np


def set_target(data, a, value):
    """Sets one actuator's target (the position target or the wheel torque command). COMMAND (channel)."""
    data.ctrl[a] = value


def set_targets(data, values):
    """Sets every actuator's target from a vector (copied into ctrl). COMMAND (channel)."""
    data.ctrl[:] = values


def live_targets(data):
    """The live target vector itself (not a copy): callers pass it to offset_targets or the feedforward. COMMAND (channel)."""
    return data.ctrl


def offset_targets(ctrl, ids, lo, hi, off):
    """Clips the targets of some actuators to their joint range and adds the feedforward offset to them, in place. COMMAND (channel).

    Args:
        ctrl (numpy.ndarray): The target vector (written in place).
        ids (sequence of int): The arm and gripper actuators.
        lo, hi (numpy.ndarray): Their joint ranges (lower and upper).
        off (numpy.ndarray): The offsets, one per actuator in ids.
    """
    ctrl[ids] = np.clip(ctrl[ids], lo, hi) + off


def set_base_velocity(data, base_dof, vx, vy, wz):
    """Sends the base's velocity command: world x and y velocities (m/s) and the yaw rate (rad/s). Roll and pitch are zero; z is left to physics. COMMAND (channel).

    Args:
        data (mujoco.MjData): The live state (its velocity vector is written).
        base_dof (int): Address of the base free joint's first degree of freedom.
        vx, vy (float): World-frame x and y velocities, metres per second.
        wz (float): Yaw rate about the world z axis, radians per second.
    """
    data.qvel[base_dof + 0] = vx
    data.qvel[base_dof + 1] = vy
    # qvel[base_dof + 2] (Z) left to physics
    data.qvel[base_dof + 3] = 0.0  # no roll
    data.qvel[base_dof + 4] = 0.0  # no pitch
    data.qvel[base_dof + 5] = wz
