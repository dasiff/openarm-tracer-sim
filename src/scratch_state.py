"""Scratch copies of the simulation state, built from the robot's sensed joints and the world model (DECIDED 2026-12-02, four-doors rule, Part 1).

A check (the full check, the stance checks, the trial run, the occlusion ray test) never copies the live MjData. It starts from:
  * the robot's own joints, as the sensors read them (src/robot_sensors.py), and
  * the base pose and the object poses and shapes, as the world model holds them (src/world_model.py; STAND-IN truth until perception).
A scratch MjData is made here, the joints are written into it, the base and the free objects are placed from the world model, and then the
kinematics are computed. The check runs on that copy (kinematics, contacts, or a render), never on the live state.

The fixed scene (walls, bench, the hotplate's body) keeps the scene file's pose: it is fixed equipment, a MAP fixture (src/lab_map.py).

    rq = robot_joint_addresses(model)                   # model metadata, read once: {qpos address: dof address}
    d = scratch_state(model, world, robot_q)            # robot_q: {qpos address: sensed angle}
"""

import mujoco
import numpy as np

from src.localization_map import robot_body_ids


def robot_joint_addresses(model):
    """The robot's own joints (its arms, fingers and pedestal: every joint of a robot body except the base's free joint).

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        dict: {qpos address: dof address} for each such joint, in model order.
    """
    bodies = set(robot_body_ids(model))
    base_free = set()
    out = {}
    for j in range(model.njnt):
        b = int(model.jnt_bodyid[j])
        if b not in bodies:
            continue
        if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
            base_free.add(j)
            continue
        out[int(model.jnt_qposadr[j])] = int(model.jnt_dofadr[j])
    return out


class SensedKinematics:
    """One reusable scratch state for the robot's kinematics (the control loop's): refreshed every tick from the sensed joints and the world
    model's base pose, then read by the kinematic consumers (gravity feedforward, sag layer, elbow guard, pad point). Objects are not placed in
    it (the robot's own kinematics do not need them). The live MjData is never passed to a kinematic consumer.

    Attributes:
        model (mujoco.MjModel): The compiled model.
        world (WorldModel): Gives the base pose (world.base_pose()).
        data (mujoco.MjData): The scratch state, refreshed in place.
        robot_qadr (list of int): The qpos addresses of the robot's own joints (the sensed ones).
    """

    def __init__(self, model, world):
        """Makes the scratch state.

        Args:
            model (mujoco.MjModel): The compiled model.
            world (WorldModel): The knowledge base, with its base pose written by a source (src/world_model.BaseTruthSource).
        """
        self.model, self.world = model, world
        self.data = mujoco.MjData(model)
        self.data.qpos[:] = model.qpos0
        self.robot_qadr = list(robot_joint_addresses(model).keys())

    def refresh(self, sensed):
        """Writes the sensed joints and the base pose into the scratch and computes the kinematics.

        Args:
            sensed (dict): {qpos address: sensed angle} of the robot's own joints.

        Returns:
            mujoco.MjData: The scratch state (self.data).
        """
        d = self.data
        base = self.world.base_pose()
        d.qpos[0:3] = (base.x, base.y, base.z)
        d.qpos[3:7] = base.quat
        for adr, val in sensed.items():
            d.qpos[int(adr)] = float(val)
        mujoco.mj_forward(self.model, d)
        return d


def scratch_state(model, world, robot_q, robot_dq=None):
    """Builds a scratch MjData: the sensed robot joints, the base pose and the free objects from the world model, kinematics computed.

    Args:
        model (mujoco.MjModel): The compiled model.
        world (WorldModel): The knowledge base (base pose, objects and loose furniture with their "body" and "quat" properties).
        robot_q (dict): {qpos address: sensed joint angle} of the robot's own joints (src/robot_sensors.joint_angles).
        robot_dq (dict or None): {dof address: sensed velocity}; zero when None.

    Returns:
        mujoco.MjData: The scratch state, with mj_kinematics applied. The live simulation is not touched.
    """
    d = mujoco.MjData(model)
    d.qpos[:] = model.qpos0
    for adr, val in robot_q.items():
        d.qpos[int(adr)] = float(val)
    for adr, val in (robot_dq or {}).items():
        d.qvel[int(adr)] = float(val)
    base = world.base_pose()
    d.qpos[0:3] = (base.x, base.y, base.z)
    d.qpos[3:7] = base.quat
    for e in world.entries():
        body = e.properties.get("body")
        if body is None or "quat" not in e.properties:
            continue                                                 # fixtures and fixed bodies keep the scene file's pose
        b = model.body(body).id
        j = int(model.body_jntadr[b])
        if j < 0 or int(model.body_jntnum[b]) == 0:
            continue
        adr = int(model.jnt_qposadr[j])
        d.qpos[adr:adr + 3] = np.asarray(e.position, float)
        d.qpos[adr + 3:adr + 7] = np.asarray(e.properties["quat"], float)
    mujoco.mj_kinematics(model, d)
    return d
