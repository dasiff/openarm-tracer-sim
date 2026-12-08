"""Gravity feedforward torque for the arm joints (decisions-log M185): the stand-in for the real controller's gravity compensation.


The real motors run MIT mode: tau = kp (q* - q) + kd (qd* - qd) + tau_ff. Here tau_ff is gravity's pull on each arm joint at the measured pose, from the ARM'S OWN bodies only, and it is added
to the position actuator's target as ctrl = q_target + tau_ff / kp, which makes the actuator's force exactly kp (q_target - q) - kd qd + tau_ff (then limited to the motor's torque, as MIT mode
limits the sum). Gravity only: no Coriolis, no inertia term.

How a held object's weight stays out
  * The bodies that count are exactly the names in robot_specs.ARM_ACTUATOR_SPECS["gravcomp_bodies"] of each arm (link1 to link7, hand, hand_tcp, the two fingers): the robot's own links, whose
    masses are the arm description's (the model's body_mass of those bodies). The list is fixed by name; nothing else in the model is looked at.
  * Each body's own mass and its own centre of mass are used (mj_jacBodyCom: the body's centre of mass, not the subtree's), and `model.body_subtreemass` and the subtree centres are never read, so
    a body that is attached below (the beaker is a free body of the world, not a child of the hand) cannot enter through a parent.
  * The mass of any other body (the beaker, the plate, the battery, the base) is never read; the experiments/gravity_ff_test.py checks that the torque is unchanged when the beaker's mass changes.
  * Since M196 one thing besides the arm's own bodies can enter: the held object's MEASURED mass, read from the held-mass ramp (src/held_mass_ramp.mass_at, M217), as a straight-down
    weight at the pad centre. A replay feeds the recorded mass through the same read (held_mass_ramp.set_replay_mass). The true mass of any body is still never read.
The pose: the robot's own joints (read through src/robot_sensors.joint_angles) and the base's pose (the first seven qpos values of the state passed in: the control loop's scratch,
whose base comes from the world model), written into a private MjData. No other state is copied: no object's pose, no velocity. The simulation's own state is not touched.
"""

import mujoco
import numpy as np

from src import command_channel, held_mass_ramp, robot_specs
from src.robot_sensors import joint_angles                   # the robot's own joints, through the sensors door (Part 2, task aa62 harness leftovers)
from src.scratch_state import robot_joint_addresses
from src.task_config import BEAKER_GRAVITY_CFG
from src.gripper_geometry import gripper_frame

G = 9.81

# Gravity torque logging for diagnostic extraction (Task 3): stores per-tick raw gravity torques before kp division
# Populated during torques() call, read by extraction script via module introspection
GRAVITY_LOG = {"tick": -1, "tau_gravity_L": None, "tau_gravity_R": None}

def held_mass(model, side):
    """The mass (kg) being compensated at the hand of `side` at the last read of the ramp (M217), 0.0 if none. The recorder reads it."""
    rec = held_mass_ramp.RAMP.get(id(model), {}).get(side)
    return rec["now"] if rec else 0.0


def clear_held_mass(model):
    """Ends the compensation of both arms, and the ramp (M217: the run-start reset)."""
    held_mass_ramp.reset(model)


class ArmGravityFeedforward:
    """tau_ff of both arms and both grippers at the measured pose; `offsets(data)` gives the ctrl offsets tau_ff / kp."""

    def __init__(self, model, arm_act, fing_act, sides=("left", "right")):
        """
        Args:
            model (mujoco.MjModel): The compiled model.
            arm_act (dict): {side: [7 actuator ids]}.
            fing_act (dict): {side: [gripper actuator id]}.
            sides (tuple): The arms. Defaults to both.
        """
        self.model = model
        self.sides = tuple(sides)
        self.pads = {}                                      # side -> (tool point body id, pad centre in the tool point frame): where the held object's weight acts (M196)
        for s in sides:
            self.pads[s] = (int(model.body(f"openarm_{s}_hand_tcp").id), np.asarray(gripper_frame(model, s)["pad_center_in_tcp"], float))
        self.scratch = mujoco.MjData(model)
        self.scratch.qpos[:] = model.qpos0                  # objects and the rest keep their model default; only the robot's joints and the base are written per call
        self.robot_qadr = list(robot_joint_addresses(model).keys())
        self.g = np.asarray(model.opt.gravity, float)
        self.bodies = []                                    # (body id, mass) of the arms' own links, hands and fingers only
        for s in sides:
            for name in robot_specs.ARM_ACTUATOR_SPECS["gravcomp_bodies"]:
                b = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"openarm_{s}_{name}")
                if b < 0:
                    raise ValueError(f"gravity feedforward: body openarm_{s}_{name} not found in the model")
                if model.body_mass[b] > 0:
                    self.bodies.append((int(b), float(model.body_mass[b])))
        ids, dofs = [], []                                  # the actuators and, for each, the dofs whose gravity torque it carries
        for s in sides:
            for a in arm_act[s]:
                ids.append(a)
                dofs.append([int(model.jnt_dofadr[model.actuator_trnid[a, 0]])])
            for a in fing_act[s]:
                ids.append(a)
                dofs.append([int(model.joint(f"openarm_{s}_finger_joint{k}").dofadr[0]) for k in (1, 2)])      # finger 2 follows finger 1 (joint equality): the actuator carries both
        self.ids = np.array(ids)
        self.dofs = dofs
        self.kp = model.actuator_gainprm[self.ids, 0].copy()
        self.lo = np.array([model.jnt_range[model.actuator_trnid[a, 0]][0] for a in ids])
        self.hi = np.array([model.jnt_range[model.actuator_trnid[a, 0]][1] for a in ids])
        self.jac = np.zeros((3, model.nv))
        self.tau = np.zeros(len(ids))

    @classmethod
    def from_model(cls, model, sides=("left", "right")):
        """For tests and scripts that write data.ctrl themselves (not through src/control_loop.py): finds the arm and gripper actuators by name."""
        arm_act = {s: [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_joint{i}_ctrl") for i in range(1, 8)] for s in sides}
        fing_act = {s: [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_gripper_ctrl")] for s in sides}
        return cls(model, arm_act, fing_act, sides)

    def _sensed_pose(self, data):
        """The private MjData at the pose of `data`, copying only the robot's own joints (read through the sensors door) and the base pose (qpos 0 to 6). Part 2 of the
        task aa62 harness leftovers: this replaces the whole-state copy `d.qpos[:] = data.qpos`. The numbers are the same: the arm's gravity torques depend on these values only."""
        d = self.scratch
        d.qpos[0:7] = np.asarray(data.qpos[0:7], float)     # the base pose of the state passed in (the control loop passes the world model's base)
        d.qpos[self.robot_qadr] = joint_angles(data, self.robot_qadr)
        return d

    def torques_arm_only(self, data):
        """2026-11-30 (landing detection and logging): the arms' own gravity torques only, without the held-object term, per actuator in self.ids order, at the measured pose.
        The same numbers as torques() when no held mass is ramped; torques() itself is unchanged."""
        m = self.model
        d = self._sensed_pose(data)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        W = np.zeros((3, m.nv))
        for b, mass in self.bodies:
            mujoco.mj_jacBodyCom(m, d, self.jac, None, b)
            W += mass * self.jac
        t = -(self.g @ W)
        return np.array([t[ds].sum() for ds in self.dofs])

    def torques(self, data):
        """tau_ff (N m, N for the gripper) of each actuator in `self.ids` at the pose `data.qpos`: the torque that holds the arms' own bodies against gravity."""
        m = self.model
        d = self._sensed_pose(data)
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        W = np.zeros((3, m.nv))
        for b, mass in self.bodies:
            mujoco.mj_jacBodyCom(m, d, self.jac, None, b)
            W += mass * self.jac
        t = -(self.g @ W)                                   # generalized gravity force is m J^T g; the holding torque is its negative
        for s in self.pads:                                 # M196: the held object's weight, straight down at the pad centre: the holding torque is m g J_z of the pad centre (M217: m is the ramp's mass at this tick, 0 when empty)
            m_held = held_mass_ramp.mass_at(m, s, data.time)
            if m_held and BEAKER_GRAVITY_CFG["enabled"]:       # M254: the beaker setting (src/task_config.py): OFF leaves the held term out; the mass record above still runs
                tcp, pad = self.pads[s]
                point = d.xpos[tcp] + d.xmat[tcp].reshape(3, 3) @ pad
                mujoco.mj_jac(m, d, self.jac, None, point, tcp)
                t = t + m_held * G * self.jac[2]
        self.tau = np.array([t[ds].sum() for ds in self.dofs])
        # Log raw gravity torques for diagnostic extraction (before kp division); self.tau order: left arm 1-7, left gripper, right arm 1-7, right gripper
        try:
            GRAVITY_LOG["tau_gravity_L"] = self.tau[:7].copy()
            GRAVITY_LOG["tau_gravity_R"] = self.tau[8:15].copy() if len(self.tau) >= 15 else None
        except Exception as _e:
            if not hasattr(self, "_logged_gravity_warning"):
                print(f"[gravity_ff] warning: failed to log tau_gravity: {_e}")
                self._logged_gravity_warning = True
        return self.tau

    def apply(self, ctrl, data):
        """Writes into `ctrl` (the ctrl vector of one physics step, targets in it): for the arm and gripper actuators, the target clipped to the joint's range plus tau_ff / kp. The tau_ff is that of
        the pose now (`torques`, computed when called; callers hold one result for a tick with `apply_offsets`)."""
        self.apply_offsets(ctrl, self.torques(data) / self.kp)

    def apply_offsets(self, ctrl, off):
        command_channel.offset_targets(ctrl, self.ids, self.lo, self.hi, off)      # the command channel (task aa62 Part 3)


def for_tests(model):
    """For tests and scripts that write data.ctrl themselves (not through src/control_loop.py): an object whose `apply(ctrl, data)` adds the feedforward to the arm and gripper targets in `ctrl`
    (call it after writing the targets, before every mj_step)."""
    return ArmGravityFeedforward.from_model(model)


