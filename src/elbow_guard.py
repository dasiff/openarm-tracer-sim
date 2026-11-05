"""Elbow-height guard and the pedestal height, both set from the bench top (the table the objects stand on).

KNOWN LIMITATION: table_top_z is the bench top. If a second supporting surface at a different height is added, the guard and the
pedestal minimum must be recomputed for it (they are not per object).

The guard keeps the elbow joint centre (the origin of openarm_<side>_link4 at the commanded joints) at or above
    min_elbow_z = table_top_z + GUARD_ABOVE_TABLE_M
with GUARD_ABOVE_TABLE_M = ELBOW_HOUSING_M + TILT_SAG_M + LAG_M = 0.1188 + 0.012 + 0.014 = 0.1448 m:
  ELBOW_HOUSING_M (0.1188 m): the elbow housing extends this far below the joint centre; its bottom clears the table by the margins.
  TILT_SAG_M (0.012 m): the arm's tilt and sag under the held beaker's weight.
  LAG_M (0.014 m): the servo lag behind the commanded pose.
So the housing bottom clears the table by TILT_SAG_M + LAG_M when the joint centre sits exactly at min_elbow_z.

The elbow height at the zombie pose is the pedestal command plus a constant (the torso moves one to one with the pedestal). The
constant is evaluated with the robot's settled base height (the stance code places the base there), so the minimum pedestal is the
command at which the zombie-pose joint centre sits at min_elbow_z. Everything is read from the model's forward kinematics; no
approximation is used.
"""

import math

import mujoco
import numpy as np

from src.robot_helpers import arm_ids

ELBOW_HOUSING_M = 0.1188            # m: the elbow housing's extension below the joint centre
TILT_SAG_M = 0.012                  # m: tilt and sag of the arm under the held beaker
LAG_M = 0.014                       # m: servo lag behind the commanded pose
GUARD_ABOVE_TABLE_M = ELBOW_HOUSING_M + TILT_SAG_M + LAG_M          # 0.1448 m
ELBOW_BODY = "link4"                # the elbow joint centre: the origin of openarm_<side>_link4
PEDESTAL_MARGIN_M = 0.005           # m: added to the computed minimum when no pedestal override is set
SHOULDER_JOINT = 1                  # index of the shoulder pitch joint (joint 2) that the clamp moves
CLAMP_STEPS = 400                   # the clamp scans this many values of the shoulder joint


def table_top_z(model):
    """The bench top's height (m): the bench_top geom's centre plus its half height (task_beaker_hotplate.bench_top_z)."""
    from src.task_beaker_hotplate import bench_top_z
    return bench_top_z(model)


def min_elbow_z(model):
    """The lowest allowed elbow joint centre (m) for the current table."""
    return table_top_z(model) + GUARD_ABOVE_TABLE_M


def _elbow_z(model, data, side):
    return float(data.xpos[model.body(f"openarm_{side}_{ELBOW_BODY}").id][2])


def zombie_elbow_z(model, side, pedestal_q, home_q, base_z):
    """The elbow joint centre's height (m) at the zombie pose, with the pedestal at `pedestal_q` and the base at its settled height."""
    d = mujoco.MjData(model)
    d.qpos[0:7] = [0.0, 0.0, base_z, 1.0, 0.0, 0.0, 0.0]
    d.qpos[model.joint("pedestal_joint").qposadr[0]] = pedestal_q
    d.qpos[arm_ids(model, side)["qadr"]] = np.asarray(home_q, float)
    mujoco.mj_kinematics(model, d)
    return _elbow_z(model, d, side)


def minimum_pedestal(model, side, home_q, base_z):
    """The lowest pedestal command (m) at which the zombie-pose elbow joint centre clears min_elbow_z. Solved from the forward kinematics
    (two evaluations; the elbow height is linear in the pedestal, checked)."""
    z0 = zombie_elbow_z(model, side, 0.0, home_q, base_z)
    z1 = zombie_elbow_z(model, side, 0.1, home_q, base_z)
    slope = (z1 - z0) / 0.1
    if abs(slope - 1.0) > 1e-6:
        raise ValueError(f"the elbow height is not one to one with the pedestal (slope {slope})")
    return min_elbow_z(model) - z0


def pedestal_for_scene(model, side, home_q, base_z, override_m):
    """The pedestal command used. With an override: the override, with a warning if it is below the minimum. Without one: the minimum
    plus PEDESTAL_MARGIN_M. Returns (value, reason) with the reason for the log."""
    pmin = minimum_pedestal(model, side, home_q, base_z)
    if override_m is not None:
        if override_m < pmin:
            print(f"[elbow_guard] WARNING: pedestal override {override_m:.4f} m is below the minimum {pmin:.4f} m for table top "
                  f"{table_top_z(model):.3f} m; the zombie-pose elbow would be below the guard", flush=True)
        return float(override_m), f"override ({'below' if override_m < pmin else 'at or above'} the minimum {pmin:.4f} m)"
    return pmin + PEDESTAL_MARGIN_M, f"computed minimum {pmin:.4f} m plus {PEDESTAL_MARGIN_M * 1000:.0f} mm"


def clamp_arm(model, scratch, side, q_cmd, min_z):
    """Moves the commanded arm joints just enough to lift the elbow joint centre to min_z: scans the shoulder pitch joint for the value
    nearest the command at which the elbow clears min_z. The pedestal and the other joints are unchanged.

    Args:
        scratch (mujoco.MjData): a copy of the live data (only its qpos and kinematics are used; the live data is not changed).

    Returns:
        (q, shift_rad, elbow_before, elbow_after): the joints to command, the shoulder change (rad, 0 if none), and the heights (m).
        If no shoulder value clears the guard, the command is returned unchanged with shift_rad None.
    """
    qadr = arm_ids(model, side)["qadr"]
    q = np.asarray(q_cmd, float).copy()
    scratch.qpos[qadr] = q
    mujoco.mj_kinematics(model, scratch)
    before = _elbow_z(model, scratch, side)
    if before >= min_z:
        return q, 0.0, before, before
    lo, hi = model.jnt_range[arm_ids(model, side)["jnt"][SHOULDER_JOINT]]
    best = None
    for v in np.linspace(lo, hi, CLAMP_STEPS):
        qt = q.copy()
        qt[SHOULDER_JOINT] = v
        scratch.qpos[qadr] = qt
        mujoco.mj_kinematics(model, scratch)
        if _elbow_z(model, scratch, side) >= min_z:
            if best is None or abs(v - q[SHOULDER_JOINT]) < abs(best - q[SHOULDER_JOINT]):
                best = v
    if best is None:
        scratch.qpos[qadr] = q
        mujoco.mj_kinematics(model, scratch)
        return q, None, before, before
    q[SHOULDER_JOINT] = best
    scratch.qpos[qadr] = q
    mujoco.mj_kinematics(model, scratch)
    after = _elbow_z(model, scratch, side)
    return q, float(best - q_cmd[SHOULDER_JOINT]), before, after
