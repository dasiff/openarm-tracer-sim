"""Read-only check of one episode's pick: where the left pad centre is relative to the beaker, and what the fingers touch.

Diagnosis helper for the Dec 14 run (item 2: localizer test 7/14 on the p3b-route-shape branch). It reads an episode's
episode_log.csv (sim truth: base pose, pedestal, left arm joints, beaker position, commands), sets the model to those values
at chosen times, runs mj_forward only (no stepping, no controller) and reports:
  - the left pad centre (the gripper frame of src/gripper_geometry.py) minus the beaker centre, in the world and in the base frame;
  - the left fingers' and hand's contacts with their normal force (the finger force column of the log is what the gripper reads).
Nothing in src/ or config is changed. The beaker's tilt is not in the log, so the beaker keeps its upright pose.

usage: python experiments/route_follow_grasp_fk.py --episode <dir with episode_log.csv> --times 71.2,84.4,87.5,88.5 [--json out.json]
Run it through run_capped (it loads a MuJoCo model): SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh <log> python experiments/route_follow_grasp_fk.py ...
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.gripper_geometry import gripper_frame  # noqa: E402

SCENE = ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml"
LEFT_JOINTS = [f"openarm_left_joint{i}" for i in range(1, 8)]
LEFT_FINGERS = ["openarm_left_finger_joint1", "openarm_left_finger_joint2"]


def load_rows(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def nearest_row(rows, t):
    return min(rows, key=lambda r: abs(float(r["sim_time"]) - t))


def body_of_geom(m, g):
    return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[g])) or ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episode", required=True)
    ap.add_argument("--times", required=True, help="comma-separated sim times in s")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()

    rows = load_rows(Path(a.episode) / "episode_log.csv")
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    q_home = d.qpos.copy()

    # beaker free joint: the body whose name contains "beaker"
    beaker_body = next(i for i in range(m.nbody) if "beaker" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or ""))
    b_adr = m.body_jntadr[beaker_body]
    b_qadr = m.jnt_qposadr[b_adr]
    b_quat0 = q_home[b_qadr + 3:b_qadr + 7].copy()

    base_adr = m.jnt_qposadr[m.joint("base_float").id]
    ped_adr = m.jnt_qposadr[m.joint("pedestal_joint").id]
    l_adr = [m.jnt_qposadr[m.joint(n).id] for n in LEFT_JOINTS]
    f_adr = [m.jnt_qposadr[m.joint(n).id] for n in LEFT_FINGERS]
    gf = gripper_frame(m, "left")
    pad_in_tcp = np.asarray(gf["pad_center_in_tcp"], float)
    tcp = m.body("openarm_left_hand_tcp").id
    hand_bodies = {i for i in range(m.nbody) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or "").startswith("openarm_left")}

    out = []
    for t in [float(x) for x in a.times.split(",")]:
        r = nearest_row(rows, t)
        x, y = float(r["base_x"]), float(r["base_y"])
        yaw = math.radians(float(r["base_yaw_deg"]))
        d.qpos[:] = q_home
        d.qpos[base_adr:base_adr + 3] = (x, y, 0.1527)  # base rests at 0.1527 m (memory: base-height-settled)
        d.qpos[base_adr + 3:base_adr + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        d.qpos[ped_adr] = float(r["pedestal_m"])
        for k, adr in enumerate(l_adr):
            d.qpos[adr] = float(r[f"left_joint{k + 1}"])
        for k, adr in enumerate(f_adr):
            d.qpos[adr] = float(r[f"left_finger{k + 1}"])  # metres, the joint's own unit (finger range 0 to 0.044 m)
        bx, by, bz = float(r["beaker_x"]), float(r["beaker_y"]), float(r["beaker_z"])
        d.qpos[b_qadr:b_qadr + 3] = (bx, by, bz)
        d.qpos[b_qadr + 3:b_qadr + 7] = b_quat0
        mujoco.mj_forward(m, d)

        R = d.xmat[tcp].reshape(3, 3)
        pad = d.xpos[tcp] + R @ pad_in_tcp
        beaker = np.array([bx, by, bz])
        rel_w = pad - beaker
        c, s = math.cos(-yaw), math.sin(-yaw)
        rel_b = np.array([c * rel_w[0] - s * rel_w[1], s * rel_w[0] + c * rel_w[1], rel_w[2]])

        contacts = []
        f6 = np.zeros(6)
        for i in range(d.ncon):
            con = d.contact[i]
            b1, b2 = body_of_geom(m, con.geom1), body_of_geom(m, con.geom2)
            if not ({b1, b2} & {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, k) for k in hand_bodies}):
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            contacts.append({"a": b1, "b": b2, "dist_mm": round(float(con.dist) * 1000, 2), "normal_N": round(float(f6[0]), 3)})

        rec = {
            "t": round(float(r["sim_time"]), 2),
            "phase": r["phase"],
            "base_xy_yaw": [round(x, 4), round(y, 4), round(float(r["base_yaw_deg"]), 2)],
            "pad_minus_beaker_world_mm": [round(float(v) * 1000, 1) for v in rel_w],
            "pad_minus_beaker_base_mm": [round(float(v) * 1000, 1) for v in rel_b],
            "pad_beaker_dist_mm": round(float(np.linalg.norm(rel_w)) * 1000, 1),
            "beaker_xyz": [round(bx, 4), round(by, 4), round(bz, 4)],
            "left_finger_force_log_N": float(r["left_finger_force_N"]),
            "contacts_hand": contacts,
        }
        out.append(rec)
        print(f"t={rec['t']:6.2f} {rec['phase'][:22]:22s} base=({x:.4f},{y:.4f},{rec['base_xy_yaw'][2]:+.2f})"
              f" pad-beaker base-frame mm={rec['pad_minus_beaker_base_mm']} dist={rec['pad_beaker_dist_mm']} mm"
              f" logForce={rec['left_finger_force_log_N']:.3f} N")
        for c_ in contacts:
            print(f"      contact {c_['a']} <-> {c_['b']}  dist {c_['dist_mm']} mm  normal {c_['normal_N']} N")

    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
