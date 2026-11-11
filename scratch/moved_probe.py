"""Read-only probe of the moved-layout pipeline (stance_select_moved_test's episode, same task and stance selection), for the CLOSE step: per tick, the
phase, the left fingers' positions, the gripper command (actuator ctrl) and force, the hand's pad centre, the beaker pose and tilt, the commanded and
applied joint targets, and the contact forces between the left fingers and the beaker, the hotplate, the bench and everything else.

Nothing is written to the simulation: the monitor only reads. The episode and the control are the test's own.

    source .venv/bin/activate && MUJOCO_GL=egl python scratch/moved_probe.py <out_dir>
"""
import csv
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src.episode_runner import run_episode  # noqa: E402
from src.gripper_geometry import gripper_frame  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from stance_select_test import PLAN4  # noqa: E402

MOVED = {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]),
         "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])}


def make_probe(model, data):
    ids = arm_ids(model, "left")
    beaker_body = model.body("task_beaker").id
    bgeoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body}
    finger_bodies = {model.body("openarm_left_right_finger").id, model.body("openarm_left_left_finger").id}
    tcp = model.body("openarm_left_hand_tcp").id
    pad_in = np.asarray(gripper_frame(model, "left")["pad_center_in_tcp"], float)
    qadr = ids["qadr"]
    fq = [int(model.jnt_qposadr[j]) for j in ids["finger_jnt"]]
    g_act = ids["gripper"]
    rows = []
    f6 = np.zeros(6)

    def cat(body_id):
        name = model.body(int(body_id)).name
        if body_id == model.body("task_hotplate").id:
            return "hotplate"
        if name == "bench":
            return "bench"
        return "other: " + name

    def step(obs):
        t = float(obs["time"])
        ps = obs.get("policy") or {}
        pad = data.xpos[tcp] + data.xmat[tcp].reshape(3, 3) @ pad_in
        bx = data.xpos[beaker_body]
        up = data.xmat[beaker_body].reshape(3, 3)[:, 2]
        forces = {}
        for i in range(data.ncon):
            c = data.contact[i]
            # fingers against the beaker, the hotplate, the bench, others (any finger geom)
            fing = [g for g in (c.geom1, c.geom2) if model.geom_bodyid[g] in finger_bodies]
            if not fing:
                continue
            other = c.geom2 if c.geom1 in fing else c.geom1
            mujoco.mj_contactForce(model, data, i, f6)
            key = "beaker" if other in bgeoms else cat(model.geom_bodyid[other])
            forces[key] = forces.get(key, 0.0) + abs(float(f6[0]))
        ap = obs["applied"]
        q = obs["joint_angles"]
        row = {"t": t, "phase": ps.get("phase", ""), "finger1_m": float(data.qpos[fq[0]]), "finger2_m": float(data.qpos[fq[1]]), "finger1_vel_mm_s": 1000.0 * float(data.qvel[int(model.jnt_dofadr[ids["finger_jnt"][0]])]), "finger2_vel_mm_s": 1000.0 * float(data.qvel[int(model.jnt_dofadr[ids["finger_jnt"][1]])]),
               "gripper_ctrl": float(data.ctrl[g_act]), "gripper_actuator_force_N": float(data.actuator_force[g_act]),
               "applied_gripper_m": float(ap["gripper"]["left"]), "applied_gripper_force_N": float(ap["gripper_force"]["left"]),
               "pad_x": pad[0], "pad_y": pad[1], "pad_z": pad[2], "beaker_x": bx[0], "beaker_y": bx[1], "beaker_z": bx[2],
               "tilt_deg": float(np.degrees(np.arccos(np.clip(up[2], -1, 1)))),
               "f_beaker_N": forces.get("beaker", 0.0), "f_hotplate_N": forces.get("hotplate", 0.0), "f_bench_N": forces.get("bench", 0.0),
               "f_other_N": sum(v for k, v in forces.items() if k.startswith("other")), "pedestal_m": float(obs["pedestal_height"])}
        for j in range(7):
            row[f"tgt{j}"] = float(ap["arm_targets"]["left"][j])
            row[f"q{j}"] = float(q[qadr[j]])
        rows.append(row)

    return {"name": "moved probe", "step": step, "rows": rows}


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    sim = load_task(MOVED, cameras=True)
    task = make_pipeline_task(PLAN4, task_cfg=MOVED)
    box = {}

    def extra(m, d):
        box["p"] = make_probe(m, d)
        return {"probe": box["p"]}

    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", record_dir=out / "recording", extra_sources=extra)
    rows = box["p"]["rows"]
    with open(out / "moved_probe.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    state = task["pipeline"]["orchestrator"]["state"]
    print("outcome", s["outcome"], "failure", state.get("failure"), "rows", len(rows))


if __name__ == "__main__":
    main()
