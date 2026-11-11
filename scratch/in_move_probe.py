"""Read-only probe of the pipeline run (mpvi_pipeline_test's task and sources), for the IN move: per tick, the phase, the left arm's commanded targets and joint
positions, the pad centre, the beaker's position and tilt, and the contact force between the beaker and each other body (fingers/hand, hotplate, bench, other).

Writes a CSV next to the run's episode log. Nothing is changed in the simulation: the monitor only reads.

    source .venv/bin/activate && MUJOCO_GL=egl python scratch/in_move_probe.py <out_dir>
"""
import csv
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src.episode_runner import run_episode  # noqa: E402
from src.elbow_clearance_log import make_elbow_clearance_monitor, write_elbow_clearance  # noqa: E402
from src.gripper_geometry import gripper_frame  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402


def make_probe(model, data):
    beaker_body = model.body("task_beaker").id
    bgeoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body}
    tcp = model.body("openarm_left_hand_tcp").id
    pad_in = np.asarray(gripper_frame(model, "left")["pad_center_in_tcp"], float)
    qadr = arm_ids(model, "left")["qadr"]
    rows = []
    f6 = np.zeros(6)

    def cat(body):
        if body == "task_hotplate":
            return "hotplate"
        if body == "bench":
            return "bench"
        if body.startswith("openarm_left_") and ("hand" in body or "finger" in body):
            return "left hand/finger"
        if body.startswith("openarm_left_"):
            return "left arm"
        return "other"

    def step(obs):
        t = float(obs["time"])
        ps = obs.get("policy") or {}
        ph = ps.get("phase", "")
        pad = data.xpos[tcp] + data.xmat[tcp].reshape(3, 3) @ pad_in
        bx = data.xpos[beaker_body]
        up = data.xmat[beaker_body].reshape(3, 3)[:, 2]
        tilt = float(np.degrees(np.arccos(np.clip(up[2], -1, 1))))
        force = {}
        for i in range(data.ncon):
            c = data.contact[i]
            if c.geom1 in bgeoms or c.geom2 in bgeoms:
                other = c.geom2 if c.geom1 in bgeoms else c.geom1
                mujoco.mj_contactForce(model, data, i, f6)
                key = cat(model.body(int(model.geom_bodyid[other])).name)
                force[key] = force.get(key, 0.0) + float(np.linalg.norm(f6[:3]))
        ap = obs["applied"]["arm_targets"]["left"]
        q = obs["joint_angles"]
        rows.append({"t": t, "phase": ph, "pad_x": pad[0], "pad_y": pad[1], "pad_z": pad[2], "beaker_x": bx[0], "beaker_y": bx[1], "beaker_z": bx[2], "tilt_deg": tilt,
                     "force_hand_N": force.get("left hand/finger", 0.0), "force_arm_N": force.get("left arm", 0.0), "force_hotplate_N": force.get("hotplate", 0.0),
                     "force_bench_N": force.get("bench", 0.0), "force_other_N": force.get("other", 0.0),
                     **{f"tgt{j}": float(ap[j]) for j in range(7)}, **{f"q{j}": float(q[qadr[j]]) for j in range(7)}})

    return {"name": "in probe", "step": step, "rows": rows}


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    task = make_pipeline_task()
    box = {}

    def extra(m, d):
        box["p"] = make_probe(m, d)
        box["e"] = make_elbow_clearance_monitor(m, d)
        return {"probe": box["p"], "elbow": box["e"]}

    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", record_dir=out / "recording", extra_sources=extra)
    write_elbow_clearance(box["e"], out / "elbow_clearance.json")
    rows = box["p"]["rows"]
    with open(out / "in_probe.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("outcome", s["outcome"], "rows", len(rows), "phases", sorted({r["phase"] for r in rows}))


if __name__ == "__main__":
    main()
