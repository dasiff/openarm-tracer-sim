"""Read-only probe of the 200 g pick and place with the mock VLA policy as the command source (make_pipeline_task(manipulation="mock")).

The trim switch is the existing setting SAG_LAYER_CFG["enabled"]; with MOCK_TRIM=off it is set to False in this process before the run (no file is
edited). The probe reads the sag layer's state (SAG_LAYERS, PLAN_TRACE) and the sensed state; it writes nothing into the simulation.

    source .venv/bin/activate && MUJOCO_GL=egl OPENARM_SIGNAL_TRACE=1 MOCK_TRIM=on|off python scratch/mock_probe.py <out_dir>
"""
import csv
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import sag_layer as sagl  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.gripper_geometry import gripper_frame  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import SAG_LAYER_CFG, TASK_CFG  # noqa: E402


def make_probe(model, data):
    ids = arm_ids(model, "left")
    qadr = ids["qadr"]
    tcp = model.body("openarm_left_hand_tcp").id
    pad_in = np.asarray(gripper_frame(model, "left")["pad_center_in_tcp"], float)
    beaker_body = model.body("task_beaker").id
    fq = int(model.jnt_qposadr[ids["finger_jnt"][0]])
    rows = []

    def step(obs):
        t = float(obs["time"])
        ps = obs.get("policy") or {}
        pt = sagl.PLAN_TRACE.get("left") or {}
        layer = sagl.SAG_LAYERS.get("left")
        C = layer.C if layer is not None else {"p": np.zeros(3), "r": np.zeros(3)}
        pad = data.xpos[tcp] + data.xmat[tcp].reshape(3, 3) @ pad_in
        bx = data.xpos[beaker_body]
        ap = obs["applied"]["arm_targets"]["left"]
        q = obs["joint_angles"]
        plan = pt.get("p")
        row = {"t": t, "phase": ps.get("phase", ""), "label": pt.get("label", ""), "pad_x": pad[0], "pad_y": pad[1], "pad_z": pad[2],
               "plan_x": (plan[0] if plan is not None else ""), "plan_y": (plan[1] if plan is not None else ""), "plan_z": (plan[2] if plan is not None else ""),
               "beaker_x": bx[0], "beaker_y": bx[1], "beaker_z": bx[2], "finger1_m": float(data.qpos[fq]),
               "C_p_norm_m": float(np.linalg.norm(C["p"])), "C_r_norm_rad": float(np.linalg.norm(C["r"]))}
        for j in range(7):
            row[f"tgt{j}"] = float(ap[j])
            row[f"q{j}"] = float(q[qadr[j]])
        rows.append(row)

    return {"name": "mock probe", "step": step, "rows": rows}


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    mode = os.environ.get("MOCK_TRIM", "on")
    if mode == "off":
        SAG_LAYER_CFG["enabled"] = False
    print("trim setting:", "on" if SAG_LAYER_CFG["enabled"] else "off", flush=True)
    sim = load_task(cameras=True)
    task = make_pipeline_task(manipulation="mock", mock_stats_path=out / "mock_queries.csv")
    # logging only: the layer's input (the source's raw left-arm targets) and its output, for each manipulation command (the wrapper calls the real function)
    import src.control_loop as cl
    real_correct = cl.correct_command
    layer_log = []

    def logged_correct(layers, cmd, data, t, nominal):
        out_cmd = real_correct(layers, cmd, data, t, nominal)
        if cmd.get("mode") == "arms" and cmd.get("arm_targets") and cmd.get("manip"):
            layer_log.append({"t": float(t), "raw": list(map(float, cmd["arm_targets"]["left"])), "out": list(map(float, out_cmd["arm_targets"]["left"]))})
        return out_cmd

    cl.correct_command = logged_correct
    box = {}

    def extra(m, d):
        base = task["extra_sources"](m, d) if task.get("extra_sources") else {}   # the mock's "vla" source comes from the task (make_pipeline_task)
        box["p"] = make_probe(m, d)
        return {**base, "probe": box["p"]}

    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", extra_sources=extra, loop_cfg=task.get("loop_cfg"))
    rows = box["p"]["rows"]
    with open(out / "mock_probe.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    import json
    (out / "layer_io.json").write_text(json.dumps(layer_log))
    state = task["pipeline"]["orchestrator"]["state"]
    print("outcome", s["outcome"], "failure", state.get("failure"), "rows", len(rows), "layer commands", len(layer_log), flush=True)


if __name__ == "__main__":
    main()
