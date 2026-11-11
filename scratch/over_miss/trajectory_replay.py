"""Scratch (2026-11-10): per control tick (every 5 physics steps, 150 Hz) of the OVER move in the verified replay of edge_staging_20261110_111521.
Writes data/diag/over_trajectory_20261110.json. Commanded = the controller command the recording holds (planner + sag + bridge together; the bridge logged no events)."""
import json, sys
from pathlib import Path
import mujoco, numpy as np
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim"); sys.path.insert(0, str(ROOT))
from src.replay import build_model, replay_run
from src.mink_arm import MinkArm
from src.robot_helpers import arm_ids
from src.task_config import MINK_CFG, TASK_CFG
RUN = ROOT / "data/demo_record/edge_staging_20261110_111521/recording"
REF = json.loads((ROOT / "data/diag/over_miss_staging_20261110.json").read_text())
OVER = np.array(REF["matched_bin"]["over_world"])
T0, T1 = 68.49 + 1.4013, 99.31 + 1.4013
model, data0, _ = build_model(json.loads((RUN / "meta.json").read_text()))
arm = MinkArm(model, data0, "left", np.asarray(TASK_CFG["home_q_left"], float), MINK_CFG)
ids = arm_ids(model, "left")
bench = model.geom("bench_top")
rows = []
def hook(step, data):
    t = float(data.time)
    if t < T0 or t > T1 or step % 5:
        return
    p, _ = arm.pad_pose(data)
    c = data.geom_xpos[bench.id]; hs = model.geom_size[bench.id]
    top = c[2] + hs[2]
    box = float(np.linalg.norm(np.maximum(np.abs(p - c) - hs, 0.0)))
    rows.append({"frame": step, "t_run_s": round(t - 1.4013, 4), "label": "pick: OVER (waypoint OVER)",
                 "q_meas_rad": [float(data.qpos[a]) for a in ids["qadr"]], "q_cmd_rad": [float(data.ctrl[a]) for a in ids["act"]],
                 "pad_m": p.tolist(), "err_to_waypoint_mm": 1000 * float(np.linalg.norm(p - OVER)),
                 "bench_top_box_m": box, "front_face_y_m": float(p[1] - (c[1] + hs[1])), "pad_above_top_m": float(p[2] - top)})
report = replay_run(RUN, out_dir=None, video="none", verify=True, quiet=True, step_hook=hook)
out = {"run": "edge_staging_20261110_111521 (seed 2680074893), verified replay", "waypoint_OVER_world_m": OVER.tolist(), "ticks": rows,
       "note": "q_cmd_rad is the recorded controller command (planner + sag trim + bridge); the planner's own output before the sag trim was not captured (a logging wrapper changed the run, see the report)."}
(ROOT / "data/diag/over_trajectory_20261110.json").write_text(json.dumps(out, indent=1))
print("ticks", len(rows), "report ok", report.get("ok") if isinstance(report, dict) else report)
