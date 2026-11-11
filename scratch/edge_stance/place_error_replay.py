"""Scratch (2026-11-10): the place DOWN final error in the verified replay of place5_staging. Read-only."""
import json, sys
from pathlib import Path
import mujoco, numpy as np
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim"); sys.path.insert(0, str(ROOT))
from src.replay import build_model, replay_run
from src.mink_arm import MinkArm
from src.robot_helpers import arm_ids
from src.task_config import MINK_CFG, PICK_PLACE_CFG, TASK_CFG
RUN = ROOT / "data/demo_record/place5_staging_20261110_223412/recording"
model, d0, _ = build_model(json.loads((RUN / "meta.json").read_text()))
arm = MinkArm(model, d0, "left", np.asarray(TASK_CFG["home_q_left"], float), MINK_CFG)
rec = {}
def hook(step, d):
    t = float(d.time) - 1.4013
    if 70.0 <= t <= 89.0 and step % 5 == 0:
        p, _ = arm.pad_pose(d)
        rec.setdefault("t", []).append(round(t, 4)); rec.setdefault("pad", []).append(p.tolist())
        if "pick_grasp" not in rec and t >= 77.7:                    # the grasp: pad and beaker bottom at CLOSE
            rec["pick_grasp"] = {"pad": p.tolist(), "beaker_base": d.site("beaker_base").xpos.tolist()}
        if "hotplate_top" not in rec:
            rec["hotplate_top"] = d.site("hotplate_top").xpos.tolist()
        if t >= 87.88 and "open" not in rec:
            rec["open"] = {"t": round(t, 4), "pad": p.tolist()}
TR = [0.0, 0.0]
_h = hook
def hook2(step, d):
    TR[1] = float(d.time); TR[0] = TR[0] or float(d.time)
    _h(step, d)
REP = replay_run(RUN, out_dir=None, video="none", verify=True, quiet=True, step_hook=hook2)
print("REPORT", {k: str(v)[:200] for k, v in (REP.items() if isinstance(REP, dict) else [])})
print("sim time range", TR, "keys", list(rec.keys()))
g = rec["pick_grasp"]; off = np.array(g["pad"]) - np.array(g["beaker_base"])
hp = np.array(rec["hotplate_top"]); target = np.array([hp[0] + off[0], hp[1] + off[1], hp[2] + off[2] + PICK_PLACE_CFG["setdown_gap_m"]])
pad = np.array(rec["open"]["pad"])
err = pad - target
print("place DOWN target (planner formula)", np.round(target, 4).tolist())
print("pad when OPEN began (t %.2f s)" % rec["open"]["t"], np.round(pad, 4).tolist())
print("final hand-to-target error: %.2f mm (x %.1f, y %.1f, z %.1f)" % (1000 * np.linalg.norm(err), 1000 * err[0], 1000 * err[1], 1000 * err[2]))
