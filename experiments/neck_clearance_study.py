"""Closest approach of the CAD neck to the robot's other collision geoms over the pan/tilt grid (home arm pose, robot-only model).

    MUJOCO_GL=egl python experiments/neck_clearance_study.py   (writes data/camera_head/neck_closest.json, prints the same)
"""
import sys, json
from pathlib import Path
import numpy as np
import mujoco
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.safety_filter.robot_model import shared_robot_only_model
from src import head as H
from src import robot_specs

m = shared_robot_only_model()
d = mujoco.MjData(m)
NECK_BODIES = {"head_bracket", "head_pan", "head_tilt", "eagle_cam_body"}
gname = lambda i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or f"geom{i}"
bname = lambda i: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
neck = [g for g in range(m.ngeom) if bname(m.geom_bodyid[g]) in NECK_BODIES and m.geom_contype[g] + m.geom_conaffinity[g] > 0]
others = [g for g in range(m.ngeom) if bname(m.geom_bodyid[g]) not in NECK_BODIES and gname(g) != "floor"
          and (m.geom_contype[g] + m.geom_conaffinity[g]) > 0]
pan_j = m.joint(H.PAN_JOINT).qposadr[0]; tilt_j = m.joint(H.TILT_JOINT).qposadr[0]
pans = np.arange(-90, 91, 15.0)
tilts = np.arange(0.0, 82.1, 10.0)            # degrees below level (config range)
tilts = np.append(tilts, 82.0) if tilts[-1] != 82.0 else tilts
def group(name):
    if name.startswith("openarm_right_link0") or name.startswith("openarm_left_link0"): return "shoulder mount (link0, torso-fixed)"
    for side in ("left", "right"):
        if name.startswith(f"openarm_{side}_"):
            for k in range(1, 8):
                if name.startswith(f"openarm_{side}_link{k}"): return f"{side} link{k}"
            return f"{side} hand/fingers"
    return "torso/base/pedestal/battery"
best = {}                                      # other geom -> (distance, pan, tilt, neck geom)
best_pair = {}                                 # (neck geom, group) -> (distance, pan, tilt)
home = None
def dist(a, b):
    fromto = np.zeros(6)
    return mujoco.mj_geomDistance(m, d, a, b, 0.5, fromto)
pairs_home = {}
for tl in tilts:
    for pn in pans:
        mujoco.mj_resetData(m, d)
        d.qpos[pan_j] = np.radians(pn); d.qpos[tilt_j] = np.radians(H.tilt_joint_from_below_level(tl))
        mujoco.mj_forward(m, d)
        for o in others:
            for g in neck:
                dd = dist(g, o)
                key = gname(o)
                pk = (gname(g), group(key))
                if pk not in best_pair or dd < best_pair[pk][0]:
                    best_pair[pk] = (float(dd), float(pn), float(tl))
                if key not in best or dd < best[key][0]:
                    best[key] = (float(dd), float(pn), float(tl), gname(g))
        if pn == 0.0 and tl == 50.0:
            home = {gname(o): float(min(dist(g, o) for g in neck)) for o in others}
# per link group
rows = {}
for k, (dd, pn, tl, ng) in best.items():
    g = group(k)
    if g not in rows or dd < rows[g][0]:
        rows[g] = (dd, pn, tl, ng, k)
out = {"grid": {"pan_deg": [-90, 90, 15], "tilt_below_level_deg": [0, 82, 10]}, "geoms_neck": len(neck), "geoms_other": len(others),
       "closest_by_group_mm": {g: {"mm": round(v[0] * 1000, 2), "pan_deg": v[1], "tilt_below_level_deg": v[2], "neck_geom": v[3], "other_geom": v[4]} for g, v in sorted(rows.items())},
       "working_pose_pan0_tilt50_mm": {k: round(v * 1000, 2) for k, v in sorted(home.items(), key=lambda kv: kv[1])[:12]}}
out["per_neck_part_by_group_mm"] = {f"{a} | {b}": {"mm": round(v[0]*1000,2), "pan_deg": v[1], "tilt_below_level_deg": v[2]} for (a,b),v in sorted(best_pair.items(), key=lambda kv: kv[1][0]) if v[0] < 0.1}
TXT = json.dumps(out, indent=1)
PATH = str(ROOT / "data" / "camera_head" / "neck_closest.json")
open(PATH, "w").write(TXT + "\n")
print(TXT)
