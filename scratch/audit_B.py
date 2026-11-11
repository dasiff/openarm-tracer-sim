"""Scratch (not in git): waypoints of the pick, from the code's formulas (no sim).
Full check side: stance_select.step_target builds OVER/standoff/back from fwd = forward of ctx.yaw (the staging yaw, -90 deg), not the candidate heading.
Executed side: mpvi_modules.plan_pick builds stand/over/back from a = bin direction of the robot's heading."""
import json, math
import numpy as np
from src.task_config import PICK_PLACE_CFG as P
from src.grasp_rules import bin_center
ST, RT, CL = P["standoff_m"], P["retreat_m"], P["clearance_m"]
b = np.array([1.0, 0.66]); zm = 1.0125; z_over = 0.96 + CL; z_back = zm + 0.1
def fwd(deg): h = math.radians(deg); return np.array([math.cos(h), math.sin(h)])
def bin_dir(k, deg):
    c = bin_center(k); f = fwd(deg)
    return np.array([math.cos(c) * f[0] - math.sin(c) * f[1], math.sin(c) * f[0] + math.cos(c) * f[1]])
def wps(d):
    return {"over": np.array([*(b - d * ST), z_over]), "standoff": np.array([*(b - d * ST), zm]), "back": np.array([*(b - d * RT), z_back])}
out = []
cases = [("bin 11 stance (pipeline stance 0.775,1.105 / diagnosis stance), robot heading -90 (staging)", 11, -90),
         ("bin 11 stance, candidate heading -100 (if the robot stood there)", 11, -100),
         ("bin 0 stance, heading -90", 0, -90)]
fc_dir = {}
for name, k, robot in cases:
    full = wps(fwd(-90))                                 # stance_select.step_target: forward of the staging yaw
    ex = wps(bin_dir(k, robot))                          # plan_pick: bin direction of the robot's heading
    for key in ("over", "standoff", "back"):
        dxy = 1000 * float(np.linalg.norm(full[key][:2] - ex[key][:2]))
        out.append({"case": name, "point": key, "full_check_xyz": [round(float(v), 4) for v in full[key]], "executed_xyz": [round(float(v), 4) for v in ex[key]], "delta_xy_mm": round(dxy, 1)})
    fc_ang = math.degrees(math.acos(float(np.clip(np.dot(bin_dir(k, -90), bin_dir(k, robot)), -1, 1))))
    out.append({"case": name, "point": "hand approach direction (angle between check's and executed)", "delta_deg": round(fc_ang, 1)})
for o in out: print(o)
json.dump(out, open("scratch/audit_B.json", "w"), indent=1)
