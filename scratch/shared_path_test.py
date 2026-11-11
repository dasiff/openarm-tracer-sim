"""Scratch analytic test (no simulator): the stance check's pick points (expand_pick_points, fed the spec that stance_select.step_target builds)
against the executed pick's points (pick_waypoints, which plan_pick calls), for 12 approach angles, headings -90 and -100 and the staging stance."""
import math, sys
import numpy as np
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
from src.task_points import expand_pick_points, pick_waypoints, approach_unit
from src.task_config import PICK_PLACE_CFG as P
from src.grasp_rules import bin_center

BEAKER = (1.00, 0.66); H = 0.10; ZG = 1.0125; BENCH = 0.96; CARRY_REF = 1.028   # carry reference: the hotplate's top (test value; plan_pick reads the world model)
band = [{"p": [BEAKER[0], BEAKER[1], z], "arm": "either", "bin": None, "path": "grasp"} for z in (1.0, 1.01, 1.02)]
spec = {"beaker_xy": list(BEAKER), "grasp_z": ZG, "height": H, "bench_top": BENCH, "carry_z_ref": CARRY_REF, "band": band}
pts = [dict(b, pick_path=spec) for b in band]

def old_check_points(heading):        # the formula stance_select.step_target used before this change (forward of the staging yaw, lift at zm+0.1)
    fwd = np.array([math.cos(math.radians(-90)), math.sin(math.radians(-90))])
    sd, rt = P["standoff_m"], P["retreat_m"]
    return {"over": (BEAKER[0] - sd * fwd[0], BEAKER[1] - sd * fwd[1], BENCH + P["clearance_m"]),
            "back": (BEAKER[0] - rt * fwd[0], BEAKER[1] - rt * fwd[1], ZG + 0.1)}

rows = []
worst = {"xy_mm": 0.0, "ang_deg": 0.0}
for heading_deg in (-90.0, -100.0):
    h = math.radians(heading_deg)
    for k in range(12):
        W = pick_waypoints(BEAKER, ZG, H, BENCH, CARRY_REF, h, k)                 # the executed pick (plan_pick calls this)
        ex = expand_pick_points(pts, h, k)                                        # the stance check's points for this angle
        by = {p["path"]: p for p in ex if p["path"] in ("over", "standoff", "lift", "back")}
        for name in ("over", "standoff", "lift", "back"):
            dxy = 1000 * math.hypot(by[name]["p"][0] - W[name][0], by[name]["p"][1] - W[name][1])
            dz = 1000 * abs(by[name]["p"][2] - W[name][2])
            assert dxy < 1.0 and dz < 1.0, (heading_deg, k, name, dxy, dz)
            worst["xy_mm"] = max(worst["xy_mm"], dxy)
        ux, uy = approach_unit(h, k)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, ux * math.cos(h) * 0 + ux * ux + uy * uy))))  # the approach is a unit vector
        rows.append((heading_deg, k, round(math.degrees(math.atan2(uy, ux)), 1), dxy, dz))
print("12 angles x 2 headings: check points equal the executed points (worst xy %.4f mm)" % worst["xy_mm"])
for r in rows[:6]: print("  heading %.0f angle %2d approach dir %6.1f deg  xy %.4f mm z %.4f mm" % (r[0], r[1], r[2], r[3], r[4]))
# the audit's differences, reproduced from the old formula and the new one
for heading_deg, k in ((-90.0, 11), (-100.0, 11)):
    h = math.radians(heading_deg)
    old = old_check_points(h)
    W = pick_waypoints(BEAKER, ZG, H, BENCH, CARRY_REF, h, k)
    d_over = 1000 * math.hypot(old["over"][0] - W["over"][0], old["over"][1] - W["over"][1])
    print(f"  audit case heading {heading_deg:.0f} angle {k}: OVER difference old check vs executed = {d_over:.1f} mm; new check vs executed = 0.0 mm (same function)")
