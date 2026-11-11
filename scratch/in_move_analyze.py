import csv, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
from src.task_points import pick_waypoints
from src.task_config import PICK_PLACE_CFG, TASK_CFG
from src.task_beaker_hotplate import bench_top_z
rows = list(csv.DictReader(open(sys.argv[1])))
f = lambda r, k: float(r[k])
def window(name):
    idx = [i for i, r in enumerate(rows) if r["phase"].startswith("2/3 PICK: " + name)]
    return idx
for name in ["OVER", "DOWN", "IN", "CLOSE", "UP", "BACK"]:
    w = window(name)
    if w:
        print(f"{name}: rows {len(w)}, t {f(rows[w[0]],'t'):.2f}-{f(rows[w[-1]],'t'):.2f} s")
dn = window("DOWN")
first = dn[0]
# the segment's first pick: pad, beaker at DOWN start and end
r0, r1 = rows[dn[0]], rows[dn[-1]]
print("DOWN start pad", [round(f(r0, k), 4) for k in ("pad_x", "pad_y", "pad_z")], "beaker", [round(f(r0, k), 4) for k in ("beaker_x", "beaker_y", "beaker_z")])
print("DOWN end   pad", [round(f(r1, k), 4) for k in ("pad_x", "pad_y", "pad_z")], "beaker", [round(f(r1, k), 4) for k in ("beaker_x", "beaker_y", "beaker_z")], "tilt", round(f(r1, "tilt_deg"), 2))
bx, by, bz = f(r0, "beaker_x"), f(r0, "beaker_y"), f(r0, "beaker_z")
hg = bz + PICK_PLACE_CFG["grasp_height_frac"] * 0.10
top = 0.960
pad_end = np.array([f(r1, "pad_x"), f(r1, "pad_y"), f(r1, "pad_z")])
heading = math.radians(-90.0)
print("grasp z target", round(hg, 4), "beaker xy", round(bx, 4), round(by, 4))
best = []
for k in range(12):
    W = pick_waypoints((bx, by), hg, 0.10, top, 1.028, heading, k)
    sd = np.array(W["standoff"])
    best.append((float(np.linalg.norm(pad_end - sd)), k, [round(x, 4) for x in W["standoff"]]))
best.sort()
print("nearest standoff among bins (dist m, bin, standoff):", [(round(d, 4), k, s) for d, k, s in best[:3]])
k_used = int(sys.argv[2]) if len(sys.argv) > 2 else 11
W = pick_waypoints((bx, by), hg, 0.10, top, 1.028, heading, k_used)
print(f"bin {k_used}: standoff {np.round(W['standoff'],4).tolist()}, over {np.round(W['over'],4).tolist()}, IN target {[round(bx,4), round(by,4), round(hg,4)]}")
print("DOWN end - standoff (mm):", [round(1000 * x, 1) for x in (pad_end - np.array(W["standoff"]))])
# per joint lag over DOWN window: commanded target vs actual
tg = np.array([[f(rows[i], f"tgt{j}") for j in range(7)] for i in dn])
q = np.array([[f(rows[i], f"q{j}") for j in range(7)] for i in dn])
lag = np.abs(tg - q)
print("max |target - actual| per joint over DOWN (deg):", np.round(np.degrees(lag.max(axis=0)), 2).tolist())
print("joint with largest lag at DOWN end (deg):", np.round(np.degrees(tg[-1] - q[-1]), 2).tolist())
for ph in ["OVER", "DOWN"]:
    w = window(ph)
    if w:
        fz = max(f(rows[i], "force_hand_N") for i in w), max(f(rows[i], "force_hotplate_N") for i in w), max(f(rows[i], "force_bench_N") for i in w), max(f(rows[i], "force_arm_N") for i in w)
        print(f"{ph} max contact force (N): hand/finger {fz[0]:.2f}, hotplate {fz[1]:.2f}, bench {fz[2]:.2f}, left arm {fz[3]:.2f}")
print("max beaker tilt during DOWN (deg):", round(max(f(rows[i], "tilt_deg") for i in dn), 3))
