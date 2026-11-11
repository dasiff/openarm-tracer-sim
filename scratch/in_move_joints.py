import csv, sys
import numpy as np
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
import mujoco
from src.task_beaker_hotplate import load_task
from src.robot_helpers import arm_ids
from src.task_config import MINK_CFG
rows = list(csv.DictReader(open(sys.argv[1])))
sim = load_task(cameras=False)
m = sim.model
ids = arm_ids(m, "left")
qadr = ids["qadr"]
jids = [int(np.where(m.jnt_qposadr == a)[0][0]) for a in qadr]
print("joint, name, hardware range (deg), solver range with margin", MINK_CFG.get("joint_margin_deg") if isinstance(MINK_CFG, dict) else "")
for j, jid in enumerate(jids):
    lo, hi = np.degrees(m.jnt_range[jid])
    print(f"  J{j+1} {m.joint(jid).name:32s} {lo:8.1f} {hi:8.1f}")
dn = [r for r in rows if r["phase"].startswith("2/3 PICK: DOWN")]
for label, r in (("DOWN start", dn[0]), ("DOWN end", dn[-1])):
    tg = [float(r[f"tgt{j}"]) for j in range(7)]
    q = [float(r[f"q{j}"]) for j in range(7)]
    print(label, "t", round(float(r["t"]), 2))
    print("  target deg ", [round(np.degrees(x), 1) for x in tg])
    print("  actual deg ", [round(np.degrees(x), 1) for x in q])
    print("  target-act ", [round(np.degrees(a - b), 1) for a, b in zip(tg, q)])
