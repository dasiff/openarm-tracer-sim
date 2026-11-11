# Diagnostic (read-only): where the robot base ends up after StanceChecks.place, and which joint qpos[0:7] belongs to.
import sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
import mujoco, numpy as np
from src.task_beaker_hotplate import load_task
from src.task_config import TASK_CFG
from src.stance_checks import StanceChecks
from src.stance_finder import robot_geometry
sim = load_task(TASK_CFG, cameras=True); m, d = sim.model, sim.data
print("joint 0:", m.joint(0).name, m.jnt_type[0], "qposadr", m.jnt_qposadr[0])
for j in range(min(6, m.njnt)):
    print("  joint", j, m.joint(j).name, "type", int(m.jnt_type[j]), "qposadr", int(m.jnt_qposadr[j]))
mujoco.mj_forward(m, d)
print("before place: qpos[0:3]", np.round(d.qpos[0:3], 3))
geom = robot_geometry(m)
chk = StanceChecks(m, d, geom["base_z"])
for st in [(0.7337, 0.2486, np.radians(-90.0), 0.1315), (0.775, 1.105, np.radians(-90.0), 0.12)]:
    chk.place(st)
    mujoco.mj_forward(m, d)
    bid = m.body("base_link").id if "base_link" in [m.body(i).name for i in range(m.nbody)] else 1
    print("stance", st[:2], "qpos[0:3]", np.round(d.qpos[0:3], 3), "base_link xpos", np.round(d.xpos[bid], 3))
    print("   link5 centre", np.round(d.geom_xpos[m.geom("openarm_right_link5_collision").id], 3))
