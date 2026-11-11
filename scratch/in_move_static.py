import csv, sys
import numpy as np
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
import mujoco
from src.task_beaker_hotplate import load_task
from src.robot_helpers import arm_ids
rows = list(csv.DictReader(open(sys.argv[1])))
sim = load_task(cameras=False)
m, d = sim.model, sim.data
qadr = arm_ids(m, "left")["qadr"]
jids = [int(np.where(m.jnt_qposadr == a)[0][0]) for a in qadr]
dofs = [int(m.jnt_dofadr[j]) for j in jids]
acts = {}
for a in range(m.nu):
    t = m.actuator_trnid[a][0]
    if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and t in jids:
        acts[t] = a
def at(r, label):
    mujoco.mj_resetData(m, d)
    d.qpos[:] = sim.data.qpos[:]
    for j, a in enumerate(qadr):
        d.qpos[a] = float(r[f"q{j}"])
    mujoco.mj_forward(m, d)
    print(label, "t", round(float(r["t"]), 2))
    bias = d.qfrc_bias.copy()
    for j, jid in enumerate(jids):
        a = acts.get(jid)
        fr = m.actuator_forcerange[a] if a is not None else [np.nan, np.nan]
        print(f"  J{j+1}: gravity/bias torque {bias[dofs[j]]:+7.2f} N·m, actuator force range {np.round(fr,1).tolist()}, gain {m.actuator_gainprm[a][0] if a is not None else 'na'}")
    left = {g for g in range(m.ngeom) if m.body(int(m.geom_bodyid[g])).name.startswith("openarm_left_")}
    pairs = []
    for i in range(d.ncon):
        c = d.contact[i]
        if c.geom1 in left or c.geom2 in left:
            o = c.geom2 if c.geom1 in left else c.geom1
            pairs.append((m.body(int(m.geom_bodyid[c.geom1 if c.geom1 in left else c.geom2])).name, m.body(int(m.geom_bodyid[o])).name, round(float(c.dist), 4)))
    print("  left-arm contacts/penetrations at this pose:", pairs if pairs else "none")
dn = [r for r in rows if r["phase"].startswith("2/3 PICK: DOWN")]
at(dn[0], "DOWN start (stall pose, arm at rest)")
