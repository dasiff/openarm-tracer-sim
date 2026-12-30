import sys, numpy as np, mujoco, math
root="/home/vboxuser/projects/ot-backout-lift"; sys.path.insert(0,root)
from src import task_config as tc
from src.task_beaker_hotplate import load_task
from src.mink_arm import MinkArm
from src.safety_filter.world import catalog_object
from src.backout_clearance import footprints_of, distance_to_footprint
sim=load_task(cameras=False); model,data=sim.model,sim.data
z=np.load(f"{root}/data/safety_filter/plugin_runs/run_20261230_192746.npz",allow_pickle=True); t=z["t"]
k=int(np.searchsorted(t,89.2)); print("t",t[k],"base",z["base"][k],"ped",z["pedestal"][k],"q_meas L",np.round(z["q_meas"][k,0],3))
for j in range(model.njnt):
    n=model.joint(j).name
    if "pedestal" in n or "lift" in n: print("joint",j,n,model.jnt_qposadr[j])
home_q=np.array(tc.__dict__.get("TASK_CFG",{}).get("home_q_left") or tc.ROBOT_CFG["home_q_left"]) if False else None
