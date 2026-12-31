import sys, numpy as np
from pathlib import Path
root="/home/vboxuser/projects/ot-backout-lift"; sys.path.insert(0,root)
from src import task_config as tc
from src.safety_filter import config as sfcfg
from src.safety_filter.robot_model import load_robot_only_model
from src.safety_filter.shapes import RobotShapes, RobotState
from src.safety_filter.touch import gap_between
sh=RobotShapes(load_robot_only_model(), Path(root)/sfcfg.SHAPES_FILE)
home=np.array(tc.TASK_CFG["home_q_left"])
def run(npz,t0,t1,step):
    z=np.load(f"{root}/data/safety_filter/plugin_runs/{npz}",allow_pickle=True); t=z["t"]
    def gaps(k,q):
        b=z["base"][k]; ql=np.array(z["sent"][k]); ql[0]=q
        st=RobotState(base_xyz=tuple(b[:3]),base_quat=tuple(b[3:7]),pedestal_m=float(z["pedestal"][k]),q_left=tuple(q),q_right=tuple(z["sent"][k,1]),finger_left=float(z["fingers"][k,0]),finger_right=float(z["fingers"][k,1]))
        pl=sh.place(st); tor=[s for s in pl if s.part=="torso"]
        out={}
        for s in pl:
            if s.arm=="left" and s.part in ("link7","link6","link5","palm","held") or s.id in ("left_link7_2",):
                for T in tor:
                    g=gap_between(s,T)[0]; out[s.id]=min(out.get(s.id,9),g)
        return out
    print("   t   max|sent-home| rad  raw-measured max  link7_2|torso gap at SENT  at RAW  at HOME  (m)")
    for k in np.flatnonzero((t>=t0)&(t<=t1))[::step]:
        gs=gaps(k,z["sent"][k,0]); gr=gaps(k,z["raw"][k,0]); gh=gaps(k,home)
        print(f"{t[k]:.2f} {np.abs(z['sent'][k,0]-home).max():.3f} {np.abs(z['raw'][k,0]-z['q_meas'][k,0]).max():.3f}  {gs.get('left_link7_2',np.nan):.4f} {gr.get('left_link7_2',np.nan):.4f} {gh.get('left_link7_2',np.nan):.4f} status {z['status'][k]}")
    return z
if __name__=="__main__":
    run(sys.argv[1],float(sys.argv[2]),float(sys.argv[3]),int(sys.argv[4]))
