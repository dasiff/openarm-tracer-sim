import sys, numpy as np
sys.path.insert(0, "/home/vboxuser/projects/ot-hotplate-camera")
from pathlib import Path
from src.safety_filter import config as sfcfg
from src.safety_filter.braking import make_tool_fn
from src.safety_filter.robot_model import load_robot_only_model
from src.safety_filter.shapes import RobotShapes, RobotState
ROOT = Path("/home/vboxuser/projects/ot-hotplate-camera")
z = np.load(ROOT / sys.argv[1], allow_pickle=True)
shapes = RobotShapes(load_robot_only_model(), ROOT / sfcfg.SHAPES_FILE); tool = make_tool_fn(shapes)
t = z["t"]
def st(k, q):
    b = z["base"][k]
    return RobotState(base_xyz=tuple(b[:3]), base_quat=tuple(b[3:7]), pedestal_m=float(z["pedestal"][k]), q_left=tuple(q[0]), q_right=tuple(q[1]), finger_left=float(z["fingers"][k, 0]), finger_right=float(z["fingers"][k, 1]))
a, b = float(sys.argv[2]), float(sys.argv[3]); step = int(sys.argv[4])
j = np.flatnonzero((t >= a) & (t <= b))
print("t  status  profile(brake_speed)  limit  tool speed of SENT step  tool speed of MEASURED step")
for k in j[::step]:
    dt = t[k] - t[k-1]
    ps = tool(z["sent"][k-1], st(k-1, z["q_meas"][k-1]))[0]; cs = tool(z["sent"][k], st(k-1, z["q_meas"][k-1]))[0]
    pm = tool(z["q_meas"][k-1], st(k-1, z["q_meas"][k-1]))[0]; cm = tool(z["q_meas"][k], st(k-1, z["q_meas"][k-1]))[0]
    print(f"{t[k]:.3f} {z['status'][k]:13s} {z['brake_speed'][k,0]:.3f} {z['brake_limit'][k,0]:.3f} sent {np.linalg.norm(cs-ps)/dt:.3f} meas {np.linalg.norm(cm-pm)/dt:.3f}")
