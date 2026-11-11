# Diagnostic (read-only): project geom centres and the closest-pair points of draw 3 into the top view, to check the marker placement.
import sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import mujoco, numpy as np
import show_home_clearance as S
from src.task_beaker_hotplate import load_task
from src.task_config import TASK_CFG
from src.stance_checks import StanceChecks
from src.stance_finder import robot_geometry
sim = load_task(TASK_CFG, cameras=True); m, d = sim.model, sim.data
mujoco.mj_forward(m, d)
geom = robot_geometry(m)
chk = StanceChecks(m, d, geom["base_z"])
st = (0.7337, 0.2486, np.radians(-90.0), 0.1315)
chk.place(st); mujoco.mj_forward(m, d)
x, y, th, q = st
r = mujoco.Renderer(m, height=480, width=640)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [x + 0.25 * np.cos(th), y + 0.25 * np.sin(th), 1.0]; cam.distance, cam.azimuth, cam.elevation = 2.6, 90.0, -89.0
r.update_scene(d, camera=cam)
sc = r._scene.camera[0]
fwd, up = np.array(sc.forward, float), np.array(sc.up, float)
right = np.cross(fwd, up); right /= np.linalg.norm(right); up = np.cross(right, fwd)
frame = (np.array(sc.pos, float), right, up, fwd)
fovy = float(m.vis.global_.fovy)
def px(p): return tuple(np.round(S.project(p, frame, fovy, 640, 480), 1))
for name in ("openarm_right_link5_collision", "micro_arm"):
    gid = m.geom(name).id
    print(name, "centre", np.round(d.geom_xpos[gid], 3), "-> px", px(d.geom_xpos[gid]))
pairs = S.pairs_at(chk, m, d, st, 1)
p = pairs[0]
print("closest pair", p["arm_part"], p["object"], round(p["gap_mm"], 2), "p_arm", np.round(p["p_arm"], 4), "px", px(p["p_arm"]), "p_obj", np.round(p["p_obj"], 4), "px", px(p["p_obj"]))
print("cam pos", np.round(frame[0], 3), "fwd", np.round(fwd, 3), "up", np.round(up, 3))
r.close()
