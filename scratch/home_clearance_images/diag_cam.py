# Diagnostic (read-only): the free camera's pose as the renderer sees it, for the projection frame.
import sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
import mujoco, numpy as np
from src.task_beaker_hotplate import load_task
from src.task_config import TASK_CFG
sim = load_task(TASK_CFG, cameras=True); m, d = sim.model, sim.data
mujoco.mj_forward(m, d)
r = mujoco.Renderer(m, height=480, width=640)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [0.6, 0.6, 1.0]; cam.distance, cam.azimuth, cam.elevation = 2.2, 90.0, 0.0
r.update_scene(d, camera=cam)
sc = r._scene.camera[0]
pos, fwd, up = np.array(sc.pos), np.array(sc.forward), np.array(sc.up)
L = np.array(cam.lookat)
print("pos", pos, "fwd", fwd, "up", up, "|fwd|", np.linalg.norm(fwd), "dot(fwd,up)", fwd @ up)
print("unit(L-pos)", (L - pos) / np.linalg.norm(L - pos), "dist", np.linalg.norm(L - pos))
print("fovy model", m.vis.global_.fovy)
r.close()
