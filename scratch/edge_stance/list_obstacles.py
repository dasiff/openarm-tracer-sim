"""Scratch: list the scene's static obstacles (bbox, height) and the bench geoms, for the usable-edge work (2026-11-10)."""
import sys
import numpy as np
import mujoco
sys.path.insert(0, ".")
from src.task_config import TASK_CFG
from src.full_check import FullCheck
from src.nav_footprint import obstacles_from_model, robot_footprint

fc = FullCheck(task_cfg=TASK_CFG, say=lambda *a, **k: None)
m, d = fc.model, fc.scene_data
obs = obstacles_from_model(m, d)
for o in obs:
    P = np.asarray(o["outline"])
    print(f"{o['id']:<40} x[{P[:,0].min():+.3f},{P[:,0].max():+.3f}] y[{P[:,1].min():+.3f},{P[:,1].max():+.3f}] z[{o['height_range'][0]:.3f},{o['height_range'][1]:.3f}]")
g = m.geom("bench_top")
print("bench_top centre", d.geom_xpos[g.id], "half", m.geom_size[g.id])
fp = robot_footprint(m, d, TASK_CFG["pedestal_q"])
P = fp["polygon"]
print("footprint x[%.3f,%.3f] y[%.3f,%.3f] r_in %.3f r_out %.3f" % (P[:,0].min(), P[:,0].max(), P[:,1].min(), P[:,1].max(), fp["r_in"], fp["r_out"]))
print("staging", TASK_CFG["staging_xy"], TASK_CFG["staging_yaw"], "beaker", TASK_CFG["beaker_xy"], "hotplate", TASK_CFG["hotplate_xy"])
