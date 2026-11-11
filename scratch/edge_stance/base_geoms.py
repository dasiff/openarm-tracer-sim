"""Scratch: the robot's base (chassis) geoms and their sizes, to get the base length for the usable-edge strip (2026-11-10)."""
import sys
import numpy as np
import mujoco
sys.path.insert(0, ".")
from src.task_config import TASK_CFG
from src.full_check import FullCheck
from src.nav_footprint import robot_footprint
fc = FullCheck(task_cfg=TASK_CFG, say=lambda *a, **k: None)
m, d = fc.model, fc.scene_data
root = m.body("base_link").id
def under(b, r):
    while b > 0:
        if b == r:
            return True
        b = int(m.body_parentid[b])
    return False
for g in range(m.ngeom):
    if under(int(m.geom_bodyid[g]), root) and (m.geom_contype[g] or m.geom_conaffinity[g]):
        bn = m.body(int(m.geom_bodyid[g])).name
        if "openarm" in bn or "pedestal" in bn.lower() or "torso" in bn.lower():
            continue
        print(f"{m.geom(g).name or g:<30} body {bn:<28} type {int(m.geom_type[g])} size {np.round(m.geom_size[g],3)} xpos {np.round(d.geom_xpos[g],3)}")
