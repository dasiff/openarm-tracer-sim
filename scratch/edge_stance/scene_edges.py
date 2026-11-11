"""Scratch: usable edges of the real staging scene (2026-11-10)."""
import sys
import numpy as np
sys.path.insert(0, ".")
from src.task_config import TASK_CFG
from src.full_check import FullCheck
from src.nav_footprint import obstacles_from_model
from src.usable_edges import base_length, furniture_tops, usable_segments
from src.world_model import WorldModel, SimGroundTruthSource
from src.usable_edges import attach
fc = FullCheck(task_cfg=TASK_CFG, say=lambda *a, **k: None)
m, d = fc.model, fc.scene_data
obs = obstacles_from_model(m, d)
L = base_length(m, d)
print("base length %.3f m" % L)
tops = furniture_tops(obs)
for t in tops:
    print("TOP", t["id"], "top_z %.3f" % t["top_z"], "floor", t["floor"], np.round(t["outline"], 3).tolist())
segs = usable_segments(tops, obs, L)
for s in segs:
    print("SEG", s["furniture"], s["side"], "edge", s["edge"], "p0", np.round(s["p0"], 3), "p1", np.round(s["p1"], 3), "len %.3f" % s["length"])
world = WorldModel([SimGroundTruthSource(m, d, TASK_CFG)]); world.refresh(d.time)
print("attached", {k: len(v) for k, v in attach(world, tops, segs).items()})
