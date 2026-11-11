import sys, json
sys.path.insert(0, "experiments"); sys.path.insert(0, ".")
import numpy as np, mujoco
from src import bench_stance as bs
from src.full_check import FullCheck
from src.task_config import TASK_CFG
from stance_failure_six_run import build_points, MAPS
rid = "250635-20261109123435-1"
rec = next(json.loads(l) for l in open("data/logs/stance_failures/checks.jsonl") if json.loads(l).get("id") == rid)
fc = FullCheck(maps=bs.load_maps(MAPS), task_cfg=TASK_CFG, say=lambda *_: None, maps_dir=MAPS, failure_log_dir=None)
pts_all = build_points(fc)                      # what the logged process did before its first check
fc.rng.bit_generator.state = rec["generator_state_before"]
fc.scene_data.qpos[:] = np.asarray(rec["scene_before"]["qpos"], float)
fc.scene_data.qvel[:] = np.asarray(rec["scene_before"]["qvel"], float)
mujoco.mj_forward(fc.model, fc.scene_data)
fc.chk.q_scene = np.asarray(rec["scene_before"]["q_scene"], float).copy()
r = fc.check(tuple(rec["stance_raw"]), rec["points"], rec["objects"], approach_bin=rec["approach_bin"], all_angles=rec["all_angles"], use_cache=False)
print("AFTER_BUILD ok", r["ok"], r["failed"], r["reason"][:120])
