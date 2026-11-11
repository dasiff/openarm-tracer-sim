import sys, json
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
import mujoco
from src.task_beaker_hotplate import load_task, bench_top_z
from src.task_points import plate_top_z
from src.world_model import WorldModel, StaticTaskSource
from src.task_config import TASK_CFG, BEAKER_CFG
sim = load_task(TASK_CFG)
m, d = sim.model, sim.data
mujoco.mj_forward(m, d)
out = {"scene_model": {"bench_top_z": bench_top_z(m), "plate_top_z": plate_top_z(m, d), "beaker_z_body": float(d.body("task_beaker").xpos[2]),
                       "hotplate_z_body": float(d.body("task_hotplate").xpos[2]), "beaker_height_cfg": BEAKER_CFG["height"]}}
w = WorldModel([StaticTaskSource(TASK_CFG)]); w.refresh(0.0)
out["stance_time_world_static"] = {"bench_top_z": w.bench_top_z(), "hotplate_z": float(w.object_pose("hotplate")["position"][2]), "beaker_z": float(w.object_pose("beaker")["position"][2]),
                                   "beaker_height": float(w.object_height("beaker"))}
print(json.dumps(out, indent=1))
