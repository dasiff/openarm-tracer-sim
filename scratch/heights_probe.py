import sys, json, math
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
import mujoco
from src.task_beaker_hotplate import load_task, bench_top_z
from src.task_config import TASK_CFG, BEAKER_CFG
from src.world_model import SimGroundTruthSource, WorldModel
sim = load_task(TASK_CFG, cameras=False)
m, d = sim.model, sim.data
mujoco.mj_forward(m, d)
plate = m.geom("task_hotplate_top_plate").id
w = WorldModel([SimGroundTruthSource(m, d, TASK_CFG)]); w.refresh(d.time)
out = {
 "bench_top_z_fn": bench_top_z(m),
 "world_bench_top_z": w.bench_top_z(),
 "world_bench_position_z": float(w.object_pose("bench")["position"][2]),
 "world_hotplate_pose_z_object_pose": float(w.object_pose("hotplate")["position"][2]),
 "hotplate_body_origin_z": float(d.body("task_hotplate").xpos[2]),
 "hotplate_top_site_z": float(d.site("hotplate_top").xpos[2]),
 "plate_geom_top_z": float(d.geom_xpos[plate][2] + m.geom_size[plate][2]),
 "world_beaker_z": float(w.object_pose("beaker")["position"][2]),
 "beaker_body_z": float(d.body("task_beaker").xpos[2]),
 "world_beaker_height": float(w.object_height("beaker")),
 "beaker_geom_extent": None,
}
bg = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("task_beaker").id]
if bg:
    lo = min(float(d.geom_xpos[g][2] - m.geom_size[g][2]) for g in bg if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH)
    hi = max(float(d.geom_xpos[g][2] + m.geom_size[g][2]) for g in bg if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH)
    out["beaker_geom_extent"] = [lo, hi, hi - lo]
print(json.dumps(out, indent=1))
