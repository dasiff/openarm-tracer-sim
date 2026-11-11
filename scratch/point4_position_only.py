"""Scratch: is point 4 reachable at all? Position-only IK (no orientation), same solver, same bounds, zombie + 24 seeded starts."""
import json, math, os, sys
REPO = "/home/vboxuser/projects/openarm-tracer-sim"
os.chdir(REPO); sys.path.insert(0, REPO); sys.path.insert(0, os.path.join(REPO, "experiments"))
import numpy as np
from scipy.spatial.transform import Rotation
from src import bench_stance as bs
from src.full_check import FullCheck
from src.arm_kinematics import batch_fk, solve_ik
from src.grasp_rules import make_pose_constraint
from src.task_config import FULLCHECK_CFG, PICK_PLACE_CFG, TASK_CFG
from src.task_points import task_points
from src.task_beaker_hotplate import bench_top_z
import mujoco
STANCE = (0.8697814538684719, 1.0722355522305604, math.radians(-100.0), 0.10)
maps = bs.load_maps("data/reach_map_before_bench", sides=("left",))
fc = FullCheck(maps=maps, task_cfg=TASK_CFG, say=lambda *_: None)
T4 = fc.to_torso(STANCE, np.array([[1.0, 0.78, 1.16]]))[0]
tp, R = fc._pose_target(STANCE, {"pose": "skill", "path": "over"}, T4, 0.0)
seeds = np.vstack([np.asarray(fc.zombie_q)[None], np.random.default_rng(11).uniform(fc.lo, fc.hi, (24, 7))])
Q = solve_ik(fc.chain, seeds, fc.lo, fc.hi, make_pose_constraint(np.repeat(tp[None], len(seeds), 0), R, rot_weight=0.0), fc.pad, 150, PICK_PLACE_CFG and fc.C["ik_damping"], fc.C["ik_max_step"])[0]
p, Rf = batch_fk(fc.chain, Q, fc.pad)
pos_err = np.linalg.norm(p - tp, axis=1) * 1000
# position-only: same solver with an identity-free pose target at the nominal orientation of the zombie pose, measured for position only
from src.grasp_rules import make_constraint
out = {"pose_err_mm_min": float(pos_err.min()), "pose_err_mm_zombie": float(pos_err[0])}
ang = np.degrees(np.linalg.norm(Rotation.from_matrix(R[None] @ Rf.transpose(0, 2, 1)).as_rotvec(), axis=1))
out["ang_deg_at_best_pos"] = float(ang[np.argmin(pos_err)])
out["rotation_axis_skill_R_z"] = [float(v) for v in R[:, 2]]
out["rotation_axis_skill_R_x"] = [float(v) for v in R[:, 0]]
print(json.dumps(out, indent=1), flush=True)
json.dump(out, open("scratch/point4_position_only.json", "w"), indent=1)
