"""Scratch helpers (not in git). Uses the existing FullCheck, solver and constraint functions as they are. Changes to joint margins and
approach directions are made in memory for each run only (fc.lo / fc.hi are replaced; no source file is edited)."""
import math, os, sys
REPO = "/home/vboxuser/projects/openarm-tracer-sim/scratch/head85"
os.chdir(REPO); sys.path.insert(0, REPO); sys.path.insert(0, os.path.join(REPO, "experiments"))
import numpy as np, mujoco
from scipy.spatial.transform import Rotation
from src import bench_stance as bs
from src.full_check import FullCheck, SIDE
from src.arm_kinematics import batch_fk, solve_ik
from src.grasp_rules import make_pose_constraint, joint_bounds, bin_center
from src.mpvi_postprocess import postprocess
from src.stance_select import make_context, step_target, _manip_steps
from src.task_config import BEAKER_CFG, BENCH_STANCE_CFG, PICK_PLACE_CFG, TASK_CFG
from src.task_beaker_hotplate import bench_top_z
from src.world_model import StaticTaskSource, WorldModel
from stance_select_test import PLAN4

STANCE = (0.8697814538684719, 1.0722355522305604, math.radians(-100.0), 0.10)
TOL_MM = PICK_PLACE_CFG["tol_m"] * 1000
TOL_DEG = math.degrees(PICK_PLACE_CFG["tol_rad"])


def build():
    maps = bs.load_maps("data/reach_map_before_bench", sides=(SIDE,))
    fc = FullCheck(maps=maps, task_cfg=TASK_CFG, say=lambda *_: None)
    ctx = make_context(fc.model, fc.scene_data, maps, TASK_CFG, BENCH_STANCE_CFG, chk=fc.chk, say=lambda *_: None)
    world = WorldModel([StaticTaskSource(TASK_CFG)]); world.refresh(0.0)
    tagged = postprocess(PLAN4, False, say=lambda *_: None)
    steps = _manip_steps(tagged)
    targets = {i: step_target(ctx, world, tagged["segments"][i], i, lambda *_: None) for i in steps}
    pts = [p for i in steps for p in targets[i]["points"]]
    nonplace = [p for p in pts if p.get("pose") != "place"]
    return fc, pts, nonplace


ORIG = {}
def remember_bounds(fc):
    ORIG["lo"], ORIG["hi"] = fc.lo.copy(), fc.hi.copy()


def set_margin(fc, m):
    """The solver's joint bounds with every joint's margin set to m degrees (joint_bounds, the pipeline's function). In memory only."""
    assert "joint_margin_deg" in fc.C, "grasp settings carry the margin"
    fc.lo, fc.hi = joint_bounds(fc.model, SIDE, {**fc.C, "joint_margin_deg": float(m)})


def restore_margin(fc):
    fc.lo, fc.hi = ORIG["lo"].copy(), ORIG["hi"].copy()


def starts25(fc):
    """The same 25 starts as the earlier report: the zombie pose and 24 seeded uniform draws within the margin-10 bounds."""
    seeds = np.random.default_rng(11).uniform(ORIG["lo"], ORIG["hi"], (24, 7))
    return np.vstack([np.asarray(fc.zombie_q)[None], seeds])


def solve_pose(fc, tp, R, Q0):
    """The pipeline's skill-pose solver call (src/full_check._solve_pose_point, without the start selection): the pose constraint, the solver's bounds."""
    Q, _, it = solve_ik(fc.chain, Q0, fc.lo, fc.hi, make_pose_constraint(np.repeat(np.asarray(tp, float)[None], len(Q0), 0), R), fc.pad,
                        fc.cfg["pose_ik_iterations"], fc.C["ik_damping"], fc.C["ik_max_step"])
    p, Rf = batch_fk(fc.chain, Q, fc.pad)
    e = np.linalg.norm(p - tp, axis=1) * 1000
    a = np.degrees(np.linalg.norm(Rotation.from_matrix(R[None] @ Rf.transpose(0, 2, 1)).as_rotvec(), axis=1))
    conv = (e <= TOL_MM) & (a <= TOL_DEG)
    return Q, e, a, conv


def pairs_within(fc, q, thresh_m=0.005):
    """Every pair of bodies in contact or within thresh_m of each other at joint vector q (left arm against everything else, not its own neighbours)."""
    m = fc.model
    d = mujoco.MjData(m)
    d.qpos[:] = fc.scene_data.qpos
    qadr = np.array([m.joint(f"openarm_left_joint{j}").qposadr[0] for j in range(1, 8)])
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    arm = [g for g in range(m.ngeom) if (m.body(int(m.geom_bodyid[g])).name or "").startswith("openarm_left_") and not m.body(int(m.geom_bodyid[g])).name.endswith("link0")]
    armset = set(arm)
    out = []
    fromto = np.zeros(6)
    for g1 in arm:
        b1 = int(m.geom_bodyid[g1])
        for g2 in range(m.ngeom):
            if g2 == g1 or g2 in armset or not (m.geom_contype[g2] or m.geom_conaffinity[g2]):
                continue
            b2 = int(m.geom_bodyid[g2])
            if b2 == b1 or m.body_parentid[b1] == b2 or m.body_parentid[b2] == b1:
                continue
            dist = mujoco.mj_geomDistance(m, d, g1, g2, 0.02, fromto)
            if dist < thresh_m:
                n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g2) or m.body(b2).name
                out.append({"pair": f"{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g1)} vs {n2}", "gap_mm": round(1000 * float(dist), 2)})
    out.sort(key=lambda z: z["gap_mm"])
    return out


def joint_report(fc, q, margin_deg):
    rows = []
    for j in range(7):
        jid = fc.model.joint(f"openarm_left_joint{j + 1}").id
        lo_h, hi_h = fc.model.jnt_range[jid]
        dq = math.degrees(min(q[j] - lo_h, hi_h - q[j]))
        rows.append({"joint": j + 1, "deg": round(math.degrees(q[j]), 2), "nearest_hw_limit_deg": round(dq, 2), "at_margin": dq <= margin_deg + 0.5})
    return rows


def path_test(fc, stance, points, approach_bin=None):
    """The arm path test exactly as the full check runs it: the body check, then the IK path at each error stance (nominal first, warm-started from the nominal answer)."""
    nominal = None
    for name, s in fc._error_stances(stance):
        bd, pair = fc.clear.body_distance(s)
        if bd <= fc.cfg["body_clearance"]:
            return {"ok": False, "stance": name, "point": None, "path": "body", "pair": pair}
        info = fc._solve_stance(s, points, approach_bin, None if nominal is None else nominal["solution"])
        if not info["ok"]:
            return {"ok": False, "stance": name, "point": info["failed_point"], "path": info.get("failed_path")}
        if nominal is None:
            nominal = info
    return {"ok": True}
