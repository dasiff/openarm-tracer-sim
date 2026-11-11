"""Scratch (not in git): read-only diagnosis of the arm path failure at point 4 for one stance (standard scene). Uses the existing
FullCheck functions as they are (no new check, no limit changed)."""
import json, math, os, sys
REPO = "/home/vboxuser/projects/openarm-tracer-sim"
os.chdir(REPO); sys.path.insert(0, REPO); sys.path.insert(0, os.path.join(REPO, "experiments"))
import numpy as np, mujoco
from scipy.spatial.transform import Rotation
from src import bench_stance as bs, robot_specs
from src.full_check import FullCheck, SIDE
from src.arm_kinematics import batch_fk, solve_ik
from src.grasp_rules import make_pose_constraint, make_constraint
from src.mpvi_postprocess import postprocess
from src.stance_select import make_context, step_target, _manip_steps
from src.task_config import BEAKER_CFG, BENCH_STANCE_CFG, FULLCHECK_CFG, GRASP_MAP_CFG, PICK_PLACE_CFG, TASK_CFG
from src.task_beaker_hotplate import bench_top_z
from src.world_model import StaticTaskSource, WorldModel
from stance_select_test import PLAN4

OUT = {}
STANCE = (0.8697814538684719, 1.0722355522305604, math.radians(-100.0), 0.10)
quiet = lambda *_: None
maps = bs.load_maps("data/reach_map_before_bench", sides=("left",))
fc = FullCheck(maps=maps, task_cfg=TASK_CFG, say=quiet)
ctx = make_context(fc.model, fc.scene_data, maps, TASK_CFG, BENCH_STANCE_CFG, chk=fc.chk, say=quiet)
world = WorldModel([StaticTaskSource(TASK_CFG)]); world.refresh(0.0)
tagged = postprocess(PLAN4, False, say=quiet)
steps = _manip_steps(tagged)
targets = {i: step_target(ctx, world, tagged["segments"][i], i, quiet) for i in steps}
pts = [p for i in steps for p in targets[i]["points"]]
nonplace = [p for p in pts if p.get("pose") != "place"]
m = fc.model
cfgF = FULLCHECK_CFG

# ---- step 1: reproduce
r = fc.check(STANCE, pts)
OUT["step1_reproduce"] = {"ok": r["ok"], "failed": r["failed"], "reason": r["reason"], "tried_arms": [SIDE], "steps": steps}
print("STEP1 full check:", r["failed"], r["reason"], flush=True)
rows = []
for i, p in enumerate(nonplace):
    rows.append({"index": i, "path": p.get("path"), "pose": p.get("pose"), "p": [round(float(v), 4) for v in p["p"]]})
OUT["step1_points"] = rows
res = fc._solve_stance(STANCE, nonplace, None, None)
OUT["step1_path"] = {"ok": res["ok"], "failed_point": res["failed_point"], "failed_path": res.get("failed_path")}
print("STEP1 path (nonplace points):", OUT["step1_path"], flush=True)
T = fc.to_torso(STANCE, np.array([p["p"] for p in nonplace], float))
indiv = []
for i, p in enumerate(nonplace):
    if p.get("pose") in ("skill", "place"):
        found = fc._solve_pose_point(STANCE, p, T[i], 0.0, None, None)
        indiv.append({"index": i, "path": p.get("path"), "kind": "skill pose, zombie start", "solved": found is not None})
    else:
        single = fc._solve_stance(STANCE, [p], None, None)
        indiv.append({"index": i, "path": p.get("path"), "kind": "grasp (any bin), alone", "solved": single["ok"]})
OUT["step1_individual"] = indiv
for x in indiv: print("  point", x, flush=True)

# ---- step 2: geometry
sh_torso = np.asarray(fc.shoulder, float)                     # the left shoulder in the torso frame (the solver's frame)
def geo(i):
    t = T[i]
    v = t - sh_torso
    return {"index": i, "path": nonplace[i]["path"], "straight_mm": 1000 * float(np.linalg.norm(v)), "forward_mm": 1000 * float(v[0]), "left_mm": 1000 * float(v[1]), "up_mm": 1000 * float(v[2])}
OUT["step2_points"] = {"point4": geo(4), "point0": geo(0)}
rng = np.random.default_rng(1)
Qs = rng.uniform(fc.lo, fc.hi, (200000, 7))
Pa, _ = batch_fk(fc.chain, Qs, fc.pad)
reach_solver = float(np.max(np.linalg.norm(Pa - sh_torso, axis=1)))
hw = m.jnt_range[[m.joint(f"openarm_left_joint{j}").id for j in range(1, 8)]]
Qh = rng.uniform(hw[:, 0], hw[:, 1], (200000, 7))
Ph, _ = batch_fk(fc.chain, Qh, fc.pad)
reach_hw = float(np.max(np.linalg.norm(Ph - sh_torso, axis=1)))
OUT["step2_reach"] = {"solver_bounds_mm": 1000 * reach_solver, "hardware_range_mm": 1000 * reach_hw, "method": "200000 uniform joint samples, batch_fk of the pad centre (src/arm_kinematics.batch_fk), distance from the torso-frame shoulder"}
print("STEP2", OUT["step2_points"], OUT["step2_reach"], flush=True)

# ---- step 3: solver at point 4, collisions on (a) and off (b)
pt4 = nonplace[4]
tp4, R4 = fc._pose_target(STANCE, pt4, T[4], 0.0)
C = fc.C
def err_of(Q):
    p, Rf = batch_fk(fc.chain, Q, fc.pad)
    e = np.linalg.norm(p - tp4, axis=1)
    a = np.degrees(np.linalg.norm(Rotation.from_matrix(R4[None] @ Rf.transpose(0, 2, 1)).as_rotvec(), axis=1))
    return e * 1000, a
def solve_from(Q0):
    Q, _, it = solve_ik(fc.chain, Q0, fc.lo, fc.hi, make_pose_constraint(np.repeat(tp4[None], len(Q0), 0), R4), fc.pad, cfgF and 150, C["ik_damping"], C["ik_max_step"])
    return Q
zombie = np.array([fc.zombie_q])
seeds = np.random.default_rng(11).uniform(fc.lo, fc.hi, (24, 7))
Q_all = solve_from(np.vstack([zombie, seeds]))
e_all, a_all = err_of(Q_all)
tol_m, tol_rad = PICK_PLACE_CFG["tol_m"], PICK_PLACE_CFG["tol_rad"]
good = (e_all <= tol_m * 1000) & (a_all <= math.degrees(tol_rad))
OUT["step3_b_collisions_off"] = {"starts": 25, "converged_within_tolerance": int(good.sum()), "best_err_mm": float(e_all.min()), "best_ang_deg": float(a_all[np.argmin(e_all)]),
                                 "tolerance_mm": tol_m * 1000, "tolerance_deg": math.degrees(tol_rad), "zombie_start_err_mm": float(e_all[0]), "zombie_start_ang_deg": float(a_all[0])}
Qb = Q_all[good] if good.any() else Q_all[np.argmin(e_all)][None]
adm = fc._admissible(STANCE, Qb, None, False)
hm, am, hp, ap = fc.clear.arm_distances(STANCE, Qb)
coll = fc._checker(STANCE).check(Qb)
OUT["step3_a_collisions_on"] = {"candidates_within_tolerance": int(good.sum()), "admissible": int(adm.sum()),
                                "collision_flags": [bool(v) for v in coll], "hand_min_mm": [1000 * float(v) for v in hm], "hand_pair": list(hp), "arm_min_mm": [1000 * float(v) for v in am], "arm_pair": list(ap)}
q_best = Qb[np.argmin(e_all[good])] if good.any() else Qb[0]
def joints(q):
    out = []
    for j in range(7):
        jid = m.joint(f"openarm_left_joint{j + 1}").id
        lo_h, hi_h = m.jnt_range[jid]
        dq = math.degrees(min(q[j] - lo_h, hi_h - q[j]))
        out.append({"joint": j + 1, "deg": round(math.degrees(q[j]), 2), "hw_lo_deg": round(math.degrees(lo_h), 2), "hw_hi_deg": round(math.degrees(hi_h), 2), "nearest_limit_deg": round(dq, 2), "within_2deg": dq <= 2.0})
    return out
OUT["step3_joints_b_best"] = joints(q_best)
print("STEP3 b:", OUT["step3_b_collisions_off"], flush=True)
print("STEP3 a:", OUT["step3_a_collisions_on"], flush=True)

# ---- step 4: pairs within 5 mm for the (b) solution (non-adjacent bodies; arm vs everything)
def pairs_within(q, thresh=0.005):
    d = mujoco.MjData(m)
    d.qpos[:] = fc.scene_data.qpos
    d.qpos[fc.qadr if hasattr(fc, "qadr") else []] = 0
    qadr = np.array([m.joint(f"openarm_left_joint{j}").qposadr[0] for j in range(1, 8)])
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    arm_geoms = [g for g in range(m.ngeom) if (m.body(int(m.geom_bodyid[g])).name or "").startswith("openarm_left_") and not m.body(int(m.geom_bodyid[g])).name.endswith("link0")]
    out = []
    fromto = np.zeros(6)
    for g1 in arm_geoms:
        b1 = int(m.geom_bodyid[g1])
        for g2 in range(m.ngeom):
            if g2 == g1 or not (m.geom_contype[g2] or m.geom_conaffinity[g2]):
                continue
            b2 = int(m.geom_bodyid[g2])
            if b2 == b1 or m.body_parentid[b1] == b2 or m.body_parentid[b2] == b1:
                continue
            if g2 in arm_geoms:
                continue
            dist = mujoco.mj_geomDistance(m, d, g1, g2, 0.02, fromto)
            if dist < thresh:
                out.append({"pair": f"{mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g1)} vs {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g2) or m.body(b2).name}", "gap_mm": 1000 * float(dist)})
    out.sort(key=lambda z: z["gap_mm"])
    return out
OUT["step4_pairs_b_best"] = pairs_within(q_best)
print("STEP4 pairs:", OUT["step4_pairs_b_best"][:6], flush=True)

# ---- step 6: 50 random starts, same solver call (solve_ik accepts a start array)
starts50 = np.random.default_rng(2026).uniform(fc.lo, fc.hi, (50, 7))
Q50 = solve_from(starts50)
e50, a50 = err_of(Q50)
conv50 = (e50 <= tol_m * 1000) & (a50 <= math.degrees(tol_rad))
adm50 = np.zeros(50, bool)
if conv50.any():
    adm50[conv50] = fc._admissible(STANCE, Q50[conv50], None, False)
worst = {}
for k in np.nonzero(conv50 & ~adm50)[0]:
    pr = pairs_within(Q50[k])
    key = pr[0]["pair"] if pr else "none within 5 mm"
    worst[key] = worst.get(key, 0) + 1
OUT["step6"] = {"starts": 50, "b_collisions_off_converged": int(conv50.sum()), "a_collisions_on_succeeded": int(adm50.sum()),
                "a_failed_by_collision": int((conv50 & ~adm50).sum()), "worst_pair_counts_among_colliding": worst, "start_arm": "uniform random in the solver's joint bounds, seed 2026"}
print("STEP6:", OUT["step6"], flush=True)
json.dump(OUT, open("scratch/point4_diag.json", "w"), indent=1, default=float)
print("WROTE scratch/point4_diag.json", flush=True)
