"""Arm dimensions from the generated robot model, kinematics only (no physics stepping).

Reconciles the two reach numbers in the records: 0.634 m (the arm model's sum, data/stance_score/arm_model.json: upper_len + fore_len) and
0.663 m (arm_max_reach_m, M515, the farthest labelled grasp). Reads models/robot/combined_robot.xml once through the chain that
src/arm_kinematics.py uses (one MuJoCo model load; the rest is numpy and scipy). Computes:
  1. the maximum distance from each candidate reference point (link0 origin = the shoulder mount the reach rules use; joint1 = the pan
     joint; joint2 = the shoulder pitch joint) to each candidate target (pad centre = the reached point; tool point; the wrist = joint6);
  2. the same maxima with the grasp rules of src/grasp_rules.py: joint limits shrunk by joint_margin_deg, and the approach and the
     finger-closing axes within level_deg of horizontal (a level side grasp);
  3. the link-by-link offsets at the pose of the maximum (joint anchors, segment lengths) and the rigid body offsets from the XML;
  4. the two arm model numbers (upper_len at the zero pose, fore_len at the home pose) and the distances they actually measure.

Sampling (2 M uniform joint vectors) finds the basin; scipy SLSQP refines the best starts to the constrained maximum.
Writes data/arm_dimensions/arm_dimensions.json (temporary file, then renamed). Run through experiments/run_capped.sh.
"""

import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.arm_kinematics import arm_chain, batch_fk  # noqa: E402
from src.gripper_geometry import gripper_frame  # noqa: E402
from src.grasp_rules import GRASP_MAP_CFG, joint_bounds  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

OUT_DIR = ROOT / "data" / "arm_dimensions"
N_RANDOM = 1_000_000
CHUNK = 200_000
N_START = 30                  # best sampled starts per (reference, target, rule set) sent to SLSQP
SEED = 0


def points(chain, Q, pad, name):
    """Torso-frame position of a named point for many joint vectors, and the tool point frame rotation (for the orientation rule)."""
    if name == "pad":
        p, R = batch_fk(chain, Q, pad)
    elif name == "tcp":
        p, R = batch_fk(chain, Q, None)
    else:                                               # joint anchors: the origin of link body k (its joint's axis point)
        k = int(name[len("joint"):]) if name.startswith("joint") else 0
        p, R = batch_fk(chain[: k + 1], Q, None)      # link0 origin for k = 0 (the mount); joint k anchor for k >= 1
    return p, R


def orientation_ok(R, a, c, s):
    """True where the approach and the closing axes both lie within the level band (|z component| <= s)."""
    za = np.einsum("nij,j->ni", R, a)[:, 2]
    zc = np.einsum("nij,j->ni", R, c)[:, 2]
    return (np.abs(za) <= s) & (np.abs(zc) <= s)


def maximise(chain, lo, hi, ref, tgt, pad, a, c, level, rng):
    """Max of |tgt(q) - ref(q)| over the box [lo, hi], with or without the level-grasp rule. Returns (max m, q at max, sampled max m, n valid samples)."""
    s = np.sin(np.radians(level)) if level is not None else None
    best_sampled, best_q_s, n_valid = -1.0, None, 0
    tops_q, tops_d = [], []
    for _ in range(N_RANDOM // CHUNK):
        Q = lo + (hi - lo) * rng.random((CHUNK, 7))
        pr, _ = points(chain, Q, pad, ref)
        pt, _ = points(chain, Q, pad, tgt)
        _, R = points(chain, Q, pad, "tcp")                  # the hand's orientation (the tool point frame), whatever the target
        d = np.linalg.norm(pt - pr, axis=1)
        ok = orientation_ok(R, a, c, s) if level is not None else np.ones(len(Q), bool)
        n_valid += int(ok.sum())
        if not ok.any():
            continue
        dv = np.where(ok, d, -1.0)
        k = int(np.argmax(dv))
        if dv[k] > best_sampled:
            best_sampled, best_q_s = float(dv[k]), Q[k].copy()
        idx = np.argsort(-dv)[:N_START]
        tops_q.append(Q[idx])
        tops_d.append(dv[idx])
    if not tops_q:
        return None, None, None, 0
    Qt = np.concatenate(tops_q)
    dt = np.concatenate(tops_d)
    starts = Qt[np.argsort(-dt)[:N_START]]
    best_val, best_q = best_sampled, best_q_s

    def neg_dist(q):
        pr, _ = points(chain, q[None, :], pad, ref)
        pt, _ = points(chain, q[None, :], pad, tgt)
        return -float(np.linalg.norm(pt[0] - pr[0]))

    cons = []
    if level is not None:
        def ori(q, axis_vec):
            _, R = points(chain, q[None, :], pad, "tcp")
            z = (R[0] @ axis_vec)[2]
            return s * s - z * z
        cons = [{"type": "ineq", "fun": lambda q: ori(q, a)}, {"type": "ineq", "fun": lambda q: ori(q, c)}]
    for q0 in starts:
        res = minimize(neg_dist, np.clip(q0, lo, hi), method="SLSQP", bounds=list(zip(lo, hi)), constraints=cons,
                       options={"maxiter": 300, "ftol": 1e-12})
        q = np.clip(res.x, lo, hi)
        pr, _ = points(chain, q[None, :], pad, ref)
        pt, _ = points(chain, q[None, :], pad, tgt)
        _, R = points(chain, q[None, :], pad, "tcp")
        feasible = level is None or bool(orientation_ok(R, a, c, s)[0])
        dist = float(np.linalg.norm(pt[0] - pr[0]))
        if feasible and dist > best_val:
            best_val, best_q = dist, q.copy()
    return best_val, best_q, best_sampled, n_valid


def mujoco_check(m, chain, q, pad):
    """MuJoCo forward kinematics at q versus the chain: the tool point and joint anchors must agree (metres)."""
    d = mujoco.MjData(m)
    for j in range(7):
        d.qpos[m.joint(f"openarm_left_joint{j + 1}").qposadr[0]] = q[j]
    mujoco.mj_forward(m, d)
    base = d.xpos[m.body("openarm_body_link0").id]
    worst = 0.0
    p_tcp, _ = batch_fk(chain, q[None, :], None)
    worst = max(worst, float(np.linalg.norm(p_tcp[0] - (d.xpos[m.body("openarm_left_hand_tcp").id] - base))))
    for k in range(1, 8):
        pk, _ = points(chain, q[None, :], None, f"joint{k}")
        worst = max(worst, float(np.linalg.norm(pk[0] - (d.xanchor[m.joint(f"openarm_left_joint{k}").id] - base))))
    return worst


def anchors_at(chain, q, pad):
    """Named point positions (torso frame) at one joint vector, from the chain."""
    out = {}
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"):
        out[name] = points(chain, q[None, :], pad, name)[0][0]
    out["tcp"] = points(chain, q[None, :], pad, "tcp")[0][0]
    out["pad"] = points(chain, q[None, :], pad, "pad")[0][0]
    out["link0"] = points(chain, q[None, :], pad, "link0")[0][0]
    return out


def main():
    m = load_robot_only_model()
    side = "left"
    chain = arm_chain(m, side)
    fr = gripper_frame(m, side)
    pad = np.asarray(fr["pad_center_in_tcp"], float)
    a = np.asarray(fr["approach_axis"], float)
    c = np.asarray(fr["closing_axis"], float)
    rng_lim = m.jnt_range[[m.joint(f"openarm_{side}_joint{j}").id for j in range(1, 8)]]
    lo_raw, hi_raw = rng_lim[:, 0].copy(), rng_lim[:, 1].copy()
    lo_m, hi_m = (np.asarray(v, float) for v in joint_bounds(m, side, GRASP_MAP_CFG))
    level = float(GRASP_MAP_CFG["level_deg"])
    rng = np.random.default_rng(SEED)

    worst_chain = 0.0
    for q in (np.zeros(7), np.array(TASK_CFG["home_q_left"], float), 0.5 * (lo_raw + hi_raw)):
        worst_chain = max(worst_chain, mujoco_check(m, chain, q, pad))
    print(f"chain vs MuJoCo forward kinematics (3 poses): worst point difference {1000 * worst_chain:.6f} mm", flush=True)
    print(f"pad centre in tool point frame {np.round(pad, 4).tolist()} m; approach axis {a.tolist()}; closing axis {c.tolist()}; level {level} deg", flush=True)

    refs = ["link0", "joint1", "joint2"]
    tgts = ["pad", "tcp", "joint6"]
    cases = {"unconstrained, model limits": (lo_raw, hi_raw, None), "grasp rules (level side grasp, joint margin)": (lo_m, hi_m, level)}
    results = {}
    t0 = time.time()
    for cname, (lo, hi, lev) in cases.items():
        results[cname] = {}
        for r in refs:
            for t in tgts:
                if r == t:
                    continue
                mx, qmx, smx, nv = maximise(chain, lo, hi, r, t, pad, a, c, lev, rng)
                key = f"{r} -> {t}"
                results[cname][key] = {"max_m": mx, "sampled_max_m": smx, "valid_samples": nv, "q_at_max": None if qmx is None else qmx.tolist()}
                print(f"  [{cname}] {key:18s} max {mx if mx is None else round(mx, 5)} m (sampled {smx if smx is None else round(smx, 5)}; valid samples {nv:,}) "
                      f"{time.time() - t0:.0f} s", flush=True)

    # pose of the grasp-rule maximum for pad centre from link0 (the reach rule's measure): link-by-link offsets
    qg = np.array(results["grasp rules (level side grasp, joint margin)"]["link0 -> pad"]["q_at_max"])
    qu = np.array(results["unconstrained, model limits"]["link0 -> pad"]["q_at_max"])
    pose_out = {}
    for label, q in (("grasp_rules_max", qg), ("unconstrained_max", qu)):
        an = anchors_at(chain, q, pad)
        seq = ["link0", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7", "tcp"]
        names = ["mount(link0) -> joint1 (pan)", "joint1 -> joint2", "joint2 -> joint3", "joint3 -> joint4 (elbow)", "joint4 -> joint5", "joint5 -> joint6 (wrist)",
                 "joint6 -> joint7", "joint7 -> tool point"]
        seg = [float(np.linalg.norm(an[seq[i + 1]] - an[seq[i]])) for i in range(len(seq) - 1)]
        R_tool = batch_fk(chain, q[None, :], None)[1][0]
        za = float((R_tool @ a)[2])
        zc = float((R_tool @ c)[2])
        pose_out[label] = {
            "q": q.tolist(),
            "segments_m": {n: s for n, s in zip(names, seg)},
            "sum_segments_m": float(sum(seg)),
            "link0_to_pad_m": float(np.linalg.norm(an["pad"] - an["link0"])),
            "link0_to_tcp_m": float(np.linalg.norm(an["tcp"] - an["link0"])),
            "link0_to_joint1_m": float(np.linalg.norm(an["joint1"] - an["link0"])),
            "joint1_to_pad_m": float(np.linalg.norm(an["pad"] - an["joint1"])),
            "joint2_to_pad_m": float(np.linalg.norm(an["pad"] - an["joint2"])),
            "link0_to_joint4_elbow_m": float(np.linalg.norm(an["joint4"] - an["link0"])),
            "link0_to_joint6_wrist_m": float(np.linalg.norm(an["joint6"] - an["link0"])),
            "elbow_to_pad_m": float(np.linalg.norm(an["pad"] - an["joint4"])),
            "wrist_to_pad_m": float(np.linalg.norm(an["pad"] - an["joint6"])),
            "approach_z_component": za, "closing_z_component": zc,
            "approach_elevation_deg": float(np.degrees(np.arcsin(abs(za)))), "closing_elevation_deg": float(np.degrees(np.arcsin(abs(zc)))),
            "anchors_torso_frame_m": {k: np.round(v, 5).tolist() for k, v in an.items()},
        }
    # rigid body offsets from the XML (pose independent): the body position relative to its parent body origin
    rigid = {}
    for n in ("link0", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "hand", "hand_tcp"):
        b = m.body(f"openarm_{side}_{n}")
        rigid[n] = float(np.linalg.norm(m.body_pos[b.id]))
    # the arm model's two numbers (data/stance_score/arm_model.json, experiments/stance_score_arm_model.py)
    zero = anchors_at(chain, np.zeros(7), pad)
    home = anchors_at(chain, np.array(TASK_CFG["home_q_left"], float), pad)
    arm_model = {
        "upper_len (link0 origin to joint4 at the zero pose)": float(np.linalg.norm(zero["joint4"] - zero["link0"])),
        "fore_len (joint4 to tool point at the home pose)": float(np.linalg.norm(home["tcp"] - home["joint4"])),
        "link0 to tool point at the zero pose (straight arm)": float(np.linalg.norm(zero["tcp"] - zero["link0"])),
        "link0 to tool point at the home pose": float(np.linalg.norm(home["tcp"] - home["link0"])),
        "link0 to pad centre at the zero pose": float(np.linalg.norm(zero["pad"] - zero["link0"])),
    }
    arm_model["sum upper_len + fore_len"] = arm_model["upper_len (link0 origin to joint4 at the zero pose)"] + arm_model["fore_len (joint4 to tool point at the home pose)"]
    out = {"home_q_left": TASK_CFG["home_q_left"], "pad_centre_in_tcp": pad.tolist(), "maxima": results, "max_pose": pose_out,
           "rigid_body_offsets_m": rigid, "arm_model": arm_model, "chain_vs_mujoco_worst_m": worst_chain}
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    tmp = OUT_DIR / "arm_dimensions.json.tmp"
    tmp.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    tmp.replace(OUT_DIR / "arm_dimensions.json")
    print("done", flush=True)


if __name__ == "__main__":
    main()
