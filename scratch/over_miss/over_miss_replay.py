"""Scratch (2026-11-10): replay of the staging run that missed OVER (edge_staging_20261110_111521, seed 2680074893), with logging at the OVER move.

    python scratch/over_miss/over_miss_replay.py <out json>

Logs, every 0.5 s of the OVER move and at the moment it was given up: the left pad position (MinkArm.pad_pose, the planner's own pad),
the seven joint angles and their commands, joint-limit margins, the beaker pose, the closest distances of the pad to the bench top
(box and its four top edges), the arm contacts with the bench, the hotplate and the beaker, and the arm's distance to the bench geoms.
At the failure it also rebuilds the OVER waypoint for every approach bin (the planner's pick_waypoints) and keeps the bin whose
waypoint is 51.4 mm from the measured pad (the log's number), then runs the full check's own IK (stance_passes.evaluate_cell's
solve_ik) for that waypoint from the zombie start and compares its joints and its FK error with what the arm actually reached.
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
from src.arm_kinematics import arm_chain, batch_fk, solve_ik  # noqa: E402
from src.full_check import FULLCHECK_CFG  # noqa: E402
from src.grasp_rules import GRASP_MAP_CFG, make_constraint  # noqa: E402
from src.mink_arm import MinkArm  # noqa: E402
from src.replay import build_model, replay_run  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.stance_passes import ArmPoses, to_torso  # noqa: E402
from src.task_beaker_hotplate import bench_top_z  # noqa: E402
from src.task_config import BEAKER_CFG, MINK_CFG, PICK_PLACE_CFG, TASK_CFG  # noqa: E402
from src.task_points import pick_waypoints, plate_top_z  # noqa: E402

RUN = ROOT / "data/demo_record/edge_staging_20261110_111521/recording"
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "data/diag/over_miss_staging_20261110.json"
OVER_START_S, OVER_FAIL_S = 68.49 + 1.4013, 99.31 + 1.4013   # the log times are run time; the simulator clock starts at 1.4013 s (replay probe: sim time 1.40 to 119.66 s = run 0 to 118.26 s)
STANCE = (0.9860, 1.0704, math.radians(-101.8), 0.1056)   # the chosen stance (record seed 2680074893, draw 2)
LOGGED_ERR_M = 0.0514                                # the log: "51.4 mm"
PAD_ARM = "left"


def world_dist_box(p, c, hs):
    """Distance from point p to an axis-aligned box (centre c, half sizes hs); 0 inside."""
    d = np.maximum(np.abs(np.asarray(p) - c) - hs, 0.0)
    return float(np.linalg.norm(d))


def seg_dist(p, a, b):
    a, b, p = np.asarray(a, float), np.asarray(b, float), np.asarray(p, float)
    t = np.clip(np.dot(p - a, b - a) / max(np.dot(b - a, b - a), 1e-12), 0.0, 1.0)
    q = a + t * (b - a)
    return float(np.linalg.norm(p - q)), q.tolist()


def main():
    meta = json.loads((RUN / "meta.json").read_text())
    model, data0, _reset = build_model(meta)
    mujoco.mj_forward(model, data0)
    arm = MinkArm(model, data0, PAD_ARM, np.asarray(TASK_CFG["home_q_left"], float), MINK_CFG)
    ids = arm_ids(model, PAD_ARM)
    beaker_body = model.body(BEAKER_CFG["body"]).id
    bench = model.geom("bench_top")
    left_geoms = {g for g in range(model.ngeom) if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(f"openarm_{PAD_ARM}_")}
    scene_geoms = {g for g in range(model.ngeom) if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(("bench_", "task_hotplate"))}
    beaker_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body}
    series, cap = [], {}
    last = {"t": -1.0}

    def snapshot(data, t):
        p, R = arm.pad_pose(data)
        q = np.array([data.qpos[a] for a in ids["qadr"]])
        ctrl = np.array([data.ctrl[a] for a in ids["act"]])
        return {"t": t, "pad": p.tolist(), "q": q.tolist(), "ctrl": ctrl.tolist()}

    def hook(step, data):
        t = float(data.time)
        if "t_range" not in cap:
            cap["t_range"] = [t, t]
        cap["t_range"][1] = t
        if t - last.get("pad_t", -1.0) >= 1.0 - 1e-9:                # the whole-run pad path, 1 s steps (window check)
            last["pad_t"] = t
            cap.setdefault("pad_path", []).append([t, *arm.pad_pose(data)[0].tolist()])
        if t < OVER_START_S - 1e-9 or t > OVER_FAIL_S + 0.01:      # 10 ms past the failure is enough: the failure state is taken at the first step at or after it
            return
        if "start" not in cap:
            cap["start"] = True
            b = data.xpos[beaker_body].copy()
            f = data.xmat[model.body("base_link").id].reshape(3, 3)[:, 0].copy()
            cap["beaker_at_start"] = {"pos": b.tolist(), "heading_from_base_x": math.atan2(f[1], f[0])}
        if t - last["t"] >= 0.5 - 1e-9:
            last["t"] = t
            series.append(snapshot(data, t))
        if t >= OVER_FAIL_S - 1e-9 and "fail" not in cap:
            cap["fail"] = snapshot(data, t)
            cap["fail"].update(_detail(data))

    def _detail(data):
        p, R = arm.pad_pose(data)
        out = {"beaker": {"pos": data.xpos[beaker_body].tolist(), "quat_wxyz": data.xquat[beaker_body].tolist(),
                          "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, data.xmat[beaker_body].reshape(3, 3)[2, 2]))))}}
        c = np.array(data.geom_xpos[bench.id])
        hs = np.array(model.geom_size[bench.id])
        top = c[2] + hs[2]
        corners = [np.array([c[0] + sx * hs[0], c[1] + sy * hs[1], top]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        edges = {"-y (back)": (corners[0], corners[1]), "+x": (corners[1], corners[2]), "+y (front)": (corners[2], corners[3]), "-x": (corners[3], corners[0])}
        dist = {"bench_top_box_m": world_dist_box(p, c, hs), "front_face_y_m": float(p[1] - (c[1] + hs[1])), "bench_top_z_m": float(top), "pad_height_above_top_m": float(p[2] - top)}
        dist["top_edges"] = {k: {"dist_m": seg_dist(p, a, b)[0], "closest": seg_dist(p, a, b)[1]} for k, (a, b) in edges.items()}
        contacts = []
        for i in range(data.ncon):
            ct = data.contact[i]
            pair = {ct.geom1, ct.geom2}
            if pair & left_geoms and pair & (scene_geoms | beaker_geoms):
                contacts.append({"geoms": [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, ct.geom1), mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, ct.geom2)], "dist_m": float(ct.dist)})
        near = []
        ft = np.zeros(6)
        for g in sorted(left_geoms):
            for s in sorted(scene_geoms):
                if np.linalg.norm(data.geom_xpos[g] - data.geom_xpos[s]) > 0.25:
                    continue
                v = mujoco.mj_geomDistance(model, data, g, s, 0.25, ft)
                if v < 0.25:
                    near.append({"arm_geom": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g), "scene_geom": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, s), "dist_m": float(v)})
        near.sort(key=lambda r: r["dist_m"])
        lim = []
        for a, jn in zip(ids["qadr"], ids["jnt"]):
            lo, hi = model.jnt_range[jn]
            lim.append({"joint": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jn), "q": float(data.qpos[a]), "to_low_rad": float(data.qpos[a] - lo), "to_high_rad": float(hi - data.qpos[a])})
        out.update(distances=dist, arm_contacts=contacts, arm_nearest_scene=near[:8], joint_limits=lim)
        return out

    report = replay_run(RUN, out_dir=None, video="none", verify=True, quiet=True, step_hook=hook)
    fail = cap.get("fail")
    if fail is None:
        Path(OUT.parent / "over_window_probe.json").write_text(json.dumps({"t_range": cap.get("t_range"), "pad_path": cap.get("pad_path")}, indent=1))
        raise SystemExit(f"replay did not reach the failure time; sim time range {cap.get('t_range')}")
    # the OVER waypoint of each approach bin, from the planner's own function, with the beaker and heading at the start of OVER
    b = np.array(cap["beaker_at_start"]["pos"])
    heading = cap["beaker_at_start"]["heading_from_base_x"]
    frac = PICK_PLACE_CFG["grasp_height_frac"]
    height = BEAKER_CFG["height"]
    hg = b[2] + frac * height
    p_fail = np.array(fail["pad"])
    bins = []
    for k in range(GRASP_MAP_CFG["n_bins"]):
        W = pick_waypoints(b[:2], hg, height, bench_top_z(model), plate_top_z(model, data0), heading, k, PICK_PLACE_CFG)
        over = np.array(W["over"], float)
        bins.append({"k": k, "over_world": over.tolist(), "err_m": float(np.linalg.norm(p_fail - over))})
    best = min(bins, key=lambda r: abs(r["err_m"] - LOGGED_ERR_M))
    over = np.array(best["over_world"])
    # the full check's own IK for this waypoint (zombie start), with the stance's torso frame
    rg = robot_geometry(model)
    stance = STANCE
    T = to_torso(stance, over[None], rg)[0]
    AP = ArmPoses(model, PAD_ARM, np.asarray(TASK_CFG["home_q_left"], float))
    iters = FULLCHECK_CFG["pose_ik_iterations"]
    Q, _, _ = solve_ik(AP.chain, AP.zombie[None], AP.lo, AP.hi, make_constraint(T[None], best["k"], AP.C), AP.pad, iters, AP.C["ik_damping"], AP.C["ik_max_step"])
    p_chk, _ = batch_fk(AP.chain, Q, AP.pad)
    chk_err = float(np.linalg.norm(p_chk[0] - T))
    q_fail = np.array(fail["q"])
    p_exec_torso_fk, _ = batch_fk(AP.chain, q_fail[None], AP.pad)
    # the arm's FK at the executed joints, through the check's model, back to the world: compares the check's kinematics with the simulator's
    tz = rg["base_z"] + rg["torso_z0"] + rg["lift_factor"] * stance[3]
    c, s = math.cos(stance[2]), math.sin(stance[2])
    tx, ty, tzz = p_exec_torso_fk[0]
    pad_world_check = [stance[0] + c * tx - s * ty, stance[1] + s * tx + c * ty, tzz + tz]
    result = {
        "run": str(RUN.relative_to(ROOT)), "staging_stance": {"x": STANCE[0], "y": STANCE[1], "heading_deg": math.degrees(STANCE[2]), "pedestal_m": STANCE[3]},
        "replay_report": {k: report.get(k) for k in ("ok", "mismatch", "ticks", "verified") if isinstance(report, dict) and k in report} if isinstance(report, dict) else str(type(report)),
        "logged_error_m": LOGGED_ERR_M, "beaker_at_OVER_start": cap["beaker_at_start"], "series_0p5s": series, "at_failure": fail,
        "over_waypoints_by_bin": bins, "matched_bin": best,
        "pad_error_to_matched_waypoint_m": float(np.linalg.norm(p_fail - over)), "pad_error_vector_m": (p_fail - over).tolist(),
        "check_ik": {"tol_m": PICK_PLACE_CFG["tol_m"], "ik_error_m": chk_err, "passes_tol": chk_err <= PICK_PLACE_CFG["tol_m"], "q": Q[0].tolist(),
                     "executed_minus_check_q_rad": (q_fail - Q[0]).tolist()},
        "fk_model_check_vs_sim": {"sim_pad": p_fail.tolist(), "check_fk_world_of_executed_q": pad_world_check, "difference_m": float(np.linalg.norm(np.array(pad_world_check) - p_fail))},
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(result, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
    tmp.replace(OUT)
    print("wrote", OUT)
    print("matched bin", best["k"], "pad error", round(result["pad_error_to_matched_waypoint_m"] * 1000, 1), "mm; check IK error", round(chk_err * 1000, 2), "mm; check FK vs sim", round(result["fk_model_check_vs_sim"]["difference_m"] * 1000, 2), "mm")


if __name__ == "__main__":
    main()
