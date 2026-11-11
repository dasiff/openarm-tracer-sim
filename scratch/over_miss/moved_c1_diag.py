"""Scratch (2026-11-10): the first dry-run failure of the moved layout (candidate 1, seed 3342821395). Read-only: no src/ change, no physics stepping.

    python scratch/over_miss/moved_c1_diag.py

Runs candidate 1's full check and dry-run as the generator did (the same closures from apply_stance_selection), with an instrumented copy of the
dry-run's move loop that logs every tick: the commanded pad (FK of q_cmd), the move's reference, the target, the joints. Then renders the
top-down frame at the failing tick (the scratch MjData set to that tick's state).
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scratch" / "edge_stance"))
import src.edge_sampling as es  # noqa: E402
import src.trajectory_dryrun as td  # noqa: E402
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.rate_limit import min_jerk  # noqa: E402
from src.stance_select import apply_stance_selection  # noqa: E402
from src.task_config import PICK_PLACE_CFG  # noqa: E402
from picture import layout_cfg, project  # noqa: E402

STANCE = (0.7877, 1.1272, math.radians(-109.4), 0.1711)     # candidate 1: x, y, heading, pedestal (log: score 3.445)
_TAG = "_corrected_theta" if __import__("os").environ.get("CORRECT_THETA") else ""
OUT_PNG = ROOT / "data" / "diag" / f"moved_candidate1_dryrun_fail_topdown{_TAG}.png"
OUT_JSON = ROOT / "data" / "diag" / f"moved_candidate1_dryrun_trace{_TAG}.json"
W, H = 640, 480
LOG = {"subtasks": [], "model": None}


def logged_move(model, d, arm, name, target, R, speed, cfg):
    """The dry-run's move loop (src/trajectory_dryrun._move) with every tick logged. Same logic; the log is the only difference."""
    p0, R0 = td._commanded_pad(model, d, arm, arm.q_cmd)
    target = np.asarray(target, float)
    T, _ = td.move_duration(arm, d, p0, R0, target, R, speed, cfg, name)
    slerp = Slerp([0.0, 1.0], Rotation.from_matrix([R0, R]))
    timeout = cfg["timeout_factor"] * T + cfg["timeout_extra_s"]
    rec = {"name": name, "target": target.tolist(), "p0": p0.tolist(), "T_s": T, "timeout_s": timeout, "ticks": []}
    LOG["subtasks"].append(rec)
    LOG["model"] = model
    settle_t = None
    q_prev = arm.q_cmd.copy()
    t = 0.0
    while True:
        t += td.TICK_S
        u = min(t / T, 1.0)
        s = min_jerk(u)
        p_ref = p0 + (target - p0) * s
        R_ref = slerp(s).as_matrix()
        td._track(model, d, arm)
        try:
            arm.step(d, p_ref, R_ref)
        except Exception as e:                                # noqa: BLE001
            rec["ok"], rec["fail"] = False, f"no IK solution at {t:.2f} s ({type(e).__name__})"
            return rec, False, rec["fail"]
        td._track(model, d, arm)
        p, Rp = arm.pad_pose(d)
        err = float(np.linalg.norm(p - target))
        ang = float(np.linalg.norm(Rotation.from_matrix(Rp.T @ R).as_rotvec()))
        speed_now = float(np.max(np.abs(arm.q_cmd - q_prev))) / td.TICK_S
        q_prev = arm.q_cmd.copy()
        rec["ticks"].append({"t": round(t, 4), "u": round(u, 4), "pad": p.tolist(), "ref": p_ref.tolist(), "err_target_mm": 1000 * err,
                             "err_ref_mm": 1000 * float(np.linalg.norm(p - p_ref)), "q_cmd": arm.q_cmd.tolist(), "qpos": d.qpos.tolist(), "ang_deg": math.degrees(ang), "speed": speed_now})
        if u >= 1.0 and err < cfg["tol_m"] and ang < cfg["tol_rad"] and speed_now < cfg["settle_speed_rad_s"]:
            settle_t = t if settle_t is None else settle_t
            if t - settle_t >= cfg["settle_dwell_s"]:
                rec["ok"] = True
                return rec, True, None
        else:
            settle_t = None
        if t > timeout:
            rec["ok"], rec["fail"] = False, f"not reached after {t:.1f} s ({1000 * err:.1f} mm from the waypoint)"
            return rec, False, rec["fail"]


td._move = logged_move


def generator_probe(objects, pieces, geom, arm, cfg, check, verify, **kw):
    """Stands in for the generator: checks and dry-runs candidate 1 only, as the generator did."""
    r = check(STANCE)
    LOG["full"] = {"ok": r["ok"], "reason": r["reason"], "seconds": r["seconds"]}
    raw = r.get("raw") or {}
    LOG["angle_lists"] = raw.get("task_angle_lists")
    LOG["place_info"] = {k: (v if not isinstance(v, np.ndarray) else v.tolist()) for k, v in (raw.get("place") or {}).items() if k in ("window_turns", "theta_deg", "reason", "width_deg")} if isinstance(raw.get("place"), dict) else None
    v = verify(STANCE, raw)
    LOG["dryrun"] = {k: v.get(k) for k in ("ok", "failed", "reason", "seconds", "pick_k", "place_theta_deg")}
    return iter(())


import os  # noqa: E402
CORRECT = bool(os.environ.get("CORRECT_THETA"))
_orig_dry = td.dry_run_stance


def _dry_with_theta(chk, model, stance, beaker_xy, pick_k, place_theta_deg, **kw):
    """Scratch only: the verify call passes math.degrees(theta) where theta is already in degrees (-1145.9 for -20). CORRECT_THETA=1 passes the list's value (-20) instead."""
    if CORRECT and abs(place_theta_deg + 1145.9155902616465) < 1e-3:
        place_theta_deg = -20.0
    return _orig_dry(chk, model, stance, beaker_xy, pick_k, place_theta_deg, **kw)


td.dry_run_stance = _dry_with_theta
es.iter_verified_stances = generator_probe


def render_frame(model, qpos, hand_xy, ref_xy, over_xy, title, out_png):
    """Top-down frame (the same free camera as the earlier pictures: azimuth 90, elevation -89, 2.6 m) at the given state, with the hand, the reference and the target marked."""
    d = mujoco.MjData(model)
    d.qpos[:] = qpos
    mujoco.mj_forward(model, d)
    renderer = mujoco.Renderer(model, height=H, width=W)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [hand_xy[0], hand_xy[1], 1.0]
        cam.distance, cam.azimuth, cam.elevation = 2.6, 90.0, -89.0
        renderer.update_scene(d, camera=cam)
        fovy = float(model.vis.global_.fovy)
        sc = renderer._scene.camera[0]
        fwd_v, up_v = np.array(sc.forward, float), np.array(sc.up, float)
        right_v = np.cross(fwd_v, up_v)
        right_v = right_v / np.linalg.norm(right_v)
        up_v = np.cross(right_v, fwd_v)
        frame = (np.array(sc.pos, float), right_v, up_v, fwd_v)
        img = renderer.render()
    finally:
        renderer.close()
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img)
    ax.set_axis_off()
    for p, col, lab in ((hand_xy, "#ff2020", "hand (commanded pad)"), (ref_xy, "#39ff14", "reference at this tick"), (over_xy, "#ffd400", "place OVER waypoint")):
        px, py = project((p[0], p[1], 1.2), frame, fovy, W, H)
        ax.plot([px], [py], "o", color=col, ms=9, mec="black")
        ax.text(px + 10, py - 8, lab, color=col, fontsize=8, bbox=dict(facecolor="black", alpha=0.5, pad=1, edgecolor="none"))
    ax.text(8, 18, title, color="white", fontsize=8, bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
    fig.savefig(out_png, dpi=100)
    plt.close(fig)


def main():
    task_cfg = layout_cfg("moved")
    tagged = postprocess(BEAKER_ON_HOTPLATE_PLAN, False, say=lambda *a, **k: None)
    apply_stance_selection(tagged, task_cfg, say=lambda *a, **k: None)
    print("full check:", LOG.get("full"))
    print("dry-run:", LOG.get("dryrun"))
    failing = next((s for s in LOG["subtasks"] if s.get("ok") is False), None)
    model = LOG["model"]
    out = {"stance": {"x": STANCE[0], "y": STANCE[1], "heading_deg": math.degrees(STANCE[2]), "pedestal_m": STANCE[3], "score": 3.445},
           "full_check": LOG.get("full"), "dryrun": LOG.get("dryrun"), "angle_lists": LOG.get("angle_lists"), "place_info": LOG.get("place_info"),
           "subtasks": [{k: v for k, v in s.items() if k != "ticks"} for s in LOG["subtasks"]]}
    if failing is None:
        print("no failing subtask recorded")
        OUT_JSON.write_text(json.dumps(out, indent=1, default=float))
        return 1
    ticks = failing["ticks"]
    last = ticks[-50:]
    print(f"failing subtask: {failing['name']}  target {np.round(failing['target'], 4).tolist()}  p0 {np.round(failing['p0'], 4).tolist()}  T {failing['T_s']:.2f} s  timeout {failing['timeout_s']:.1f} s")
    print(f"reason: {failing['fail']}")
    print("last 50 ticks: t, commanded pad, reference, |pad - target| mm, |pad - ref| mm, speed rad/s")
    for x in last:
        print(f"  t {x['t']:7.3f}  pad {np.round(x['pad'], 3).tolist()}  ref {np.round(x['ref'], 3).tolist()}  err_target {x['err_target_mm']:7.1f}  err_ref {x['err_ref_mm']:6.1f}  speed {x['speed']:.4f}")
    d_start = [x["err_target_mm"] for x in ticks]
    k = len(d_start)
    q1, q2 = d_start[k // 2], d_start[-1]
    print(f"error to target: first {d_start[0]:.1f} mm, at half {q1:.1f} mm, last {q2:.1f} mm, min {min(d_start):.1f} mm at t {ticks[int(np.argmin(d_start))]['t']:.2f} s")
    trend = "converging" if d_start[-1] < min(d_start) + 1e-6 and d_start[-1] < d_start[0] else "stuck"
    tail = [x["err_target_mm"] for x in last]
    if max(tail) - min(tail) < 2.0:
        trend = "stuck (last 50 ticks within 2 mm)"
    elif tail[-1] > tail[0]:
        trend = "diverging in the last 50 ticks"
    print("trend:", trend)
    x_fail = ticks[-1]
    hand = x_fail["pad"]
    ref = x_fail["ref"]
    over = failing["target"]
    dist_stance = math.hypot(over[0] - STANCE[0], over[1] - STANCE[1])
    print(f"place OVER waypoint {np.round(over, 4).tolist()}; from the stance centre: {dist_stance:.3f} m horizontally, height {over[2]:.3f} m")
    out.update(failing={k2: v for k2, v in failing.items() if k2 != "ticks"}, last50=last, trend=trend, over_from_stance_m=dist_stance)
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(out, indent=1, default=float))
    if model is not None:
        render_frame(model, np.array(x_fail["qpos"]), hand, ref, over, f"moved candidate 1 | dry-run fail: {failing['name']} at t {x_fail['t']:.2f} s | err to target {x_fail['err_target_mm']:.1f} mm",
                     OUT_PNG)
        print("wrote", OUT_PNG)
    print("wrote", OUT_JSON)
    return 0


if __name__ == "__main__":
    sys.exit(main())
