"""Scratch (2026-11-10): ONE pinned-seed run of a layout with the current code (unit fix and completion-only dry-run criterion).

    python scratch/edge_stance/run_seed_fixed.py staging|moved <seed> <record folder> <fail-picture stem>

The pipeline runs unchanged (selection, then the episode). The sampler seed is pinned with functools.partial on the generator, as the earlier pinned runs did.
Each dry-run move is logged tick by tick (a copy of trajectory_dryrun._move that also keeps the state); a failing move is rendered at its last tick as a top-down frame
(the dry run's scratch MjData set to that state, mj_forward, a free camera straight down) with the hand and the reference marked.
"""
import argparse
import functools
import json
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
sys.path.insert(0, str(ROOT / "experiments"))
import src.edge_sampling as es  # noqa: E402
import src.trajectory_dryrun as td  # noqa: E402
from src.rate_limit import min_jerk  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
import demo_video  # noqa: E402

W, H = 640, 480
DIAG = ROOT / "data" / "diag"
LOG = {"moves": []}


def logged_move(model, d, arm, name, target, R, speed, cfg):
    """The dry-run's move loop (src/trajectory_dryrun._move), logging each tick. Same logic; only the log is added."""
    p0, R0 = td._commanded_pad(model, d, arm, arm.q_cmd)
    target = np.asarray(target, float)
    T, _ = td.move_duration(arm, d, p0, R0, target, R, speed, cfg, name)
    slerp = Slerp([0.0, 1.0], Rotation.from_matrix([R0, R]))
    timeout = cfg["timeout_factor"] * T + cfg["timeout_extra_s"]
    rec = {"name": name, "target": target.tolist(), "T_s": T, "timeout_s": timeout, "ticks": [], "model": model}
    LOG["moves"].append(rec)
    settle_t, q_prev, t = None, arm.q_cmd.copy(), 0.0
    while True:
        t += td.TICK_S
        u = min(t / T, 1.0)
        p_ref = p0 + (target - p0) * min_jerk(u)
        R_ref = slerp(min_jerk(u)).as_matrix()
        td._track(model, d, arm)
        try:
            arm.step(d, p_ref, R_ref)
        except Exception as e:                                # noqa: BLE001
            rec.update(ok=False, fail=f"no IK solution at {t:.2f} s ({type(e).__name__})", kind="divergence")
            return rec, False, rec["fail"]
        td._track(model, d, arm)
        p, Rp = arm.pad_pose(d)
        err = float(np.linalg.norm(p - target))
        ang = float(np.linalg.norm(Rotation.from_matrix(Rp.T @ R).as_rotvec()))
        speed_now = float(np.max(np.abs(arm.q_cmd - q_prev))) / td.TICK_S
        q_prev = arm.q_cmd.copy()
        rec["ticks"].append({"t": round(t, 4), "pad": p.tolist(), "ref": p_ref.tolist(), "err_target_mm": 1000 * err, "err_ref_mm": 1000 * float(np.linalg.norm(p - p_ref)),
                             "speed": speed_now, "qpos": d.qpos.tolist()})
        if not np.all(np.isfinite(arm.q_cmd)):
            rec.update(ok=False, fail=f"IK diverged at {t:.2f} s (non-finite command)", kind="divergence")
            return rec, False, rec["fail"]
        if u >= 1.0 and err < cfg["tol_m"] and ang < cfg["tol_rad"] and speed_now < cfg["settle_speed_rad_s"]:
            settle_t = t if settle_t is None else settle_t
            if t - settle_t >= cfg["settle_dwell_s"]:
                rec.update(ok=True, kind="pass")
                return rec, True, None
        else:
            settle_t = None
        if t > timeout:
            rec.update(ok=False, fail=f"not reached after {t:.1f} s ({1000 * err:.1f} mm from the waypoint)", kind="timeout")
            return rec, False, rec["fail"]


td._move = logged_move


def render(model, qpos, hand, ref, target, title, out_png):
    """Top-down frame straight down (free camera, azimuth 90, elevation -89, 2.6 m, as the earlier pictures) at the state qpos."""
    d = mujoco.MjData(model)
    d.qpos[:] = qpos
    mujoco.mj_forward(model, d)
    renderer = mujoco.Renderer(model, height=H, width=W)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [hand[0], hand[1], 1.0]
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
    f = (H / 2) / np.tan(np.radians(fovy) / 2)

    def proj(p):
        dv = np.asarray(p, float) - frame[0]
        zc = float(dv @ frame[3])
        return W / 2 + f * float(dv @ frame[1]) / zc, H / 2 - f * float(dv @ frame[2]) / zc
    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(img)
    ax.set_axis_off()
    for p, col, lab in ((hand, "#ff2020", "hand (commanded pad)"), (ref, "#39ff14", "reference at this tick"), (target, "#ffd400", "move target")):
        px, py = proj([p[0], p[1], 1.2])
        ax.plot([px], [py], "o", color=col, ms=9, mec="black")
        ax.text(px + 10, py - 8, lab, color=col, fontsize=8, bbox=dict(facecolor="black", alpha=0.5, pad=1, edgecolor="none"))
    ax.text(8, 18, title, color="white", fontsize=8, bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=100)
    plt.close(fig)


def main():
    layout, seed, record, stem = sys.argv[1], int(sys.argv[2]), sys.argv[3], sys.argv[4]
    if layout == "staging":
        demo_video.MOVED = TASK_CFG
    elif layout != "moved":
        raise SystemExit("layout is staging or moved")
    es.iter_verified_stances = functools.partial(es.iter_verified_stances, seed=seed)
    rc = demo_video.main(argparse.Namespace(instruction="put the beaker on the hotplate", hz=30, name=layout, no_bridge=False, record_only=record))
    fails = [m for m in LOG["moves"] if m.get("ok") is False]
    summary = {"seed": seed, "layout": layout, "episode_rc": rc, "dryrun_moves": len(LOG["moves"]), "failing_moves": [{k: v for k, v in m.items() if k not in ("ticks", "model")} for m in fails]}
    for i, m in enumerate(fails):
        last = m["ticks"][-1]
        out_png = DIAG / f"{stem}_{i}_{m['name'].replace(' ', '_')}.png"
        render(m["model"], np.array(last["qpos"]), last["pad"], last["ref"], m["target"],
               f"{layout} seed {seed} | dry-run fail: {m['name']} ({m.get('kind')}) at t {last['t']:.2f} s | err to target {last['err_target_mm']:.1f} mm", out_png)
        summary["failing_moves"][i]["picture"] = str(out_png)
    (DIAG / f"{stem}_summary.json").write_text(json.dumps(summary, indent=1, default=str))
    print("SUMMARY", json.dumps(summary, default=str))
    return rc


if __name__ == "__main__":
    sys.exit(main())
