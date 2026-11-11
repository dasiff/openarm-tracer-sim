# Read-only: what fails home_clearance. Numbers and pictures for chosen stances (2026-11-10).
# Stances: the two highest-scoring draws of the Revision 2 run that failed home_clearance (rebuilt exactly from its seed, no check is run for the draws),
# and the overlay stance that passed at the staging layout (x 0.775, y 1.105, heading -90 deg, pedestal 0.12 m).
# Nothing in src/ or experiments/ is changed. Memory is checked before each render; the renderer is closed between stances.
import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import demo_video as dv  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import step_target  # noqa: E402
from src.stance_sampling import draw_batch, select_stance, task_points  # noqa: E402
from src.stance_checks import StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, LLM_CFG, STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402
from types import SimpleNamespace  # noqa: E402

OUT = ROOT / "docs/reports/home_clearance_images_20261110"
SEED = 3623316766                       # the Revision 2 run's sampling seed (data/logs/e2e_gauss3_20261110_025000.log)
W, H = 640, 480                        # the same size for every picture
LOOK = 0.30                            # distances looked up to this (as home_clearance does), metres
MIN_FREE_MB = 2048
# the Revision 2 run's logged draws (x, y, pedestal, score, failing check) for the replay check
LOGGED = {3: (0.7337, 0.2486, 0.1315, 3.090, "home_clearance"), 9: (0.7049, 0.3217, 0.1999, 3.071, "home_clearance")}
LOGGED_ALL = [("home_clearance",), ("placed_beaker",), ("home_clearance",), ("home_clearance",), ("ik",), ("occlusion",), ("home_clearance",), ("home_clearance",), ("home_clearance",), ("body",)]


def free_mb():
    """MemAvailable of the machine, MB."""
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) // 1024
    return -1


def stance_points():
    """The task points of the plan (the same preamble as apply_stance_selection; no checks)."""
    caller = dv.GeminiCaller(mode="cache_only")
    plan = dv.make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))("put the beaker on the hotplate")
    tagged = postprocess(plan, True)
    sim = load_task(TASK_CFG, cameras=True)
    model, data = sim.model, sim.data
    mujoco.mj_forward(model, data)
    world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG)])
    world.refresh(data.time)
    g = model.geom("bench_top")
    c, hs = data.geom_xpos[g.id], model.geom_size[g.id]
    from src import bench_stance as bs
    n_face, _ = bs.bench_frame(float(TASK_CFG["staging_yaw"]))
    corners = np.array([[c[0] + sx * hs[0], c[1] + sy * hs[1]] for sx in (-1, 1) for sy in (-1, 1)])
    ctx = SimpleNamespace(model=model, data=data, cfg=BENCH_STANCE_CFG, yaw=float(TASK_CFG["staging_yaw"]), near=float((corners @ n_face).min()))
    steps = [i for i, s in enumerate(tagged["segments"]) if s["type"] == "manipulation"]
    targets = {i: step_target(ctx, world, tagged["segments"][i], i, lambda *_: None) for i in steps}
    return model, data, task_points([targets[i] for i in steps]), c, hs


def replay_draws(points, geom):
    """The Revision 2 draws, rebuilt from the seed: the check's answers are the logged ones (every draw failed), so the order is the same."""
    draws = []
    logged = iter(LOGGED_ALL)

    def fake(stance):
        f = next(logged)
        draws.append(stance)
        return {"ok": False, "failed": list(f), "reason": "", "seconds": 0.0, "seed": None}

    cfg = {**BENCH_STANCE_CFG, "sampler_heading_held": True}
    held = float(TASK_CFG["staging_yaw"])
    rec = select_stance(points, geom, "left", held, cfg, fake, seed=SEED, say=lambda s: None)
    return rec, draws


def project(p, cam, fovy_deg, w, h):
    """Pixel of a world point for a camera given as (pos, right, up, forward) from the renderer's scene (MuJoCo's own camera frame)."""
    pos, right, up, fwd = cam
    d = np.asarray(p, float) - pos
    f = (h / 2) / math.tan(math.radians(fovy_deg) / 2)
    zc = float(d @ fwd)
    return w / 2 + f * float(d @ right) / zc, h / 2 - f * float(d @ up) / zc


def pairs_at(chk, model, data, stance, k=3):
    """The k closest (arm geom, scene geom) pairs at a stance, with their gap (m) and the closest points (world, m) on each geom."""
    m, d = model, chk.d
    chk.place(stance)
    res = []
    ft = np.zeros(6)
    for a in chk.arm_geoms:
        for b in chk.world_geoms:
            if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > LOOK:
                continue
            v = mujoco.mj_geomDistance(m, d, a, b, LOOK, ft)
            if v < LOOK:
                res.append((float(v), m.geom(a).name, m.geom(b).name, ft[:3].copy(), ft[3:].copy()))
    res.sort(key=lambda r: r[0])
    seen, out = set(), []
    for r in res:
        if (r[1], r[2]) in seen:
            continue
        seen.add((r[1], r[2]))
        out.append({"gap_mm": 1000 * r[0], "arm_part": r[1], "object": r[2], "p_arm": r[3].tolist(), "p_obj": r[4].tolist()})
        if len(out) == k:
            break
    return out


def bench_distance(xy, c, hs):
    """Signed distance (m) from the base origin to the bench top's footprint: positive outside, negative over it (box distance in the floor plane)."""
    dx, dy = abs(xy[0] - c[0]) - hs[0], abs(xy[1] - c[1]) - hs[1]
    outside = math.hypot(max(dx, 0.0), max(dy, 0.0))
    return outside if outside > 0 else max(dx, dy)


def render_stance(model, data, chk, stance, tag, label, pairs_draw, views):
    """Three pictures for one stance (side, top, eagle), one renderer, closed after. Returns the file names."""
    if free_mb() < MIN_FREE_MB:
        raise MemoryError(f"free memory {free_mb()} MB below {MIN_FREE_MB} MB")
    import matplotlib.image as mpimg
    chk.place(stance)                                   # the check's own data (chk.d) holds the robot at the stance; the renders must use it
    data = chk.d
    mujoco.mj_forward(model, data)
    files = {}
    renderer = mujoco.Renderer(model, height=H, width=W)
    try:
        for view, spec in views.items():
            cam = mujoco.MjvCamera()
            if spec["camera"] is None:
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = spec["lookat"]
                cam.distance, cam.azimuth, cam.elevation = spec["distance"], spec["azimuth"], spec["elevation"]
                renderer.update_scene(data, camera=cam)
                fovy = float(model.vis.global_.fovy)
            else:
                renderer.update_scene(data, camera=spec["camera"])
                fovy = float(model.cam_fovy[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, spec["camera"])])
            sc = renderer._scene.camera[0]
            fwd_v, up_v = np.array(sc.forward, float), np.array(sc.up, float)
            right_v = np.cross(fwd_v, up_v)                      # right = forward x up (looking along +x with z up gives -y, as it should)
            right_v = right_v / np.linalg.norm(right_v)
            up_v = np.cross(right_v, fwd_v)
            frame = (np.array(sc.pos, float), right_v, up_v, fwd_v)
            if spec['camera'] is None:                            # the renderer's own camera pose is used (MuJoCo's free camera is not centred on the look-at point exactly; the projection follows the pose)
                cx, cy = project(cam.lookat, frame, fovy, W, H)
                print(f'  {tag} {view}: look-at point projects to ({cx:.1f}, {cy:.1f}) px in the {W}x{H} image', flush=True)
            img = renderer.render()
            fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
            ax = fig.add_axes([0, 0, 1, 1])
            ax.imshow(img)
            ax.set_axis_off()
            if pairs_draw and spec.get("mark", True):
                p = pairs_draw[0]
                a = project(p["p_arm"], frame, fovy, W, H)
                b = project(p["p_obj"], frame, fovy, W, H)
                ax.plot([a[0], b[0]], [a[1], b[1]], color="#00e5ff", lw=2.5)
                ax.plot([a[0], b[0]], [a[1], b[1]], "o", color="#00e5ff", ms=5)
                ax.text(0.5 * (a[0] + b[0]) + 8, 0.5 * (a[1] + b[1]) - 8, f"{p['gap_mm']:.1f} mm", color="#00e5ff", fontsize=10, weight="bold",
                        bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
            ax.text(8, 18, f"{label} | {view} | {p['arm_part'] if pairs_draw and spec.get('mark', True) else ''}", color="white", fontsize=9,
                    bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
            name = f"{tag}_{view}.png"
            fig.savefig(OUT / name, dpi=100)
            plt.close(fig)
            files[view] = name
            frames = frame
    finally:
        renderer.close()
    return files


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    model, data, points, c, hs = stance_points()
    geom = robot_geometry(model)
    rec, draws = replay_draws(points, geom)
    print("replayed draws:", [(round(s[0], 4), round(s[1], 4), round(s[3], 4)) for s in draws], flush=True)
    chk = StanceChecks(model, data, geom["base_z"])
    chosen = {}
    for k in (3, 9):
        s = draws[k - 1]
        lg = LOGGED[k]
        ok = abs(s[0] - lg[0]) < 6e-5 and abs(s[1] - lg[1]) < 6e-5 and abs(s[3] - lg[2]) < 6e-5
        print(f"draw {k} replay matches logged x {lg[0]} y {lg[1]} ped {lg[2]}: {ok}", flush=True)
        chosen[f"draw{k}"] = s
    chosen["overlay_pass"] = (0.775, 1.105, math.radians(-90.0), 0.12)
    records = {}
    views = {
        "side": {"camera": None, "lookat": [0.0, 0.0, 0.0], "distance": 2.2, "azimuth": 90.0, "elevation": 0.0},
        "top": {"camera": None, "lookat": [0.0, 0.0, 0.0], "distance": 2.6, "azimuth": 90.0, "elevation": -89.0},
        "eagle": {"camera": "eagle_cam", "mark": False},
    }
    for name, stance in chosen.items():
        x, y, th, q = stance
        base_pt = [x, y, 0.0]
        for v in views.values():
            if v["camera"] is None:
                v["lookat"] = [x + 0.25 * math.cos(th), y + 0.25 * math.sin(th), 1.0]
        hs_pairs = {round(h, 4): pairs_at(chk, model, data, (x, y, th, h)) for h in (q, q + 0.02, q - 0.02)}
        chk.place((x, y, th, q))
        pb = pairs_draw = hs_pairs[round(q, 4)]
        dist = bench_distance((x, y), c, hs)
        files = render_stance(model, data, chk, (x, y, th, q), name, f"{name} x {x:.4f} y {y:.4f} heading {math.degrees(th):.0f} deg pedestal {q:.4f}", pairs_draw, views)
        records[name] = {"x": x, "y": y, "heading_deg": math.degrees(th), "pedestal": q, "bench_distance_m": dist,
                         "pairs_at_pedestal": pairs_draw, "pairs_at_check_heights": {str(k): v for k, v in hs_pairs.items()}, "files": files}
        print(name, "done", round(dist, 4), pairs_draw[0]["gap_mm"] if pairs_draw else None, flush=True)
        (OUT / "numbers.json").write_text(json.dumps({"bench_top_centre": [float(c[0]), float(c[1]), float(c[2])], "bench_top_half": [float(hs[0]), float(hs[1])], "records": records, "seed": SEED, "logged": LOGGED}, indent=1, default=float))
    print("done", flush=True)


if __name__ == "__main__":
    sys.exit(main())
