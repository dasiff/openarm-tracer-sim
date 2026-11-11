"""Scratch (2026-11-10, M300): top-down picture of the selected stance with the usable edges, the overlap region and the chosen base marked.

    python scratch/edge_stance/picture.py staging|moved <sampler record json> <out png>

The objects, the pieces and the overlap are rebuilt exactly as the run built them: apply_stance_selection runs up to the sampler and the sampler is replaced by a function that keeps its
arguments and stops (no draw, no full check). The chosen stance comes from the record. Same camera and size as the earlier pictures (640 x 480, free top camera at azimuth 90, elevation -89,
distance 2.6 m, looking at the stance 0.25 m along its heading; docs/reports/home_clearance_images_20261110 via scratch/home_clearance_images/show_home_clearance.py).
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

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
from src.full_check import FullCheck  # noqa: E402
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import apply_stance_selection  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, TASK_CFG  # noqa: E402
import src.edge_sampling as es  # noqa: E402

W, H = 640, 480


def project(p, cam, fovy_deg, w, h):
    pos, right, up, fwd = cam
    d = np.asarray(p, float) - pos
    f = (h / 2) / math.tan(math.radians(fovy_deg) / 2)
    zc = float(d @ fwd)
    return w / 2 + f * float(d @ right) / zc, h / 2 - f * float(d @ up) / zc


def layout_cfg(layout):
    if layout == "staging":
        return TASK_CFG
    if layout == "moved":
        s = TASK_CFG["moved_shift_x_m"]
        return {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + s, TASK_CFG["beaker_xy"][1]), "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + s, TASK_CFG["hotplate_xy"][1])}
    raise SystemExit("layout is staging or moved")


def main():
    layout, record_path, out_png = sys.argv[1], sys.argv[2], Path(sys.argv[3])
    task_cfg = layout_cfg(layout)
    rec = json.loads(Path(record_path).read_text())
    if not rec.get("ok"):
        raise SystemExit(f"the record has no chosen stance: {rec.get('stop')}")
    ch = rec["chosen"]
    x, y, q, h = ch["x"], ch["y"], ch["pedestal"], ch["heading"]

    captured = {}

    def capture(objects, pieces, geom, arm, cfg, check, **kw):
        captured.update(objects=objects, pieces=pieces, geom=geom, arm=arm, cfg=cfg)
        return {"ok": False, "stop": "capture", "draws": []}
    es.select_edge_stance = capture
    tagged = postprocess(BEAKER_ON_HOTPLATE_PLAN, False, say=lambda *a, **k: None)
    apply_stance_selection(tagged, task_cfg, say=lambda *a, **k: None)
    objects, pieces, geom, arm, cfg = captured["objects"], captured["pieces"], captured["geom"], captured["arm"], captured["cfg"]

    # the overlap: the base centres in the overlap at any pedestal height in the range, on a 1 cm grid over the feasible pieces' boxes
    feas = [p for p in pieces if p["feasible"] and p["rect"] is not None]
    x0 = min(p["rect"][0] for p in feas) - 0.02
    x1 = max(p["rect"][1] for p in feas) + 0.02
    y0 = min(p["rect"][2] for p in feas) - 0.02
    y1 = max(p["rect"][3] for p in feas) + 0.02
    GX, GY = np.meshgrid(np.arange(x0, x1, 0.01), np.arange(y0, y1, 0.01))
    GX, GY = GX.ravel(), GY.ravel()
    inside = np.zeros(len(GX), bool)
    for qq in np.linspace(cfg["pedestal_range"][0], cfg["pedestal_range"][1], es.PEDESTAL_STEPS):
        inside |= es.region(GX, GY, np.full(len(GX), qq), objects, geom, arm, cfg)[0]
    overlap_xy = np.column_stack([GX[inside], GY[inside]])

    fc = FullCheck(task_cfg=task_cfg, say=lambda *a, **k: None)
    chk = fc.chk
    chk.place((x, y, h, q))                                   # the check's own data holds the robot at the stance (the renders use it)
    data = chk.d
    mujoco.mj_forward(fc.model, data)
    renderer = mujoco.Renderer(fc.model, height=H, width=W)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [x + 0.25 * math.cos(h), y + 0.25 * math.sin(h), 1.0]
        cam.distance, cam.azimuth, cam.elevation = 2.6, 90.0, -89.0
        renderer.update_scene(data, camera=cam)
        fovy = float(fc.model.vis.global_.fovy)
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
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    # the overlap region: base centres in it (green), at the base's own height
    if len(overlap_xy):
        px = np.array([project((gx, gy, 0.1), frame, fovy, W, H) for gx, gy in overlap_xy[:: max(1, len(overlap_xy) // 4000)]])
        ax.scatter(px[:, 0], px[:, 1], s=2, c="#39ff14", alpha=0.35, linewidths=0)
    # the feasible pieces' boxes (yellow, dashed)
    for p in feas:
        xa, xb, ya, yb = p["rect"]
        corners = [project((cx_, cy_, 0.1), frame, fovy, W, H) for cx_, cy_ in ((xa, ya), (xb, ya), (xb, yb), (xa, yb), (xa, ya))]
        ax.plot([c[0] for c in corners], [c[1] for c in corners], "--", color="#ffd400", lw=1.2)
    # the usable edges (cyan), with the outward normal (a short arrow)
    seen = set()
    for o in objects:
        for seg in o["edges"]:
            key = (tuple(seg["p0"]), tuple(seg["p1"]))
            if key in seen:
                continue
            seen.add(key)
            a = project((*seg["p0"], 0.1), frame, fovy, W, H)
            b = project((*seg["p1"], 0.1), frame, fovy, W, H)
            ax.plot([a[0], b[0]], [a[1], b[1]], "-", color="#00e5ff", lw=3)
            mid = np.asarray(seg["p0"], float) * 0.5 + np.asarray(seg["p1"], float) * 0.5
            tip = mid + 0.25 * np.asarray(seg["n"], float)
            m0, m1 = project((*mid, 0.1), frame, fovy, W, H), project((*tip, 0.1), frame, fovy, W, H)
            ax.annotate("", xy=m1, xytext=m0, arrowprops=dict(arrowstyle="->", color="#00e5ff", lw=1.5))
            ax.text(m0[0] + 4, m0[1] - 4, f"{seg['furniture']} {seg['side']}", color="#00e5ff", fontsize=8,
                    bbox=dict(facecolor="black", alpha=0.5, pad=1, edgecolor="none"))
    # the task points: the pick and place midpoints (magenta)
    for o in objects:
        for key in ("pick", "place"):
            if o[key] is not None:
                px_, py_ = project(o[key], frame, fovy, W, H)
                ax.plot([px_], [py_], "x", color="#ff3db4", ms=9, mew=2)
    # the chosen base (red): its centre, the heading (a 0.25 m arrow), the shoulder (white)
    bx, by = project((x, y, 0.1), frame, fovy, W, H)
    tx, ty = project((x + 0.25 * math.cos(h), y + 0.25 * math.sin(h), 0.1), frame, fovy, W, H)
    ax.plot([bx], [by], "o", color="#ff2020", ms=8, mec="white")
    ax.annotate("", xy=(tx, ty), xytext=(bx, by), arrowprops=dict(arrowstyle="->", color="#ff2020", lw=2.5))
    ax.text(bx + 8, by + 14, f"chosen base x {x:.3f} y {y:.3f} heading {math.degrees(h):.1f} deg pedestal {q:.3f} m", color="white", fontsize=7,
            bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
    ax.text(8, 18, f"{layout} | edge sampler (M300) | seed {rec['seed']} | cyan: usable edges, green: overlap, yellow: piece boxes, magenta: pick and place, red: chosen base",
            color="white", fontsize=7, bbox=dict(facecolor="black", alpha=0.6, pad=2, edgecolor="none"))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=100)
    plt.close(fig)
    print(f"wrote {out_png}; overlap points {len(overlap_xy)}; pieces {len(feas)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
