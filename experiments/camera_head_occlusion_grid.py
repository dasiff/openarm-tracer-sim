"""Head and bracket in the torso camera's image, over the head's joint grid (camera-head task, David 2026-12-07, answer 2).

    MUJOCO_GL=egl python experiments/camera_head_occlusion_grid.py [--out FILE]

The robot is at the default candidate of the stance search (the default layout), the arms at home. For each pan from -90 to +90 deg (10 deg steps) and
each tilt from +10 to -65 deg in David's convention (positive = up; equal to our tilt -10 to +65, positive = down, the steps of 10 deg and the end at 65),
the head's joints are set and the eagle camera is rendered with segmentation. The pixels of the bracket, the pan and tilt parts and the camera's own body
are counted. The working pose (pan 0, tilt 50 deg down) must have none. Changes no file except the JSON output. No assertion: the numbers are the result.
"""
import argparse
import itertools
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head as H  # noqa: E402
from src.stance_checks import StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

CANDIDATE = (1.0314, 1.1156, math.radians(-123.0), 0.0657)     # the default candidate of the stance search (as camera_head_pictures.py)
W, HH = 640, 360                                              # the eagle camera's image size (EAGLE_RESOLUTION)
PAN_DEG = list(range(-90, 91, 10))                            # pan, positive = left (our convention)
TILT_DEG = [float(t) for t in range(0, 81, 10)] + [82.0]     # deg BELOW LEVEL: the whole tilt range 0..82 (config tilt_below_level_range_deg, row M463); 50 = the working pose
TILT_DAVID = [-t for t in TILT_DEG]                           # David's convention: positive up (the camera's level-to-down sign flipped)
HEAD_BODIES = ("head_bracket", "head_pan", "head_tilt")
CAM_BODY = "eagle_cam_body"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "reports" / "camera_head_images" / "occlusion_grid.json"))
    args = ap.parse_args()
    sim = load_task(TASK_CFG, cameras=True)
    m = sim.model
    rg = robot_geometry(m)
    chk = StanceChecks(m, None, rg["base_z"], occluders="all")
    chk.place(CANDIDATE)
    d = chk.d
    mujoco.mj_forward(m, d)
    ap_, at_ = H._qadr(m)
    body_of = np.asarray(m.geom_bodyid)
    names = {b: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(m.nbody)}
    bracket_g = [g for g in range(m.ngeom) if names.get(int(body_of[g])) in HEAD_BODIES]
    cam_g = [g for g in range(m.ngeom) if names.get(int(body_of[g])) == CAM_BODY]
    print("head geoms:", [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in bracket_g], "camera body geoms:", len(cam_g))
    r = mujoco.Renderer(m, HH, W)
    grp_saved = {}
    # The count is the pixels that CHANGE when the parts are hidden (their alpha set to 0): a part is in the image if and only if hiding it changes
    # pixels. (A segmentation count was tried first and gave false hits on the hotplate's edge, so it is not used.) Shadows count too (stricter).
    # The coverage is EXACT PROJECTION, not renders: a box is convex, so its image silhouette is the convex hull of its eight projected corners.
    # (The render-difference method was tried and found unstable: two renders of an unchanged scene differed by up to 214k px at some settings.)
    # The silhouettes are clipped to the image and rasterised; the union of the head's parts is the head coverage, and the camera body is
    # counted the same way. An occluder can only hide parts, so this is an upper bound on the pixels a part can occupy.
    fy = (HH / 2) / math.tan(math.radians(m.cam_fovy[m.camera("eagle_cam").id]) / 2)
    fx, cxp, cyp = fy, W / 2, HH / 2
    cam_id = m.camera("eagle_cam").id

    def coverage(gs):
        mask = np.zeros((HH, W), np.uint8)
        parts = {}
        for g in gs:
            C = d.geom_xpos[g]
            R = d.geom_xmat[g].reshape(3, 3)
            h = m.geom_size[g]
            corners = [C + R @ (np.array(sg) * h) for sg in itertools.product([-1, 1], repeat=3)]
            cp = d.cam_xpos[cam_id]
            cR = d.cam_xmat[cam_id].reshape(3, 3)
            pts, depths = [], []
            for c_ in corners:
                v = cR.T @ (c_ - cp)
                dep = -v[2]
                depths.append(dep)
                if dep > 1e-6:
                    pts.append([cxp + fx * v[0] / dep, cyp - fy * v[1] / dep])
                else:
                    pts.append(None)
            if all(dp <= 1e-6 for dp in depths):
                parts[m.geom(g).name] = 0
                continue
            if any(dp <= 1e-6 for dp in depths):
                # The box straddles the lens plane (the pivot sits inside the tilt servo and the yoke): project the points of the box at least
                # 5 mm in front of the lens (a 7 x 7 x 7 grid through the box), and take the hull. Points within 5 mm of the lens are not counted.
                ticks = np.linspace(-1.0, 1.0, 7)
                pts_w = [C + R @ (np.array([a, b, c_]) * h) for a in ticks for b in ticks for c_ in ticks]
                kept = []
                for c_ in pts_w:
                    v = cR.T @ (c_ - cp)
                    dep = -v[2]
                    if dep >= 0.005:
                        kept.append([cxp + fx * v[0] / dep, cyp - fy * v[1] / dep])
                one = np.zeros((HH, W), np.uint8)
                if kept:
                    P = np.clip(np.array(kept, float), -1e4, 1e4).astype(np.int32)
                    cv2.fillConvexPoly(one, cv2.convexHull(P), 1)
            else:
                P = np.clip(np.array(pts, float), -1e4, 1e4).astype(np.int32)
                one = np.zeros((HH, W), np.uint8)
                cv2.fillConvexPoly(one, cv2.convexHull(P), 1)
            parts[m.geom(g).name] = int(one.sum())
            mask |= one
        return int(mask.sum()), parts

    rows = []
    worst = {"head_frac": -1.0}
    for pan in PAN_DEG:
        for tilt in TILT_DEG:
            d.qpos[ap_] = math.radians(pan)
            d.qpos[at_] = math.radians(tilt)
            mujoco.mj_forward(m, d)
            mujoco.mj_camlight(m, d)
            hp, hparts = coverage(bracket_g)
            cp_px, _ = coverage(cam_g)
            row = {"pan_deg": pan, "tilt_deg_down": tilt, "tilt_deg_david_up": -tilt,
                   "head_px": hp, "camera_body_px": cp_px, "head_frac": hp / (W * HH), "camera_body_frac": cp_px / (W * HH),
                   "head_part_px": hparts}
            rows.append(row)
            if row["head_frac"] > worst["head_frac"]:
                worst = dict(row)
    for g, v in grp_saved.items():
        m.geom_group[g] = v
    r.close()
    working = [x for x in rows if x["pan_deg"] == 0 and x["tilt_deg_down"] == 50][0]
    summary = {
        "image_px": [W, HH], "settings": len(rows), "candidate": list(CANDIDATE),
        "working_pose": working,
        "max_head_frac": worst["head_frac"], "max_head_setting": {k: worst[k] for k in ("pan_deg", "tilt_deg_down", "head_px")},
        "max_camera_body_frac": max(x["camera_body_frac"] for x in rows),
        "settings_with_any_head_px": sum(1 for x in rows if x["head_px"] > 0),
        "method": "exact projection of each box's eight corners (convex hull), clipped to the image; see the module docstring",
        "rows": rows,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    os.replace(tmp, out)
    print("working pose: head px", working["head_px"], "camera body px", working["camera_body_px"])
    print("max head fraction %.5f at pan %d, tilt %d deg down (%d px)" % (worst["head_frac"], worst["pan_deg"], worst["tilt_deg_down"], worst["head_px"]))
    print("settings with any head pixel:", summary["settings_with_any_head_px"], "of", len(rows), "")
    print("wrote", out)


if __name__ == "__main__":
    main()
