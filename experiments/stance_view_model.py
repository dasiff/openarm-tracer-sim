"""The eagle camera's view for score v2 (2026-12-09, David's M530 answer): the analytic projection of the objects' corners must equal the pipeline's view check.

Extracts from the MuJoCo model (the grid's environment, the head at the working pose) the constants the analytic projection needs:
  - the camera's rotation at heading 0 (Rc, columns are the camera axes) and the rule R = Rz(heading) @ Rc (checked at several headings);
  - the image's field of view (fovy) and resolution, and NEAR_DEPTH (src/eagle_view.py);
  - the camera position check: camera_world(stance) (src/stance_score.py) against the model's camera position.
Then validates the analytic margins against src/eagle_view.view_margins (the pipeline's own projection, the same numbers the full check uses) on 200 random
stances, for the 8 corners of each object, and reports the largest difference.

Writes data/stance_score/view_model.json (read by src/stance_score.py). Run from the repository root with the venv python, through run_capped:
    bash experiments/run_capped.sh <log> nice -n 19 .venv/bin/python experiments/stance_view_model.py
"""

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
NECK = Path(os.path.expanduser("~/runs/camera_study/neck"))
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(NECK))
sys.path.insert(0, str(ROOT / "experiments"))
import grid_neck as G  # noqa: E402
import stance_score_study as ST  # noqa: E402
from src import stance_score as S  # noqa: E402
from src.eagle_view import NEAR_DEPTH, view_margins  # noqa: E402
from src.head import camera_state  # noqa: E402
from src.task_config import STANCE_REQUIREMENTS  # noqa: E402

OUT = ROOT / "data" / "stance_score" / "view_model.json"


def rz(h):
    c, s = math.cos(h), math.sin(h)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def corners(box):
    c = np.asarray(box.centre, float)
    h = np.asarray(box.half, float)
    return np.array([c + h * np.array([sx, sy, sz]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])


def main():
    arm = ST.load_arm()
    rng = np.random.default_rng(7)
    lj = json.loads((NECK / "grid" / "layout_000.json").read_text())
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
    env = G.make_env(G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"])))
    chk = env.fc.chk
    m, d = chk.model, chk.d
    cam = m.camera("eagle_cam").id
    W, H = [float(v) for v in m.cam_resolution[cam]]
    fovy = float(m.cam_fovy[cam])
    # the camera's rotation in the torso frame: R_world = Rz(heading) @ Rc, from several stances
    Rcs, pos_err, n = [], [], 0
    stances = []
    for _ in range(12):
        x, y = rng.uniform(-0.5, 0.5), rng.uniform(0.2, 0.9)
        h, q = rng.uniform(-math.pi, math.pi), rng.uniform(0.0, 0.25)
        stances.append((x, y, h, q))
    for x, y, h, q in stances:
        chk.place((x, y, h, q))
        pos, R = camera_state(m, d, None)
        Rcs.append(rz(-h) @ R)
        pos_err.append(float(np.linalg.norm(pos - S.camera_world(S.Stance(x, y, h, q), arm))))
        n += 1
    Rc = np.mean(np.stack(Rcs), axis=0)
    rc_spread = float(np.max([np.abs(Rc_i - Rc).max() for Rc_i in Rcs]))
    # validation: the analytic margins against the pipeline's projection, the 8 corners of each object, 200 random stances
    vm = {"fovy_deg": fovy, "resolution": [W, H], "near_depth_m": float(NEAR_DEPTH), "R_zero_heading": Rc.tolist()}
    diffs, ok_sign = [], []
    for _ in range(200):
        x, y = rng.uniform(-0.6, 0.6), rng.uniform(0.3, 1.2)
        h, q = rng.uniform(-math.pi, math.pi), rng.uniform(0.0, 0.25)
        st = S.Stance(x, y, h, q)
        pts = np.vstack([corners(scene.beaker), corners(scene.hotplate)])
        chk.place((x, y, h, q))
        mg_model = view_margins(m, d, {f"p{i}": pts[i] for i in range(len(pts))})
        mg_model = np.array([mg_model[f"p{i}"] for i in range(len(pts))])
        mg_an = S.view_margins_analytic(st, arm, pts, vm)
        diffs.append(float(np.abs(mg_model - mg_an).max()))
        ok_sign.append(bool(np.all((mg_model >= STANCE_REQUIREMENTS["view_min_margin"]) == (mg_an >= STANCE_REQUIREMENTS["view_min_margin"]))))
    out = {"camera": "eagle_cam", **vm, "validation": {
        "stances": 200, "corners_per_stance": 16, "max_abs_margin_diff": max(diffs), "median_abs_margin_diff": float(np.median(diffs)),
        "pass_fail_agree_share": float(np.mean(ok_sign)), "heading_rule_max_spread": rc_spread,
        "camera_pos_max_err_m": max(pos_err), "stances_for_camera_pos": n},
        "note": "R_world = Rz(heading) @ R_zero_heading; camera position from camera_world (src/stance_score.py). Head at the working pose (src/head.py home_readings)."}
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(out, indent=1))
    tmp.replace(OUT)
    print(json.dumps(out["validation"], indent=1))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
