"""Calibration of the camera confirmation's share and tolerance (item 3g, NAV-71 to NAV-72; PROVISIONAL values).

For a few calibration poses (drawn with their own seed, not the study's starts), the confirmation's share is measured at the TRUE pose and at
pose errors of known size (10 and 15 cm along and across the heading, 3 degrees of heading, 30 cm). The aim is the one the procedure uses
(src/depth_check.py DepthChecker.confirm, from the believed pose). The output is a table, not a decision: the threshold is chosen from it and
recorded as PROVISIONAL in src/robot_specs.py DEPTH_CHECK_SPECS. The simulator's true pose is used only to place the camera for the render;
the believed pose the check sees is the true pose plus the error.

    python experiments/camera_confirm_calibration.py --out <folder> [--poses 8] [--seed 4242]
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import lidar_test as lt  # noqa: E402
from experiments.depth_camera_standin import SimDepthCamera  # noqa: E402
from src.depth_check import DepthChecker  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

VARIANTS = (("truth", 0.0, 0.0, 0.0), ("along +10 cm", 0.10, 0.0, 0.0), ("along -10 cm", -0.10, 0.0, 0.0),
            ("across +10 cm", 0.0, 0.10, 0.0), ("across -10 cm", 0.0, -0.10, 0.0), ("along +15 cm", 0.15, 0.0, 0.0),
            ("across +15 cm", 0.0, 0.15, 0.0), ("heading +3 deg", 0.0, 0.0, math.radians(3.0)), ("across +30 cm", 0.0, 0.30, 0.0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--poses", type=int, default=12)
    ap.add_argument("--seed", type=int, default=4242)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, _, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    cam = SimDepthCamera(sim.model, sim.data, 4)
    checker = DepthChecker(sim.model, cam, base_z)
    rng = np.random.default_rng(args.seed)
    mask = maps["start_mask"]
    cells = np.flatnonzero(mask)
    meta = maps["meta"]
    rows = []
    for k in range(args.poses):
        cell = int(cells[rng.integers(cells.size)])
        iy, ix = np.unravel_index(cell, mask.shape)
        x = meta["x0"] + (ix + 0.5) * meta["cell_m"]
        y = meta["y0"] + (iy + 0.5) * meta["cell_m"]
        h = float(rng.uniform(-math.pi, math.pi))
        lt.place(sim, x, y, h, base_z, TASK_CFG["pedestal_q"])
        for name, dx, dy, dh in VARIANTS:
            # the believed pose is the true pose plus the error, in the robot's own frame (along and across the heading)
            bx = x + math.cos(h) * dx - math.sin(h) * dy
            by = y + math.sin(h) * dx + math.cos(h) * dy
            res = checker.confirm((bx, by, h + dh))
            rows.append({"pose": k, "pose_xy_h_deg": [round(x, 3), round(y, 3), round(math.degrees(h), 1)], "variant": name,
                         "share": res["share"], "comparable": res["comparable"], "expected_hits": res["expected_hits"],
                         "aim_pan_deg": res["aim_pan_deg"], "aim_jumps": res["aim_jumps"]})
            print(f"pose {k} {name:15s} share {res['share']} comparable {res['comparable']} aim {res['aim_pan_deg']}", flush=True)
    thresholds = {}
    truth = [r["share"] for r in rows if r["variant"] == "truth" and r["share"] is not None]
    for thr in (0.80, 0.85, 0.90, 0.95):
        thresholds[str(thr)] = {"truth passes": sum(v >= thr for v in truth), "of": len(truth),
                                "errors caught": {name: sum(1 for r in rows if r["variant"] == name and r["share"] is not None and r["share"] < thr)
                                                  for name, *_ in VARIANTS[1:]}}
    summary = {}
    for name, *_ in VARIANTS:
        vals = [r["share"] for r in rows if r["variant"] == name and r["share"] is not None]
        summary[name] = {"n": len(vals), "min": round(min(vals), 4) if vals else None, "median": round(float(np.median(vals)), 4) if vals else None,
                         "max": round(max(vals), 4) if vals else None}
    report = {"seed": args.seed, "poses": args.poses, "tol_m": checker.s["confirm_tol_m"], "occlusion_m": checker.s["confirm_occlusion_m"],
              "stride_px": checker.s["stride_px"], "share_used": checker.s["confirm_share"], "rows": rows, "summary": summary,
              "thresholds": thresholds, "renders": cam.renders, "time_s": round(time.time() - t0, 1)}
    target = out / "camera_confirm_calibration.json"
    tmp = target.with_name(target.stem + ".tmp.json")
    tmp.write_text(json.dumps(report, indent=1))
    tmp.replace(target)
    print(json.dumps(summary, indent=1), flush=True)
    print(f"wrote {target} ({report['time_s']} s, {cam.renders} renders)", flush=True)


if __name__ == "__main__":
    main()
