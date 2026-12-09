"""Item 6 (2026-12-09): is the optimizer's answer the same relative to the objects? For each scene with an optimizer stance (data/stance_optimizer/search.json),
four measures, each from the object positions (world frame, metres and degrees):
  reach      the 3D distance from the left shoulder to the beaker's grasp point
  angle      the base's angle around the beaker, measured from the beaker-to-hotplate line (signed, degrees; wraps to [-180, 180))
  heading    the stance heading minus the direction from the base to the pick-place midpoint (the midpoint of the beaker and hotplate centres), degrees
  pedestal   the pedestal height command (metres)
Prints min, median and max over the scenes, and the per-scene table to data/stance_optimizer/relpos.json.

Usage: .venv/bin/python experiments/stance_optimizer_relpos.py   (repository root; light, no MuJoCo)
"""

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402
from src import stance_score as S  # noqa: E402

SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"
OUT = ROOT / "data" / "stance_optimizer" / "relpos.json"


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def measures(arm, lj, best):
    bxy = np.asarray(lj["beaker_xy"], float)
    hxy = np.asarray(lj["hotplate_xy"], float)
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
    grasp = np.asarray(S.move_targets(scene, np.array([0.0, -1.0]))["pick"][1][1], float)
    st = S.Stance(best["x"], best["y"], math.radians(best["heading_deg"]), best["pedestal"])
    sh = S.shoulder_world(st, arm)
    base = np.array([best["x"], best["y"]])
    reach = float(np.linalg.norm(sh - grasp))
    vb = base - bxy
    vh = hxy - bxy
    ang = math.degrees(math.atan2(vh[0] * vb[1] - vh[1] * vb[0], vh @ vb))
    mid = (bxy + hxy) / 2.0
    to_mid = math.degrees(math.atan2(mid[1] - base[1], mid[0] - base[0]))
    head = wrap_deg(best["heading_deg"] - to_mid)
    return {"reach_m": reach, "angle_deg": ang, "heading_minus_mid_deg": head, "pedestal_m": best["pedestal"]}


def main():
    arm = ST.load_arm()
    S_ = json.loads(SEARCH.read_text())
    rows = []
    for sc in S_["scenes"]:
        if sc["best"] is None:
            continue
        lj = {"layout": sc["layout"], "beaker_xy": sc["beaker_xy"], "hotplate_xy": sc["hotplate_xy"]}
        m = measures(arm, lj, sc["best"])
        rows.append({"layout": sc["layout"], **m})
    keys = ["reach_m", "angle_deg", "heading_minus_mid_deg", "pedestal_m"]
    summ = {}
    for k in keys:
        v = np.array([r[k] for r in rows])
        summ[k] = {"min": float(v.min()), "median": float(np.median(v)), "max": float(v.max()), "sd": float(v.std())}
    out = {"scenes_with_stance": len(rows), "summary": summ, "rows": rows}
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(out, indent=1))
    tmp.replace(OUT)
    print(f"scenes with an optimizer stance: {len(rows)}")
    for k in keys:
        s = summ[k]
        print(f"{k:24s} min {s['min']:9.4f}  median {s['median']:9.4f}  max {s['max']:9.4f}  sd {s['sd']:.4f}")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
