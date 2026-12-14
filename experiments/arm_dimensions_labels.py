"""Farthest labelled grasp from the left shoulder, from the set C labels: numpy only (no MuJoCo model, no sim).

Each label record (data/stance_score/setc_labels/layout_NNN.jsonl) holds the stance base (x, y), heading (deg), the pedestal command q and the
grasp point (world, metres, geometry.grasp.p). The left shoulder is the link0 origin: torso-frame offset (0, 0.031) from the base centre, rotated
by the heading (the same formula as src/edge_sampling.shoulder), at height 1.1555 m + q (lift_factor 1.0, data/stance_score/arm_model.json).
Checks the shoulder height against the record's own "height" field (grasp z minus shoulder z).
Reports the largest shoulder-to-grasp distance over the good records and over all records, and how many lie beyond the sampler's reach limit.
Writes data/arm_dimensions/labels_reach.json (temporary file, then renamed).
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LABELS = ROOT / "data" / "stance_score" / "setc_labels"
ARM = ROOT / "data" / "stance_score" / "arm_model.json"
OUT = ROOT / "data" / "arm_dimensions" / "labels_reach.json"
SAMPLER_R_MAX = 0.6654        # task_config BENCH_STANCE_CFG sampler_r_max_m (M300)


def main():
    arm = json.loads(ARM.read_text())
    sx, sy, sz0 = arm["shoulder_base"]            # torso-frame offset of the left mount at pedestal 0 (z includes base_z)
    lift = float(arm["lift_factor"])
    recs = []
    for f in sorted(LABELS.glob("layout_*.jsonl")):
        for line in f.read_text().splitlines():
            if line.strip():
                recs.append(json.loads(line))
    dist_all, dist_good, height_err = [], [], []
    for r in recs:
        g = r.get("geometry", {}).get("grasp", {}).get("p")
        if g is None:
            continue
        x, y = float(r["x"]), float(r["y"])
        h = np.deg2rad(float(r["heading_deg"]))
        c, s = np.cos(h), np.sin(h)
        shx = x + c * sx - s * sy
        shy = y + s * sx + c * sy
        shz = sz0 + lift * float(r["q"])
        g = np.asarray(g, float)
        d = float(np.linalg.norm(g - np.array([shx, shy, shz])))
        dist_all.append(d)
        if r.get("good"):
            dist_good.append(d)
        if "height" in r.get("geometry", {}).get("grasp", {}):
            height_err.append(abs(float(r["geometry"]["grasp"]["height"]) - (g[2] - shz)))
    dist_all = np.asarray(dist_all)
    dist_good = np.asarray(dist_good)
    out = {
        "records_with_grasp": int(len(dist_all)),
        "good_records": int(len(dist_good)),
        "max_good_grasp_m": float(dist_good.max()) if len(dist_good) else None,
        "max_all_grasp_m": float(dist_all.max()),
        "good_beyond_sampler_r_max": int((dist_good > SAMPLER_R_MAX).sum()) if len(dist_good) else None,
        "all_beyond_sampler_r_max": int((dist_all > SAMPLER_R_MAX).sum()),
        "shoulder_height_check_max_abs_err_m": float(max(height_err)) if height_err else None,
        "shoulder_height_check_records": len(height_err),
        "sampler_r_max_m": SAMPLER_R_MAX,
    }
    print(json.dumps(out, indent=2), flush=True)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    tmp.replace(OUT)


if __name__ == "__main__":
    main()
