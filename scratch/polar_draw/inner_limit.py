# Read-only: the inner reach limit r_in from the filtered reach maps (left arm, all 12 bins), 2026-11-10.
import json
import sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
import numpy as np
from src.bench_stance import load_maps

maps = load_maps(ROOT / "data/reach_map_before_bench", sides=("left",))
print("maps:", len(maps), sorted(maps)[:3], "...", flush=True)
union_pts = []
per_bin_min = {}
for key in sorted(maps):
    rm = maps[key]
    idx = np.argwhere(rm.cubes)
    if idx.size == 0:
        per_bin_min[key[1]] = None
        continue
    centres = rm.origin + (idx + 0.5) * rm.cube                  # shoulder-frame centres of reachable cubes
    per_bin_min[key[1]] = float(np.linalg.norm(centres, axis=1).min())
    union_pts.append(centres)
P = np.unique(np.round(np.concatenate(union_pts), 6), axis=0)    # cells with at least one reachable bin
dist = np.linalg.norm(P, axis=1)
r_in = float(dist.min())
closest = P[dist.argmin()]
bins = np.arange(0.0, dist.max() + 0.05, 0.05)
hist, edges = np.histogram(dist, bins=bins)
out = {"cells": int(len(P)), "bins_loaded": len(maps), "r_in_m": r_in, "closest_cell_shoulder_frame_m": closest.tolist(),
       "per_bin_min_m": {int(k): v for k, v in per_bin_min.items()},
       "histogram_5cm": [{"from_m": round(float(edges[i]), 2), "to_m": round(float(edges[i + 1]), 2), "cells": int(hist[i])} for i in range(len(hist))]}
dest = ROOT / "docs/reports/home_clearance_images_20261110/r_in_histogram.json"
dest.parent.mkdir(parents=True, exist_ok=True)
dest.write_text(json.dumps(out, indent=1))
print("r_in", round(r_in, 4), "cells", len(P), "closest", np.round(closest, 4).tolist(), flush=True)
for h in out["histogram_5cm"]:
    if h["cells"]:
        print(f"  {h['from_m']:.2f}-{h['to_m']:.2f} m: {h['cells']}")
