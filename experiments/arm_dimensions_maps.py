"""Farthest reached voxel of the left-arm grasp reach maps, from the shoulder: numpy only (no MuJoCo model, no sim).

Reads data/reach_map_ext/left_bin*.npz (the maps the stance score uses) through src/reach_map.load_map and reports, per approach bin and over
all bins, the largest distance from the shoulder (the map's frame origin) to a reached voxel centre. A voxel centre is an IK solution within
ik_pos_tol of its centre; the cell itself reaches at most half a voxel diagonal further (reported as a bound).
Writes data/arm_dimensions/maps_reach.json (temporary file, then renamed).
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.reach_map import load_map  # noqa: E402

MAPS = ROOT / "data" / "reach_map_ext"
OUT = ROOT / "data" / "arm_dimensions" / "maps_reach.json"


def main():
    per_bin = {}
    best = (-1.0, None, None)
    for f in sorted(MAPS.glob("left_bin*.npz"), key=lambda p: int(p.stem.split("bin")[1])):
        _rm, reached, grid, _info = load_map(f, voxels=True)
        idx = np.argwhere(reached)
        if len(idx) == 0:
            continue
        cen = grid["origin"] + (idx + 0.5) * grid["voxel"]
        d = np.linalg.norm(cen, axis=1)
        k = int(np.argmax(d))
        half_diag = 0.5 * grid["voxel"] * np.sqrt(3.0)
        per_bin[f.stem] = {"voxels": int(len(idx)), "max_centre_m": float(d[k]), "max_cell_bound_m": float(d[k] + half_diag),
                           "centre_at_max_shoulder_frame_m": cen[k].round(5).tolist(), "voxel_m": grid["voxel"]}
        if d[k] > best[0]:
            best = (float(d[k]), f.stem, cen[k].round(5).tolist())
        print(f"{f.stem}: {len(idx):,} voxels, farthest centre {1000 * d[k]:.2f} mm at {cen[k].round(4).tolist()} (voxel {1000 * grid['voxel']:.1f} mm)", flush=True)
    out = {"maps": str(MAPS.relative_to(ROOT)), "per_bin": per_bin, "farthest_over_bins_m": best[0], "bin": best[1], "centre": best[2]}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    tmp.replace(OUT)
    print(f"farthest reached voxel centre over all bins: {1000 * best[0]:.2f} mm ({best[1]}, shoulder frame {best[2]})", flush=True)


if __name__ == "__main__":
    main()
