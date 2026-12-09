"""Match check for the extended reach maps (2026-12-09, decision M520): every voxel of data/reach_map (old) against data/reach_map_ext (extended), per arm
and bin, in world voxel coordinates of the shoulder frame. Reports: overlap size, voxels reached in old and not in ext (and the reverse) inside the overlap,
any reached voxel of ext outside the old grid, and the voxel-count totals. Writes data/reach_map_ext/match_check.json. Reads only; no map is changed.

    .venv/bin/python experiments/reach_map_ext_match.py [--old data/reach_map] [--new data/reach_map_ext] [--sides left]
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.reach_map import load_map  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--old", default=str(ROOT / "data" / "reach_map"))
    ap.add_argument("--new", default=str(ROOT / "data" / "reach_map_ext"))
    ap.add_argument("--sides", nargs="*", default=["left"])
    ap.add_argument("--bins", nargs="*", type=int, default=list(range(12)))
    args = ap.parse_args()
    out = {}
    for side in args.sides:
        for k in args.bins:
            _a, ra, ga, _ia = load_map(Path(args.old) / f"{side}_bin{k}.npz", voxels=True)
            _b, rb, gb, _ib = load_map(Path(args.new) / f"{side}_bin{k}.npz", voxels=True)
            v = ga["voxel"]
            assert abs(v - gb["voxel"]) < 1e-12
            # offset of the new grid's index 0 in the old grid's index units (both grids sit on the same 5 mm lattice)
            off = np.array([(gb["origin"][i] - ga["origin"][i]) / v for i in range(3)])
            offr = np.round(off)
            aligned = bool(np.max(np.abs(off - offr)) < 1e-6)
            off = offr.astype(int)
            sa, sb = np.array(ra.shape), np.array(rb.shape)
            # new index i is old index i + off; the overlap in new indices:
            lo_new_in_old = np.maximum(-off, 0)
            hi_new_in_old = np.minimum(sa - off, sb)
            # old index = new index + off
            ov_new = tuple(slice(int(lo_new_in_old[i]), int(hi_new_in_old[i])) for i in range(3))
            ov_old = tuple(slice(int(lo_new_in_old[i] + off[i]), int(hi_new_in_old[i] + off[i])) for i in range(3))
            n_overlap = int(np.prod([hi_new_in_old[i] - lo_new_in_old[i] for i in range(3)]))
            a_in = ra[ov_old]
            b_in = rb[ov_new]
            only_old = int((a_in & ~b_in).sum())
            only_new = int((~a_in & b_in).sum())
            same = int((a_in == b_in).sum())
            # reached voxels of the new grid outside the old grid's box
            mask_new = np.ones(sb, bool)
            mask_new[ov_new] = False
            outside_new = int(rb[mask_new].sum())
            mask_old = np.ones(sa, bool)
            mask_old[ov_old] = False
            outside_old = int(ra[mask_old].sum())
            key = f"{side}_bin{k}"
            out[key] = {"old_shape": [int(x) for x in sa], "new_shape": [int(x) for x in sb], "offset_old_index_of_new0": off.tolist(), "lattice_aligned": aligned,
                        "overlap_voxels": n_overlap, "same_state": same, "reached_only_in_old": only_old, "reached_only_in_new": only_new,
                        "new_reached_outside_old_box": outside_new, "old_reached_outside_new_box": outside_old,
                        "old_reached_total": int(ra.sum()), "new_reached_total": int(rb.sum())}
            print(key, json.dumps(out[key]), flush=True)
    allok = all(v["lattice_aligned"] and v["reached_only_in_old"] == 0 and v["reached_only_in_new"] == 0 and v["old_reached_outside_new_box"] == 0
                for v in out.values())
    out["ALL_EXACT_MATCH_IN_OVERLAP"] = bool(allok)
    dst = Path(args.new) / "match_check.json"
    tmp = Path(str(dst) + ".tmp")
    tmp.write_text(json.dumps(out, indent=1))
    tmp.replace(dst)
    print("exact match in overlap:", allok, "->", dst, flush=True)


if __name__ == "__main__":
    main()
