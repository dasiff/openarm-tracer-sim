"""Targeted test of the 30-layout generator (experiments/layouts30_generate.py, task brief 2026-12-03, decisions-log M401).

1. Determinism: the generator run twice with the same seed (quick grid, fewer layouts per range) gives the same layouts, the same G_max and the same rejection counts.
2. The saved layout file (default data/layouts30/layouts30_seed<seed>.json): 30 layouts, 5 in each of the 6 gap ranges, and every saved layout passes rules a to d when
   they are checked again from the file (full grid).

usage: python experiments/layouts30_test.py [--skip-file] [--file <layout json>]
Exit 0 on pass.
"""
import argparse
import copy
import json
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import layouts30_generate as L  # noqa: E402
from src import bench_stance as bs  # noqa: E402
from src.task_config import LAYOUT30_CFG  # noqa: E402


def quiet(*_):
    pass


def determinism():
    saved = copy.deepcopy(LAYOUT30_CFG)
    try:
        LAYOUT30_CFG["per_range"] = 2                       # a smaller run: the same code path, fewer layouts
        a = L.generate(quick=True, out=None, log=quiet)
        b = L.generate(quick=True, out=None, log=quiet)
    finally:
        LAYOUT30_CFG.clear()
        LAYOUT30_CFG.update(saved)
    same = (a["layouts"] == b["layouts"] and a["G_max"] == b["G_max"] and a["rejected_draws"] == b["rejected_draws"] and a["total_draws"] == b["total_draws"])
    print(f"determinism: two runs, {len(a['layouts'])} and {len(b['layouts'])} layouts, G_max {a['G_max']['G_max_m']:.4f} and {b['G_max']['G_max_m']:.4f} m, "
          f"same layouts and counts: {same}", flush=True)
    return same and len(a["layouts"]) == 12


def saved_file(path):
    doc = json.loads(Path(path).read_text())
    layouts = doc["layouts"]
    ok = True
    counts = {}
    for lay in layouts:
        counts[lay["range"]] = counts.get(lay["range"], 0) + 1
    per_range = all(counts.get(k, 0) == LAYOUT30_CFG["per_range"] for k in range(LAYOUT30_CFG["n_ranges"]))
    print(f"file {path}: {len(layouts)} layouts, per range {[counts.get(k, 0) for k in range(LAYOUT30_CFG['n_ranges'])]}, seed {doc['seed']}", flush=True)
    ok &= per_range and len(layouts) == LAYOUT30_CFG["n_ranges"] * LAYOUT30_CFG["per_range"]
    geo = L.Geometry()
    maps = bs.load_maps(LAYOUT30_CFG["maps_dir"], sides=(L.ARM,))
    bands = {kind: L.depth_band(geo, kind, LAYOUT30_CFG["band_region"]) for kind in ("beaker", "hotplate")}
    bad = []
    for lay in layouts:
        fails = L.check_layout(geo, maps, bands, lay)
        if fails:
            bad.append((lay["range"], lay["index_in_range"], fails))
        g = L.edge_gap(*lay["beaker_xy"], *lay["hotplate_xy"], geo)
        if abs(g - lay["edge_gap_m"]) > 1e-9:
            bad.append((lay["range"], lay["index_in_range"], "stored gap differs"))
        lo = LAYOUT30_CFG["gap_floor_m"] + lay["range"] * (doc["G_max"]["G_max_m"] - LAYOUT30_CFG["gap_floor_m"]) / LAYOUT30_CFG["n_ranges"]
        hi = lo + (doc["G_max"]["G_max_m"] - LAYOUT30_CFG["gap_floor_m"]) / LAYOUT30_CFG["n_ranges"]
        if not (lo - 1e-9 <= lay["gap_drawn_m"] <= hi + 1e-9):
            bad.append((lay["range"], lay["index_in_range"], "drawn gap outside its range"))
    print(f"rules a to d re-checked on every layout: {'all pass' if not bad else bad}", flush=True)
    ok &= not bad
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-file", action="store_true")
    ap.add_argument("--file", default=str(PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{LAYOUT30_CFG['seed']}.json"))
    args = ap.parse_args()
    results = {"determinism": determinism()}
    if not args.skip_file:
        results["saved file"] = saved_file(args.file)
    for name, ok in results.items():
        print(f"{name}: {'PASS' if ok else 'FAIL'}", flush=True)
    sys.exit(0 if all(results.values()) else 1)


if __name__ == "__main__":
    main()
