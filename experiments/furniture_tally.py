"""Furniture tally: which "other furniture" geoms block the look-phase rays into the never-seen approach cells (read-only, kinematic only).

Follow-up to docs/reports/20261213_1205_look_coverage.md, "Blind areas": 599 of the 21,120 coarse approach cells (30 layouts x 44 x 16 cells of 10 cm)
were never seen and are marked "O" (blocked by other furniture: not the robot, not the beaker or the hotplate) in the saved reason maps. That
study did not record which geom blocks them. This script names them.

Method (the same poses and rays as experiments/look_coverage.py, imported from it, no change to that file):
  - the cell list is read from the saved run's layouts.json (reason_map, code "O"); the run is the 2026-12-13 full run (default path below);
  - per layout, each approach candidate of the Shabbat stance search is placed (look_coverage.Scene.place, mj_forward, no stepping);
  - for every neck pose in the brief's tilt range (-10 to 65 deg below level) and pan -90..+90 every 15 deg, the same lens rays are cast;
  - a ray that first hits an "other" geom (class C_OTHER) and would have met the bench-top plane inside a coarse cell marked "O" in that layout
    is counted against that geom (its name, body, and root body are recorded, with the world position of the hit point);
  - the spawn is not used (the 599 cells come from the approach union only).

Outputs (git-ignored, data/furniture_tally/): tally.csv (one row per layout and geom), cells.csv (one row per layout and "O" cell: the geoms that
blocked it, or none), summary.json (pooled per geom and attribution counts). Written to temp files, then renamed.

Options: --layouts all | comma list; --spread N (per layout, N candidates spread evenly over its list; 0 = all); --max-cands N (first N).
A subset run is labelled as such in summary.json ("spread", "candidates_used") and its attribution is a lower bound, not a full tally.

Run (one MuJoCo process, capped, detached):
    tmux new-session -d -s furn_tally "cd <worktree> && source .venv/bin/activate && SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/furniture_tally_<stamp>.log python experiments/furniture_tally.py"
"""

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import look_coverage as lc  # noqa: E402  (also sets up the project path and MUJOCO_GL)

import mujoco  # noqa: E402

REF_LAYOUTS = Path("/home/vboxuser/projects/ot-look-coverage/data/look_coverage/full_20261213_1550/layouts.json")
DEFAULT_OUT = lc.PROJECT_ROOT / "data" / "furniture_tally"


def load_o_cells(path):
    """Per layout index: set of (i, j) coarse cells with reason code "O" (blocked by other furniture)."""
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    out = {}
    for k, e in d.items():
        rmap = e["reason_map"]               # rows from j = KY-1 down to 0; tokens are i = 0..KX-1
        cells = set()
        KY = len(rmap)
        for r, row in enumerate(rmap):
            for a, tok in enumerate(row.split()):
                if tok == "O":
                    cells.add((a, KY - 1 - r))
        out[int(k)] = cells
    return out


def geom_info(m, g):
    gb = int(m.geom_bodyid[g])
    b = gb
    while m.body_parentid[b] != 0:
        b = int(m.body_parentid[b])
    gtype = mujoco.mjtGeom(int(m.geom_type[g])).name
    return dict(geom_id=int(g), geom_name=m.geom(g).name or "", body=m.body(gb).name or "", root_body=m.body(b).name or "",
                geom_type=gtype, size=[round(float(v), 4) for v in m.geom_size[g]])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--layouts", type=str, default="all", help="'all' or comma list of layout indices")
    ap.add_argument("--max-cands", type=int, default=0, help="at most this many candidates per layout (0 = all)")
    ap.add_argument("--spread", type=int, default=0, help="per layout, this many candidates spread evenly over its list (0 = all)")
    ap.add_argument("--ref", type=str, default=str(REF_LAYOUTS), help="layouts.json of the 2026-12-13 look-coverage run")
    ap.add_argument("--out", type=str, default=str(DEFAULT_OUT))
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    o_cells = load_o_cells(args.ref)
    layouts, geometry = lc.load_layouts()
    hot_top = float(geometry["hotplate_top_z_m"])
    idx = sorted(o_cells) if args.layouts == "all" else [int(x) for x in args.layouts.split(",")]

    t0 = time.time()
    scene = lc.Scene()
    m = scene.model
    KX, KY = scene.KX, scene.KY
    print(f"scene ready: ngeom {m.ngeom}, coarse {KX}x{KY}, load {time.time()-t0:.1f} s, layouts {idx}", flush=True)

    tilts = [t for t in lc.TILT_SWEEP if lc.in_range(t, lc.BRIEF_TILT)]
    pans = [float(p) for p in lc.PAN_SWEEP]

    tally_rows, cell_rows = [], []
    pooled = {}                              # geom id -> dict(hits, cells: set of (layout, i, j), layouts: set, pts: [min, max])
    per_layout = {}
    all_t = time.time()
    for i in idx:
        L = layouts[i]
        b_xy, h_xy = L["beaker_xy"], L["hotplate_xy"]
        omask = np.zeros((KX, KY), bool)
        for (a, b) in o_cells[i]:
            omask[a, b] = True
        cands = lc.load_candidates(i)
        if args.spread and args.spread < len(cands):
            cands = [cands[k] for k in np.unique(np.round(np.linspace(0, len(cands) - 1, args.spread)).astype(int))]
        if args.max_cands:
            cands = cands[: args.max_cands]
        t_l = time.time()
        hits_cell = {}                      # geom id -> bool (KX, KY): O cells it blocked
        hits_n = {}                         # geom id -> ray hits landing in O cells
        pts = {}                            # geom id -> [xmin, xmax, ymin, ymax, zmin, zmax] of the hit points (world)
        for c in cands:
            base = (float(c["base_x"]), float(c["base_y"]), float(c["heading_deg"]))
            scene.place(base, float(c["pedestal_m"]), b_xy, h_xy)
            for tilt in tilts:
                for pan in pans:
                    C, R = scene.set_neck(pan, float(tilt))
                    geomid, dist, dirs = scene.cast(C, R)
                    hit_cls = np.where(geomid >= 0, scene.geom_class[np.maximum(geomid, 0)], lc.C_NONE)
                    sel = hit_cls == lc.C_OTHER
                    if not sel.any():
                        continue
                    dz = dirs[sel, 2]
                    ok = dz < -1e-9
                    t = (scene.bench_top - C[2]) / np.where(ok, dz, -1.0)
                    Pb = C + t[:, None] * dirs[sel]
                    ii, jj, inside = lc.coarse_index(scene, Pb[:, 0], Pb[:, 1])
                    good = ok & inside & (t > 0)
                    if not good.any():
                        continue
                    gsel = good.nonzero()[0]
                    in_o = omask[ii[gsel], jj[gsel]]
                    if not in_o.any():
                        continue
                    k = gsel[in_o]
                    gids = geomid[sel][k]
                    P = C + dist[sel][k, None] * dirs[sel][k]
                    for n, g in enumerate(gids):
                        g = int(g)
                        if g not in hits_cell:
                            hits_cell[g] = np.zeros((KX, KY), bool)
                            hits_n[g] = 0
                            pts[g] = [np.inf, -np.inf, np.inf, -np.inf, np.inf, -np.inf]
                        hits_cell[g][ii[k[n]], jj[k[n]]] = True
                        hits_n[g] += 1
                        p = P[n]
                        q = pts[g]
                        q[0], q[1] = min(q[0], p[0]), max(q[1], p[0])
                        q[2], q[3] = min(q[2], p[1]), max(q[3], p[1])
                        q[4], q[5] = min(q[4], p[2]), max(q[5], p[2])
        # attribution per O cell: the geoms whose rays landed in it
        attributed = {}
        for g, arr in hits_cell.items():
            for a, b in zip(*np.nonzero(arr)):
                attributed.setdefault((int(a), int(b)), []).append(g)
        n_o = len(o_cells[i])
        n_named = sum(1 for cell in o_cells[i] if cell in attributed)
        for g in sorted(hits_cell, key=lambda x: -int(hits_cell[x].sum())):
            info = geom_info(m, g)
            arr = hits_cell[g]
            q = pts[g]
            row = dict(layout=i, **info, o_cells_blocked=int(arr.sum()), ray_hits=hits_n[g],
                       hit_x_min=round(q[0], 3), hit_x_max=round(q[1], 3), hit_y_min=round(q[2], 3), hit_y_max=round(q[3], 3),
                       hit_z_min=round(q[4], 3), hit_z_max=round(q[5], 3))
            tally_rows.append(row)
            p = pooled.setdefault(g, dict(info=info, hits=0, cells=set(), layouts=set(), pts=[np.inf, -np.inf, np.inf, -np.inf, np.inf, -np.inf]))
            p["hits"] += hits_n[g]
            p["layouts"].add(i)
            for a, b in zip(*np.nonzero(arr)):
                p["cells"].add((i, int(a), int(b)))
            for kk in range(6):
                p["pts"][kk] = min(p["pts"][kk], q[kk]) if kk % 2 == 0 else max(p["pts"][kk], q[kk])
        for cell in sorted(o_cells[i]):
            gs = attributed.get(cell, [])
            names = ";".join(sorted({(m.geom(g).name or f"geom{g}") + "@" + (m.body(int(m.geom_bodyid[g])).name or "") for g in gs}))
            cell_rows.append(dict(layout=i, i=cell[0], j=cell[1], x=round(scene.x0 + (cell[0] + 0.5) * lc.COARSE, 3),
                                  y=round(scene.y0 + (cell[1] + 0.5) * lc.COARSE, 3), n_geoms=len(set(gs)), geoms=names))
        per_layout[str(i)] = dict(o_cells=n_o, o_cells_with_named_blocker=n_named, candidates_used=len(cands),
                                  geoms=len(hits_cell), seconds=round(time.time() - t_l, 1))
        print(f"layout {i:2d}: O cells {n_o:3d}, named blocker on {n_named:3d}, geoms {len(hits_cell)}, cands {len(cands)}, "
              f"{time.time()-t_l:6.1f} s", flush=True)

    elapsed = time.time() - all_t
    pooled_out = []
    for g, p in sorted(pooled.items(), key=lambda kv: -len(kv[1]["cells"])):
        q = p["pts"]
        pooled_out.append(dict(p["info"], o_cells_blocked=len(p["cells"]), ray_hits=p["hits"], layouts=len(p["layouts"]),
                               hit_x=[round(q[0], 3), round(q[1], 3)], hit_y=[round(q[2], 3), round(q[3], 3)],
                               hit_z=[round(q[4], 3), round(q[5], 3)]))
    total_o = sum(len(o_cells[i]) for i in idx)
    total_named = sum(v["o_cells_with_named_blocker"] for v in per_layout.values())
    summary = dict(
        status="PROVISIONAL reading of the study's cells; kinematic only, no stepping",
        ref_layouts=str(args.ref), layouts_run=idx, spread=args.spread, max_cands=args.max_cands,
        candidates_used=sum(v["candidates_used"] for v in per_layout.values()),
        o_cells_total=total_o, o_cells_with_named_blocker=total_named,
        seconds=round(elapsed, 1), per_layout=per_layout, geoms_pooled=pooled_out,
        brief_tilt_below_level=list(lc.BRIEF_TILT), pan_sweep=[float(v) for v in lc.PAN_SWEEP], rays=[lc.NU, lc.NV],
    )

    def write_csv(name, rows):
        if not rows:
            return
        tmp = out_dir / (name + ".tmp")
        with open(tmp, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        os.replace(tmp, out_dir / name)

    write_csv("tally.csv", tally_rows)
    write_csv("cells.csv", cell_rows)
    tmp = out_dir / "summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=1, default=float), encoding="utf-8")
    os.replace(tmp, out_dir / "summary.json")
    print(f"done in {elapsed:.0f} s: O cells {total_o}, with a named blocker {total_named}; wrote {out_dir}", flush=True)


if __name__ == "__main__":
    main()
