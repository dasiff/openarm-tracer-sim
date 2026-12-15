"""Numbers for the viewpoint plan report (item 5d; src/viewpoint_plan.py; decisions M850 to M859). Pure numpy and map data: no simulator.

    python experiments/viewpoint_plan_report.py     (prints tables; no pass or fail)

Prints:
  A the plan on the default lab map for each work surface (viewpoints, coverage per surface, the neck angles, the time);
  B the sensitivity: the same plan with the 10 % edge margin of the stance checks (edge_margin 0.10);
  C the three first Dec 3 layouts (data/layouts30/layouts30_seed20261203.json): the bench top covered by the default plan's first viewpoint with the
    layout's beaker and hotplate as occluders (the plan itself does not read the layout: the objects are not map fixtures).
"""

import json
import math
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src import neck_drive, viewpoint_plan as vp  # noqa: E402
from src.fixture_map import fixtures  # noqa: E402
from src.task_config import VIEWPOINT_CFG  # noqa: E402

LAYOUTS = PROJECT_ROOT / "data" / "layouts30" / "layouts30_seed20261203.json"
SURFACES = ("bench_top", "back_counter_top", "hood_worktop")
TOP_BENCH_Z = 0.96
BEAKER_HALF = (0.035, 0.035, 0.05)        # m: the beaker as a box (radius 0.035, height 0.1; geometry of the Dec 3 layouts)
HOTPLATE_HALF = (0.09, 0.09, 0.034)       # m: the hotplate as a box on the bench (half 0.09, top 1.028 m)


def line(*cells):
    print("  " + " | ".join(str(c) for c in cells), flush=True)


def plan_row(name, plan):
    vps = "; ".join(f"({v['base_xy'][0]}, {v['base_xy'][1]}) head {v['base_yaw_deg']:g} pan {v['pan_deg']:g} tilt {v['tilt_below_level_deg']:g}"
                    f" +{v['new_share'] * 100:.2f} %" for v in plan["viewpoints"])
    line(name, plan["n_viewpoints"], f"{plan['coverage'] * 100:.2f} %", "yes" if plan["reached"] else "no", plan["candidates"]["views"], vps or plan["reason"])


def layout_cover(view, surf, objects, fm):
    """The share of the surface's check cells seen from one viewpoint with the layout's objects as extra occluders."""
    boxes = vp.fixture_boxes(fm) + objects
    occ = vp._occluders_for(surf, boxes)
    tan_v, tan_h = vp._camera_optics()
    P = vp.surface_points(surf, float(VIEWPOINT_CFG["cell_check_m"]))
    x, y = view["base_xy"]
    C, F, Rt, U = vp.camera_pose((x, y, math.radians(view["base_yaw_deg"])), VIEWPOINT_CFG["pedestal_m"], view["pan_deg"], view["tilt_below_level_deg"])
    seen = vp._visible(C[None], F[None], Rt[None], U[None], P, tan_v, tan_h, float(VIEWPOINT_CFG["near_depth_m"]), occ)[0]
    return float(seen.mean())


def main():
    fm = fixtures()
    table = neck_drive.load_table()
    print("A default map, the plan (edge_margin 0, the full frame)", flush=True)
    line("surface", "viewpoints", "coverage", "reached", "views tried", "viewpoints (base, heading, pan, tilt, new share)")
    default = {}
    for name in SURFACES:
        t0 = time.time()
        default[name] = vp.plan_viewpoints(name, fm=fm, table=table)
        plan_row(name, default[name])
        print(f"    time {time.time() - t0:.1f} s", flush=True)
    print("B sensitivity: the same plan with the 10 % edge margin (stance checks' view margin)", flush=True)
    line("surface", "viewpoints", "coverage", "reached", "views tried", "viewpoints")
    for name in SURFACES:
        plan_row(name, vp.plan_viewpoints(name, fm=fm, table=table, edge_margin=0.10))
    print("C Dec 3 layouts 0 to 2: bench top seen from the default plan's first viewpoint, with the layout's beaker and hotplate as occluders", flush=True)
    doc = json.loads(LAYOUTS.read_text(encoding="utf-8"))
    surf = vp.work_surfaces(fm)["bench_top"]
    first = default["bench_top"]["viewpoints"][0] if default["bench_top"]["viewpoints"] else None
    line("layout", "beaker xy", "hotplate xy", "bench top seen (objects in)", "bench top seen (no objects)")
    for lay in doc["layouts"][:3]:
        bx, by = lay["beaker_xy"]
        hx, hy = lay["hotplate_xy"]
        objs = [{"name": "beaker", "centre": np.array([bx, by, TOP_BENCH_Z + BEAKER_HALF[2]]), "half": np.array(BEAKER_HALF), "rot": np.eye(3), "top_z": TOP_BENCH_Z + 2 * BEAKER_HALF[2]},
                {"name": "hotplate", "centre": np.array([hx, hy, TOP_BENCH_Z + HOTPLATE_HALF[2]]), "half": np.array(HOTPLATE_HALF), "rot": np.eye(3),
                 "top_z": TOP_BENCH_Z + 2 * HOTPLATE_HALF[2]}]
        with_objs = layout_cover(first, surf, objs, fm) if first else 0.0
        no_objs = layout_cover(first, surf, [], fm) if first else 0.0
        line(f"{lay['range']}.{lay['index_in_range']}", f"({bx:.2f}, {by:.2f})", f"({hx:.2f}, {hy:.2f})", f"{with_objs * 100:.2f} %", f"{no_objs * 100:.2f} %")
    print("done", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
