"""Test of the viewpoint plan (design plan 14.5; src/viewpoint_plan.py; decisions M850 to M859). Map data and the neck table only: no simulator, no
MuJoCo, so it runs without run_capped. The camera model is checked against the simulator by experiments/viewpoint_camera_test.py.

    python experiments/viewpoint_plan_test.py     (exit 0 = pass)

Checks:
  1 the map lists the work surfaces (bench_top, back_counter_top, hood_worktop), and the bench top is one of them.
  2 on the default lab map, for the bench top and the back counter top (and the hood's worktop): the plan reaches coverage_min. The coverage is
    recomputed here from the plan's own viewpoints (2 cm cells, a separate code path from the greedy's), so a stored number cannot pass by itself.
  3 every neck angle of every viewpoint is inside the built range (pan -90..90, tilt 0..82 below level) and allowed by the neck table in force
    (neck_drive.is_allowed).
  4 every stand is on free floor: base_radius_m clear of every fixed fixture.
  5 deterministic: a second plan of the same surface is identical.
  6 the order: the running coverage rises with each viewpoint, and the number of viewpoints is at most max_viewpoints.
  7 the camera geometry in the plan's own frame: pan turns the camera left (at yaw 0, pan 90 looks to +y, plus the tilt subassembly's yaw), tilt 0
    is level, tilt 50 looks down 50 deg (checked on the forward axis).
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src import neck_drive, robot_specs, viewpoint_plan as vp  # noqa: E402
from src.fixture_map import fixtures  # noqa: E402
from src.task_config import FURNITURE_CFG, VIEWPOINT_CFG  # noqa: E402

FAILS = []


def check(name, ok, detail):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}: {detail}")
    if not ok:
        FAILS.append(name)


def recount_coverage(surface_name, viewpoints, fm):
    """The share of the check cells seen by at least one viewpoint: an independent pass (one viewpoint at a time, no greedy state)."""
    surf = vp.work_surfaces(fm)[surface_name]
    boxes = vp.fixture_boxes(fm)
    occ = vp._occluders_for(surf, boxes)
    tan_v, tan_h = vp._camera_optics()
    m = float(VIEWPOINT_CFG["edge_margin"])
    tan_v, tan_h = tan_v * (1.0 - 2.0 * m), tan_h * (1.0 - 2.0 * m)
    P = vp.surface_points(surf, float(VIEWPOINT_CFG["cell_check_m"]))
    seen = np.zeros(len(P), bool)
    for v in viewpoints:
        x, y = v["base_xy"]
        C, F, Rt, U = vp.camera_pose((x, y, math.radians(v["base_yaw_deg"])), VIEWPOINT_CFG["pedestal_m"], v["pan_deg"], v["tilt_below_level_deg"])
        seen |= vp._visible(C[None], F[None], Rt[None], U[None], P, tan_v, tan_h, float(VIEWPOINT_CFG["near_depth_m"]), occ)[0]
    return float(seen.mean())


def stands_free(stands, fm):
    """Each stand keeps base_radius_m from every fixed fixture (the connection to the approach is the plan's own flood fill, not re-checked here)."""
    boxes = vp.fixture_boxes(fm)
    r = float(VIEWPOINT_CFG["base_radius_m"])
    ok_free = True
    for x, y in stands:
        for b in boxes:
            hx, hy = vp.footprint_halves(b)
            dx = max(abs(x - b["centre"][0]) - hx, 0.0)
            dy = max(abs(y - b["centre"][1]) - hy, 0.0)
            if math.hypot(dx, dy) < r - 1e-9:
                ok_free = False
    return ok_free


def main():
    fm = fixtures()
    surfs = vp.work_surfaces(fm)
    print("viewpoint plan test")
    check("1 work surfaces of the map", "bench_top" in surfs and len(surfs) >= 2, f"{sorted(surfs)}")
    table = neck_drive.load_table()
    t_lo, t_hi = (float(v) for v in robot_specs.HEAD_CFG["tilt_below_level_range_deg"])
    p_lo, p_hi = (float(v) for v in robot_specs.HEAD_CFG["pan_range_deg"])
    plans = {}
    for name in ("bench_top", "back_counter_top", "hood_worktop"):
        plan = vp.plan_viewpoints(name, fm=fm, table=table)
        plans[name] = plan
        n = plan["n_viewpoints"]
        seen = recount_coverage(name, plan["viewpoints"], fm) if n else 0.0
        check(f"2 coverage of {name} >= {VIEWPOINT_CFG['coverage_min']:.2f} (recounted)", seen >= VIEWPOINT_CFG["coverage_min"] and plan["reached"],
              f"{seen * 100:.2f} % with {n} viewpoints ({plan['candidates']}); stored {plan['coverage'] * 100:.2f} %"
              + (f"; reason: {plan['reason']}" if plan["reason"] else ""))
        angles = [(v["pan_deg"], v["tilt_below_level_deg"]) for v in plan["viewpoints"]]
        in_range = all(p_lo <= p <= p_hi and t_lo <= t <= t_hi for p, t in angles)
        allowed = all(neck_drive.is_allowed(p, t, table) for p, t in angles)
        check(f"3 neck angles of {name} in the built range and the table", in_range and allowed, f"{len(angles)} viewpoints; in range {in_range}; allowed {allowed}")
        stands = [v["base_xy"] for v in plan["viewpoints"]]
        check(f"4 stands of {name} on free floor", stands_free(stands, fm), f"{len(stands)} stands, base_radius_m {VIEWPOINT_CFG['base_radius_m']}")
        run = [v["coverage"] for v in plan["viewpoints"]]
        order_ok = all(b >= a for a, b in zip(run, run[1:])) and n <= VIEWPOINT_CFG["max_viewpoints"]
        check(f"6 order of {name}", order_ok, f"running coverage {run}")
    again = vp.plan_viewpoints("bench_top", fm=fm, table=table)
    check("5 deterministic (bench_top plan twice)", again == plans["bench_top"], "identical dicts" if again == plans["bench_top"] else "DIFFER")
    # 7: the camera's own axes in the plan (no simulator): pan 90 turns the camera to the left (+y at yaw 0); tilt 0 is level; tilt 50 looks down 50 deg
    _, F0, _, _ = vp.camera_pose((0.0, 0.0, 0.0), 0.155, 0.0, 0.0)
    _, F90, _, _ = vp.camera_pose((0.0, 0.0, 0.0), 0.155, 90.0, 0.0)
    _, F50, _, _ = vp.camera_pose((0.0, 0.0, 0.0), 0.155, 0.0, 50.0)
    psi = math.radians(robot_specs.HEAD_CFG["tilt_subassembly_yaw_deg"])          # the tilt subassembly's own yaw (-0.745 deg, the CAD)
    heading90 = math.atan2(F90[1], F90[0])
    left_ok = abs(heading90 - (math.pi / 2 + psi)) < 1e-9
    level_ok = abs(F0[2]) < 1e-9 and F0[0] > 0.999
    down_ok = abs(math.degrees(math.asin(-F50[2])) - 50.0) < 1e-6
    check("7 camera axes: pan left, tilt 0 level, tilt 50 down", left_ok and level_ok and down_ok,
          f"forward at pan 90 {np.round(F90, 3).tolist()}, at tilt 50 {np.round(F50, 3).tolist()}")
    print("RESULT " + ("PASS" if not FAILS else "FAIL: " + ", ".join(FAILS)))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
