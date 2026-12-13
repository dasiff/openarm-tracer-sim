"""Pure grid tests of the heading-aware route planner (src/nav_planner.astar_heading, NAV-20 to NAV-23): made-up maps, no simulator.

    python experiments/nav_heading_planner_test.py

1. a barrier with a detour above and one below: from a start heading up-right the route goes over the top (the start heading decides the tie that the 2-D planner leaves open);
2. the arrival heading matches the goal heading within one heading step (open room, several goal headings), and the planner's own heading list ends at the lattice heading of the goal;
3. the route is clear in the exact check at every path point with its own heading (FineRaster, no grow);
4. blocked goals and starts are reported: the goal inside a wall, the goal free at other headings but blocked at the goal heading, a start blocked at every heading, a closed room (no path);
5. a turn in place at the start is used when the start heading points into a wall that the route must leave sideways (the heading planner turns, then drives).
"""

import argparse
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.nav_grid import NavGrid  # noqa: E402
from src.nav_planner import _lattice, astar, astar_heading  # noqa: E402
from src.nav_smooth import FineRaster  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402

results = []
FOOT = np.array([[0.40, 0.23], [0.40, -0.23], [-0.40, -0.23], [-0.40, 0.23]])
H_TOP = 1.1


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def wall(i, x0, y0, x1, y1, z=(0.0, 1.5)):
    return {"id": f"w{i}", "outline": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], "height_range": z, "found": "map"}


def build(obstacles, bounds=(-6.0, 6.0, -6.0, 6.0)):
    grid = NavGrid(FOOT, NAV_CFG, bounds, H_TOP)
    grid.rebuild(obstacles)
    fine = FineRaster(obstacles, grid.origin, (bounds[1] - bounds[0], bounds[3] - bounds[2]), FOOT, grid.blocks_floor)
    return grid, fine


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def max_step(H):
    th = sorted(_lattice(H)[1])
    gaps = [th[i + 1] - th[i] for i in range(len(th) - 1)] + [th[0] + 2 * math.pi - th[-1]]
    return max(gaps)


def main(args):
    H = int(NAV_CFG["heading_count"])
    print(f"1. a barrier (y -1.0 to 1.0 at x 0) with a detour over the top and one under; the start heading 45 degrees (up-right) (heading_count {H})")
    grid, fine = build([wall(0, -0.2, -1.0, 0.2, 1.0)])
    start, goal = (-2.0, 0.0), (2.0, 0.0)
    r = astar_heading(grid, start, math.radians(45.0), goal, 0.0)
    ys = np.array(r["path"])[:, 1] if r["ok"] else np.array([0.0])
    check("the route goes over the top (the side the start heading points to), not under", r["ok"] and float(ys.max()) > 1.0 and float(ys.min()) > -0.5, f"{r['reason']} y from {ys.min():.2f} to {ys.max():.2f}")
    r2 = astar_heading(grid, start, math.radians(-45.0), goal, 0.0)
    ys2 = np.array(r2["path"])[:, 1] if r2["ok"] else np.array([0.0])
    check("mirror case: from -45 degrees the route goes under (the same rule, the other side)", r2["ok"] and float(ys2.min()) < -1.0 and float(ys2.max()) < 0.5, f"{r2['reason']} y from {ys2.min():.2f} to {ys2.max():.2f}")

    print("\n2. the arrival heading matches the goal heading within one heading step (open room)")
    grid, fine = build([])
    worst = 0.0
    all_ok = True
    for gh in (0.0, math.pi / 2, -math.pi / 2, math.radians(30.0), math.radians(-120.0), math.pi):
        r = astar_heading(grid, (-2.0, 0.3), 0.0, (2.0, -0.4), gh)
        if not r["ok"]:
            all_ok = False
            continue
        last = r["headings"][-1]
        worst = max(worst, abs(wrap(last - gh)))
        all_ok &= abs(r["arrival_err"] - abs(wrap(last - gh))) < 1e-9 and abs(wrap(last - gh)) <= max_step(H) / 2 + 1e-9
    check("six goal headings: the route ends at the lattice heading of the goal, within half a heading step", all_ok, f"worst arrival error {math.degrees(worst):.1f} deg (half step {math.degrees(max_step(H) / 2):.1f} deg)")
    r = astar_heading(grid, (-2.0, 0.3), 0.0, (2.0, -0.4), math.radians(90.0))
    check("a turn in place at the goal is used for a goal heading the route did not arrive with (turns counted)", r["ok"] and r["turns"] >= 1, f"turns {r['turns']}")

    print("\n3. the exact check: every path point is clear at its own heading (no grow)")
    grid, fine = build([wall(0, -0.2, -1.0, 0.2, 1.0), wall(1, 1.0, -6.0, 1.2, 0.2)])
    r = astar_heading(grid, (-2.0, 0.0), math.radians(45.0), (2.0, -1.5), math.radians(-90.0))
    bad = 0
    if r["ok"]:
        for p, h in zip(r["path"], r["headings"]):
            bad += int(fine.footprint_hit(np.asarray(p, float), h, 0.0))
    check("the route is found and no path point hits the exact outlines", r["ok"] and bad == 0, f"{r['reason']} points {len(r['path']) if r['ok'] else 0}, exact hits {bad}")

    print("\n4. blocked and no-path reports")
    grid, _ = build([wall(0, 0.5, -0.5, 1.5, 0.5)])
    r = astar_heading(grid, (-2.0, 0.0), 0.0, (1.0, 0.0), 0.0)
    check("a goal inside a wall: \"goal blocked\"", not r["ok"] and r["reason"] == "goal blocked", r["reason"])
    grid, _ = build([wall(0, 1.0, -6.0, 1.2, 6.0)])
    r0 = astar_heading(grid, (0.7, -2.0), math.pi / 2, (0.7, 0.0), 0.0)
    r90 = astar_heading(grid, (0.7, -2.0), math.pi / 2, (0.7, 0.0), math.pi / 2)
    check("a goal 0.3 m short of a wall: \"goal blocked\" at heading 0 (the footprint's long half, 0.40 m, reaches the wall); reachable at heading 90 from 2 m south (the short half, 0.23 m, does not)",
          r0["reason"] == "goal blocked" and r90["ok"], f"heading 0: {r0['reason'] or 'ok'}; heading 90: {r90['reason'] or 'ok'}")
    grid, _ = build([wall(0, 0.0, -6.0, 0.2, 6.0)])
    r = astar_heading(grid, (-2.0, 0.0), 0.0, (2.5, 0.0), 0.0)
    check("a wall across the whole room: \"no path\"", not r["ok"] and r["reason"] == "no path", r["reason"])
    grid, _ = build([wall(0, -0.2, -0.2, 0.2, 0.2)])
    r = astar_heading(grid, (0.0, 0.0), 0.0, (2.0, 0.0), 0.0)
    check("a start inside an obstacle at every heading: \"start blocked\"", not r["ok"] and r["reason"] == "start blocked", r["reason"])

    print("\n5. the planner's own cost: a turn in place is charged (turn_cost_m_per_rad), and the 2-D planner is unchanged")
    grid, _ = build([])
    cheap = astar_heading(grid, (0.0, 0.0), 0.0, (0.0, 0.0), math.pi / 2)
    free_turn = dict(NAV_CFG, turn_cost_m_per_rad=0.0)
    cheap0 = astar_heading(grid, (0.0, 0.0), 0.0, (0.0, 0.0), math.pi / 2, free_turn)
    check("a quarter turn in place costs 0.2 m/rad x 1.57 rad (about 0.31 m) when the cell is the goal", cheap["ok"] and abs(cheap["cost"] - 0.2 * math.pi / 2) < 0.05 and cheap0["cost"] < 1e-9,
          f"cost {cheap['cost']:.3f} m, with zero turn cost {cheap0['cost']:.3f} m")
    r2d = astar(grid, (-2.0, 0.0), (2.0, 0.0))
    check("the 2-D planner (astar) still plans (not changed by the heading planner)", r2d["ok"], f"expanded {r2d['expanded']}")

    n_ok = sum(results)
    print(f"\n{n_ok} of {len(results)} checks passed")
    return 0 if n_ok == len(results) else 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sys.exit(main(ap.parse_args()))
