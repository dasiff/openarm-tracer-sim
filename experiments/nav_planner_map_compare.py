"""
Measurement, not a test (it always exits 0): how the route planner's grid changes when its obstacles come from the lab map and the world model (NAV-14) instead of the scene's
static geoms (obstacles_from_model, read from the simulator). Needs the scene (MuJoCo), so run it through the memory queue:

    MUJOCO_GL=egl python experiments/nav_planner_map_compare.py

It loads the standard task scene without cameras, builds the robot footprint at the drive pedestal height (as nav_build does), the old list (obstacles_from_model on the scene) and the
new list (planner_obstacles on the lab map and the world model's furniture, world refreshed at the scene's time), builds one NavGrid from each on the same bounds (the old list's bounds, as
nav_build makes them) and prints: the obstacle ids on one side only, and the cells that differ (how many, where: their bounding box in metres, and the largest ones), split into cells
blocked only by the old list and cells blocked only by the new one.
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import base_pose_source as _base_pose_source  # noqa: E402
from src.fixture_map import fixtures  # noqa: E402
from src.nav_footprint import obstacles_from_model, planner_obstacles, robot_footprint  # noqa: E402
from src.nav_grid import NavGrid  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402
from src.world_model import make_sim_world_model  # noqa: E402

_base_pose_source.set_setting("sim_truth_stand_in")   # NAV-11: the stand-in pinned explicitly (no localizer in this run)


def main():
    sim = load_task(cameras=False)
    model, data = sim.model, sim.data
    mujoco.mj_forward(model, data)
    fp = robot_footprint(model, data, TASK_CFG["pedestal_q"])
    old = obstacles_from_model(model, data)
    world = make_sim_world_model(model, data, TASK_CFG)
    world.refresh(float(data.time))
    new = planner_obstacles(fixtures(), world, NAV_CFG)
    old_ids = sorted(o["id"] for o in old)
    new_ids = sorted(o["id"] for o in new)
    print(f"old list (obstacles_from_model): {len(old)} obstacles; new list (planner_obstacles): {len(new)} obstacles")
    print(f"  only in old: {sorted(set(old_ids) - set(new_ids))}")
    print(f"  only in new: {sorted(set(new_ids) - set(old_ids))}")
    xs = np.concatenate([np.asarray(o["outline"])[:, 0] for o in old + new])
    ys = np.concatenate([np.asarray(o["outline"])[:, 1] for o in old + new])
    bounds = (math.floor(xs.min()) - 0.5, math.ceil(xs.max()) + 0.5, math.floor(ys.min()) - 0.5, math.ceil(ys.max()) + 0.5)
    g_old = NavGrid(fp["polygon"], NAV_CFG, bounds, fp["h_top"])
    g_old.rebuild(old)
    g_new = NavGrid(fp["polygon"], NAV_CFG, bounds, fp["h_top"])
    g_new.rebuild(new)
    diff = g_old.mask != g_new.mask
    n_cells = diff.size
    n_diff = int(diff.sum())
    only_old = g_old.mask & ~g_new.mask
    only_new = g_new.mask & ~g_old.mask
    print(f"grid {g_old.shape[1]} x {g_old.shape[0]} cells at {NAV_CFG['cell'] * 100:.0f} cm; blocked cells: old {int(g_old.mask.sum())}, new {int(g_new.mask.sum())}")
    print(f"differing cells: {n_diff} of {n_cells} ({100.0 * n_diff / n_cells:.2f} %); blocked only by old: {int(only_old.sum())}; blocked only by new: {int(only_new.sum())}")
    cell = g_old.res
    for label, m in (("only old", only_old), ("only new", only_new)):
        if not m.any():
            print(f"  {label}: none")
            continue
        iy, ix = np.nonzero(m)
        x0, x1 = g_old.origin[0] + (ix.min() + 0.5) * cell, g_old.origin[0] + (ix.max() + 0.5) * cell
        y0, y1 = g_old.origin[1] + (iy.min() + 0.5) * cell, g_old.origin[1] + (iy.max() + 0.5) * cell
        print(f"  {label}: bounding box of the cell centres x {x0:.2f}..{x1:.2f} m, y {y0:.2f}..{y1:.2f} m")
        # the largest connected-ish clusters by a coarse 1 m bucket, so the report names the places
        buckets = {}
        for yy, xx in zip(iy, ix):
            key = (math.floor(g_old.origin[0] + (xx + 0.5) * cell), math.floor(g_old.origin[1] + (yy + 0.5) * cell))
            buckets[key] = buckets.get(key, 0) + 1
        for (bx, by), k in sorted(buckets.items(), key=lambda kv: -kv[1])[:8]:
            print(f"    1 m square at x {bx}..{bx + 1}, y {by}..{by + 1} m: {k} cell(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
