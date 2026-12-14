"""Planning time and route shape of the route planner: the heading-aware planner ("heading", NAV-20 to NAV-23) against the 2-D planner ("2d"), on the 30 layouts and on the spawn cases.

    source .venv/bin/activate
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/heading/timing_<stamp>.log python experiments/heading_planner_timing.py [--out <json>] [--layouts <json>] [--limit N]

For each layout (the same beaker and hotplate positions as experiments/layouts30_episode.py) the scene is loaded without cameras, the navigation grid is built the way the staging does
(src/staging_source.py nav_build: the lab map's fixtures and the world model's loose furniture, the robot's footprint at the drive pedestal height), and two spawn cases are planned to the
approach spot (the goal of src/nav_smooth.plan_route) of two stances: the staging of TASK_CFG (the reference stance of the tests) and the stance the sampler chose in the Dec 11 spawn case
(x 1.0314, y 1.1156, heading -123 deg; approach spot (1.144, 1.289, -123 deg), docs/reports/20261211_1948_nav_route_spawn_2d.md, the case with the lead-in rejected and the corner fallback).
Each goal is planned from two spawns: the spawn as configured, and the spawn moved by 10 micrometres in x (the tie case of the 2-D planner).

Per case and planner the script times plan_route (the whole route: planning, smoothing, spline, verification) and records the route shape: the route's start heading error (its first tangent
against the robot's heading), the arrival heading error (its last tangent against the stance heading), the total turn (start turn + the turns along the route + the arrival turn, degrees), the
route type (spline with a lead-in, spline with a turn at the goal, or the corner fallback), and the A* expansions. Summary tables are printed; the full records go to --out (JSON).

The stance of each layout is not searched here (a stance search takes minutes per layout): every layout uses the approach spot of TASK_CFG, which is the staging the pipeline's tests use.
The grid and the obstacles do differ per layout only through the world model's loose furniture; the beaker and the hotplate sit on the bench.
"""
import argparse
import copy
import gc
import json
import math
import os
import resource
import statistics
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import base_pose_source  # noqa: E402
from src.nav_grid import NavGrid  # noqa: E402
from src.nav_smooth import FineRaster, plan_route  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402

DEFAULT_LAYOUTS = PROJECT_ROOT / "data" / "layouts30" / "layouts30_seed20261203.json"
PLANNERS = ("2d", "heading")
TIE_SHIFT_M = 1e-5                                             # the 10 micrometre change of the spawn that flips the 2-D planner's first leg (the Dec 11 report)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scene_grid(layout):
    """The navigation grid and the fine outlines for one layout, built as staging_source.nav_build builds them."""
    from src.fixture_map import fixtures
    from src.nav_footprint import planner_obstacles, robot_footprint
    from src.task_beaker_hotplate import load_task
    from src.world_model import SimGroundTruthSource, WorldModel

    cfg = copy.deepcopy(TASK_CFG)
    if layout is not None:
        cfg["beaker_xy"] = (float(layout["beaker_xy"][0]), float(layout["beaker_xy"][1]))
        cfg["hotplate_xy"] = (float(layout["hotplate_xy"][0]), float(layout["hotplate_xy"][1]))
    sim = load_task(cfg, cameras=False)
    model, data = sim.model, sim.data
    mujoco.mj_forward(model, data)
    world = WorldModel([SimGroundTruthSource(model, data, cfg)])
    world.refresh(float(data.time))
    obstacles = planner_obstacles(fixtures(), world, NAV_CFG)
    fp = robot_footprint(model, data, TASK_CFG["pedestal_q"])
    xs = np.concatenate([np.asarray(o["outline"])[:, 0] for o in obstacles])
    ys = np.concatenate([np.asarray(o["outline"])[:, 1] for o in obstacles])
    bounds = (math.floor(xs.min()) - 0.5, math.ceil(xs.max()) + 0.5, math.floor(ys.min()) - 0.5, math.ceil(ys.max()) + 0.5)
    grid = NavGrid(fp["polygon"], NAV_CFG, bounds, fp["h_top"])
    grid.rebuild(obstacles)
    fine = FineRaster(obstacles, grid.origin, (bounds[1] - bounds[0], bounds[3] - bounds[2]), fp["polygon"], grid.blocks_floor)
    n_obs = len(obstacles)
    del sim, model, data, world
    return grid, fine, {"grid_shape": list(grid.shape), "obstacles": n_obs}


def route_shape(r, start, goal):
    """The route's shape against the robot's heading at the start and the stance heading at the goal."""
    if not r["ok"]:
        return {"route": "failed", "reason": r["reason"]}
    s = r["samples"]
    h = np.asarray(s[:, 2], float)
    d = np.array([wrap(h[i + 1] - h[i]) for i in range(len(h) - 1)])
    start_err = abs(wrap(h[0] - start[2]))
    arrival_err = abs(wrap(h[-1] - goal[2]))
    total = start_err + float(np.abs(d).sum()) + arrival_err
    if not r["smoothed"]:
        kind = "corner fallback"
    elif r["lead_in_m"] > 0:
        kind = "spline + lead-in"
    else:
        kind = "spline, turn at goal"
    return {"route": kind, "reason": r["reason"], "lead_in_m": r["lead_in_m"], "lead_out_m": r["lead_out_m"],
            "start_err_deg": math.degrees(start_err), "arrival_err_deg": math.degrees(arrival_err), "total_turn_deg": math.degrees(total),
            "turns": len(r["turns"]), "length_m": float(r["length"]), "max_curvature": float(r["max_curvature"]),
            "astar": r["astar"]["reason"] if r["astar"] else None, "expanded": r["astar"]["expanded"] if r["astar"] else None}


def main():
    base_pose_source.set_setting("sim_truth_stand_in")   # the route is planned from the scene's own poses here (no localizer is built in this script; NAV-12 forbids a silent fallback, so it is pinned by name)
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(PROJECT_ROOT / "data" / "logs" / "heading" / "timing.json"))
    ap.add_argument("--layouts", default=str(DEFAULT_LAYOUTS))
    ap.add_argument("--limit", type=int, default=0, help="only the first N layouts (0: all)")
    ap.add_argument("--no-layouts", action="store_true", help="only the default scene (no layout file)")
    ap.add_argument("--turn-costs", default="", help="comma list of turn costs (m/rad): a sweep of the heading planner on the sampled goal, spawn case only (the route shape vs turn cost; PROVISIONAL value)")
    args = ap.parse_args()

    layouts = [None] if args.no_layouts else json.loads(Path(args.layouts).read_text())["layouts"]
    if args.limit:
        layouts = layouts[:args.limit]
    spawn = (float(TASK_CFG["spawn_xy"][0]), float(TASK_CFG["spawn_xy"][1]), float(TASK_CFG["spawn_yaw"]))
    goals = {"staging": (float(TASK_CFG["staging_xy"][0]), float(TASK_CFG["staging_xy"][1]) + float(TASK_CFG["staging_approach_back_m"]), float(TASK_CFG["staging_yaw"])),
             "sampled": (1.144, 1.289, math.radians(-123.0))}
    spawns = {"spawn": spawn, "spawn_tie": (spawn[0] + TIE_SHIFT_M, spawn[1], spawn[2])}
    cases = {f"{g}/{sn}": (goals[g], spawns[sn]) for g in goals for sn in spawns}
    sweep = [float(v) for v in args.turn_costs.split(",") if v.strip()]
    if sweep:
        cases = {"sampled/spawn": (goals["sampled"], spawns["spawn"])}
    records = []
    for i, lay in enumerate(layouts):
        t0 = time.perf_counter()
        grid, fine, info = scene_grid(lay)
        t_build = time.perf_counter() - t0
        print(f"layout {i}: grid {info['grid_shape']}, obstacles {info['obstacles']}, built in {t_build:.1f} s", flush=True)
        for cname, (goal, sp) in cases.items():
            runs = [("heading", tc) for tc in sweep] if sweep else [(pl, None) for pl in PLANNERS]
            for pl, tc in runs:
                cfg = dict(NAV_CFG, planner=pl) if tc is None else dict(NAV_CFG, planner="heading", turn_cost_m_per_rad=tc)
                t = time.perf_counter()
                r = plan_route(grid, fine, sp, goal, cfg)
                dt = time.perf_counter() - t
                rec = {"layout": i, "case": cname, "planner": pl if tc is None else f"heading@{tc}", "time_s": dt, "goal": list(goal), "spawn": list(sp), **route_shape(r, sp, goal)}
                records.append(rec)
                print(f"  {cname:10s} {pl:8s} {dt:7.3f} s  {rec['route']:22s} reason {rec['reason'] or '-':12s} start {rec.get('start_err_deg', float('nan')):6.1f} "
                      f"arrive {rec.get('arrival_err_deg', float('nan')):6.1f} turn {rec.get('total_turn_deg', float('nan')):6.1f} deg, expanded {rec.get('expanded')}", flush=True)
        del grid, fine
        gc.collect()
    peak_mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(out.suffix + ".tmp")
    tmp.write_text(json.dumps({"peak_rss_mb": peak_mb, "goals": goals, "spawns": spawns, "tie_shift_m": TIE_SHIFT_M, "records": records}, indent=1))
    os.replace(tmp, out)

    print(f"\npeak RSS {peak_mb:.0f} MB; records {len(records)} -> {out}")
    print("\n| goal/spawn | planner | n | median time (s) | worst time (s) | routes |")
    print("|---|---|---|---|---|---|")
    for cname in cases:
        for pl in sorted({x["planner"] for x in records}):
            rs = [x for x in records if x["case"] == cname and x["planner"] == pl]
            kinds = {}
            for x in rs:
                kinds[x["route"]] = kinds.get(x["route"], 0) + 1
            print(f"| {cname} | {pl} | {len(rs)} | {statistics.median(x['time_s'] for x in rs):.3f} | {max(x['time_s'] for x in rs):.3f} | "
                  + ", ".join(f"{k} {v}" for k, v in sorted(kinds.items())) + " |")
    allt = [x["time_s"] for x in records]
    print(f"\nall cases: median {statistics.median(allt):.3f} s, worst {max(allt):.3f} s")


if __name__ == "__main__":
    main()
