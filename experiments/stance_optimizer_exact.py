"""Exact check of the optimizer's stances (2026-12-09; M527/M529). For each beaker_left layout: the optimizer's best stance (rank 0), and its first fallback
(rank 1) only if rank 0 fails (calc, pick or place).

Per stance, the same calculated checks as the grid (body, home, placed beaker, view, path-in; grid_neck.run) and the two exact checks of the full check
(src/full_check.py FullCheck.check): only="ik" (the pick points) and only="place" (the place window). Pass rates are reported for pick and place separately.

The environment is the grid's (grid_neck.make_env, as in grid_neck.run; the scene world of the layout), so the exact numbers are the grid's own check.

Usage (repository root, through run_capped):
    bash experiments/run_capped.sh <log> nice -n 19 .venv/bin/python experiments/stance_optimizer_exact.py [--limit N]
Writes data/stance_optimizer/exact.json (atomic).
"""

import argparse
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NECK = Path(os.path.expanduser("~/runs/camera_study/neck"))
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(NECK))
import grid_neck as G  # noqa: E402  (the grid's environment and its fast calc checks; imports the study world)
from src.stance_select import path_in_clear_at, points_at_heading  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, STANCE_REQUIREMENTS  # noqa: E402
from src import scratch_state  # noqa: E402
from fastcheck import body_fast, home_fast  # noqa: E402

OUT = ROOT / "data" / "stance_optimizer" / "exact.json"
SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"


def calc_checks(env, st):
    """The grid's calc checks for one stance (grid_neck.run), all of them, with the numbers."""
    fc, chk = env.fc, env.fc.chk
    req = STANCE_REQUIREMENTS
    bd, _pair = body_fast(fc, st)
    body_ok = bool(bd > fc.cfg["body_clearance"])
    hc = home_fast(chk, st)
    home_ok = bool(hc >= req["home_min_clearance"])
    pb = chk.beaker_on_hotplate_clearance(st)
    placed_ok = bool(pb is None or pb >= req["placed_beaker_min_clearance"])
    v = chk.view_margin(st)
    view_ok = bool(float(v["margin"]) >= req["view_min_margin"])
    path_ok = None
    if env.path is not None:
        furn, foot, back = env.path
        path_ok = bool(path_in_clear_at(furn, foot, st, back, BENCH_STANCE_CFG["path_in_margin_m"], BENCH_STANCE_CFG["path_in_heading_err_deg"]))
    return {"body_ok": body_ok, "body_mm": round(1000 * float(bd), 2), "home_ok": home_ok, "home_mm": round(1000 * float(hc), 2),
            "placed_ok": placed_ok, "view_ok": view_ok, "view_margin": round(float(v["margin"]), 4), "path_in_ok": path_ok,
            "calc_pass": bool(body_ok and home_ok and placed_ok and view_ok)}


def exact(env, st, idx, tag):
    """The two exact checks: pick (ik) and place (place window). Each returns ok and the failed items."""
    pts = points_at_heading(env.pts, st[2])
    out = {}
    for group in ("ik", "place"):
        t0 = time.perf_counter()
        res = env.fc.check(st, pts, only=group, seed=1000 * (tag + 1) + idx)
        out[group] = {"ok": bool(res["ok"]), "failed": [str(f) for f in res.get("failed", [])], "seconds": round(time.perf_counter() - t0, 2)}
    return out


def check_one(env, lj, rec, idx, rank):
    st = G.stance_of(env, rec["x"], rec["y"], math.radians(rec["heading_deg"]), rec["pedestal"])
    t0 = time.perf_counter()
    calc = calc_checks(env, st)
    ex = exact(env, st, idx, rank)                      # run on every stance: pick and place are reported apart from the calc checks
    return {"rank": rank, "x": rec["x"], "y": rec["y"], "heading_deg": rec["heading_deg"], "pedestal": rec["pedestal"], "optimizer_total": rec["total"],
            "calc": calc, "exact_run": ex is not None, "pick_ik_ok": None if ex is None else ex["ik"]["ok"],
            "pick_failed": None if ex is None else ex["ik"]["failed"], "place_ok": None if ex is None else ex["place"]["ok"],
            "place_failed": None if ex is None else ex["place"]["failed"], "seconds": round(time.perf_counter() - t0, 2),
            "seconds_pick": None if ex is None else ex["ik"]["seconds"], "seconds_place": None if ex is None else ex["place"]["seconds"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()
    S = json.loads(SEARCH.read_text())
    scenes = [s for s in S["scenes"] if s["side"] == "beaker_left"]
    if args.limit:
        scenes = scenes[: args.limit]
    out = []
    t0 = time.perf_counter()
    for s in scenes:
        idx = int(s["layout"].split("_")[-1])
        bx, by = s["beaker_xy"]
        hx, hy = s["hotplate_xy"]
        if s["best"] is None:
            out.append({"layout": s["layout"], "stances": [], "note": "optimizer found no stance"})
            print(s["layout"], "no optimizer stance", flush=True)
            continue
        ts = time.perf_counter()
        env = G.make_env(G.sw.layout_cfg((bx, by), (hx, hy)))
        world_, q_sensed = env.fc._scene_world()
        env.fc.sync(world_, q_sensed)
        recs = [check_one(env, s, s["best"], idx, 0)]
        if not (recs[0]["calc"]["calc_pass"] and recs[0]["pick_ik_ok"] and recs[0]["place_ok"]) and s["fallbacks"]:
            recs.append(check_one(env, s, s["fallbacks"][0], idx, 1))
        out.append({"layout": s["layout"], "stances": recs, "seconds_env_and_checks": round(time.perf_counter() - ts, 1)})
        r0 = recs[0]
        print(f"{s['layout']} rank0 calc {r0['calc']['calc_pass']} pick {r0['pick_ik_ok']} place {r0['place_ok']} ({r0['seconds']} s)"
              + (f"; rank1 pick {recs[1]['pick_ik_ok']} place {recs[1]['place_ok']}" if len(recs) > 1 else ""), flush=True)
        del env
        gc.collect()
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"scenes": out, "total_seconds": round(time.perf_counter() - t0, 1)}, indent=1))
    os.replace(tmp, OUT)
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
