"""Diagnosis of the route smoother (navigation item 3b, decisions NAV-60 to NAV-69): why the spline of the route fails the dense check.

    source .venv/bin/activate
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/p3b/diag_<stamp>.log python experiments/route_shape_diag.py [--out <json>]

The default scene (no layout file), the staging's grid and the exact outlines as staging_source.nav_build builds them. For the Dec 11 sampled stance (approach spot (1.144, 1.289),
heading -123 deg, spawn as configured) and for the staging goal, each planner: the route as plan_route builds it, and, for every verification call inside plan_route, which samples fail
(arc length, position, heading, the distance to the nearest A* corner of the path that was smoothed). Output: a printed table and the JSON file.
"""
import argparse
import json
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import numpy as np  # noqa: E402

import heading_planner_timing as HT  # noqa: E402
import src.nav_smooth as NS  # noqa: E402
from src import base_pose_source  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402

CALLS = []


def _verify_spy(samples, fine, cfg=NAV_CFG):
    bad = _orig_verify(samples, fine, cfg)
    CALLS.append({"samples": np.asarray(samples, float), "bad": np.asarray(bad, bool)})
    return bad


_orig_verify = NS.verify


def diagnose(grid, fine, spawn, goal, planner):
    cfg = dict(NAV_CFG, planner=planner)
    CALLS.clear()
    NS.verify = _verify_spy
    try:
        r = NS.plan_route(grid, fine, spawn, goal, cfg)
    finally:
        NS.verify = _orig_verify
    rounds = []
    for c in CALLS:
        s, b = c["samples"], c["bad"]
        idx = np.nonzero(b)[0]
        rounds.append({"n": int(len(s)), "bad": int(b.sum()),
                       "bad_s": [round(float(s[i, 4]), 3) for i in idx[:: max(1, len(idx) // 12)]],
                       "bad_xy": [[round(float(s[i, 0]), 3), round(float(s[i, 1]), 3), round(math.degrees(float(s[i, 2])), 1)] for i in idx[:: max(1, len(idx) // 12)]]})
    out = {"planner": planner, "ok": bool(r["ok"]), "reason": r["reason"], "smoothed": bool(r["smoothed"]), "repairs": r.get("repairs", 0),
           "lead_in_m": r["lead_in_m"], "lead_out_m": r["lead_out_m"], "turns": [{k: (v if not isinstance(v, float) else round(v, 3)) for k, v in t.items()} for t in r["turns"]],
           "length": float(r["length"]), "verify_calls": rounds}
    if r["astar"]:
        out["astar_reason"] = r["astar"]["reason"]
    return out


def main():
    base_pose_source.set_setting("sim_truth_stand_in")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(PROJECT_ROOT / "data" / "logs" / "p3b" / "diag.json"))
    args = ap.parse_args()
    spawn = (float(TASK_CFG["spawn_xy"][0]), float(TASK_CFG["spawn_xy"][1]), float(TASK_CFG["spawn_yaw"]))
    goals = {"staging": (float(TASK_CFG["staging_xy"][0]), float(TASK_CFG["staging_xy"][1]) + float(TASK_CFG["staging_approach_back_m"]), float(TASK_CFG["staging_yaw"])),
             "sampled": (1.144, 1.289, math.radians(-123.0))}
    grid, fine, info = HT.scene_grid(None)
    print("grid", info, flush=True)
    res = {}
    for gname, goal in goals.items():
        for pl in ("2d", "heading"):
            d = diagnose(grid, fine, spawn, goal, pl)
            res[f"{gname}/{pl}"] = d
            print(f"{gname:8s} {pl:8s} ok {d['ok']} smoothed {d['smoothed']} repairs {d['repairs']} reason '{d['reason']}' lead-in {d['lead_in_m']:.2f} turns {len(d['turns'])} length {d['length']:.2f}", flush=True)
            for k, v in enumerate(d["verify_calls"]):
                print(f"    verify call {k}: {v['bad']} of {v['n']} samples fail; first at s {v['bad_s'][:6]} xy/heading {v['bad_xy'][:4]}", flush=True)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(res, indent=1))
    print("wrote", args.out, flush=True)


if __name__ == "__main__":
    main()
