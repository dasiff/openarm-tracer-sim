"""Exact check of the optimizer's stances (2026-12-09; M527/M529, rerun for M532/M533). For each beaker_left layout: the optimizer's best stance (rank 0), and its
first fallback (rank 1) only if rank 0 fails (calc, pick or place).

Per stance: the calc hard rules (experiments/stance_calc.py: FullCheck clearance, body and view groups with the grippers, and path-in; the same definition the
optimizer uses, M532), then the two exact checks of the full check (src/full_check.py FullCheck.check): only="ik" (the pick points) and only="place" (the place
window). Pass rates are reported for calc, pick and place separately.

The environment is the layout's own world model (stance_calc.build). Writes data/stance_optimizer/exact.json (atomic). The previous (view-rule, grid calc) run is kept
as exact_view_rule.json.

Usage (repository root, through run_capped):
    bash experiments/run_capped.sh <log> nice -n 19 .venv/bin/python experiments/stance_optimizer_exact.py [--limit N]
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
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_calc as SC  # noqa: E402  (M532: the calc hard rules, the same as the optimizer's)
import grid_neck as G  # noqa: E402  (stance_of only)
from src import stance_score as S  # noqa: E402
from src.stance_select import points_at_heading  # noqa: E402
from src import scratch_state  # noqa: E402

OUT = ROOT / "data" / "stance_optimizer" / "exact.json"
SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"


def exact(env, st, idx, tag):
    """The two exact checks: pick (ik) and place (place window). Each returns ok and the failed items."""
    pts = points_at_heading(env.pts, st[2])
    out = {}
    for group in ("ik", "place"):
        t0 = time.perf_counter()
        res = env.fc.check(st, pts, only=group, seed=1000 * (tag + 1) + idx)
        out[group] = {"ok": bool(res["ok"]), "failed": [str(f) for f in res.get("failed", [])], "reason": res.get("reason", ""),
                      "seconds": round(time.perf_counter() - t0, 2)}
    return out


def check_one(env, calc, rec, idx, rank):
    st_obj = S.Stance(float(rec["x"]), float(rec["y"]), math.radians(rec["heading_deg"]), float(rec["pedestal"]))
    st = G.stance_of(env, st_obj.x, st_obj.y, st_obj.heading, st_obj.pedestal)
    t0 = time.perf_counter()
    t_c = time.perf_counter()
    cfails, cdetail = calc(st_obj)
    calc_s = round(time.perf_counter() - t_c, 2)
    calc = {**cdetail, "fails": cfails, "calc_pass": not cfails}
    ex = exact(env, st, idx, rank)                      # run on every stance: pick and place are reported apart from the calc checks
    return {"rank": rank, "x": rec["x"], "y": rec["y"], "heading_deg": rec["heading_deg"], "pedestal": rec["pedestal"], "optimizer_total": rec["total"],
            "calc": calc, "calc_seconds": calc_s, "pick_ik_ok": ex["ik"]["ok"], "pick_failed": ex["ik"]["failed"], "pick_reason": ex["ik"]["reason"],
            "place_ok": ex["place"]["ok"], "place_failed": ex["place"]["failed"], "place_reason": ex["place"]["reason"],
            "seconds": round(time.perf_counter() - t0, 2), "seconds_pick": ex["ik"]["seconds"], "seconds_place": ex["place"]["seconds"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--limit", type=int, default=0)
    args = ap.parse_args()
    S_ = json.loads(SEARCH.read_text())
    scenes = [s for s in S_["scenes"] if s["side"] == "beaker_left"]
    if args.limit:
        scenes = scenes[: args.limit]
    out = []
    t0 = time.perf_counter()
    for s in scenes:
        idx = int(s["layout"].split("_")[-1])
        if s["best"] is None:
            out.append({"layout": s["layout"], "stances": [], "note": "optimizer found no stance"})
            print(s["layout"], "no optimizer stance", flush=True)
            continue
        ts = time.perf_counter()
        env = SC.build(s)
        calc = SC.calc_rules(env)
        recs = [check_one(env, calc, s["best"], idx, 0)]
        if not (recs[0]["calc"]["calc_pass"] and recs[0]["pick_ik_ok"] and recs[0]["place_ok"]) and s["fallbacks"]:
            recs.append(check_one(env, calc, s["fallbacks"][0], idx, 1))
        out.append({"layout": s["layout"], "stances": recs, "seconds_env_and_checks": round(time.perf_counter() - ts, 1)})
        r0 = recs[0]
        print(f"{s['layout']} rank0 calc {r0['calc']['calc_pass']} pick {r0['pick_ik_ok']} place {r0['place_ok']} ({r0['seconds']} s)"
              + (f"; rank1 calc {recs[1]['calc']['calc_pass']} pick {recs[1]['pick_ik_ok']} place {recs[1]['place_ok']}" if len(recs) > 1 else ""), flush=True)
        del env, calc
        gc.collect()
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"scenes": out, "total_seconds": round(time.perf_counter() - t0, 1), "calc": "stance_calc (M532): FullCheck clearance, body, view + path-in"}, indent=1))
    os.replace(tmp, OUT)
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
