"""Validation of the cheap twins (David, 2026-12-10, item 4; M535). For every beaker_left layout (55), 100 stances: 50 from the optimizer's own start
distribution (Region / start_cloud) and 50 from a wider heading spread around the same direction. Each stance gets the real rules (numeric values, the same
functions as FullCheck: body over the nine error stances, arms at home at the three heights, the beaker on the hotplate at the three heights, the view
margin with the grippers at the three heights, path-in) and the twins (src/stance_twins.LayoutTwin).

Outputs (atomic): data/stance_optimizer/twin_validation.json (counts per rule, disagreements, the tightening that makes no twin pass a real failure),
data/stance_optimizer/twin_samples.csv (every stance: real and twin values per rule, pass/fail per rule).
A rule's disagreement: twin pass and real fail (a violation: the twin would pass what the real rule fails), or twin fail and real pass (over-strict).

Usage (repository root, through run_capped, CAP_GB=4):
    bash experiments/run_capped.sh <log> nice -n 19 .venv/bin/python experiments/stance_twins_validate.py [--per-layout 100] [--limit N]
"""

import argparse
import csv
import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_calc as SC  # noqa: E402
import stance_optimizer as O  # noqa: E402
from src import robot_specs  # noqa: E402
from src import scratch_state  # noqa: E402
from src.stance_select import path_in_clear_at  # noqa: E402
from src.stance_twins import LayoutTwin  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, STANCE_REQUIREMENTS, STANCE_TWIN_CFG  # noqa: E402

OUTJ = O.OUTDIR / "twin_validation.json"
OUTC = O.OUTDIR / "twin_samples.csv"
FRESH_J = O.OUTDIR / "twin_validation_fresh.json"
FRESH_C = O.OUTDIR / "twin_samples_fresh.csv"
RULES = ("body", "home", "placed", "view")


def arm_model():
    spec = importlib.util.spec_from_file_location("sss", ROOT / "experiments" / "stance_score_study.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.load_arm()


def real_values(env, st):
    """The real rules, numeric: returns dict rule -> value (lower is worse for every rule) and the path pass flag."""
    fc, chk = env.fc, env.fc.chk
    zmax = float(robot_specs.PEDESTAL_SPECS["range"][1])
    x, y, th, q = st
    body = min(fc.clear.body_distance(v)[0] for _, v in fc._error_stances(st))
    hs = [float(np.clip(q + o, 0.0, zmax)) for o in fc.cfg["height_offsets"]]
    home = min(chk.home_clearance((x, y, th, h))["arms"] for h in hs)
    pbs = [chk.beaker_on_hotplate_clearance((x, y, th, h)) for h in hs]
    placed = None if pbs[0] is None else min(pbs)
    view = min(chk.view_margin((x, y, th, h))["margin"] for h in hs)
    path = True
    if env.path is not None:
        furn, foot, back = env.path
        path = bool(path_in_clear_at(furn, foot, st, back, BENCH_STANCE_CFG["path_in_margin_m"], BENCH_STANCE_CFG["path_in_heading_err_deg"]))
    return {"body": float(body), "home": float(home), "placed": None if placed is None else float(placed), "view": float(view), "path": path}


def thresholds(env):
    fc = env.fc
    return {"body": float(fc.cfg["body_clearance"]), "home": float(STANCE_REQUIREMENTS["home_min_clearance"]),
            "placed": float(STANCE_REQUIREMENTS["placed_beaker_min_clearance"]), "view": float(STANCE_REQUIREMENTS["view_min_margin"])}


def sample_stances(lj, scene, arm, rng, n_region, n_wide):
    """The optimizer's start distribution (Region, start_cloud) and a wider heading spread around the same direction."""
    reg = O.Region(scene, arm)
    cloud, _ = O.start_cloud(reg, rng, n_region)
    out = [tuple(map(float, v)) for v in cloud]
    mx, my = reg.mid
    while len(out) < n_region + n_wide:
        x = rng.uniform(-reg.half_x, reg.half_x)
        y = rng.uniform(reg.front_y + O.EDGE_M, reg.front_y + O.O["region_y_span_m"])
        q = rng.uniform(O.PED_LO, O.PED_HI)
        h = math.atan2(my - y, mx - x) + math.radians(45.0) * rng.standard_normal()
        if reg.ok(x, y, h, q):
            out.append((x, y, h, q))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--per-layout", type=int, default=100)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--seed-offset", type=int, default=0, help="a fresh set of stances (out-of-sample check); outputs get the suffix _fresh")
    args = ap.parse_args()
    import stance_score_study as ST
    arm = arm_model()
    lays = O.left_layouts()
    if args.limit:
        lays = lays[: args.limit]
    n_reg = args.per_layout // 2
    rows, t_real, t_twin = [], 0.0, 0.0
    for lj in lays:
        idx = int(lj["layout"].split("_")[-1])
        scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        rng = np.random.default_rng(7000 + idx + 100000 * args.seed_offset)
        stances = sample_stances(lj, scene, arm, rng, n_reg, args.per_layout - n_reg)
        env = SC.build(lj)
        twin = LayoutTwin(env, arm)
        th_ = thresholds(env)
        t0 = time.perf_counter()
        real = [real_values(env, st) for st in stances]
        t_real += time.perf_counter() - t0
        X, Y, TH, Q = (np.array([st[i] for st in stances]) for i in range(4))
        t0 = time.perf_counter()
        tv = twin.evaluate(X, Y, TH, Q)
        t_twin += time.perf_counter() - t0
        for k, st in enumerate(stances):
            r = real[k]
            pr = {"body": r["body"] > th_["body"], "home": r["home"] >= th_["home"],
                  "placed": True if r["placed"] is None else r["placed"] >= th_["placed"], "view": r["view"] >= th_["view"]}
            pt = {"body": tv["body"][k] > th_["body"], "home": tv["home"][k] >= th_["home"],
                  "placed": True if r["placed"] is None else tv["placed"][k] >= th_["placed"], "view": tv["view"][k] >= th_["view"]}
            rows.append({"layout": lj["layout"], "x": st[0], "y": st[1], "heading_deg": math.degrees(st[2]), "pedestal": st[3],
                         "real_body": r["body"], "twin_body": float(tv["body"][k]), "real_home": r["home"], "twin_home": float(tv["home"][k]),
                         "real_placed": r["placed"], "twin_placed": None if r["placed"] is None else float(tv["placed"][k]),
                         "real_view": r["view"], "twin_view": float(tv["view"][k]), "real_path": r["path"], "twin_path": bool(tv["path"][k]),
                         **{f"pass_real_{q}": bool(pr[q]) for q in RULES}, **{f"pass_twin_{q}": bool(pt[q]) for q in RULES},
                         "pass_real_path": r["path"], "pass_twin_path": bool(tv["path"][k])})
        print(f"{lj['layout']} {len(stances)} stances real {t_real:.0f} s twin {t_twin:.1f} s", flush=True)
        del env, twin
        scratch_state._HEAD_SCRATCH.clear()
    # summary
    summ = {}
    for q in RULES + ("path",):
        agree = sum(1 for r in rows if r[f"pass_real_{q}"] == r[f"pass_twin_{q}"])
        viol = [r for r in rows if r[f"pass_twin_{q}"] and not r[f"pass_real_{q}"]]
        over = [r for r in rows if (not r[f"pass_twin_{q}"]) and r[f"pass_real_{q}"]]
        summ[q] = {"agree": agree, "of": len(rows), "twin_pass_real_fail": len(viol), "twin_fail_real_pass": len(over)}
    # the tightening (threshold space) that makes no twin pass a real failure on this set
    tighten = {}
    for q in RULES:
        real_fail = [r for r in rows if not r[f"pass_real_{q}"]]
        if q == "placed":
            real_fail = [r for r in real_fail if r["real_placed"] is not None]
        if not real_fail:
            tighten[q] = 0.0
            continue
        worst = max(r[f"twin_{q}"] for r in real_fail if r[f"twin_{q}"] is not None)
        thr = th_[q]
        tighten[q] = max(0.0, float(worst) - thr + (1e-6 if q != "body" else 0.0))
    stance_count = len(rows)
    out = {"samples": stance_count, "layouts": len(lays), "per_layout": args.per_layout, "rules": summ, "tighten_m": tighten,
           "note": "tighten_m is added to each real threshold (view: margin fraction) so that no twin passes a stance the real rule fails on this set",
           "seconds_real_total": round(t_real, 1), "seconds_twin_total": round(t_twin, 2)}
    oj, oc = (OUTJ, OUTC) if args.seed_offset == 0 else (FRESH_J, FRESH_C)
    O.write_atomic(oj, out)
    tmp = oc.with_suffix(".csv.tmp")
    with open(tmp, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    import os
    os.replace(tmp, oc)
    print(json.dumps(out, indent=1), flush=True)
    print("wrote", oj, oc, flush=True)


if __name__ == "__main__":
    main()
