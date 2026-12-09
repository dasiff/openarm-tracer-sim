"""Score v2 analysis (2026-12-09, David's decisions 1-7; decision rows M515 to M519, M517 is the X study).

Stages (default: all):
  xstudy   over-extension limit X in {85, 90, 95} % of the max reach: on set C (898 labelled stances, PICK targets only, the labels cover the pick only)
           the share of good stances rejected, the share of exact-IK failures caught; on the 110 grid scenes (calc-pass candidates, both moves,
           all v2 hard rules, voxel with the maps given by --maps): the number of scenes left with no passing stance.
  dresult  D rerun on set C with score v2 (pick targets): per-term separation and the top choice, with X chosen by the rule in the report.

Pools (stated in the report): set C = the labelled stances. Grid = the candidates of data/../runs/camera_study/neck/grid that pass the calculated
checks body, home, placed, view and path-in (the pipeline's pre-filter, column calc_pass). The 75 of 110 scenes with no such candidate are reported as
they are; X cannot change them.

Run through experiments/run_capped.sh with the venv python from the repository root:
    bash experiments/run_capped.sh <log> python experiments/stance_score_v2.py [--stage xstudy|dresult|all] [--maps data/reach_map_ext]
Writes data/stance_score/v2_results.json (stages add their keys; the file is re-read so the stages can run apart).
"""

import argparse
import csv
import json
import math
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_setc as Z  # noqa: E402
import stance_score_study as ST  # noqa: E402
import stance_score_followup2 as F2  # noqa: E402  (AUC, catches, top choice helpers; its main is not run)
from src import stance_score as S  # noqa: E402
from src.reach_map import load_map  # noqa: E402
from src.task_config import STANCE_SCORE_CFG as C  # noqa: E402

OUT = ROOT / "data" / "stance_score" / "v2_results.json"
X_SET = (0.85, 0.90, 0.95)
R_MAX = C["arm_max_reach_m"]


def load_maps(mapdir):
    """The 12 approach-bin voxel maps (left arm) as VoxelMap (M516)."""
    maps = {}
    for k in range(12):
        _rm, reached, grid, _info = load_map(Path(mapdir) / f"left_bin{k}.npz", voxels=True)
        maps[k] = S.VoxelMap(reached=reached, origin=tuple(float(v) for v in grid["origin"]), voxel=float(grid["voxel"]))
    return maps


def fail_cats(fails):
    cats = set()
    for f in fails:
        if f.startswith("reach:"):
            cats.add("reach_max")
        elif f.startswith("overext:"):
            cats.add("overext")
        elif f.startswith("elbow"):
            cats.add("elbow")
        elif f.startswith("approach"):
            cats.add("approach")
        elif f.startswith("voxel"):
            cats.add("voxel")
        elif f.startswith("base room"):
            cats.add("base_room")
        else:
            cats.add("other:" + f[:30])
    return cats


def pick_eval(scene, arm, st, corr, maps, path_in_ok):
    """Set C (pick targets only, as the labels): the v2 hard fails on the pick and the terms. The over-extension ratio is kept; the X test is applied later."""
    sh = S.shoulder_world(st, arm)
    d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
    pick = S.move_targets(scene, d)["pick"]
    dists, rf = S.reach_terms(sh, pick, frac=1.0)               # frac 1.0: only the max reach fails here; X is applied as a ratio
    ratio = max(dists) / R_MAX
    obstacles = [scene.bench, *scene.others]
    ecost, _m, ef = S.elbow_terms(sh, pick, arm, obstacles)
    ch = corr["pick_choice"]
    afail = None if ch is not None else "approach: no clear pick angle"
    acost = None if ch is None else S.clearance_cost(float(corr["pick_clearance"][ch]), C["arm_world_margin_m"], C["clearance_full_cost_m"])
    kd = S.approach_bin(d, st.heading)
    vshare, vf = S.voxel_terms(pick, sh, st, maps, kd)
    base = S.base_room(st, arm, list(scene.others), C["base_margin_m"], path_in_ok)
    cam, _shares = S.camera_terms(st, arm, scene)
    fails = [f for f in (rf, ef, afail, vf, base) if f]
    return {"ratio": ratio, "fails": fails, "cats": fail_cats(fails), "elbow": ecost, "approach": acost, "voxel": vshare, "camera": float(cam)}


def pass_x(rec, X):
    """Pick-only v2 hard rules with the over-extension limit X (fraction of the max reach)."""
    return (not rec["fails"]) and rec["ratio"] <= X


def xstudy(recs, grid_scenes, maps, arm):
    """Set C: rejection of good stances and catches of IK failures, per X; plus the grid: scenes with no passing stance, per X."""
    res = {"set_c": {}, "grid": {}}
    goods = [r for r in recs if r["good"]]
    ik_bad = [r for r in recs if (not r["good"]) and r["kind"] == "ik"]
    bad = [r for r in recs if not r["good"]]
    for X in X_SET:
        g_rej_all = sum(1 for r in goods if not pass_x(r["_v2"], X))
        g_rej_over = sum(1 for r in goods if r["_v2"]["ratio"] > X)
        g_rej_hard = sum(1 for r in goods if r["_v2"]["fails"])
        ik_caught = sum(1 for r in ik_bad if not pass_x(r["_v2"], X))
        ik_caught_over = sum(1 for r in ik_bad if r["_v2"]["ratio"] > X)
        res["set_c"][str(X)] = {
            "good_total": len(goods), "good_rejected_all_v2_hard_with_X": g_rej_all, "good_rejected_share": g_rej_all / len(goods),
            "good_rejected_by_overext_alone": g_rej_over, "good_rejected_by_overext_share": g_rej_over / len(goods),
            "good_rejected_by_other_hard_rules": g_rej_hard,
            "ik_failures_total": len(ik_bad), "ik_failures_caught_all_v2_hard": ik_caught, "ik_failures_caught_share": ik_caught / max(1, len(ik_bad)),
            "ik_failures_caught_by_overext_alone": ik_caught_over, "bad_total": len(bad), "bad_caught_all_v2_hard": sum(1 for r in bad if not pass_x(r["_v2"], X)),
        }
    for X in X_SET:
        empty, n_pass = [], {}
        for lid, cands in grid_scenes.items():
            ok = [c for c in cands if pass_x(c, X)]
            n_pass[lid] = len(ok)
            if not ok:
                empty.append(lid)
        res["grid"][str(X)] = {"scenes_total": len(grid_scenes), "scenes_with_calc_candidates": sum(1 for c in grid_scenes.values() if c),
                               "scenes_no_passing_stance": len(empty), "scenes_no_passing_stance_list": empty,
                               "passing_stances_total": int(sum(n_pass.values())),
                               "scenes_with_no_calc_candidate_at_all": sum(1 for c in grid_scenes.values() if not c)}
    return res


def dresult(recs, X, weights, maps_note):
    """D rerun on set C, pick targets, with X: per-term separation and the top choice."""
    def value(term):
        def f(r):
            v = r["_v2"]
            return {"overext_ratio": v["ratio"], "camera": v["camera"], "voxel": v["voxel"], "elbow": v["elbow"], "approach": v["approach"]}[term]
        return f
    per_term = {}
    for term in ("overext_ratio", "camera", "voxel", "elbow", "approach"):
        f = value(term)
        unw = F2.auc_and_catches(term, f, recs, lambda r: 1.0)
        new = F2.auc_and_catches(term, f, [r for r in recs if Z.is_fair(r)], lambda r: weights[r["stratum"]])
        per_term[term] = {"auc_new_weighted": new["auc"], "auc_all_898_unweighted": unw["auc"], "good_rejected_p90": unw["good_rejected"],
                          "good_total": unw["good_total"], "catches_by_kind_p90": unw["catches_by_kind"]}
    hard_all = {cat: F2.hard_rule(cat, cat, recs) for cat in ("reach_max", "overext", "elbow", "approach", "voxel", "base_room")}
    cand_i = lambda r: pass_x(r["_v2"], X) and r["_v2"]["camera"] is not None
    cost_i = lambda r: r["_v2"]["camera"]
    cand_ii = lambda r: (not (r["_v2"]["cats"] & {"voxel", "base_room"})) and r["_v2"]["ratio"] <= 1.0
    cost_ii = lambda r: r["_v2"]["camera"]
    top_i = F2.top_choice(recs, cost_i, cand_i)
    top_ii = F2.top_choice(recs, cost_ii, cand_ii)
    good_rej_share = sum(1 for r in recs if r["good"] and not pass_x(r["_v2"], X)) / max(1, sum(1 for r in recs if r["good"]))
    return {"X": X, "per_term": per_term, "hard_rules_all_898": hard_all, "good_rejected_share_all_v2_hard": good_rej_share,
            "top_choice_i_all_v2_hard_and_camera_cost": top_i, "top_choice_ii_voxel_baseroom_hard_camera_cost": top_ii,
            "load_term": "not labelled (place targets have no labels): not in the pick-only top choice", "maps": maps_note}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", default="all", choices=["all", "xstudy", "dresult"])
    ap.add_argument("--maps", default=str(ROOT / "data" / "reach_map_ext"))
    ap.add_argument("--grid-limit", type=int, default=0, help="smoke test: only the first N layouts")
    ap.add_argument("--grid-voxel", default="all", choices=["all", "pick_only"], help="sensitivity: pick_only applies the voxel rule to the pick targets only (the place voxel rule rejects every place target at 'above', see the report); stored under grid_sensitivity_voxel_pick_only")
    ap.add_argument("--x", type=float, default=None, help="the chosen over-extension limit (fraction) for the D rerun; default: chosen_X in the results file")
    args = ap.parse_args()
    t0 = time.perf_counter()
    arm = ST.load_arm()
    maps = load_maps(args.maps)
    res = json.loads(OUT.read_text()) if OUT.exists() else {}
    res["maps"] = args.maps
    res["X_set_percent_of_max_reach"] = [100 * x for x in X_SET]
    res["max_reach_m"] = R_MAX
    print(f"maps {args.maps} loaded in {time.perf_counter() - t0:.1f} s", flush=True)

    recs = Z.load_labels()
    scenes = {}
    t1 = time.perf_counter()
    for r in recs:
        lid = r["layout"]
        if lid not in scenes:
            k = int(str(lid).split("_")[-1])
            lj = json.loads((Z.GRID / f"layout_{k:03d}.json").read_text())
            scenes[lid] = (ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"]), S.world_corridors(ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])))
        scene, corr = scenes[lid]
        st = S.Stance(r["x"], r["y"], math.radians(r["heading_deg"]), r["q"])
        r["_v2"] = pick_eval(scene, arm, st, corr, maps, r["path_in_ok"])
        r["kind"] = F2.kind_of(r)
        r["cats"] = r["_v2"]["cats"]
    print(f"set C: {len(recs)} stances scored (pick targets) in {time.perf_counter() - t1:.1f} s", flush=True)

    if args.stage in ("all", "xstudy"):
        grid_scenes = {}
        t2 = time.perf_counter()
        layouts = sorted(Z.GRID.glob("layout_*.csv"))
        if args.grid_limit:
            layouts = layouts[: args.grid_limit]
        for f in layouts:
            k = int(f.stem.split("_")[-1])
            lid = f"layout_{k:03d}"
            lj = json.loads((Z.GRID / f"layout_{k:03d}.json").read_text())
            scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
            corr = S.world_corridors(scene)
            cands = []
            for i, row in enumerate(csv.DictReader(open(f))):
                if row["side"] != "beaker_left" or row["calc_pass"] != "True":
                    continue
                st = S.Stance(float(row["x"]), float(row["y"]), math.radians(float(row["heading_deg"])), float(row["q"]))
                if args.grid_voxel == "all":
                    full = S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=maps, overext_frac=1.0)
                else:
                    full = S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=None, overext_frac=1.0)
                    sh_ = S.shoulder_world(st, arm)
                    d_ = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
                    pick_ = S.move_targets(scene, d_)["pick"]
                    _w, vf = S.voxel_terms(pick_, sh_, st, maps, S.approach_bin(d_, st.heading))
                    if vf:
                        full = {**full, "fails": full["fails"] + [vf]}
                cands.append({"row": i, "ratio": full["terms"]["overext"], "fails": full["fails"], "cats": fail_cats(full["fails"]),
                              "camera": full["terms"]["camera"], "load": full["terms"]["load"], "x": st.x, "y": st.y, "heading_deg": float(row["heading_deg"]),
                              "pedestal": st.pedestal})
            grid_scenes[lid] = cands
        n_c = sum(len(v) for v in grid_scenes.values())
        print(f"grid: {len(grid_scenes)} scenes, {n_c} calc-pass candidates scored in {time.perf_counter() - t2:.1f} s", flush=True)
        xs = xstudy(recs, grid_scenes, maps, arm)
        if args.grid_voxel == "all":
            res.update(xs)
        else:
            res["grid_sensitivity_voxel_pick_only"] = xs["grid"]
        res["grid_candidates_scored"] = n_c

    if args.stage in ("all", "dresult"):
        xs = res.get("set_c", {})
        if not xs:
            raise SystemExit("dresult needs the xstudy results first (run --stage xstudy)")
        X = args.x if args.x is not None else float(res["chosen_X"])
        res["chosen_X"] = X
        weights = {}
        info = json.loads((Z.DATA / "setc_sample_info.json").read_text())
        fair = [r for r in recs if Z.is_fair(r)]
        n_s = Counter(r["stratum"] for r in fair)
        for s_, n in n_s.items():
            weights[s_] = info["pool_by_outcome"].get(s_, 0) / max(1, n)
        res["dresult"] = dresult(recs, X, weights, args.maps)
    res["timing_s"] = round(time.perf_counter() - t0, 1)
    OUT.write_text(json.dumps(res, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
