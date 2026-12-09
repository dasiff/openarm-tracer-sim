"""Follow-up 2 (2026-12-09, David's answers): the same set C (898 labelled stances, data/stance_score/setc_labels) scored with the corrected
score: corridor (M512: target excluded, sideways/up widened by hand + sigma + margin, 10 mm toward the bench top), hand half-width 0.04137 m
(M514: half the open fingertip span), no reach floor (M511: reach is a soft cost; only the max reach is hard, M507), and the voxel term
(M513: every voxel within voxel_sigma_m of each target reachable in the target's approach bin). The approach rule is ON.

Labels cover the PICK only (the place check was not run). The tests therefore use the PICK targets only (pre_grasp, grasp, lift) for every
term and hard fail; load and the place targets are not tested (no place labels). Camera and base room are stance-level and are kept.

Stages: analyse (default). Writes data/stance_score/followup2_results.json (the old setc_results.json is left as it was).
Run through experiments/run_capped.sh with the venv python from the repository root.
"""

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
import stance_score_setc as Z  # noqa: E402  (labels, candidate rule, IK classification helpers)
import stance_score_study as ST  # noqa: E402
from src import stance_score as S  # noqa: E402
from src.reach_map import load_map  # noqa: E402
from src.task_config import STANCE_SCORE_CFG as C  # noqa: E402

OUT = ROOT / "data" / "stance_score" / "followup2_results.json"
MAPDIR = ROOT / "data" / "reach_map"
TARGETS = Z.TARGETS


def load_maps():
    """The 12 approach-bin reach maps (left arm), as VoxelMap (M513)."""
    maps = {}
    for k in range(12):
        _rm, reached, grid, _info = load_map(MAPDIR / f"left_bin{k}.npz", voxels=True)
        maps[k] = S.VoxelMap(reached=reached, origin=tuple(float(v) for v in grid["origin"]), voxel=float(grid["voxel"]))
    return maps


def fail_cats(fails):
    """The rule families of a stance's hard fails."""
    cats = set()
    for f in fails:
        if f.startswith("reach:"):
            cats.add("reach_max")
        elif f.startswith("elbow"):
            cats.add("elbow")
        elif f.startswith("approach"):
            cats.add("approach")
        elif f.startswith("camera"):
            cats.add("camera")
        elif f.startswith("voxel"):
            cats.add("voxel")
        elif f.startswith("base room"):
            cats.add("base_room")
        else:
            cats.add("other:" + f[:30])
    return cats


def kind_of(rec):
    """Set C kind: good, the first failing calculated check, or the exact IK failure."""
    if rec["good"]:
        return "good"
    if rec["failing_checks"]:
        return "first:" + rec["failing_checks"][0]
    if rec["ik_ok"] is False:
        return "ik"
    return "other"


def weighted_auc(g, wg, b, wb):
    return Z.weighted_auc(g, wg, b, wb)


def auc_and_catches(name, value, recs, weights, goods_thr_pct=90):
    """Per-term AUC (goods vs bads, weighted by weights[rec]) and the catches by kind at the 90th percentile of the good stances."""
    gv = [(value(r), weights(r)) for r in recs if r["good"] and value(r) is not None]
    bv = [(value(r), weights(r)) for r in recs if not r["good"] and value(r) is not None]
    auc = weighted_auc([a for a, _ in gv], [b for _, b in gv], [a for a, _ in bv], [b for _, b in bv]) if gv and bv else float("nan")
    thr = float(np.percentile([a for a, _ in gv], goods_thr_pct)) if gv else float("nan")
    caught, rejected = Counter(), 0
    for r in recs:
        v = value(r)
        hit = (v is None) or (v > thr)
        if r["good"]:
            rejected += int(hit)
        elif hit:
            caught[kind_of(r)] += 1
    return {"auc": auc, "threshold_p90_good": thr, "good_rejected": rejected,
            "good_total": sum(1 for r in recs if r["good"]), "catches_by_kind": dict(caught)}


def hard_rule(name, cat, recs):
    """A hard fail family: the good stances it rejects, and the bad stances it catches by kind."""
    good_rej = sum(1 for r in recs if r["good"] and cat in r["cats"])
    caught = Counter(kind_of(r) for r in recs if (not r["good"]) and cat in r["cats"])
    return {"good_rejected": good_rej, "catches_by_kind": dict(caught)}


def top_choice(recs, cost, is_cand):
    """Per layout (with at least one candidate and at least one good candidate): is the lowest-cost candidate good? Returns the counts,
    the random-pick expectation (mean over those layouts of the good share), and the base rate (the good share of all their candidates)."""
    by = defaultdict(list)
    for r in recs:
        if is_cand(r):
            c = cost(r)
            if c is not None:
                by[r["layout"]].append((c, r))
    n_lay, top_good, rand, cand_n, cand_good = 0, 0, [], 0, 0
    for lid, lst in by.items():
        goods = [x for x in lst if x[1]["good"]]
        if not goods:
            continue
        n_lay += 1
        best = min(lst, key=lambda x: x[0])
        top_good += int(best[1]["good"])
        rand.append(len(goods) / len(lst))
        cand_n += len(lst)
        cand_good += len(goods)
    return {"layouts": n_lay, "top_is_good": top_good, "top_share": top_good / max(1, n_lay),
            "random_expectation": float(np.mean(rand)) if rand else float("nan"),
            "base_rate_good_among_candidates": cand_good / max(1, cand_n), "candidates_in_those_layouts": cand_n}


def classify_position(recs, best_by_kind, p95):
    """The IK failure classes of the earlier analysis (same rules): POSITION, ARM CONFIGURATION, SOLVER, UNCLASSIFIED."""
    out = {}
    for r in recs:
        if not (r["quick_pass"] and r["ik_ok"] is False and not r["good"]):
            continue
        t = (r.get("ik_fail") or {}).get("target")
        g = r["geometry"].get(t) if t in r["geometry"] else None
        clo = (r.get("ik_fail") or {}).get("closest") or {}
        if r.get("ik_ok_20x"):
            c = "SOLVER"
        elif (g is not None and Z.rule_hit(g, best_by_kind["frac"])) or (g is not None and Z.rule_hit(g, best_by_kind["height"])) \
                or (g is not None and Z.rule_hit(g, best_by_kind["bearing"])) or (clo and clo.get("position_reachable") is False):
            c = "POSITION"
        elif (clo and clo.get("closest_at_limit")) or (g is not None and g["approach_deg"] > p95.get(t, float("inf"))):
            c = "ARM CONFIGURATION"
        else:
            c = "UNCLASSIFIED"
        out[(r["layout"], r["row"], r["set"])] = (c, t)
    return out


def main():
    t0 = time.perf_counter()
    arm = ST.load_arm()
    recs = Z.load_labels()
    maps = load_maps()
    print(f"loaded {len(recs)} labelled stances and 12 maps in {time.perf_counter() - t0:.1f} s", flush=True)
    info = json.loads((Z.DATA / "setc_sample_info.json").read_text())
    pool = info["pool_by_outcome"]
    fair = [r for r in recs if Z.is_fair(r)]
    stratum_n = Counter(r["stratum"] for r in fair)
    wt = {r["stratum"]: pool.get(r["stratum"], 0) / max(1, stratum_n[r["stratum"]]) for r in fair}
    scenes, n_done = {}, 0
    t1 = time.perf_counter()
    margin, full = C["arm_world_margin_m"], C["clearance_full_cost_m"]
    for r in recs:
        lid = r["layout"]
        if lid not in scenes:
            k = int(str(lid).split("_")[-1])
            lj = json.loads((Z.GRID / f"layout_{k:03d}.json").read_text())
            scenes[lid] = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        scene = scenes[lid]
        st = S.Stance(r["x"], r["y"], math.radians(r["heading_deg"]), r["q"])
        sc = S.score_stance(scene, arm, st, path_in_ok=r["path_in_ok"], approach_required=True, reach_maps=maps)
        sh = S.shoulder_world(st, arm)
        d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
        pick = S.move_targets(scene, d)["pick"]
        obstacles = [scene.bench, *scene.others]
        corr = S.world_corridors(scene)
        # reach (soft cost; max reach hard), elbow, continuity, approach (pick corridor), voxel (pick targets, robot-side bin)
        _sc_, reach_costs, rfail = S.reach_terms(sh, pick, arm)
        reach_pick = float(sum(reach_costs)) if math.isfinite(sum(reach_costs)) else None
        ecost, masks, efail = S.elbow_terms(sh, pick, arm, obstacles)
        cont = S.continuity_cost(masks) if masks is not None and efail is None else None
        ch = corr["pick_choice"]
        appr_cost = None if ch is None else S.clearance_cost(float(corr["pick_clearance"][ch]), margin, full)
        afail = None if ch is not None else "approach: no clear pick angle"
        kd = S.approach_bin(d, st.heading)
        vshare, vfail = S.voxel_terms(pick, sh, st, maps, kd)
        cam = sc["terms"]["camera"]
        base = [f for f in sc["fails"] if f.startswith("base room")]
        cam_fail = [f for f in sc["fails"] if f.startswith("camera")]
        fails_pick = [f for f in (rfail, efail, afail, vfail, *base, *cam_fail) if f]
        r["_p"] = {"reach": reach_pick, "elbow+continuity": None if ecost is None or cont is None else ecost + cont,
                   "approach": appr_cost, "camera": cam, "voxel": vshare, "fails": fails_pick}
        r["_sc"] = sc
        r["cats"] = fail_cats(fails_pick)
        r["_place_only_fail"] = bool(sc["fails"]) and not fails_pick and any(
            any(n in f for n in ("above", "set_down", "release_retreat")) for f in sc["fails"])
        r["kind"] = kind_of(r)
        r["_total_i"] = None
        if not fails_pick and reach_pick is not None and r["_p"]["elbow+continuity"] is not None and appr_cost is not None:
            r["_total_i"] = reach_pick + r["_p"]["elbow+continuity"] + appr_cost + cam
        n_done += 1
    print(f"scored {n_done} stances (pick targets) in {time.perf_counter() - t1:.1f} s", flush=True)

    res = {"records": len(recs), "fair_new": len(fair), "good": sum(r["good"] for r in recs),
           "bad": sum(not r["good"] for r in recs), "kinds": dict(Counter(r["kind"] for r in recs))}

    # ---- corridor (M512): clear angles and the binding obstacle per layout, and the good stances it rejects
    corr_rows = []
    for lid, scene in scenes.items():
        c = S.world_corridors(scene)
        corr_rows.append({"layout": lid, "pick_clear_angles": int(c["pick_clear"].sum()), "place_clear_angles": int(c["place_clear"].sum()),
                          "pick_best_clearance_m": float(c["pick_clearance"].max()), "place_best_clearance_m": float(c["place_clearance"].max())})
    res["corridor"] = {"layouts": len(corr_rows), "layouts_with_no_pick_corridor": sum(x["pick_clear_angles"] == 0 for x in corr_rows),
                       "layouts_with_no_place_corridor": sum(x["place_clear_angles"] == 0 for x in corr_rows),
                       "good_rejected_by_approach": sum(1 for r in recs if r["good"] and "approach" in r["cats"]),
                       "min_pick_best_clearance_m": min(x["pick_best_clearance_m"] for x in corr_rows),
                       "min_place_best_clearance_m": min(x["place_best_clearance_m"] for x in corr_rows),
                       "pick_clear_angles_min_median_max": [min(x["pick_clear_angles"] for x in corr_rows),
                                                            float(np.median([x["pick_clear_angles"] for x in corr_rows])),
                                                            max(x["pick_clear_angles"] for x in corr_rows)]}

    # ---- approach bin for the voxel term, on the pick targets (all 898): pass = every voxel within sigma of every pick target reachable
    bin_tab = {}
    for label, pick_bin in (("robot_side_d", "d"), ("corridor_chosen", "corr"), ("any_bin", "any")):
        cnt = Counter()
        for r in recs:
            scene = scenes[r["layout"]]
            st = S.Stance(r["x"], r["y"], math.radians(r["heading_deg"]), r["q"])
            sh = S.shoulder_world(st, arm)
            d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
            pick = S.move_targets(scene, d)["pick"]
            corr = S.world_corridors(scene)
            if pick_bin == "d":
                bins = [S.approach_bin(d, st.heading)]
            elif pick_bin == "corr":
                ch = corr["pick_choice"]
                if ch is None:
                    bins = []
                else:
                    a = math.radians(float(corr["angles"][ch]))
                    bins = [S.approach_bin(-np.array([math.cos(a), math.sin(a)]), st.heading)]
            else:
                bins = list(range(12))
            ok = any(all(S.voxel_unreachable_share(S.shoulder_frame(p, st, sh), maps[b], C["voxel_sigma_m"]) == 0.0 for _n, p in pick) for b in bins)
            cnt[("good" if r["good"] else "bad") + ("_pass" if ok else "_fail")] += 1
        bin_tab[label] = dict(cnt)
    res["bin_choice_pick_targets"] = bin_tab

    # ---- hard families (all 898)
    res["hard_rules"] = {cat: hard_rule(cat, cat, recs) for cat in ("reach_max", "elbow", "approach", "camera", "voxel", "base_room")}
    res["hard_rules"]["any_fail"] = {"good_rejected": sum(1 for r in recs if r["good"] and r["cats"]),
                                     "catches_by_kind": dict(Counter(r["kind"] for r in recs if (not r["good"]) and r["cats"]))}
    res["good_rejected_only_by_place_targets"] = sum(1 for r in recs if r["good"] and r["_place_only_fail"])

    # ---- per-term separation (all 898 unweighted; the 327 new stances weighted by stratum, the valid estimator)
    cand_rule = Z.search_candidate(recs)
    best = cand_rule["best_overall"]["rule_tuple"]

    def term(name):
        def f(r):
            if name == "ik_candidate":
                return Z.candidate_cost(r, best)
            return r["_p"][name]
        return f

    names = ["reach", "elbow+continuity", "approach", "camera", "voxel", "ik_candidate"]
    per_term = {}
    for name in names:
        f = term(name)
        all_unw = auc_and_catches(name, f, recs, lambda r: 1.0)
        new_w = auc_and_catches(name, f, fair, lambda r: wt[r["stratum"]])
        per_term[name] = {"auc_new_weighted": new_w["auc"], "auc_all_898_unweighted": all_unw["auc"],
                          "good_rejected_p90": all_unw["good_rejected"], "good_total": all_unw["good_total"],
                          "catches_by_kind_p90": all_unw["catches_by_kind"], "threshold_p90_good": all_unw["threshold_p90_good"]}
    res["per_term"] = per_term
    res["candidate_rule_used_as_comparator"] = cand_rule["best_overall"]["rule"]
    strong = [n for n in names if per_term[n]["auc_new_weighted"] == per_term[n]["auc_new_weighted"] and per_term[n]["auc_new_weighted"] > 0.65]
    res["terms_auc_over_065_new_weighted"] = strong
    res["refit_weights"] = "run" if len(strong) >= 3 else f"skipped: {len(strong)} term(s) with AUC above 0.65 ({', '.join(strong) or 'none'})"

    # ---- top choice: (i) every term and every hard fail; (ii) camera + voxel + base room only
    def total_i(r):
        return r["_total_i"]

    def cand_i(r):
        return r["_total_i"] is not None

    def cost_ii(r):
        return r["_p"]["camera"]

    def cand_ii(r):
        return not (r["cats"] & {"camera", "voxel", "base_room"}) and r["_p"]["camera"] is not None

    res["top_choice_i_all_terms"] = top_choice(recs, total_i, cand_i)
    res["top_choice_ii_camera_voxel_baseroom"] = top_choice(recs, cost_ii, cand_ii)

    # ---- position failures (107 in the earlier analysis: the same classes, now on the corrected records)
    p95 = {}
    good_quick = [r for r in recs if r["quick_pass"] and r["good"]]
    for name in TARGETS:
        gv = [r["geometry"][name]["approach_deg"] for r in good_quick]
        p95[name] = float(np.percentile(gv, 95)) if gv else float("inf")
    classes = classify_position(recs, best_by_kind={k: v["rule_tuple"] for k, v in cand_rule["best_per_kind"].items()}, p95=p95)
    counts = Counter(c for c, _t in classes.values())
    pos = [(key, t) for key, (c, t) in classes.items() if c == "POSITION"]
    res["ik_failure_classes"] = dict(counts)
    pos_geo = []
    for key, t in pos:
        rr = next(r for r in recs if (r["layout"], r["row"], r["set"]) == key)
        pos_geo.append({"target": t, **{k: rr["geometry"][t][k] for k in ("frac", "height", "bearing_deg")}})
    good_geo = [{"target": "grasp", **{k: r["geometry"]["grasp"][k] for k in ("frac", "height", "bearing_deg")}} for r in good_quick]
    pos_grasp = [x for x in pos_geo if x["target"] == "grasp"]

    def hist(vals, edges):
        return np.histogram(np.asarray(vals, float), bins=edges)[0].tolist()

    edges = {"frac": np.round(np.arange(0.5, 1.31, 0.1), 2).tolist(), "height": np.round(np.arange(-0.8, 0.41, 0.1), 2).tolist(),
             "abs_bearing_deg": [0, 30, 60, 90, 120, 150, 180]}
    feats = {"frac": ("frac", lambda x: x), "height": ("height", lambda x: x), "abs_bearing_deg": ("bearing_deg", lambda x: abs(x))}
    sep = {}
    for fname, (key, fn) in feats.items():
        gv = [fn(x[key]) for x in good_geo]
        pv = [fn(x[key]) for x in pos_geo]
        pg = [fn(x[key]) for x in pos_grasp]
        auc_all = weighted_auc(gv, [1.0] * len(gv), pv, [1.0] * len(pv)) if gv and pv else float("nan")
        auc_grasp = weighted_auc(gv, [1.0] * len(gv), pg, [1.0] * len(pg)) if gv and pg else float("nan")
        sep[fname] = {"auc_good_vs_position_all": auc_all, "auc_good_vs_position_grasp": auc_grasp,
                      "hist_good": hist(gv, edges[fname]), "hist_position_all": hist(pv, edges[fname]),
                      "bins": edges[fname]}
    res["position"] = {"count": len(pos_geo), "by_target": dict(Counter(x["target"] for x in pos_geo)),
                       "good_grasp_count": len(good_geo), "separation": sep,
                       "best_feature": max(sep, key=lambda f: abs(sep[f]["auc_good_vs_position_all"] - 0.5))}

    # ---- holes: the 9 holes of the earlier analysis under the corrected score, and the holes as they now rank
    old = json.loads(Z.RESULTS.read_text())["holes"]["rows"]
    byk = {(r["layout"], r["row"], r["set"]): r for r in recs}
    hole_old = []
    for h in old:
        lay = h["layout"] if isinstance(h["layout"], str) else f"layout_{int(h['layout']):03d}"
        key = (lay, int(h["row"]), "B")
        rr = byk.get(key)
        if rr is None:
            continue
        hole_old.append({"layout": key[0], "row": key[1], "voxel_fail": "voxel" in rr["cats"], "cats": sorted(rr["cats"]),
                         "candidate_i": rr["_total_i"] is not None, "total_i": rr["_total_i"]})
    res["holes_old_nine"] = {"count": len(hole_old), "voxel_caught": sum(h["voxel_fail"] for h in hole_old),
                             "caught_by_any_hard_fail": sum(bool(h["cats"]) for h in hole_old), "rows": hole_old}
    new_holes = []
    by_layout = defaultdict(list)
    for r in recs:
        if r["_total_i"] is not None:
            by_layout[r["layout"]].append(r)
    for lid, lst in by_layout.items():
        lst.sort(key=lambda r: r["_total_i"])
        quarter = math.ceil(len(lst) / 4)
        for r in lst[:quarter]:
            if r["set"] == "B" and (not r["good"]) and r["quick_pass"] and not r["failing_checks"] and r["ik_ok"] is False:
                new_holes.append({"layout": lid, "row": r["row"], "total": r["_total_i"]})
    res["holes_new_ranking"] = {"count": len(new_holes), "rows": new_holes[:40]}

    res["timing_s"] = {"total": round(time.perf_counter() - t0, 1)}
    OUT.write_text(json.dumps(res, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print(json.dumps({k: v for k, v in res.items() if k not in ("holes_old_nine", "holes_new_ranking", "corridor")}, indent=1, default=str)[:9000], flush=True)
    print("corridor", json.dumps(res["corridor"], default=str), flush=True)
    print("holes_old_nine", res["holes_old_nine"]["count"], "voxel_caught", res["holes_old_nine"]["voxel_caught"], flush=True)
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
