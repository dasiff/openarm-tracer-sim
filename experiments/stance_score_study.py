"""Weight study for the heuristic stance score (design_plan.md section 19; decision rows M487-M501). Offline: no physics simulation.

Stages (run through experiments/run_capped.sh, nice 19; each stage is a separate run):
  rows      build the labelled grid stances (left arm, exact-IK checked) and score every term (sigma 0): data/stance_score/labelled_grid.csv
  analyse   per-term separation (AUC), the holes, the non-negative logistic fit, leave-layouts-out check (5 folds), reliability table
  robust    the chosen weights with worst-case objects within sigma = 1, 2, 3 cm (four corner displacements of both objects)
  timing    full search and neighbourhood re-score on the default layout (10 runs each)

Labels: (B) the neck grid's stances with exact IK: good = calc_pass and ik_exact; bad = the rest of those checked with exact IK.
(A) the 30-layout candidates is counted and reported, but its labels are not used: the two layouts that succeeded in their episodes
have accepted candidates whose full-check records say the pick failed (see the report).
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import stance_score as S  # noqa: E402
from src.task_config import STANCE_SCORE_CFG as C  # noqa: E402

GRID = Path(os.path.expanduser("~/runs/camera_study/neck/grid"))
L30 = Path(os.path.expanduser("~/runs/layouts30_neck"))
DATA = ROOT / "data" / "stance_score"
ARM_JSON = DATA / "arm_model.json"
ROWS_CSV = DATA / "labelled_grid.csv"
RESULTS_JSON = DATA / "study_results.json"

BENCH = S.Box("bench", (0.0, 0.0, 0.90), (2.2, 0.8, 0.06))             # the fixture bench top (top z 0.96; front edge y 0.8)
BEAKER_HALF = (0.035, 0.035, 0.05)                                      # radius 35 mm, height 100 mm
BEAKER_Z = 0.96 + 0.05
HOT_HALF = (0.09, 0.09, 0.034)                                          # layouts30 geometry: half 0.09 m, top z 1.028
HOT_Z = 1.028 - 0.034
FEATURES = ["reach", "elbow+continuity", "approach", "load", "camera"]


def load_arm():
    d = json.loads(ARM_JSON.read_text())
    arm = S.ArmModel(shoulder_base=tuple(d["shoulder_base"]), upper_len=d["upper_len"], fore_len=d["fore_len"],
                     arm_radius_upper=d["arm_radius_upper"], arm_radius_fore=d["arm_radius_fore"], rest_segments=tuple((tuple(a), tuple(b), r) for a, b, r in d["rest_segments"]),
                     cam_base=tuple(d["cam_base"]), base_half=tuple(d["base_half"]), pedestal_slope=d["lift_factor"],
                     hand_len=d["hand_len"])
    return arm


def scene_for(bxy, hxy, shift=(0.0, 0.0)):
    sx, sy = shift
    return S.Scene(beaker=S.Box("beaker", (bxy[0] + sx, bxy[1] + sy, BEAKER_Z), BEAKER_HALF),
                   hotplate=S.Box("hotplate", (hxy[0] + sx, hxy[1] + sy, HOT_Z), HOT_HALF), bench=BENCH, others=())


def tf(v):
    return None if v in ("", None) else (str(v) == "True")


def stage_rows():
    arm = load_arm()
    DATA.mkdir(parents=True, exist_ok=True)
    out_rows = []
    corr_cache, n_rows, n_ik = {}, 0, 0
    t0 = time.time()
    for k in range(110):
        csv_path = GRID / f"layout_{k:03d}.csv"
        lay = json.loads((GRID / f"layout_{k:03d}.json").read_text())
        bxy, hxy = lay["beaker_xy"], lay["hotplate_xy"]
        rows = list(csv.DictReader(open(csv_path)))
        n_rows += len(rows)
        scene = scene_for(bxy, hxy)
        corr = S.world_corridors(scene)
        for i, r in enumerate(rows):
            if r["side"] != "beaker_left" or r["ik_exact"] == "":
                continue
            n_ik += 1
            st = S.Stance(float(r["x"]), float(r["y"]), math.radians(float(r["heading_deg"])), float(r["q"]))
            res = S.score_stance(scene, arm, st, path_in_ok=tf(r["path_in_ok"]), corr=corr)
            good = (r["calc_pass"] == "True" and r["ik_exact"] == "True")
            t = res["terms"]
            out_rows.append({
                "layout": k, "row": i, "label": int(good), "x": st.x, "y": st.y, "heading": st.heading, "pedestal": st.pedestal,
                "spot_type": r["spot_type"], "grid_first_fail": r["first_fail"], "path_in_ok": r["path_in_ok"],
                "hard_fail": int(res["total"] is None), "fails": " | ".join(res["fails"]),
                "reach": t["reach"] if t["reach"] is not None else "", "elbow": t["elbow"] if t["elbow"] is not None else "",
                "continuity": t["continuity"] if t["continuity"] is not None else "",
                "approach": t["approach"] if t["approach"] is not None else "", "load": t["load"],
                "camera": t["camera"], "total": res["total"] if res["total"] is not None else "",
            })
    tmp = ROWS_CSV.with_suffix(".csv.tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)
    tmp.replace(ROWS_CSV)
    print(f"grid rows {n_rows}; left-arm IK-checked rows scored {n_ik} in {time.time() - t0:.1f} s; wrote {ROWS_CSV}")
    counts_30 = count_layouts30()
    print("layouts30:", json.dumps(counts_30))
    (DATA / "layouts30_counts.json").write_text(json.dumps(counts_30, indent=1))


def count_layouts30():
    """(A) counts only: the 30-layout candidates with a full-check record, and the labels they would give."""
    c = {"layouts": 0, "candidates_full_checked": 0, "with_left_solutions": 0, "left_all_ok": 0,
         "layouts_success": 0, "accepted_full_check_fails_but_episode_success": []}
    for lay in sorted(L30.glob("layout_*")):
        if not (lay / "search" / "full_check_solutions.json").exists():
            continue
        c["layouts"] += 1
        f = json.loads((lay / "search" / "full_check_solutions.json").read_text())["candidates"]
        c["candidates_full_checked"] += len(f)
        for num, sols in f.items():
            left = [s for s in sols if s.get("arm") == "left"]
            if left:
                c["with_left_solutions"] += 1
                if all(s.get("ok") for s in left):
                    c["left_all_ok"] += 1
        res = json.loads((lay / "result.json").read_text())
        if res.get("outcome") == "SUCCESS":
            c["layouts_success"] += 1
            acc = json.loads((lay / "search" / "candidates_list.json").read_text())["accepted"]
            sols = f.get(str(acc), [])
            left_ok = bool(sols) and all(s.get("ok") for s in sols if s.get("arm") == "left")
            if not left_ok:
                c["accepted_full_check_fails_but_episode_success"].append(lay.name)
    return c


def load_rows():
    rows = list(csv.DictReader(open(ROWS_CSV)))
    for r in rows:
        r["layout"] = int(r["layout"]); r["label"] = int(r["label"]); r["hard_fail"] = int(r["hard_fail"])
        for k in ("x", "y", "heading", "pedestal"):
            r[k] = float(r[k])
        for k in ("reach", "elbow", "continuity", "approach", "load", "camera", "total"):
            r[k] = float(r[k]) if r[k] != "" else float("nan")
        r["elbow+continuity"] = r["elbow"] + r["continuity"]
    return rows


def ok_rows(rows):
    return [r for r in rows if r["hard_fail"] == 0 and not math.isnan(r["camera"])]


def auc_cost(cost_good, cost_bad):
    """P(cost of a good stance < cost of a bad one), ties as half (a cost: lower is better)."""
    g, b = np.asarray(cost_good), np.asarray(cost_bad)
    if len(g) == 0 or len(b) == 0:
        return float("nan")
    diff = b[None, :] - g[:, None]
    return float(((diff > 0).sum() + 0.5 * (diff == 0).sum()) / (len(g) * len(b)))


def feats(rows):
    return np.array([[r[f] if f != "elbow+continuity" else r["elbow+continuity"] for f in FEATURES] for r in rows], float)


def fit_logistic(X, y, bounded=True):
    """Balanced logistic regression on costs: P(good) = sigmoid(b - w.x); w >= 0 when bounded (a cost may never make a stance better).
    A feature that is constant over the rows gets weight 0 (not identifiable; it cannot separate anything)."""
    X = np.asarray(X, float)
    y = np.asarray(y, float)
    varying = X.std(axis=0) > 0
    if not varying.all():
        sub = fit_logistic(X[:, varying], y, bounded)
        w_full = np.zeros(X.shape[1])
        w_full[varying] = sub["w"]
        return {"b": sub["b"], "w": w_full, "nll": sub["nll"], "ok": sub["ok"], "constant": (~varying).tolist()}
    scale = X.std(axis=0)
    scale[scale == 0] = 1.0
    Xs = X / scale
    n1, n0 = y.sum(), len(y) - y.sum()
    sw = np.where(y == 1, 0.5 / n1, 0.5 / n0)

    ridge = 0.0 if bounded else 1e-3      # the unconstrained diagnostic gets a tiny ridge (separable data have no finite minimum otherwise)

    def nll(p):
        z = p[0] - Xs @ p[1:]
        ll = y * (-np.logaddexp(0, -z)) + (1 - y) * (-np.logaddexp(0, z))
        return -np.sum(sw * ll) + ridge * np.sum(p[1:] ** 2)

    p0 = np.zeros(1 + X.shape[1])
    p0[0] = math.log(n1 / n0) if n1 > 0 and n0 > 0 else 0.0
    if bounded:
        res = minimize(nll, p0, method="L-BFGS-B", bounds=[(None, None)] + [(0.0, None)] * X.shape[1])
    else:
        res = minimize(nll, p0, method="BFGS")
    b = float(res.x[0])
    w_raw = res.x[1:] / scale
    return {"b": b, "w": w_raw, "nll": float(res.fun), "ok": bool(res.success)}


def unconstrained_from(X, y, start):
    """The unconstrained negative log-likelihood (balanced, ridge 1e-3) minimised from the constrained solution; returns the weights (raw units)."""
    X = np.asarray(X, float)
    y = np.asarray(y, float)
    v = X.std(axis=0) > 0
    scale = X[:, v].std(axis=0)
    Xs = X[:, v] / scale
    n1, n0 = y.sum(), len(y) - y.sum()
    sw = np.where(y == 1, 0.5 / n1, 0.5 / n0)

    def nll(p):
        z = p[0] - Xs @ p[1:]
        ll = y * (-np.logaddexp(0, -z)) + (1 - y) * (-np.logaddexp(0, z))
        return -np.sum(sw * ll) + 1e-3 * np.sum(p[1:] ** 2)
    p0 = np.concatenate([[start["b"]], start["w"][v] * scale])
    r = minimize(nll, p0, method="L-BFGS-B")
    w = np.zeros(X.shape[1])
    w[v] = r.x[1:] / scale
    return w


def sigmoid(z):
    return 1.0 / (1.0 + np.exp(-z))


def top_choice_success(rows, weights_fn):
    """Per layout: the labelled ok stance with the lowest cost is good? Returns (successes, layouts_with_a_good, details)."""
    by_layout = {}
    for r in rows:
        by_layout.setdefault(r["layout"], []).append(r)
    succ, eligible = 0, 0
    detail = {}
    for k, rs in by_layout.items():
        if not any(r["label"] == 1 for r in rs):
            continue
        eligible += 1
        cost = weights_fn(rs)
        top = rs[int(np.argmin(cost))]
        succ += top["label"]
        detail[k] = top["label"]
    return succ, eligible, detail


def stage_analyse():
    rows = load_rows()
    ok = ok_rows(rows)
    res = {}
    res["counts"] = {"labelled_rows": len(rows), "good": sum(r["label"] for r in rows), "bad": sum(1 - r["label"] for r in rows),
                     "layouts": len({r["layout"] for r in rows}), "hard_fail_rule_good": sum(r["label"] for r in rows if r["hard_fail"]),
                     "hard_fail_rule_bad": sum(1 - r["label"] for r in rows if r["hard_fail"]),
                     "ok_rows": len(ok), "ok_good": sum(r["label"] for r in ok), "ok_bad": sum(1 - r["label"] for r in ok)}
    g = [r for r in ok if r["label"] == 1]
    b = [r for r in ok if r["label"] == 0]
    sep = {}
    for f in FEATURES:
        sep[f] = {"auc": auc_cost([r[f] for r in g], [r[f] for r in b]),
                  "good_median": float(np.median([r[f] for r in g])) if g else float("nan"),
                  "bad_median": float(np.median([r[f] for r in b])) if b else float("nan")}
    res["separation"] = sep
    # the holes: bad stances that pass the rules and rank in the best quarter of their layout by the equal-weight total
    holes = {}
    byl = {}
    for r in ok:
        byl.setdefault(r["layout"], []).append(r)
    for k, rs in byl.items():
        tot = np.array([sum(r[f] for f in FEATURES) for r in rs])
        cut = np.quantile(tot, 0.25)
        for r, t in zip(rs, tot):
            if r["label"] == 0 and t <= cut:
                key = r["grid_first_fail"] or "exact IK failed (calculated checks passed)"
                holes[key] = holes.get(key, 0) + 1
    res["holes_bad_in_best_quarter"] = dict(sorted(holes.items(), key=lambda kv: -kv[1]))
    X = feats(ok)
    y = np.array([r["label"] for r in ok])
    # the sign check: the unconstrained optimum, started from the constrained one (a free start at zero does not converge: the
    # first-order terms vanish on this data); the search runs over the varying features only
    full = fit_logistic(X, y, bounded=True)
    unb_w = unconstrained_from(X, y, full)
    res["unconstrained_weights"] = dict(zip(FEATURES, [round(float(v), 4) for v in unb_w]))
    res["unconstrained_negative"] = [f for f, v in zip(FEATURES, unb_w) if v < -1e-6]
    res["constant_features"] = [f for f, sd in zip(FEATURES, X.std(axis=0)) if sd == 0]
    wn = full["w"] / full["w"][0] if full["w"][0] > 0 else np.full(len(full["w"]), np.nan)
    res["learned_weights_raw"] = dict(zip(FEATURES, [float(v) for v in full["w"]]))
    res["learned_weights_norm_reach1"] = dict(zip(FEATURES, [float(v) for v in wn]))
    res["learned_bias"] = full["b"]
    # five folds of layouts (rotations): fit on 4/5, test on 1/5
    layouts = sorted({r["layout"] for r in ok})
    rng = np.random.default_rng(0)
    perm = list(rng.permutation(layouts))
    folds = [set(perm[i::5]) for i in range(5)]
    fold_rows = []
    cv_learned, cv_equal, cv_elig, pred, act = 0, 0, 0, [], []
    per_fold_w = []
    for fi, test_set in enumerate(folds):
        tr = [r for r in ok if r["layout"] not in test_set]
        te = [r for r in ok if r["layout"] in test_set]
        f = fit_logistic(feats(tr), np.array([r["label"] for r in tr]), bounded=True)
        per_fold_w.append(f["w"] / f["w"][0] if f["w"][0] > 0 else np.full(len(f["w"]), np.nan))
        wl = f["w"]
        s_l, e_l, _ = top_choice_success(te, lambda rs: feats(rs) @ wl)
        s_e, e_e, _ = top_choice_success(te, lambda rs: feats(rs).sum(axis=1))
        cv_learned += s_l
        cv_equal += s_e
        cv_elig += e_l
        pz = f["b"] - feats(te) @ wl
        pred += list(sigmoid(pz))
        act += [r["label"] for r in te]
        fold_rows.append({"fold": fi, "test_layouts": len(test_set), "eligible": e_l, "learned_success": s_l, "equal_success": s_e})
    res["cv_folds"] = fold_rows
    res["cv_learned_top_success"] = cv_learned / cv_elig if cv_elig else float("nan")
    res["cv_equal_top_success"] = cv_equal / cv_elig if cv_elig else float("nan")
    res["cv_eligible_layouts"] = cv_elig
    pw = np.array(per_fold_w)
    res["cv_weights_norm_reach1"] = {f: {"mean": float(np.nanmean(pw[:, i])), "min": float(np.nanmin(pw[:, i])), "max": float(np.nanmax(pw[:, i])),
                                         "folds_with_reach_zero": int(np.isnan(pw[:, i]).sum())} for i, f in enumerate(FEATURES)}
    bins = np.linspace(0, 1, 6)
    rel = []
    pred, act = np.array(pred), np.array(act)
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = (pred >= lo) & (pred < hi if hi < 1 else pred <= hi)
        rel.append({"bin": f"{lo:.1f}-{hi:.1f}", "n": int(m.sum()), "mean_predicted": float(pred[m].mean()) if m.any() else None,
                    "actual_good_rate": float(act[m].mean()) if m.any() else None})
    res["reliability"] = rel
    # per-term separation within each fold is not needed; keep the summary
    use_learned = res["cv_learned_top_success"] - res["cv_equal_top_success"] > 0.03
    res["recommended"] = "learned" if use_learned else "equal (learned within 3 points or below)"
    res["chosen_for_robustness"] = "learned" if use_learned else "equal"
    RESULTS_JSON.write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: res[k] for k in ("counts", "cv_learned_top_success", "cv_equal_top_success", "cv_eligible_layouts",
                                          "unconstrained_negative", "recommended")}, indent=1, default=float))


def worst_terms(scene, arm, st, path_in_ok, sigma, corr_fn):
    """Worst case within sigma: both objects moved to each of the four corners (+-sigma in x and y); the worst of each term."""
    if sigma <= 0:
        r = S.score_stance(scene, arm, st, path_in_ok=path_in_ok, corr=corr_fn(scene))
        return r
    worst, fails = None, []
    for sx in (-sigma, sigma):
        for sy in (-sigma, sigma):
            sc = scene_shift(scene, sx, sy)
            r = S.score_stance(sc, arm, st, path_in_ok=path_in_ok, corr=corr_fn(sc))
            if r["total"] is None:
                fails += r["fails"]
                continue
            if worst is None:
                worst = {"total": 0.0, "terms": {k: 0.0 for k in ("reach", "elbow", "continuity", "approach", "load", "camera")}}
            for k in worst["terms"]:
                worst["terms"][k] = max(worst["terms"][k], r["terms"][k])
    if worst is None or fails:
        return {"total": None, "fails": fails or ["all corners fail"], "terms": {}}
    worst["total"] = sum(worst["terms"].values())
    return {"total": worst["total"], "fails": [], "terms": worst["terms"]}


def scene_shift(scene, sx, sy):
    b, h = scene.beaker, scene.hotplate
    nb = S.Box(b.name, (b.centre[0] + sx, b.centre[1] + sy, b.centre[2]), b.half)
    nh = S.Box(h.name, (h.centre[0] + sx, h.centre[1] + sy, h.centre[2]), h.half)
    return S.Scene(beaker=nb, hotplate=nh, bench=scene.bench, others=scene.others)


def stage_robust():
    arm = load_arm()
    res_main = json.loads(RESULTS_JSON.read_text())
    wd = res_main["learned_weights_raw"] if res_main["chosen_for_robustness"] == "learned" else {f: 1.0 for f in FEATURES}
    w = np.array([wd[f] for f in FEATURES])
    rows = load_rows()
    by = {}
    for r in rows:
        by.setdefault(r["layout"], []).append(r)
    out = {"weights_used": dict(zip(FEATURES, [float(v) for v in w])), "source": res_main["chosen_for_robustness"]}
    for sigma in (0.0, 0.01, 0.02, 0.03):
        succ, elig = 0, 0
        for k, rs in by.items():
            if not any(r["label"] == 1 for r in rs):
                continue
            scene = scene_for(json.loads((GRID / f"layout_{k:03d}.json").read_text())["beaker_xy"],
                              json.loads((GRID / f"layout_{k:03d}.json").read_text())["hotplate_xy"])
            corr_cache = {}

            def corr_fn(sc, cc=corr_cache):
                key = (round(sc.beaker.centre[0], 6), round(sc.beaker.centre[1], 6))
                if key not in cc:
                    cc[key] = S.world_corridors(sc)
                return cc[key]
            best, best_cost, best_label = None, None, None
            for r in rs:
                st = S.Stance(r["x"], r["y"], r["heading"], r["pedestal"])
                res = worst_terms(scene, arm, st, tf(r["path_in_ok"]), sigma, corr_fn)
                if res["total"] is None:
                    continue
                t = res["terms"]
                cost = (w[0] * t["reach"] + w[1] * (t["elbow"] + t["continuity"]) + w[2] * t["approach"] + w[3] * t["load"] + w[4] * t["camera"])
                if best_cost is None or cost < best_cost:
                    best_cost, best_label = cost, r["label"]
            if best_cost is None:
                continue
            elig += 1
            succ += best_label
        out[f"sigma_{int(round(sigma * 100))}cm"] = {"top_choice_good": succ, "layouts": elig,
                                                    "share": (succ / elig) if elig else None}
        print(f"sigma {sigma * 100:.0f} cm: top choice good in {succ} of {elig} layouts")
    (DATA / "robustness.json").write_text(json.dumps(out, indent=1))


def stage_timing():
    arm = load_arm()
    scene = scene_for([1.0, 0.66], [0.8, 0.66])
    corr = S.world_corridors(scene)
    spots = [(x, y) for x in np.arange(0.6, 1.41, 0.05) for y in np.arange(0.85, 1.26, 0.05)]
    headings = [math.radians(-90.0 + d) for d in range(-20, 21, 5)]
    full_t, nb_t, n_spots = [], [], len(spots)
    best = None
    for _ in range(10):
        t0 = time.perf_counter()
        res = S.search(scene, arm, spots, headings, keep=C["search_keep_best"])
        full_t.append(time.perf_counter() - t0)
        if res:
            best = res[0]
    for _ in range(10):
        t0 = time.perf_counter()
        if best is not None:
            S.rescore_neighbourhood(scene, arm, S.Stance(best["x"], best["y"], best["heading"], best["pedestal"]))
        nb_t.append(time.perf_counter() - t0)
    out = {"layout": "default (beaker (1.00, 0.66), hotplate (0.80, 0.66))", "base_spots": n_spots, "headings": len(headings),
           "pedestal_grid": int(round(0.418 / C["pedestal_step_m"])) + 1, "keep_best": C["search_keep_best"], "runs": 10,
           "full_search_mean_s": float(np.mean(full_t)), "full_search_max_s": float(np.max(full_t)),
           "rescore_mean_s": float(np.mean(nb_t)), "rescore_max_s": float(np.max(nb_t)),
           "best_total": None if best is None else best["total"]}
    (DATA / "timing.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("stage", choices=["rows", "analyse", "robust", "timing"])
    a = ap.parse_args()
    {"rows": stage_rows, "analyse": stage_analyse, "robust": stage_robust, "timing": stage_timing}[a.stage]()


if __name__ == "__main__":
    main()
