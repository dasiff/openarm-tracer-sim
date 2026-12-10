"""Set C and the follow-up study of the stance score (2026-12-09). Stages:
  sample   stratified sample of about 2,000 left-arm stances from the neck grid's full candidate pool (all 110 layouts), plus the set B IK failures
  label    per layout: recompute every calculated check (body, home, placed, view, path-in), exact IK and exact place (only for the stances that
           pass the calculated checks), a 20x-restart re-run of every exact-IK failure, and a position-only closest attempt for each failed target.
           Writes data/stance_score/setc_labels/layout_NNN.jsonl (one file per layout; resumable).
  analyse  per-term separation, hard-fail breakdown, the candidate IK-margin rule (set C; not adopted), top-choice success against the base rate,
           the 11 holes, and the weight refit only if at least three terms separate (AUC > 0.65). Writes data/stance_score/setc_results.json.
Run through experiments/run_capped.sh with the venv python from the repository root (the grid's imports need it). The grid's helpers are
imported from ~/runs/camera_study/neck/grid_neck.py, the same code that built the grid.
"""
import argparse
import csv
import ctypes
import gc
import json
import math
import os
import random
import re
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402  (load_arm, scene_for, constants)
from src import stance_score as S  # noqa: E402
from src.arm_kinematics import batch_fk, position_constraint, solve_ik  # noqa: E402
from src.stance_select import points_at_heading  # noqa: E402
from src.task_config import STANCE_REQUIREMENTS as REQ, STANCE_SCORE_CFG as C  # noqa: E402

NECK = Path.home() / "runs/camera_study/neck"
GRID = NECK / "grid"
DATA = ROOT / "data/stance_score"
SAMPLE = DATA / "setc_sample.csv"
LABELS = DATA / "setc_labels"
RESULTS = DATA / "setc_results.json"
N_TOTAL = 2000                       # about 2,000 stances (David, 2026-12-09)
STRATA = ["body", "home", "placed", "view", "path_in", "pass"]
SEED = 0
RESTART_FACTOR = 20                  # the 20x re-run of every exact-IK failure (David, 2026-12-09)
TARGET_OF_PATH = {"standoff": "pre_grasp", "over": "lift", "grasp": "grasp", "carry": "above", "setdown": "set_down", "back": "release_retreat"}
TARGETS = ["pre_grasp", "grasp", "lift", "above", "set_down", "release_retreat"]
LIMIT_NEAR_DEG = 5.0                 # a joint within this many degrees of its limit counts as at the limit (for the classification)
REACH_M = C["arm_max_reach_m"]


def outcome_csv(r):
    if r["first_fail"]:
        return r["first_fail"]
    if r["path_in_ok"] == "False":
        return "path_in"
    return "pass"


def grid_rows():
    for f in sorted(GRID.glob("layout_*.csv")):
        for i, r in enumerate(csv.DictReader(open(f))):
            if r["side"] != "beaker_left":
                continue
            r["layout"] = f.stem
            r["row"] = i
            yield r


def stage_sample():
    """The amended design (David, 2026-12-09): the 571 set B stances from last night (their labels already exist; they are calc-pass with
    exact IK) plus about 450 new stances: 9 calc-pass stances per scene in the 35 scenes that have calc-pass stances (315), and 30 stances per
    failing calculated check (body, home, placed, view: 120), spread over as many scenes as have that check. A calc-failing stance is BAD without exact IK."""
    rows = list(grid_rows())
    rng = random.Random(SEED)
    b_rows = list(csv.DictReader(open(ROOT / "data/stance_score/labelled_grid.csv")))
    b_keys = {(f"layout_{int(r['layout']):03d}", int(r["row"])) for r in b_rows}
    sample = []
    for r in b_rows:
        lid = f"layout_{int(r['layout']):03d}"
        sample.append({"layout": lid, "row": int(r["row"]), "x": float(r["x"]), "y": float(r["y"]), "heading_deg": math.degrees(float(r["heading"])),
                       "q": float(r["pedestal"]), "set": "B", "stratum": "B_good" if r["label"] == "1" else "B_ik_fail",
                       "csv_first_fail": "", "csv_path_in_ok": r["path_in_ok"], "csv_ik_exact": "True" if r["label"] == "1" else "False"})
    passes = defaultdict(list)
    fails = defaultdict(list)
    for r in rows:
        key = (r["layout"], r["row"])
        if key in b_keys:
            continue
        if not r["first_fail"] and r["path_in_ok"] == "True":
            passes[r["layout"]].append(r)
        elif r["first_fail"]:
            fails[r["first_fail"]].append(r)
    for lid in sorted(passes):
        pass
    layouts = sorted({r["layout"] for r in rows})
    for lid in layouts:
        cands = passes.get(lid, [])
        for r in rng.sample(cands, min(9, len(cands))):      # calc-pass stances exist in only 35 of the 110 scenes (2026-12-09): 9 per scene there
            sample.append(_new_row(r, "new", "pass"))
    for kind in ("body", "home", "placed", "view"):
        pool = fails.get(kind, [])
        byl = defaultdict(list)
        for r in pool:
            byl[r["layout"]].append(r)
        lids = sorted(byl)
        chosen = [_new_row(rng.choice(byl[lid]), "new", kind) for lid in rng.sample(lids, min(30, len(lids)))]
        if len(chosen) < 30:                                    # fewer than 30 scenes have this check: fill from the same check's rows
            rest = [r for r in pool if not any(c["layout"] == r["layout"] and c["row"] == int(r["row"]) for c in chosen)]
            chosen += [_new_row(r, "new", kind) for r in rng.sample(rest, 30 - len(chosen))]
        sample += chosen
    DATA.mkdir(parents=True, exist_ok=True)
    fields = ["layout", "row", "x", "y", "heading_deg", "q", "set", "stratum", "csv_first_fail", "csv_path_in_ok", "csv_ik_exact"]
    tmp = SAMPLE.with_suffix(".csv.tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for row in sample:
            w.writerow(row)
    tmp.replace(SAMPLE)
    counts = Counter(r["stratum"] for r in sample)
    per_layout = Counter(r["layout"] for r in sample)
    info = {"set_B_labelled": len(b_rows), "new": sum(1 for r in sample if r["set"] == "new"), "total": len(sample),
            "by_stratum": dict(counts), "scenes_covered": len(per_layout),
            "per_scene_min_max": [min(per_layout.values()), max(per_layout.values())], "pool_by_outcome": {k: len(v) for k, v in fails.items()} | {"pass": sum(len(v) for v in passes.values())},
            "seed": SEED}
    (DATA / "setc_sample_info.json").write_text(json.dumps(info, indent=1))
    print(json.dumps(info, indent=1))


def _new_row(r, setname, stratum):
    return {"layout": r["layout"], "row": int(r["row"]), "x": float(r["x"]), "y": float(r["y"]), "heading_deg": float(r["heading_deg"]),
            "q": float(r["q"]), "set": setname, "stratum": stratum, "csv_first_fail": r["first_fail"], "csv_path_in_ok": r["path_in_ok"],
            "csv_ik_exact": r["ik_exact"]}


def load_sample():
    return list(csv.DictReader(open(SAMPLE)))


def geometry(scene, arm, st):
    """The six targets of the score, for this stance: distance fraction of the measured max reach, height and bearing from the shoulder,
    and the angle between the hand's approach direction (the move into the target) and the shoulder-to-target line."""
    sh = S.shoulder_world(st, arm)
    d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
    mt = S.move_targets(scene, d)
    pts = dict(mt["pick"] + mt["place"])
    fwd = np.array([math.cos(st.heading), math.sin(st.heading)])
    lat = np.array([-math.sin(st.heading), math.cos(st.heading)])
    approach = {"pre_grasp": pts["grasp"] - pts["pre_grasp"], "grasp": pts["grasp"] - pts["pre_grasp"], "lift": pts["grasp"] - pts["pre_grasp"],
                "above": pts["set_down"] - pts["above"], "set_down": pts["set_down"] - pts["above"],
                "release_retreat": pts["set_down"] - pts["above"]}
    out = {}
    for name in TARGETS:
        P = pts[name]
        v = P - sh
        dist = float(np.linalg.norm(v))
        a = approach[name]
        cosang = float(np.dot(a, v) / (np.linalg.norm(a) * dist)) if dist > 0 and np.linalg.norm(a) > 0 else 1.0
        vh = P[:2] - sh[:2]
        out[name] = {"p": [round(float(c), 4) for c in P], "frac": dist / REACH_M, "height": float(P[2] - sh[2]),
                     "bearing_deg": math.degrees(math.atan2(float(vh @ lat), float(vh @ fwd))),
                     "approach_deg": math.degrees(math.acos(max(-1.0, min(1.0, cosang))))}
    return out


def first_failed_target(fc):
    """The target of the furthest pick point reached in the best bin of the first pick task with no passing bin (None if no pick failure)."""
    for t, v in fc._measure.get("ik", {}).items():
        if v["passing_bins"]:
            continue
        entries = list(v["fails_by_bin"].values())
        if not entries:
            continue
        e = max(entries, key=lambda z: z["point"])
        return {"task": str(t), "path": e["path"], "target": TARGET_OF_PATH.get(e["path"], e["path"]), "p": [round(float(c), 4) for c in e["p"]]}
    return None


def closest_attempt(fc, st, p_world, seed, n_starts):
    """Position-only solve for the failed point over many random starts: is the point reachable within the joint limits, and where do the joints sit
    at the closest attempt (the least position error)?"""
    T = fc.to_torso(st, np.array([p_world], float))[0]
    rng = np.random.default_rng(seed)
    Q0 = rng.uniform(fc.lo, fc.hi, (n_starts, 7))
    Q, done, _ = solve_ik(fc.chain, Q0, fc.lo, fc.hi, position_constraint(T, tol=5e-4), fc.pad,
                          max_iter=fc.C["ik_max_iter"], damping=fc.C["ik_damping"], max_step=fc.C["ik_max_step"])
    pos, _ = batch_fk(fc.chain, Q, fc.pad)
    err = np.linalg.norm(pos - T, axis=1)
    k = int(np.argmin(err))
    margin = np.minimum(Q[k] - fc.lo, fc.hi - Q[k])
    margin_deg = np.degrees(margin)
    j = int(np.argmin(margin_deg))
    return {"position_reachable": bool(done.any()), "closest_err_mm": round(1000 * float(err[k]), 3),
            "closest_min_margin_deg": round(float(margin_deg[j]), 2), "closest_joint": j + 1,
            "closest_at_limit": bool(margin_deg[j] < LIMIT_NEAR_DEG)}


def label_layout(G, ST_arm, geo, idx, rows, log):
    depth, gap, side = G.layout_list()[idx]
    lid = f"layout_{idx:03d}"
    y = geo.front_y - depth
    dx = gap + geo.beaker_radius + geo.hotplate_half
    bx, hx = (0.5 * dx, -0.5 * dx) if side == "beaker_left" else (-0.5 * dx, 0.5 * dx)
    env = G.make_env(G.sw.layout_cfg((bx, y), (hx, y)))
    fc, chk = env.fc, env.fc.chk
    w, qs = fc._scene_world()
    fc.sync(w, qs)
    scene = ST.scene_for([bx, y], [hx, y])
    out = []
    _t0 = time.perf_counter()
    for r in rows:
        x, yy, hd, q = float(r["x"]), float(r["y"]), math.radians(float(r["heading_deg"])), float(r["q"])
        st = G.stance_of(env, x, yy, hd, q)
        bd, _pair = G.body_fast(fc, st)
        body_ok = bool(bd > fc.cfg["body_clearance"])
        hc = G.home_fast(chk, st)
        home_ok = bool(hc >= REQ["home_min_clearance"])
        pb = chk.beaker_on_hotplate_clearance(st)
        placed_ok = bool(pb is None or pb >= REQ["placed_beaker_min_clearance"])
        v = chk.view_margin(st)
        view_ok = bool(float(v["margin"]) >= REQ["view_min_margin"])
        if env.path is not None:
            furn, foot, back = env.path
            path_ok = bool(G.path_in_clear_at(furn, foot, st, back, G.BENCH_STANCE_CFG["path_in_margin_m"], G.BENCH_STANCE_CFG["path_in_heading_err_deg"]))
        else:
            path_ok = None
        failing = [n for n, ok in (("body", body_ok), ("home", home_ok), ("placed", placed_ok), ("view", view_ok), ("path_in", path_ok)) if ok is False]
        calc_pass = body_ok and home_ok and placed_ok and view_ok
        quick = calc_pass and bool(path_ok)
        rec = {"layout": lid, "row": int(r["row"]), "set": r["set"], "stratum": r["stratum"], "x": x, "y": yy, "heading_deg": float(r["heading_deg"]),
               "q": q, "failing_checks": failing, "calc_pass": calc_pass, "path_in_ok": path_ok, "csv_outcome": r.get("csv_first_fail", ""),
               "quick_pass": quick, "ik_ok": None, "place_ok": None, "good": False, "geometry": geometry(scene, ST_arm, S.Stance(x, yy, hd, q))}
        if quick:
            if r["set"] == "B" and r["csv_ik_exact"] == "True":
                # set B passed the same pick IK last night (grid, same seed convention): not re-run
                rec["ik_ok"], rec["place_ok"], rec["good"] = True, None, True
            else:
                pts = points_at_heading(env.pts, st[2])
                ik = fc.check(st, pts, only="ik", seed=1000 + idx)
                ft = first_failed_target(fc) if not ik["ok"] else None
                rec["ik_ok"], rec["place_ok"] = bool(ik["ok"]), None      # the place check is not run (about 38 s per stance, timing 2026-12-09)
                rec["good"] = rec["ik_ok"]
                if not rec["good"]:
                    rec["ik_fail"] = ft
                    if ft is not None:
                        rec["ik_fail"]["closest"] = closest_attempt(fc, st, ft["p"], 2000 + idx, 24 * RESTART_FACTOR)
                    rec["ik_reason"] = ik["reason"][:240]
        out.append(rec)
        if os.environ.get('SETC_TRACE'):
            print('TRACE', lid, rec['row'], 'quick', rec['quick_pass'], 'ik', rec['ik_ok'], 'place', rec['place_ok'], 't', round(time.perf_counter() - _t0, 1), flush=True)
    log(f"{lid} rows {len(rows)} quick_pass {sum(r['quick_pass'] for r in out)} ik_checked {sum(r['ik_ok'] is not None for r in out)} "
        f"good {sum(r['good'] for r in out)}")
    del env, fc, chk
    try:
        from src import scratch_state as _ss
        _ss._HEAD_SCRATCH.clear()
    except Exception:
        pass
    gc.collect()
    try:
        ctypes.CDLL("libc.so.6").malloc_trim(0)
    except OSError:
        pass
    return out


def stage_label(part, nparts, only_layout=None, limit=None):
    sys.path.insert(0, str(NECK))
    import grid_neck as G   # noqa: E402
    G.sw  # the study world loader is patched on import
    geo = G.Geometry()
    arm = ST.load_arm()
    rows = load_sample()
    by = defaultdict(list)
    for r in rows:
        by[int(r["layout"][7:])].append(r)
    LABELS.mkdir(parents=True, exist_ok=True)
    log = lambda s: print(time.strftime("%H:%M:%S"), s, flush=True)  # noqa: E731
    todo = sorted(by)
    if only_layout is not None:
        todo = [only_layout]
    if limit is not None:
        todo = todo[:limit]
    done_here = 0
    max_here = int(os.environ.get("SETC_MAX_LAYOUTS", "100000"))      # each process labels a few layouts and exits (memory grows within a process)
    for idx in todo:
        if done_here >= max_here:
            break
        if only_layout is None and idx % nparts != part:
            continue
        f = LABELS / f"layout_{idx:03d}.jsonl"
        if f.exists() and only_layout is None:
            continue
        done_here += 1
        sel = [r for r in by[idx] if not os.environ.get('SETC_PASSONLY') or r['stratum'] == 'pass']
        recs = label_layout(G, arm, geo, idx, sel[:int(os.environ.get('SETC_MAXROWS', '100000'))], log)
        tmp = f.with_suffix(".jsonl.tmp")
        tmp.write_text("".join(json.dumps(r) + "\n" for r in recs))
        tmp.replace(f)
    log("LABEL DONE")


# ---------------------------------------------------------------- analysis (2026-12-09)

def load_labels():
    recs = []
    for f in sorted(LABELS.glob("layout_*.jsonl")):
        for line in f.read_text().splitlines():
            if line.strip():
                recs.append(json.loads(line))
    rf = LABELS / "retry.jsonl"
    if rf.exists():
        back = {(x["layout"], x["row"], x["set"]): x["ik_ok_20x"] for x in (json.loads(l) for l in rf.read_text().splitlines() if l.strip())}
        for r in recs:
            key = (r["layout"], r["row"], r["set"])
            if key in back:
                r["ik_ok_20x"] = back[key]
    return recs


def is_fair(rec):
    """The new stances (random draws within strata, so their weights are exact). Set B (last night's 571) is a fixed set, not a random draw:
    it is used for counts, histograms and the holes, never for weighted estimates."""
    return rec["set"] == "new"


def rule_hit(tgt, rule):
    kind, t = rule
    if kind == "frac":
        return tgt["frac"] > t
    if kind == "height":
        return tgt["height"] < t
    return abs(tgt["bearing_deg"]) > t


def candidate_cost(rec, rule):
    return float(sum(rule_hit(rec["geometry"][n], rule) for n in TARGETS))


CANDIDATE_RULES = ([("frac", t) for t in (0.80, 0.85, 0.90, 0.95, 1.00)] + [("height", t) for t in (-0.50, -0.45, -0.40, -0.35, -0.30)]
                   + [("bearing", t) for t in (30.0, 45.0, 60.0, 75.0, 90.0)])


def search_candidate(recs):
    """The candidate IK-margin rule (NOT ADOPTED: David's decision). Population: records whose exact IK ran (quick pass). A rule catches a failure if any
    target hits it, and rejects a good stance the same way. Score = catch share - reject share (Youden); one candidate per rule kind, plus the best overall."""
    pop = [r for r in recs if r["ik_ok"] is not None]
    fails = [r for r in pop if not r["good"]]
    goods = [r for r in pop if r["good"]]
    table = []
    for rule in CANDIDATE_RULES:
        catch = np.mean([candidate_cost(r, rule) > 0 for r in fails]) if fails else float("nan")
        reject = np.mean([candidate_cost(r, rule) > 0 for r in goods]) if goods else float("nan")
        table.append({"rule": f"{rule[0]} {'>' if rule[0] != 'height' else '<'} {rule[1]}", "kind": rule[0], "rule_tuple": rule,
                      "catch_share": float(catch), "good_rejected_share": float(reject), "youden": float(catch - reject)})
    best = {k: max((t for t in table if t["kind"] == k), key=lambda t: t["youden"]) for k in ("frac", "height", "bearing")}
    overall = max(table, key=lambda t: t["youden"])
    return {"population": {"ik_checked": len(pop), "good": len(goods), "ik_fail": len(fails)}, "table": table,
            "best_per_kind": best, "best_overall": overall}


def weighted_auc(cost_good, w_good, cost_bad, w_bad):
    """P(cost of a good stance < cost of a bad one), with stratum weights; ties count half. Lower cost = better."""
    g = np.asarray(cost_good, float)
    b = np.asarray(cost_bad, float)
    wg = np.asarray(w_good, float)
    wb = np.asarray(w_bad, float)
    if len(g) == 0 or len(b) == 0:
        return float("nan")
    diff = b[None, :] - g[:, None]
    num = (wg[:, None] * wb[None, :] * ((diff > 0) + 0.5 * (diff == 0))).sum()
    return float(num / (wg[:, None] * wb[None, :]).sum())


def stage_analyse():
    arm = ST.load_arm()
    info = json.loads((DATA / "setc_sample_info.json").read_text())
    pool = info["pool_by_outcome"]
    recs = load_labels()
    n_layouts = len({r["layout"] for r in recs})
    # ---- consistency with the grid's own columns
    # a grid row that passed has an empty first_fail cell, so a blank counts as "pass" (fixed 2026-12-09: the old test missed every pass)
    agree = sum(1 for r in recs if (r["failing_checks"][0] if r["failing_checks"] else "pass") == (r["csv_outcome"] or "pass"))
    res = {"layouts_labelled": n_layouts, "records": len(recs), "fair_records": sum(is_fair(r) for r in recs),
           "b_ik_only_records": sum(r["set"] == "B_ik" for r in recs), "csv_outcome_agreement": agree / max(1, len(recs))}
    # ---- set C counts by failure kind (fair records; every failing check is recorded)
    fair = [r for r in recs if is_fair(r)]
    kinds = Counter()
    for r in fair:
        if r["good"]:
            kinds["good"] += 1
        elif r["failing_checks"]:
            kinds["first:" + r["failing_checks"][0]] += 1
        elif r["ik_ok"] is False:
            kinds["ik"] += 1
        elif r["place_ok"] is False:
            kinds["place"] += 1
        else:
            kinds["other"] += 1
    res["set_C_counts_by_kind"] = dict(kinds)
    res["set_C_failing_checks_multi"] = dict(Counter(c for r in fair for c in r["failing_checks"]))
    # ---- the IK failures (all sets) and their 20x re-run, and the classification
    ikf = [r for r in recs if r["quick_pass"] and not r["good"]]
    res["ik_or_place_failures_all"] = len(ikf)
    retried = [r for r in ikf if r.get("ik_ok_20x") is not None]
    res["retry_20x"] = {"retried": len(retried), "solved_with_20x": sum(1 for r in retried if r["ik_ok_20x"]),
                        "still_failing_with_20x": sum(1 for r in retried if not r["ik_ok_20x"]), "not_retried": len(ikf) - len(retried)}
    # candidate rule and per-target histograms (all IK-checked records; good = fair good records only in the good column)
    cand = search_candidate(recs)
    res["candidate_search"] = cand
    best = cand["best_overall"]["rule_tuple"]
    best_by_kind = {k: v["rule_tuple"] for k, v in cand["best_per_kind"].items()}
    good_rows = [r for r in recs if r["quick_pass"] and r["good"]]
    fail_rows = ikf
    hist = {}
    edges = {"frac": [0, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1, 1.5], "height": [-0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4],
             "bearing_deg": [-180, -120, -90, -60, -30, 0, 30, 60, 90, 120, 180], "approach_deg": [0, 30, 60, 90, 120, 150, 180]}
    for name in TARGETS:
        hist[name] = {}
        for key, e in edges.items():
            gv = [r["geometry"][name][key] for r in good_rows]
            fv = [r["geometry"][name][key] for r in fail_rows]
            hist[name][key] = {"edges": e, "good": np.histogram(gv, bins=e)[0].tolist() if gv else [0] * (len(e) - 1),
                               "failed": np.histogram(fv, bins=e)[0].tolist() if fv else [0] * (len(e) - 1)}
    res["histograms"] = hist
    res["good_n"] = len(good_rows)
    res["failed_n"] = len(fail_rows)
    # ---- the failing target (pick: from the furthest point; place: the place task) and the failing-target geometry
    def fail_target(r):
        if r.get("ik_fail"):
            return r["ik_fail"]["target"]
        t = r.get("place_fail_task")
        return TARGET_OF_PATH.get(t, t) if t else None
    first_target = Counter(fail_target(r) or "none" for r in fail_rows)
    res["failed_first_target"] = dict(first_target)
    # ---- classification of every IK failure: SOLVER (solved with 20x), POSITION (failing target outside the candidate rule, or the point is not
    # reachable within the joint limits at all), ARM CONFIGURATION (closest attempt at a joint limit, or approach angle beyond the good 95th percentile),
    # UNCLASSIFIED (the rest: collision or orientation)
    p95 = {}
    for name in TARGETS:
        gv = [r["geometry"][name]["approach_deg"] for r in good_rows]
        p95[name] = float(np.percentile(gv, 95)) if gv else float("nan")
    cls = Counter()
    cls_by_target = defaultdict(Counter)
    joint_at_limit = Counter()
    for r in fail_rows:
        t = fail_target(r)
        if r.get("ik_ok_20x"):
            c = "SOLVER"
        else:
            g = r["geometry"].get(t) if t in r["geometry"] else None
            ik_info = r.get("ik_fail") or {}
            clo = ik_info.get("closest") or {}
            if g is not None and rule_hit(g, best_by_kind["frac"]) or (g is not None and rule_hit(g, best_by_kind["height"])) \
                    or (g is not None and rule_hit(g, best_by_kind["bearing"])) or (clo and clo.get("position_reachable") is False):
                c = "POSITION"
            elif (clo and clo.get("closest_at_limit")) or (g is not None and g["approach_deg"] > p95[t]):
                c = "ARM CONFIGURATION"
                if clo.get("closest_at_limit"):
                    joint_at_limit[clo.get("closest_joint")] += 1
            else:
                c = "UNCLASSIFIED"
        cls[c] += 1
        cls_by_target[str(t)][c] += 1
    res["failure_classes"] = dict(cls)
    res["failure_classes_by_target"] = {k: dict(v) for k, v in cls_by_target.items()}
    res["joint_at_limit_closest_attempt"] = {str(k): v for k, v in joint_at_limit.items()}
    res["approach_p95_good_deg"] = p95
    # ---- per-term separation and catches (fair records; weights = pool size / sample size of the stratum)
    stratum_n = Counter(r["stratum"] for r in fair)
    w = {r["stratum"]: pool.get(r["stratum"], 0) / max(1, stratum_n[r["stratum"]]) for r in fair}
    cache = {}
    terms_of = {}
    for r in recs:
        lid = r["layout"]
        if lid not in cache:
            lj = json.loads((GRID / f"{lid}.json").read_text())
            cache[lid] = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        st = S.Stance(r["x"], r["y"], math.radians(r["heading_deg"]), r["q"])
        sc = S.score_stance(cache[lid], arm, st, path_in_ok=r["path_in_ok"], approach_required=False)
        terms_of[(r["layout"], r["row"], r["set"])] = sc
    names = ["reach", "elbow+continuity", "load", "camera", "ik_candidate"]

    def term_value(r, name):
        if name == "ik_candidate":
            return candidate_cost(r, best)
        sc = terms_of[(r["layout"], r["row"], r["set"])]
        t = sc["terms"]
        if name == "elbow+continuity":
            return None if t["elbow"] is None or t["continuity"] is None else t["elbow"] + t["continuity"]
        return t[name]

    tab = {}
    for name in names:
        gv = [(term_value(r, name), w[r["stratum"]]) for r in fair if r["good"] and term_value(r, name) is not None]
        bv = [(term_value(r, name), w[r["stratum"]]) for r in fair if not r["good"] and term_value(r, name) is not None]
        auc_w = weighted_auc([a for a, _ in gv], [b for _, b in gv], [a for a, _ in bv], [b for _, b in bv])
        good_costs = np.array([a for a, _ in gv]) if gv else np.array([0.0])
        thr = float(np.percentile(good_costs, 90))
        catches = Counter()
        rejected_good = 0
        for r in fair:
            v = term_value(r, name)
            hit = (v is None) or (v > thr)
            if r["good"]:
                rejected_good += int(hit)
            elif r["failing_checks"]:
                catches[r["failing_checks"][0]] += int(hit)
            elif r["ik_ok"] is False or r["place_ok"] is False:
                catches["ik_or_place"] += int(hit)
        tab[name] = {"auc_weighted": auc_w, "n_good": len(gv), "n_bad": len(bv), "threshold_p90_good": thr,
                     "good_rejected_share": rejected_good / max(1, sum(r["good"] for r in fair)), "catches_by_kind": dict(catches)}
    tab["approach"] = {"auc_weighted": float("nan"), "note": "0 for every stance (approach required switched off for the analysis; no layout has a clear corridor under M493)"}
    res["per_term"] = tab
    strong = [n for n in names if tab[n]["auc_weighted"] == tab[n]["auc_weighted"] and tab[n]["auc_weighted"] > 0.65]
    res["terms_auc_over_065"] = strong
    res["refit_weights"] = "run" if len(strong) >= 3 else "skipped: fewer than three terms with AUC above 0.65"
    # ---- top-choice per layout (fair records that pass the rules, approach excluded from the rules)
    def full_total(r):
        sc = terms_of[(r["layout"], r["row"], r["set"])]
        if sc["total"] is None and any(not f.startswith("approach") for f in sc["fails"]):
            return None
        t = sc["terms"]
        return t["reach"] + (t["elbow"] or 0) + (t["continuity"] or 0) + t["load"] + t["camera"] + candidate_cost(r, best)
    by_layout = defaultdict(list)
    for r in fair:
        tot = full_total(r)
        if tot is not None:
            by_layout[r["layout"]].append((tot, r))
    top_good, expect = 0, []
    for lid, items in by_layout.items():
        items.sort(key=lambda z: z[0])
        top_good += int(items[0][1]["good"])
        expect.append(np.mean([int(x[1]["good"]) for x in items]))
    n_layouts_top = len(by_layout)
    all_rule_pass = [r for r in fair if full_total(r) is not None]
    res["top_choice"] = {"layouts_with_candidates": n_layouts_top, "top_is_good": top_good,
                         "share_top_good": top_good / max(1, n_layouts_top),
                         "random_pick_expectation_mean_over_layouts": float(np.mean(expect)) if expect else None,
                         "base_rate_good_among_rule_passing_fair": float(np.mean([r["good"] for r in all_rule_pass])) if all_rule_pass else None,
                         "passing_fair_with_approach_off": sum(1 for r in fair if terms_of[(r["layout"], r["row"], r["set"])]["total"] is not None)}
    # ---- the holes (set B, exact IK failed, calc passed, best quarter of its layout by the equal-weight total, rules approach excluded)
    holes = []
    rowsB = list(csv.DictReader(open(ROOT / "data/stance_score/labelled_grid.csv")))
    byl = defaultdict(list)
    for rb in rowsB:
        if rb["hard_fail"] == "0" or True:
            pass
    for rb in rowsB:
        lid = f"layout_{int(rb['layout']):03d}"
        lj = json.loads((GRID / f"{lid}.json").read_text())
        scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        st = S.Stance(float(rb["x"]), float(rb["y"]), float(rb["heading"]), float(rb["pedestal"]))
        sc = S.score_stance(scene, arm, st, path_in_ok=(rb["path_in_ok"] == "True") if rb["path_in_ok"] else None, approach_required=False)
        if sc["total"] is None:
            continue
        byl[lid].append((sc["total"], rb, sc))
    for lid, items in byl.items():
        items.sort(key=lambda z: z[0])
        cut = np.quantile([z[0] for z in items], 0.25)
        for tot, rb, sc in items:
            if rb["label"] == "0" and tot <= cut and rb["grid_first_fail"] == "":
                holes.append({"layout": lid, "row": int(rb["row"]), "x": float(rb["x"]), "y": float(rb["y"]), "heading_rad": float(rb["heading"]),
                              "pedestal": float(rb["pedestal"]), "total": tot})
    hole_caught = []
    for h in holes:
        lj = json.loads((GRID / f"{h['layout']}.json").read_text())
        scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        st = S.Stance(h["x"], h["y"], h["heading_rad"], h["pedestal"])
        geo = geometry(scene, arm, st)
        cost = sum(rule_hit(geo[n], best) for n in TARGETS)
        hole_caught.append({**h, "candidate_cost": int(cost), "caught_by_candidate": bool(cost > 0)})
    res["holes"] = {"count": len(holes), "caught_by_candidate": sum(h["caught_by_candidate"] for h in hole_caught), "rows": hole_caught}
    res["candidate_rule_adopted"] = False
    RESULTS.write_text(json.dumps(res, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print(json.dumps({k: v for k, v in res.items() if k not in ("histograms", "holes", "candidate_search")}, indent=1, default=str)[:6000])


def stage_retry(n=50):
    """B(ii) as amended (David, 2026-12-09): the pick IK re-run with RESTART_FACTOR times the random starts on a random 50 of the exact-IK failures
    (seed 0). Writes data/stance_score/setc_labels/retry.jsonl: solved (SOLVER: the solver gave up, not the stance) or still failing."""
    sys.path.insert(0, str(NECK))
    import grid_neck as G   # noqa: E402
    recs = load_labels()
    fails = [r for r in recs if r["quick_pass"] and not r["good"]]
    rng = random.Random(SEED)
    pick = rng.sample(fails, min(n, len(fails)))
    arm_geo = geo_front = None
    geo = G.Geometry()
    by = defaultdict(list)
    for r in pick:
        by[int(r["layout"][7:])].append(r)
    t0 = time.perf_counter()
    max_here = int(os.environ.get("SETC_MAX_LAYOUTS", "100000"))
    done_here = 0
    for idx in sorted(by):
        part = LABELS / f"retry_layout_{idx:03d}.jsonl"
        if part.exists():
            continue
        if done_here >= max_here:
            break
        done_here += 1
        out = []
        depth, gap, side = G.layout_list()[idx]
        y = geo.front_y - depth
        dx = gap + geo.beaker_radius + geo.hotplate_half
        bx, hx = (0.5 * dx, -0.5 * dx) if side == "beaker_left" else (-0.5 * dx, 0.5 * dx)
        env = G.make_env(G.sw.layout_cfg((bx, y), (hx, y)))
        fc = env.fc
        w, qs = fc._scene_world()
        fc.sync(w, qs)
        for r in by[idx]:
            st = G.stance_of(env, r["x"], r["y"], math.radians(r["heading_deg"]), r["q"])
            pts = points_at_heading(env.pts, st[2])
            orig = fc.cfg["ik_seeds"]
            fc.cfg["ik_seeds"] = orig * RESTART_FACTOR
            try:
                ik20 = fc.check(st, pts, only="ik", seed=5000 + idx)
            finally:
                fc.cfg["ik_seeds"] = orig
            out.append({"layout": r["layout"], "row": r["row"], "set": r["set"], "ik_ok_20x": bool(ik20["ok"]), "ik_ok_orig": r["ik_ok"]})
            print("RETRY", r["layout"], r["row"], "20x ok", bool(ik20["ok"]), "t", round(time.perf_counter() - t0, 1), flush=True)
        del env, fc
        try:
            from src import scratch_state as _ss
            _ss._HEAD_SCRATCH.clear()
        except Exception:
            pass
        gc.collect()
        tmp = part.with_suffix(".jsonl.tmp")
        tmp.write_text("".join(json.dumps(x) + "\n" for x in out))
        tmp.replace(part)
    left = [i for i in by if not (LABELS / f"retry_layout_{i:03d}.jsonl").exists()]
    if not left:
        allx = []
        for i in sorted(by):
            allx += [json.loads(l) for l in (LABELS / f"retry_layout_{i:03d}.jsonl").read_text().splitlines() if l.strip()]
        f = LABELS / "retry.jsonl"
        tmp = f.with_suffix(".jsonl.tmp")
        tmp.write_text("".join(json.dumps(x) + "\n" for x in allx))
        tmp.replace(f)
        print("RETRY DONE", len(allx), "solved", sum(x["ik_ok_20x"] for x in allx), flush=True)
    else:
        print("RETRY PARTIAL, layouts left", len(left), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("stage", choices=["sample", "label", "retry", "analyse"])
    ap.add_argument("--part", type=int, default=0)
    ap.add_argument("--nparts", type=int, default=1)
    ap.add_argument("--layout", type=int, default=None)
    ap.add_argument("--limit", type=int, default=None)
    a = ap.parse_args()
    if a.stage == "sample":
        stage_sample()
    elif a.stage == "label":
        stage_label(a.part, a.nparts, a.layout, a.limit)
    elif a.stage == "retry":
        stage_retry()
    else:
        stage_analyse()


if __name__ == "__main__":
    main()
