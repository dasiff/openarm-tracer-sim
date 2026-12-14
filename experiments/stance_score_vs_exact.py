"""Current stance score against the exact-check results, for every stance considered in a 30-layout run (Job 10, 2026-12-11).

For every layout folder of the run (layout_NN/): the stance search's draws (search/candidates_list.json) and the pedestal pass's probes
(pedestal_winner.json, pedestal_rejected.json). Each stance gets:
  the current score: src/stance_score.py score_stance (score v2, hard rules and the cost terms), total or None when a hard rule fails,
     and which hard rule(s) failed;
  the exact outcome from the record: the first failing exact check in the search's order (path_in, body, full_check, dry_run), with its
     reason; pass when the candidate was accepted (or passed every check and was not the one chosen); "not_run" when the search stopped before it.

Classes: agree-pass, agree-fail, score-pass/exact-fail, score-reject/exact-pass, exact-not-run (left out of the counts), score-error.
Disagreements are grouped by cause: score-reject/exact-pass by the hard rule set that rejected; score-pass/exact-fail by the exact check and its
reason text (normalised: numbers, coordinates and quoted stance names replaced).

SCOPE OF THE SCORE HERE: score_stance is called with calc=None. The calc rules (M532, src/stance_calc.py: body, home clearance, eagle view with the
grippers, path-in through the environment) need the layout's MuJoCo environment, and this script loads no scene. So the body, full-check and view
failures the exact check finds are not seen by the score. path_in is NOT a scene question: it comes from the record and goes to the score as
path_in_ok (the base-room rule). The score's own view rule (M530) is the analytic approximation of the view check.

Scene geometry: experiments/stance_score_study.py scene_for (the layouts' beaker and hotplate from the layout's result.json; the bench is the
study's fixture bench). Inputs: data/stance_score/arm_model.json, data/reach_map_ext/left_bin0..11.npz (read here like src/reach_map.load_map).

Outputs, written atomically (tmp file, then os.replace): <out>/rows.csv (one row per stance) and <out>/summary.json.

    nice -n 19 python experiments/stance_score_vs_exact.py --runs <run folder> --out <folder> [--maps <folder>] [--calc]
    python experiments/stance_score_vs_exact.py --selftest      (synthetic rows, no scene, no scoring)

--calc (2026-12-11): the M532 calc hard rules are added (src/stance_calc.py calc_rules on the layout's environment, stance_calc.build). The calc
rules only reject, so they run only on the rows whose no-calc score passes; every other row keeps its no-calc result. The environment is built per
layout, the scratch cache is cleared after each layout, and each finished layout is written to <out>/partial/layout_NN.json, so a restart skips it.
The calc environment is the camera-study world (its loader removes the loose bodies, see the report), not the Dec 3 episode's world.
--maps: the reach maps for the voxel rule (default data/reach_map_ext; the Dec 3 search used data/reach_map).
"""

import argparse
import csv
import io
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REACH_MAPS = ROOT / "data" / "reach_map_ext"
ROW_FIELDS = ["source", "layout", "stance_id", "label", "base_x", "base_y", "heading_deg", "pedestal_m", "path_in_ok",
              "score_total", "score_pass", "hard_rules", "score_fails", "camera", "load", "overext", "elbow", "approach", "voxel", "place_proxy", "view",
              "exact_result", "exact_check", "exact_reason_norm", "exact_reason", "search_status", "class", "record",
              "calc_applied", "calc_reject_rule"]
CLASSES = ("agree-pass", "agree-fail", "score-pass/exact-fail", "score-reject/exact-pass")
NOT_RUN = "exact-not-run"
ERROR = "score-error"
DISAGREE = ("score-pass/exact-fail", "score-reject/exact-pass")
SEARCH_CHECKS = (("path_in", "path_in"), ("body_check", "body"), ("full_check", "full_check"), ("dry_run", "dry_run"))
PASS_STATUSES = ("accepted", "passed_not_chosen")


# ---------- exact outcome from the records ----------

def exact_from_search(cand):
    """(result, check, reason) of one search draw: the first failing check in the search's order; 'pass' when accepted; else 'not_run'."""
    checks = cand.get("checks", {})
    for key, name in SEARCH_CHECKS:
        c = checks.get(key)
        if c is not None and c.get("passed") is False:
            return "fail", name, c.get("reason", "") or ""
    if cand.get("status") in PASS_STATUSES:
        return "pass", None, ""
    return "not_run", None, ""


def exact_from_probe(p):
    """(result, check, reason) of one pedestal probe (layouts30_pedestal.probe): passed, or failed_at in path_in, body, full_check, dry_run."""
    if p.get("passed") is True:
        return "pass", None, ""
    if p.get("passed") is False and p.get("failed_at"):
        return "fail", p["failed_at"], p.get("reason", "") or ""
    return "not_run", None, ""


def norm_reason(text):
    """A reason text with the numbers, coordinate lists and quoted names (stance, point) replaced, so that one cause gives one text.
    Numbers inside an identifier (openarm_left_link4_collision) are kept: the link is part of the cause."""
    t = (text or "").strip().lower()
    t = re.sub(r"'[^']*'", "'s'", t)
    t = re.sub(r"\[[^\]]*\]", "[v]", t)
    t = re.sub(r"(?<![\w])[-+]?\d+(\.\d+)?", "#", t)
    t = re.sub(r"\s+", " ", t).strip()
    return t[:160]


# ---------- score and classes ----------

def rule_names(fails):
    """The hard rule of each fail text: the words before the first colon ('reach', 'overext', 'elbow', 'approach', 'camera', 'view', 'base room',
    'voxel reach', 'place proxy', 'calc ...'), without repeats, in order."""
    return list(dict.fromkeys(f.split(":", 1)[0].strip() for f in fails))


def classify(score_pass, exact):
    if exact == "not_run":
        return NOT_RUN
    exact_pass = exact == "pass"
    if score_pass and exact_pass:
        return "agree-pass"
    if not score_pass and not exact_pass:
        return "agree-fail"
    return "score-pass/exact-fail" if score_pass else "score-reject/exact-pass"


def cause_key(row):
    """The cause a disagreement is grouped by (None for the other classes)."""
    if row["class"] == "score-reject/exact-pass":
        return "rules: " + " + ".join(sorted(set(row["hard_rules"].split(";")))) if row["hard_rules"] else "rules: (none listed)"
    if row["class"] == "score-pass/exact-fail":
        return f"{row['exact_check']}: {row['exact_reason_norm']}"
    return None


def fmt(v, nd=4):
    return "" if v is None else (round(float(v), nd) if isinstance(v, float) else v)


def make_row(item, score_res=None, score_error=None):
    """One output row from a stance item (source, layout, pose, path_in_ok, exact outcome) and its score (or the error)."""
    exact, check, reason = item["exact"]
    row = {k: "" for k in ROW_FIELDS}
    row.update(calc_applied=False, source=item["source"], layout=item["layout"], stance_id=item["stance_id"], label=item.get("label", ""),
               base_x=fmt(item["x"]), base_y=fmt(item["y"]), heading_deg=fmt(item["heading_deg"]), pedestal_m=fmt(item["ped"]),
               path_in_ok="" if item["path_in_ok"] is None else item["path_in_ok"], exact_result=exact, exact_check=check or "",
               exact_reason_norm=norm_reason(reason) if exact == "fail" else "", exact_reason=reason if exact == "fail" else "",
               search_status=item.get("status", ""), record=item["record"])
    if score_error is not None:
        row.update(score_fails=f"ERROR {score_error}", **{"class": ERROR})
        return row
    fails = score_res["fails"]
    t = score_res["terms"]
    row.update(score_total=fmt(score_res["total"]), score_pass=score_res["total"] is not None, hard_rules=";".join(rule_names(fails)),
               score_fails=" | ".join(fails), camera=fmt(t.get("camera")), load=fmt(t.get("load")), overext=fmt(t.get("overext")),
               elbow=fmt(t.get("elbow")), approach=fmt(t.get("approach")), voxel=fmt(t.get("voxel")), place_proxy=fmt(t.get("place_proxy")),
               view=fmt(t.get("view")))
    row["class"] = classify(score_res["total"] is not None, exact)
    return row


def merge_calc(row, cfails):
    """Applies the calc hook's result to one row whose no-calc score passed (in place). cfails: the hook's fail texts, [] when every calc rule passed.
    The calc rules only reject: score_stance adds the calc fails to the fails (M532), so a calc reject makes the total None and the class is recomputed."""
    row["calc_applied"] = True
    if not cfails:
        row["calc_reject_rule"] = ""
        return row
    names = rule_names(cfails)
    prior = [x for x in row["hard_rules"].split(";") if x]
    row.update(score_total="", score_pass=False, hard_rules=";".join(dict.fromkeys(prior + names)),
               score_fails=" | ".join(x for x in [row["score_fails"], *cfails] if x), calc_reject_rule=";".join(names))
    row["class"] = classify(False, row["exact_result"])
    return row


def build_rows(items, score_of, calc_of=None):
    """One layout's rows. score_of(item) -> the no-calc score result (a raise makes a score-error row). calc_of(item) -> the calc hook's fail texts,
    called only for an item whose no-calc score passes (None: no calc mode). A raise in calc_of makes a score-error row."""
    rows = []
    for it in items:
        try:
            res = score_of(it)
        except Exception as e:  # one bad stance must not stop the run; it is counted as score-error
            rows.append(make_row(it, score_error=f"{type(e).__name__}: {e}"[:200]))
            continue
        row = make_row(it, score_res=res)
        if calc_of is not None and res["total"] is not None:
            try:
                merge_calc(row, calc_of(it))
            except Exception as e:
                row["score_fails"] = f"ERROR calc {type(e).__name__}: {e}"[:200]
                row["calc_reject_rule"] = "error"
                row["class"] = ERROR
        rows.append(row)
    return rows


def write_partial(path, layout, maps, calc, rows):
    """One finished layout's rows (atomic). The header keeps the maps and the mode, so a restart cannot mix runs."""
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    write_atomic(path, json.dumps({"layout": layout, "maps": str(maps), "calc": bool(calc), "rows": rows}, default=str))


def read_partial(path, layout, maps, calc):
    """The rows of a finished layout, or None when it has no partial file. A partial file of another map set or mode stops the run."""
    if not path.exists():
        return None
    d = json.loads(path.read_text())
    if d["layout"] != layout or d["maps"] != str(maps) or d["calc"] != bool(calc):
        raise SystemExit(f"{path} was written for layout {d['layout']}, maps {d['maps']}, calc {d['calc']}; this run has layout {layout}, maps {maps}, "
                         f"calc {bool(calc)}. Use another --out folder or delete the partial folder.")
    return d["rows"]


def summarise(rows, meta):
    """Counts (all, by source, and the disagreement groups by cause), written to summary.json."""
    stanced = [r for r in rows if r["class"] != ERROR]
    classes = Counter(r["class"] for r in rows)
    by_source = defaultdict(Counter)
    for r in rows:
        by_source[r["source"]][r["class"]] += 1
    groups = {}
    for cls in DISAGREE:
        g = defaultdict(lambda: {"count": 0, "layouts": set(), "sources": Counter(), "examples": []})
        for r in rows:
            if r["class"] != cls:
                continue
            key = cause_key(r)
            e = g[key]
            e["count"] += 1
            e["layouts"].add(str(r["layout"]))
            e["sources"][r["source"]] += 1
            if len(e["examples"]) < 3:
                e["examples"].append(f"layout {r['layout']} {r['source']} {r['stance_id']}")
        groups[cls] = sorted(({"cause": k, "count": v["count"], "layouts": len(v["layouts"]), "sources": dict(v["sources"]),
                               "examples": v["examples"]} for k, v in g.items()), key=lambda d: (-d["count"], d["cause"]))
    return {**meta, "stances": len(rows), "scored": len(stanced), "classes": {c: classes.get(c, 0) for c in CLASSES + (NOT_RUN, ERROR)},
            "classes_by_source": {s: dict(c) for s, c in sorted(by_source.items())}, "disagreement_groups": groups}


def write_atomic(path, text):
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def rows_csv(rows):
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=ROW_FIELDS, extrasaction="ignore")
    w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k, "") for k in ROW_FIELDS})
    return buf.getvalue()


def print_table(summary):
    print("\nclass                      count")
    for c, n in summary["classes"].items():
        print(f"{c:<26} {n:>6}")
    for src, cc in summary["classes_by_source"].items():
        print(f"\nsource {src}: " + ", ".join(f"{c} {n}" for c, n in cc.items()))
    for cls in DISAGREE:
        gs = summary["disagreement_groups"][cls]
        print(f"\n{cls}: {sum(g['count'] for g in gs)} stances in {len(gs)} causes")
        for g in gs[:15]:
            print(f"  {g['count']:>5}  layouts {g['layouts']:>2}  {g['cause']}")


# ---------- the run: records and scoring ----------

def load_maps(mapdir):
    """The 12 approach-bin voxel maps (M516), read like src/reach_map.load_map(voxels=True)."""
    import numpy as np
    from src import stance_score as S
    maps = {}
    for k in range(12):
        z = np.load(str(Path(mapdir) / f"left_bin{k}.npz"))
        shape = tuple(int(v) for v in z["shape"])
        reached = np.unpackbits(z["reached"])[:int(np.prod(shape))].reshape(shape).astype(bool)
        maps[k] = S.VoxelMap(reached=reached, origin=tuple(float(v) for v in z["origin"]), voxel=float(z["voxel"]))
    return maps


def layout_items(lay_dir, idx):
    """Every stance considered in one layout folder, as items (search draws, then the pedestal probes that are not a draw again)."""
    items, skipped = [], 0
    cand_file = lay_dir / "search" / "candidates_list.json"
    seen = set()
    if cand_file.exists():
        for c in json.loads(cand_file.read_text()).get("candidates", []):
            if c.get("base_x") is None or c.get("base_y") is None or c.get("heading_deg") is None or c.get("pedestal_m") is None:
                skipped += 1
                continue
            pin = None
            if "path_in" in c.get("checks", {}):
                pin = bool(c["checks"]["path_in"].get("passed"))
            key = (round(c["base_x"], 4), round(c["base_y"], 4), round(c["heading_deg"], 3), round(c["pedestal_m"], 4))
            seen.add(key)
            items.append({"source": "search", "layout": idx, "stance_id": f"draw {c['number']}", "label": "", "x": c["base_x"], "y": c["base_y"],
                          "heading_deg": c["heading_deg"], "ped": c["pedestal_m"], "path_in_ok": pin, "exact": exact_from_search(c),
                          "status": c.get("status", ""), "record": str(cand_file)})
    dup = 0
    for spot in ("winner", "rejected"):
        f = lay_dir / f"pedestal_{spot}.json"
        if not f.exists():
            continue
        rec = json.loads(f.read_text())
        if "x" not in rec or "probes" not in rec:
            continue
        for p in rec["probes"]:
            if p.get("q") is None:
                continue
            key = (round(rec["x"], 4), round(rec["y"], 4), round(rec["heading_deg"], 3), round(p["q"], 4))
            if key in seen:
                dup += 1
                continue
            seen.add(key)
            pin = p.get("failed_at") != "path_in"          # the probe runs the path-in check first: it failed there or passed it
            items.append({"source": f"probe_{spot}", "layout": idx, "stance_id": f"probe q={p['q']:.4f}", "label": p.get("label", ""),
                          "x": rec["x"], "y": rec["y"], "heading_deg": rec["heading_deg"], "ped": p["q"], "path_in_ok": pin,
                          "exact": exact_from_probe(p), "status": "", "record": str(f)})
    return items, skipped, dup


def run(runs, out, maps_dir, calc_mode):
    import gc
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "experiments"))
    from src import stance_score as S   # the score's own package is imported before stance_calc (whose loader puts the main project first on sys.path)
    import stance_score_study as ST
    arm = ST.load_arm()
    maps = load_maps(maps_dir)
    SC = scratch_state = None
    if calc_mode:
        import stance_calc as SC            # the calc environment: the camera-study world (study_world changes the working directory)
        from src import scratch_state
    partial_dir = out / "partial"
    rows = []
    notes = {"layouts_scored": 0, "layouts_from_partial": 0, "layouts_without_layout_xy": [], "draws_without_pose": 0,
             "probe_repeats_of_a_draw": 0, "calc_env_builds": 0}
    for lay_dir in sorted(runs.glob("layout_*")):
        idx = int(lay_dir.name.split("_")[1])
        res_file = lay_dir / "result.json"
        lxy = json.loads(res_file.read_text()).get("layout_xy") if res_file.exists() else None
        if not lxy:
            notes["layouts_without_layout_xy"].append(idx)
            continue
        pfile = partial_dir / f"layout_{idx:02d}.json"
        done = read_partial(pfile, idx, maps_dir, calc_mode)
        if done is not None:
            rows.extend(done)
            notes["layouts_from_partial"] += 1
            print(f"layout {idx}: from the partial file", flush=True)
            continue
        scene = ST.scene_for(lxy["beaker"], lxy["hotplate"])
        corr = S.world_corridors(scene)
        items, skipped, dup = layout_items(lay_dir, idx)
        notes["draws_without_pose"] += skipped
        notes["probe_repeats_of_a_draw"] += dup
        notes["layouts_scored"] += 1
        env = {}

        def score_of(it):
            st = S.Stance(float(it["x"]), float(it["y"]), math.radians(float(it["heading_deg"])), float(it["ped"]))
            return S.score_stance(scene, arm, st, path_in_ok=it["path_in_ok"], corr=corr, approach_required=True, reach_maps=maps)

        def calc_of(it):
            if "hook" not in env:                      # built on the first row that needs it (most layouts have none)
                env["env"] = SC.build({"beaker_xy": lxy["beaker"], "hotplate_xy": lxy["hotplate"]})
                env["hook"] = SC.calc_rules(env["env"])
                notes["calc_env_builds"] += 1
            cfails, _detail = env["hook"](S.Stance(float(it["x"]), float(it["y"]), math.radians(float(it["heading_deg"])), float(it["ped"])))
            return cfails

        layout_rows = build_rows(items, score_of, calc_of if calc_mode else None)
        if env:                                        # the scratch cache and the environment are released per layout (the optimizer's OOM fix)
            env.clear()
            scratch_state._HEAD_SCRATCH.clear()
            gc.collect()
        write_partial(pfile, idx, maps_dir, calc_mode, layout_rows)
        rows.extend(layout_rows)
        print(f"layout {idx}: {len(items)} stances, calc on {sum(1 for r in layout_rows if r['calc_applied'])}", flush=True)
    meta = {"runs": str(runs), "out": str(out), "reach_maps": str(maps_dir), "arm_model": str(ROOT / "data" / "stance_score" / "arm_model.json"),
            "calc_rules_included": bool(calc_mode),
            "scope": ("score_stance with the calc hook (M532) on the rows whose no-calc score passes; path_in from the record" if calc_mode else
                      "score_stance with calc=None (M532 calc rules need the MuJoCo environment, not loaded); path_in from the record"),
            "calc_applied_rows": sum(1 for r in rows if r["calc_applied"] is True), "calc_rejected_rows": sum(1 for r in rows if r["calc_reject_rule"]),
            **notes}
    summary = summarise(rows, meta)
    out.mkdir(parents=True, exist_ok=True)
    write_atomic(out / "rows.csv", rows_csv(rows))
    write_atomic(out / "summary.json", json.dumps(summary, indent=1, default=str))
    print_table(summary)
    print(f"\nwritten: {out / 'rows.csv'} and {out / 'summary.json'}")


# ---------- selftest (synthetic records, no scene, no scoring) ----------

def selftest():
    import tempfile
    fails = []

    def check(name, ok, detail=""):
        print(("PASS" if ok else "FAIL"), name, detail)
        if not ok:
            fails.append(name)

    # exact outcome from a search draw
    c_path = {"number": 1, "status": "not_checked", "checks": {"path_in": {"passed": False, "reason": "the creep-in path clips"}}}
    check("exact: a path_in fail is a fail at path_in", exact_from_search(c_path) == ("fail", "path_in", "the creep-in path clips"), str(exact_from_search(c_path)))
    c_body = {"number": 2, "status": "rejected_body_check", "checks": {"path_in": {"passed": True}, "body_check": {"passed": False, "reason": "touches x"}}}
    check("exact: a body fail is a fail at body", exact_from_search(c_body)[:2] == ("fail", "body"), str(exact_from_search(c_body)))
    c_full = {"number": 3, "status": "rejected_full_check", "checks": {"path_in": {"passed": True}, "body_check": {"passed": True},
                                                                       "full_check": {"passed": False, "reason": "home clearance 10 mm"}}}
    check("exact: a full check fail carries its reason", exact_from_search(c_full) == ("fail", "full_check", "home clearance 10 mm"), str(exact_from_search(c_full)))
    c_acc = {"number": 4, "status": "accepted", "checks": {"path_in": {"passed": True}, "body_check": {"passed": True},
                                                           "full_check": {"passed": True}, "dry_run": {"passed": True}}}
    check("exact: accepted is a pass", exact_from_search(c_acc)[0] == "pass")
    c_stop = {"number": 5, "status": "not_checked", "checks": {"path_in": {"passed": True}}}
    check("exact: a draw the search never checked is not_run", exact_from_search(c_stop)[0] == "not_run")
    c_int = {"number": 6, "status": "interrupted", "checks": {"path_in": {"passed": True}, "body_check": {"start": 1}}}
    check("exact: an interrupted draw (no pass/fail written) is not_run", exact_from_search(c_int)[0] == "not_run")

    # exact outcome from a probe
    check("probe: passed is a pass", exact_from_probe({"passed": True, "failed_at": None}) == ("pass", None, ""))
    check("probe: failed_at names the check", exact_from_probe({"passed": False, "failed_at": "full_check", "reason": "ik"})[:2] == ("fail", "full_check"))

    # reason normalisation
    a = norm_reason("at the stance 'nominal' point 2 (grasp, [-1.103, 0.365, 1.005]) has no collision-free solution")
    b = norm_reason("at the stance 'y-1' point 5 (grasp, [-0.9, 0.2, 1.1]) has no collision-free solution")
    check("normalise: stance names and coordinates give one text", a == b, a)
    n = norm_reason("touches openarm_left_link4_collision vs task_hotplate_top at -0.8 mm (limit 0.0 mm)")
    check("normalise: a link number is kept, measured values are not", "link4" in n and "-0.8" not in n and "# mm" in n, n)
    check("normalise: a different link gives a different text", n != norm_reason("touches openarm_left_link3_collision vs task_hotplate_top at -0.8 mm (limit 0.0 mm)"))

    # rule names of the score's fail texts
    fl = ["reach: t is 0.7 m", "base room: footprint within 10 mm of bench", "voxel reach: pick has 4%", "place proxy: no bin", "approach: no clear pick angle",
          "camera: 45% hidden", "view: an object corner", "elbow: nope", "overext: t"]
    check("rules: the rule name is the words before the colon", rule_names(fl) == ["reach", "base room", "voxel reach", "place proxy", "approach",
                                                                                   "camera", "view", "elbow", "overext"], str(rule_names(fl)))
    check("rules: repeats are listed once", rule_names(["reach: a", "reach: b"]) == ["reach"])

    # the four classes and not_run
    check("class: score pass, exact pass", classify(True, "pass") == "agree-pass")
    check("class: score reject, exact fail", classify(False, "fail") == "agree-fail")
    check("class: score pass, exact fail", classify(True, "fail") == "score-pass/exact-fail")
    check("class: score reject, exact pass", classify(False, "pass") == "score-reject/exact-pass")
    check("class: exact not_run is left out", classify(True, "not_run") == NOT_RUN and classify(False, "not_run") == NOT_RUN)

    # rows and grouping: synthetic items through make_row and summarise
    def item(src, lay, exact, pin=True):
        """exact: (result, check, reason) as exact_from_search / exact_from_probe return it."""
        return {"source": src, "layout": lay, "stance_id": f"s{lay}", "x": 0.1, "y": 0.2, "heading_deg": 3.0, "ped": 0.05, "path_in_ok": pin,
                "exact": exact, "status": "", "record": "r"}

    def score(total=None, fails=()):
        return {"total": total, "fails": list(fails), "terms": {"camera": 0.1 if total is not None else None, "load": 0.2 if total is not None else None}}

    items = [
        (item("search", 0, ("pass", None, "")), score(0.3)),                                                    # agree-pass
        (item("search", 0, ("fail", "path_in", "clips")), score(None, ["base room: the straight path in is blocked"])),   # agree-fail
        (item("search", 1, ("fail", "body", "touches a at 1 mm")), score(0.4)),                                  # score-pass/exact-fail
        (item("search", 1, ("fail", "body", "touches a at 2 mm")), score(0.5)),                                  # same cause, other number
        (item("search", 2, ("fail", "full_check", "at the stance 'nominal' point 2 (grasp, [1, 2, 3]) x")), score(0.6)),
        (item("search", 2, ("fail", "full_check", "at the stance 'y+1' point 7 (grasp, [4, 5, 6]) x")), score(0.6)),
        (item("probe_winner", 3, ("pass", None, "")), score(None, ["reach: far", "overext: near"])),              # score-reject/exact-pass
        (item("probe_winner", 3, ("pass", None, "")), score(None, ["reach: far"])),                               # score-reject/exact-pass
        (item("search", 4, ("not_run", None, "")), score(0.1)),                                                    # not run
    ]
    rows = [make_row(i, score_res=s) for i, s in items]
    rows.append(make_row(item("search", 5, ("pass", None, "")), score_error="ValueError: x"))
    check("rows: classes", [r["class"] for r in rows] == ["agree-pass", "agree-fail", "score-pass/exact-fail", "score-pass/exact-fail",
                                                           "score-pass/exact-fail", "score-pass/exact-fail", "score-reject/exact-pass",
                                                           "score-reject/exact-pass", NOT_RUN, ERROR], str([r["class"] for r in rows]))
    sm = summarise(rows, {"test": True})
    check("summary: counts", sm["classes"]["score-pass/exact-fail"] == 4 and sm["classes"]["score-reject/exact-pass"] == 2
          and sm["classes"][NOT_RUN] == 1 and sm["classes"][ERROR] == 1 and sm["stances"] == 10 and sm["scored"] == 9, str(sm["classes"]))
    pf = {g["cause"]: g["count"] for g in sm["disagreement_groups"]["score-pass/exact-fail"]}
    check("group: body reasons that differ only in the number join one group", pf.get("body: touches a at # mm") == 2, str(pf))
    check("group: full-check reasons that differ only in the stance name join one group",
          pf.get("full_check: at the stance 's' point # (grasp, [v]) x") == 2, str(pf))
    rj = sm["disagreement_groups"]["score-reject/exact-pass"]
    check("group: score-reject/exact-pass by the hard rule set", len(rj) == 2 and {g["cause"] for g in rj} == {"rules: overext + reach", "rules: reach"},
          str([g["cause"] for g in rj]))

    # --calc merge (fake calc hook; no scene): the calc rules only reject, and the class is recomputed
    calc_items = [
        (item("search", 6, ("fail", "full_check", "x")), score(0.5)),     # calc body rejects: exact fail -> agree-fail
        (item("search", 6, ("pass", None, "")), score(0.5)),              # calc passes: stays agree-pass
        (item("search", 6, ("pass", None, "")), score(0.5)),              # calc view rejects an exact pass: score-reject/exact-pass
        (item("search", 6, ("fail", "body", "y")), score(None, ["reach: far"])),   # no-calc reject: the calc hook is not called
    ]
    hook_calls = []
    calc_answer = {id(calc_items[0][0]): ["calc body: touches a at 1 mm"],
                   id(calc_items[2][0]): ["calc view: an object corner is 3.0 % from the image edge"]}

    def fake_calc(it):
        hook_calls.append(id(it))
        return calc_answer.get(id(it), [])

    # the no-calc result for each item (the same objects), then the calc pass over the items
    def score_of(it):
        return next(s for i, s in calc_items if i is it)

    crows = build_rows([i for i, _s in calc_items], score_of, fake_calc)
    check("calc: the hook runs only on rows whose no-calc score passes", len(hook_calls) == 3, str(hook_calls))
    check("calc: a body reject turns an exact fail into agree-fail",
          crows[0]["class"] == "agree-fail" and crows[0]["calc_reject_rule"] == "calc body" and crows[0]["score_pass"] is False
          and crows[0]["calc_applied"] is True and crows[0]["hard_rules"] == "calc body", str({k: crows[0][k] for k in ("class", "hard_rules", "calc_reject_rule")}))
    check("calc: a pass stays agree-pass with calc_applied and no reject rule",
          crows[1]["class"] == "agree-pass" and crows[1]["calc_applied"] is True and crows[1]["calc_reject_rule"] == "")
    check("calc: a view reject on an exact pass is a score-reject/exact-pass (the rule is named)",
          crows[2]["class"] == "score-reject/exact-pass" and crows[2]["calc_reject_rule"] == "calc view", crows[2]["class"])
    check("calc: a no-calc reject keeps its result and calc_applied is False",
          crows[3]["class"] == "agree-fail" and crows[3]["calc_applied"] is False and crows[3]["hard_rules"] == "reach")
    csum = summarise(crows, {"test": True})
    check("calc: the cause of a calc reject is its rule", {g["cause"] for g in csum["disagreement_groups"]["score-reject/exact-pass"]} == {"rules: calc view"})

    def failing_calc(it):
        raise RuntimeError("env gone")

    erow = build_rows([item("search", 7, ("fail", "full_check", "x"))], lambda it: score(0.4), failing_calc)[0]
    check("calc: a raise in the hook is a score-error row, not a stop", erow["class"] == ERROR and erow["calc_reject_rule"] == "error")

    # partial files: a finished layout is kept, and a restart with other maps or mode stops
    with tempfile.TemporaryDirectory(dir=str(ROOT / "data")) as td:
        pdir = Path(td) / "partial"
        pfile = pdir / "layout_07.json"
        check("partial: a missing file reads as None", read_partial(pfile, 7, "maps_a", True) is None)
        write_partial(pfile, 7, "maps_a", True, crows)
        back = read_partial(pfile, 7, "maps_a", True)
        check("partial: the rows come back as written", back == crows and not any(p.name.endswith(".tmp") for p in pdir.iterdir()))
        stopped = False
        try:
            read_partial(pfile, 7, "maps_b", True)
        except SystemExit:
            stopped = True
        check("partial: other maps stop the run", stopped)
        stopped = False
        try:
            read_partial(pfile, 7, "maps_a", False)
        except SystemExit:
            stopped = True
        check("partial: the no-calc mode does not read a calc file", stopped)

    # atomic write: files appear complete and no .tmp is left
    with tempfile.TemporaryDirectory(dir=str(ROOT / "data")) as td:
        d = Path(td)
        write_atomic(d / "rows.csv", rows_csv(rows))
        write_atomic(d / "summary.json", json.dumps(sm, indent=1, default=str))
        back = json.loads((d / "summary.json").read_text())
        check("write: summary.json reads back", back["stances"] == 10)
        check("write: rows.csv has a header and one line per row", len((d / "rows.csv").read_text().splitlines()) == len(rows) + 1)
        check("write: no tmp file left", not any(p.name.endswith(".tmp") for p in d.iterdir()))
    print("selftest:", "PASS" if not fails else f"FAIL ({len(fails)}: {fails})")
    return 0 if not fails else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--runs", help="the 30-layout run folder (layout_NN/ inside)")
    ap.add_argument("--out", help="output folder (rows.csv, summary.json)")
    ap.add_argument("--maps", default=str(REACH_MAPS), help="reach maps folder for the voxel rule (default data/reach_map_ext; the Dec 3 search used data/reach_map)")
    ap.add_argument("--calc", action="store_true", help="add the M532 calc hard rules (loads the camera-study world; needs a scene: run through run_capped)")
    ap.add_argument("--selftest", action="store_true", help="synthetic rows; no scene, no scoring")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    if not a.runs or not a.out:
        ap.error("--runs and --out are needed (or --selftest)")
    # absolute paths: the calc loader changes the working directory (study_world.py), so a relative path would then point elsewhere
    runs = Path(a.runs).expanduser().resolve()
    if not runs.is_dir():
        ap.error(f"no run folder {runs}")
    maps_dir = Path(a.maps).expanduser().resolve()
    if not (maps_dir / "left_bin0.npz").exists():
        ap.error(f"no reach maps in {maps_dir}")
    run(runs, Path(a.out).expanduser().resolve(), maps_dir, a.calc)


if __name__ == "__main__":
    main()
