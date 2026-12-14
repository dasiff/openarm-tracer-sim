"""Live proof of the exact check's early stop (Dec 14 run, item 1a; decisions-log M640 to M643). Loads the real check (one simulation, one FullCheck).

For each chosen recorded stance (default: a view failure, a place failure, an ik failure, and two full-check passers, one of them the
open-issue-2 passer whose ik fails standalone) the real check is run four times from the saved start state, with no cache:

  A  normal, computed order        (what a normal run does now: stops at its first failed part)
  B  analysis (every part), computed order
  C  analysis (every part), GROUPS order (today's order, the fallback)
  D  normal, GROUPS order          (today's behaviour: compared with the recorded answer)

Checks reported:
  1. A == B on the verdict (ok) and on the first failed part (the early stop does not change the answer);
  2. B == C per part (ok, failed names, reason): the order does not change any part's answer on these stances;
  3. D == the recorded answer (ok, failed, reason): the replay reproduces the record, as in the profile.
The stance inputs and the start state are restored before each run exactly as experiments/exact_check_profile.py does. The sim-truth base pose
stand-in is pinned there too (no localizer in this run).

usage: python experiments/exact_check_early_stop_live.py --records <checks.jsonl> [--profile <file> ...] [--out <json>] [--ids a,b,c,d]
Writes the summary to --out (atomically) and prints a table. Exit 0 if all three checks hold on every stance.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

from src import base_pose_source                                  # noqa: E402
from src import bench_stance as bs                                 # noqa: E402
from src.full_check import GROUPS, FullCheck                       # noqa: E402
from src.task_config import TASK_CFG                               # noqa: E402
from exact_check_profile import load_records, restore_scene        # noqa: E402

OPEN_ISSUE_2 = "303488-20261211224415-1"                          # a passer whose ik fails standalone (profile report, open issue 2)


def read_profile(paths):
    out = {}
    for p in paths:
        for line in open(p):
            if line.strip():
                r = json.loads(line)
                if "parts" in r:
                    out.setdefault(r["id"], r)
    return out


def choose(records, profile, ids=None):
    """Four stances: the first recorded failure at view, at place and at ik (sample), and two passers (one is the open-issue-2 passer)."""
    if ids:
        by = {r["id"]: r for r in records}
        return [by[i] for i in ids]
    rec_fail = {}
    for r in records:
        if not r["result"]["ok"] and r["id"] in profile:
            rec_fail.setdefault(r["result"]["failed"][0] if r["result"]["failed"] else "?", r)
    passers = [r for r in records if r["result"]["ok"] and r["id"] in profile]
    chosen = [rec_fail["view"], rec_fail["place_angle_window"], rec_fail["ik"]]
    chosen.append(next(r for r in passers if r["id"] == OPEN_ISSUE_2))
    chosen.append(next(r for r in passers if r["id"] != OPEN_ISSUE_2))
    return chosen


def run_one(fc, rec, order, all_parts):
    """One real check of the record's stance from its saved start state, with no cache. Returns the answer dict (ok, failed, reason, parts)."""
    fc.part_order = tuple(order)
    fc.run_all_parts = bool(all_parts)
    restore_scene(fc, rec)
    start = fc._snapshot()
    fc._restore(start)
    t0 = time.perf_counter()
    r = fc.check(tuple(rec["stance_raw"]), rec["points"], rec["objects"], approach_bin=rec["approach_bin"], all_angles=rec["all_angles"],
                 use_cache=False, seed=rec["seed"])
    out = {"ok": bool(r["ok"]), "failed": list(r["failed"]), "reason": r["reason"], "seconds": round(time.perf_counter() - t0, 2)}
    if all_parts:
        out["parts"] = r.get("parts", {})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--records", required=True, help="the run's checks.jsonl (the full inputs of each recorded check)")
    ap.add_argument("--profile", nargs="+", default=["data/exact_check/sample100.jsonl", "data/exact_check/passers.jsonl"])
    ap.add_argument("--maps-dir", default="data/reach_map")
    ap.add_argument("--ids", default=None, help="comma-separated record ids (default: the four chosen stances)")
    ap.add_argument("--out", default="data/exact_check/early_stop_live.json")
    a = ap.parse_args()

    base_pose_source.set_setting(base_pose_source.SIM_TRUTH)       # as the profile: no localizer in this run (NAV-12 has no silent fallback)
    records = load_records(a.records)
    profile = read_profile([str(PROJECT_ROOT / p) if not Path(p).is_absolute() else p for p in a.profile])
    chosen = choose(records, profile, a.ids.split(",") if a.ids else None)
    print("stances:", [(r["id"], "recorded " + (",".join(r["result"]["failed"]) or "pass")) for r in chosen], flush=True)

    t0 = time.time()
    fc = FullCheck(maps=bs.load_maps(a.maps_dir), task_cfg=TASK_CFG, say=lambda *_: None, maps_dir=a.maps_dir, failure_log_dir=None)
    print(f"check loaded in {time.time() - t0:.1f} s; computed order {list(fc.part_order)} ({fc.part_order_source})", flush=True)
    computed = tuple(fc.part_order)
    gorder = tuple(GROUPS)

    results, bad = [], []
    for rec in chosen:
        row = {"id": rec["id"], "recorded": {"ok": rec["result"]["ok"], "failed": rec["result"]["failed"], "reason": rec["result"]["reason"]}}
        for tag, order, allp in (("A", computed, False), ("B", computed, True), ("C", gorder, True), ("D", gorder, False)):
            row[tag] = run_one(fc, rec, order, allp)
            print(f"  {rec['id']} {tag}: ok {row[tag]['ok']} failed {row[tag]['failed']} ({row[tag]['seconds']} s)", flush=True)
        # 1. early stop equals run-every-part
        c1 = (row["A"]["ok"], row["A"]["failed"][:1]) == (row["B"]["ok"], row["B"]["failed"][:1])
        # 2. the order does not change any part's answer (every part, analysis mode, computed vs GROUPS)
        parts_b = row["B"]["parts"]
        parts_c = row["C"]["parts"]
        diff_parts = [p for p in GROUPS if parts_b.get(p) != parts_c.get(p)]
        c2 = not diff_parts
        # 3. the GROUPS-order normal check reproduces the record
        c3 = (row["D"]["ok"], row["D"]["failed"], row["D"]["reason"]) == (row["recorded"]["ok"], row["recorded"]["failed"], row["recorded"]["reason"])
        row["checks"] = {"early_stop_equals_all_parts": c1, "order_independent_per_part": c2, "groups_normal_reproduces_record": c3}
        row["parts_differing_between_orders"] = diff_parts
        row["parts_in_analysis"] = {p: {"ok": parts_b[p]["ok"], "failed": parts_b[p]["failed"]} for p in computed if p in parts_b}
        if not (c1 and c2 and c3):
            bad.append(rec["id"])
        results.append(row)
        print(f"  {rec['id']} checks: early=all {c1}, order-independent {c2} {diff_parts or ''}, groups normal = record {c3}", flush=True)

    n = len(results)
    summary = {"stances": n, "early_stop_equals_all_parts": sum(r["checks"]["early_stop_equals_all_parts"] for r in results),
               "order_independent_per_part": sum(r["checks"]["order_independent_per_part"] for r in results),
               "groups_normal_reproduces_record": sum(r["checks"]["groups_normal_reproduces_record"] for r in results),
               "computed_order": list(computed), "groups_order": list(gorder), "order_source": fc.part_order_source,
               "generated": time.strftime("%Y-%m-%d %H:%M:%S"), "results": results}
    out = Path(a.out) if Path(a.out).is_absolute() else PROJECT_ROOT / a.out
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(out.suffix + ".tmp")
    with open(tmp, "w") as f:
        json.dump(summary, f, indent=1)
    os.replace(tmp, out)
    print(f"stances {n}: early=all {summary['early_stop_equals_all_parts']}, order-independent {summary['order_independent_per_part']}, "
          f"GROUPS normal = record {summary['groups_normal_reproduces_record']}; written {out}", flush=True)
    print("RESULT", "PASS" if not bad else f"FAIL on {bad}", flush=True)
    sys.exit(0 if not bad else 1)


if __name__ == "__main__":
    main()
