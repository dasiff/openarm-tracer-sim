"""Before and after the D4 quick-score change (reach limit 0.745 m, soft preference from 0.65 m, elbow beyond 0.634 m; decision rows M840 to M844).

Reads two folders written by experiments/stance_score_vs_exact.py (rows.csv): the before run (old score) and the after run (new score), for one
layout set (Dec 3 or Shabbat). Read-only: no MuJoCo, no new episodes. Prints the tables and writes <out>/compare.json.

Per layout: the score's chosen stance = the passing stance with the lowest total (search draws and pedestal probes together). A layout "changes"
when its chosen stance id differs. A layout "loses all candidates" when it has a passing stance before and none after.

    python experiments/quickscore_5b_compare.py --before data/quickscore_5b/before_dec3 --after data/quickscore_5b/after_dec3 --out data/quickscore_5b/compare_dec3.json
"""

import argparse
import csv
import json
import os
from collections import Counter, defaultdict
from pathlib import Path


def load(folder):
    rows = list(csv.DictReader(open(Path(folder) / "rows.csv", newline="")))
    return rows


def key(r):
    return (r["layout"], r["source"], r["stance_id"], r["base_x"], r["base_y"], r["heading_deg"], r["pedestal_m"])


def passing(r):
    return r["score_pass"] in ("True", "true")


def quant(v):
    if not v:
        return None
    v = sorted(v)
    def q(p):
        i = (len(v) - 1) * p
        lo, hi = int(i), min(int(i) + 1, len(v) - 1)
        return v[lo] + (v[hi] - v[lo]) * (i - lo)
    return {"n": len(v), "min": round(v[0], 4), "q25": round(q(0.25), 4), "median": round(q(0.5), 4), "q75": round(q(0.75), 4), "max": round(v[-1], 4)}


def chosen(rows):
    best = {}
    for r in rows:
        if not passing(r):
            continue
        t = float(r["score_total"])
        L = r["layout"]
        if L not in best or t < best[L][0]:
            best[L] = (t, r)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--before", required=True)
    ap.add_argument("--after", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    B, A = load(a.before), load(a.after)
    bk = {key(r): r for r in B}
    ak = {key(r): r for r in A}
    same_set = set(bk) == set(ak)
    cb, ca = chosen(B), chosen(A)
    layouts = sorted(set(r["layout"] for r in B), key=lambda s: int(s))
    per = []
    changed, lost_all, gained_first = [], [], []
    for L in layouts:
        b = cb.get(L)
        c = ca.get(L)
        rec = {"layout": L, "before_chosen": None, "before_total": None, "before_exact": None, "after_chosen": None, "after_total": None, "after_exact": None}
        if b:
            rec.update(before_chosen=b[1]["stance_id"], before_total=round(b[0], 4), before_exact=b[1]["exact_result"])
        if c:
            rec.update(after_chosen=c[1]["stance_id"], after_total=round(c[0], 4), after_exact=c[1]["exact_result"])
        same = (b is not None and c is not None and b[1]["stance_id"] == c[1]["stance_id"] and b[1]["source"] == c[1]["source"])
        rec["changed"] = (not same) and not (b is None and c is None)
        if rec["changed"]:
            changed.append(L)
        if b is not None and c is None:
            lost_all.append(L)
        if b is None and c is not None:
            gained_first.append(L)
        per.append(rec)
    # pass counts and hard-rule changes per stance
    pass_b = sum(passing(r) for r in B)
    pass_a = sum(passing(r) for r in A)
    flips = Counter()
    for k in bk.keys() & ak.keys():
        pb, pa = passing(bk[k]), passing(ak[k])
        if pb and not pa:
            flips["pass -> fail"] += 1
        elif pa and not pb:
            flips["fail -> pass"] += 1
    newly_failed_rules = Counter()
    newly_passed_rules = Counter()
    for k in bk.keys() & ak.keys():
        if passing(bk[k]) != passing(ak[k]):
            tgt = newly_failed_rules if passing(bk[k]) else newly_passed_rules
            for rule in (ak[k]["hard_rules"] if passing(bk[k]) else bk[k]["hard_rules"]).split(";"):
                if rule:
                    tgt[rule] += 1
    # exact outcome of the score's chosen stance (record)
    def exact_of(ch):
        return Counter(v[1]["exact_result"] for v in ch.values())
    out = {
        "same_stance_set": same_set,
        "stances": len(B),
        "layouts": len(layouts),
        "passing_before": pass_b,
        "passing_after": pass_a,
        "flips": dict(flips),
        "stances_newly_failing_by_new_rule": dict(newly_failed_rules),
        "stances_newly_passing_by_old_rule": dict(newly_passed_rules),
        "score_distribution_before": quant([float(r["score_total"]) for r in B if passing(r)]),
        "score_distribution_after": quant([float(r["score_total"]) for r in A if passing(r)]),
        "chosen_score_before": quant([v[0] for v in cb.values()]),
        "chosen_score_after": quant([v[0] for v in ca.values()]),
        "layouts_with_candidates_before": len(cb),
        "layouts_with_candidates_after": len(ca),
        "chosen_changed": changed,
        "chosen_changed_count": len(changed),
        "layouts_losing_all_candidates": lost_all,
        "layouts_gaining_first_candidate": gained_first,
        "chosen_exact_before": dict(exact_of(cb)),
        "chosen_exact_after": dict(exact_of(ca)),
        "per_layout": per,
    }
    tmp = a.out + ".tmp"
    with open(tmp, "w") as f:
        json.dump(out, f, indent=1)
    os.replace(tmp, a.out)
    print(f"stances {len(B)} (same set in both runs: {same_set}); layouts {len(layouts)}")
    print(f"passing stances: before {pass_b}, after {pass_a}; flips {dict(flips)}")
    print(f"layouts with a score-passing stance: before {len(cb)}, after {len(ca)}")
    print(f"chosen stance changes: {len(changed)} layouts {changed}")
    print(f"layouts losing all candidates: {lost_all}; gaining a first candidate: {gained_first}")
    print(f"passing score distribution before {out['score_distribution_before']}")
    print(f"passing score distribution after  {out['score_distribution_after']}")
    print(f"chosen score before {out['chosen_score_before']}")
    print(f"chosen score after  {out['chosen_score_after']}")
    print(f"exact result of chosen before {out['chosen_exact_before']}; after {out['chosen_exact_after']}")
    print(f"newly failing stances (passed before) by the new hard rules: {dict(newly_failed_rules)}")
    print(f"newly passing stances (failed before) by the old hard rules that rejected them: {dict(newly_passed_rules)}")
    for rec in per:
        if rec["changed"] or rec["before_chosen"] is None or rec["after_chosen"] is None:
            print("  ", rec)


if __name__ == "__main__":
    main()
