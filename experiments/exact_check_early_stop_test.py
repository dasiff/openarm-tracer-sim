"""Offline proof of the exact check's early stop (Dec 14 run, item 1a; decisions-log M640 to M643). Pure json and numpy-free: no simulation, no run_capped.

For every candidate with a per-part record (the profile records of experiments/exact_check_profile.py: 100 sampled + 15 other full-check passers
= 115 of the 911 computed checks), the verdict of a normal check (stops at its first failed part, in the computed order) is compared with the
verdict of a check that runs every part (analysis mode). Both are computed from the same per-part answers.

Checks (exit 0 only if all pass):
  1. the order file equals the order computed from the profile records now (src/check_order.compute_order), and it keeps the fixed pairs;
  2. for every profiled candidate: early-stop verdict (ok, and the first failed part) == run-every-part verdict.
Reported, not a failure: how many candidates' recorded whole-check verdict differs from the per-part answers (open issues 1 and 2 of
docs/reports/20261213_0540_exact_check_profile.md: the standalone parts differ from the in-check parts in two passers). The live proof
(experiments/exact_check_early_stop_live.py) runs the real check and is the evidence for the in-check verdicts.

usage: python experiments/exact_check_early_stop_test.py [--profile <file> ...] [--order <file>]
"""
import argparse
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src import check_order as co                                 # noqa: E402
from src.task_config import FULLCHECK_PART_CFG                    # noqa: E402

DEFAULT_PROFILE = ["experiments/exact_check_records/sample100.jsonl", "experiments/exact_check_records/passers.jsonl"]


def load(paths):
    seen, out = set(), []
    for p in paths:
        for line in open(PROJECT_ROOT / p if not Path(p).is_absolute() else p):
            if line.strip():
                r = json.loads(line)
                if "parts" in r and r["id"] not in seen:
                    seen.add(r["id"])
                    out.append(r)
    return out


def normal_verdict(rec, order):
    """Stop at the first failed part in the order: (ok, first failed part or None, parts that ran)."""
    ran = []
    for p in order:
        ok = rec["parts"][p]["ok"]
        if ok is None:
            continue
        ran.append(p)
        if not ok:
            return False, p, ran
    return True, None, ran


def all_verdict(rec, order):
    """Every part runs: (ok, first failed part in the order or None, parts that ran)."""
    ran = [p for p in order if rec["parts"][p]["ok"] is not None]
    failed = [p for p in order if rec["parts"][p]["ok"] is False]
    return (not failed), (failed[0] if failed else None), ran


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--profile", nargs="+", default=DEFAULT_PROFILE)
    ap.add_argument("--order", default=FULLCHECK_PART_CFG["order_file"])
    a = ap.parse_args()
    recs = load(a.profile)
    stats = co.part_stats(recs)
    computed = co.compute_order(stats)
    fails = []

    # 1. the order file
    order_path = PROJECT_ROOT / a.order if not Path(a.order).is_absolute() else Path(a.order)
    doc = json.load(open(order_path))
    file_order = tuple(doc["order"])
    same = file_order == computed
    print(f"order file {order_path}: {' > '.join(file_order)}")
    print(f"recomputed from the {len(recs)} records: {' > '.join(computed)}  -> {'SAME' if same else 'DIFFERENT'}")
    if not same:
        fails.append("order file differs from the order computed from the records (regenerate it)")
    bad = co.validate_order(file_order)
    print(f"fixed pairs and permutation: {'OK' if not bad else bad}")
    if bad:
        fails.append(bad)

    # 2. early stop equals run-every-part, per candidate
    n_eq, n_diff, n_rec_mismatch, first_counts, ran_normal, ran_all = 0, [], 0, {}, [], []
    for r in recs:
        ok_e, first_e, ran_e = normal_verdict(r, file_order)
        ok_a, first_a, ran_a = all_verdict(r, file_order)
        if (ok_e, first_e) == (ok_a, first_a):
            n_eq += 1
        else:
            n_diff.append(r["id"])
        first_counts[str(first_e)] = first_counts.get(str(first_e), 0) + 1
        ran_normal.append(len(ran_e))
        ran_all.append(len(ran_a))
        rec_ok = r["recorded"]["ok"]
        if rec_ok != ok_a:
            n_rec_mismatch += 1
    print(f"candidates with per-part records: {len(recs)}")
    print(f"early stop verdict == run-every-part verdict (ok and first failed part): {n_eq} of {len(recs)}")
    print(f"first failed part under the order (normal runs): {dict(sorted(first_counts.items(), key=lambda kv: -kv[1]))}")
    print(f"parts run per candidate: normal median {sorted(ran_normal)[len(ran_normal) // 2]}, run-every-part median {sorted(ran_all)[len(ran_all) // 2]} (of {len(file_order)})")
    print(f"recorded whole-check verdict differs from the standalone per-part verdict: {n_rec_mismatch} (open issue 2: the two passers; see the live proof)")
    if n_diff:
        fails.append(f"{len(n_diff)} candidates differ: {n_diff[:5]}")
    print("RESULT", "PASS" if not fails else "FAIL: " + "; ".join(fails))
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
