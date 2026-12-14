"""Regenerates the exact check's part order from the profile records (Dec 14 run, item 1a; decisions-log M640, M641).

The profile records are written by experiments/exact_check_profile.py (one JSON line per candidate, per-part times and pass/fail).
This script reads them, computes the order with src/check_order.py (median cost / failure rate, ascending) and writes the order file
that src/full_check.py reads (FULLCHECK_PART_CFG["order_file"], default experiments/exact_check_part_order.json), atomically.

usage:
    python experiments/exact_check_order_regen.py --profile experiments/exact_check_records/sample100.jsonl experiments/exact_check_records/passers.jsonl [--out <file>]

No simulation is loaded (numpy-free, pure json): no run_capped needed.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src import check_order as co                                 # noqa: E402
from src.task_config import FULLCHECK_PART_CFG                    # noqa: E402


def read_records(paths):
    """The profile records of the files, one per candidate id (a repeated id is kept once, the first seen)."""
    seen, out = set(), []
    for path in paths:
        for line in open(path):
            if not line.strip():
                continue
            rec = json.loads(line)
            if "parts" not in rec or rec.get("id") in seen:
                continue
            seen.add(rec.get("id"))
            out.append(rec)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--profile", nargs="+", required=True, help="profile records (JSON lines) from experiments/exact_check_profile.py")
    ap.add_argument("--out", default=FULLCHECK_PART_CFG["order_file"], help="the order file (default: the configured one)")
    a = ap.parse_args()
    recs = read_records(a.profile)
    stats = co.part_stats(recs)
    order = co.compute_order(stats)
    print(f"records {len(recs)} (distinct ids) from {len(a.profile)} file(s)")
    print(f"{'part':<10} {'ran':>4} {'fails':>5} {'median s':>9} {'fail rate':>9} {'median/rate':>11}")
    for p in co.PARTS:
        s = stats[p]
        rt = co.ratio(stats, p)
        print(f"{p:<10} {s['ran']:>4} {s['fails']:>5} {s['mean_s']:>9.3f} {(s['fail_rate'] or 0):>9.3f} {('never failed' if rt is None else f'{rt:.3f}'):>11}")
    never = [p for p in co.PARTS if stats[p]["fails"] == 0]
    print("order:", " > ".join(order), "(PROVISIONAL: never-failed parts last)" if never else "")
    out = co.write_order(a.out, order, stats, {"records": len(recs), "profile_files": [str(p) for p in a.profile]})
    print("written", out)


if __name__ == "__main__":
    main()
