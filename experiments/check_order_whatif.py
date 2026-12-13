"""Offline what-if: the order of the six full-check parts with an early exit at the first failure (task F9, Dec 13).

No simulation runs here. The per-part times and pass/fail results come from the exact-check profile
(experiments/exact_check_profile.py; data in data/exact_check/ of the exact-check-profile worktree), each part
run alone from the same saved state. The population counts (911 computed checks, 17 passers, 894 failures, and
the first failing group under today's order) come from the Shabbat 30-layout records (checks.jsonl).

Model (stated in the report):
  * A failing candidate stops at the first part of the order that fails alone; its cost is the sum of the
    part times up to and including that part. A passing candidate runs all six parts.
  * Constraint: place uses the random starts drawn after the IK path check (full_check.py, part 5), so
    ik must come before place. Every other pair is free: clearance, body, view and occlusion draw no random
    numbers and read no output of another part, and ik draws from the seed's start state either way.
  * The trial run (dry_run) runs only on candidates that pass all six parts and needs their approach angles,
    so it always comes last. It is order-independent and is reported apart from the six parts.
  * Group times are upper bounds (the real check also stops inside a group at its first failing item).

Usage (from the worktree, venv active):
    python experiments/check_order_whatif.py [--sample PATH] [--passers PATH] [--records PATH] [--boot N] [--out PATH]
Prints the tables; the report is written by hand from this output.
"""

import argparse
import itertools
import json
import os
import statistics as st

import numpy as np

PARTS = ["clearance", "body", "view", "occlusion", "ik", "place"]           # full_check.GROUPS, today's order
NAME_TO_PART = {"home_clearance": "clearance", "placed_beaker": "clearance", "body": "body", "view": "view",
                "occlusion": "occlusion", "ik": "ik", "place_angle_window": "place"}
DEFAULT_DIR = "/home/vboxuser/projects/ot-exact-check/data/exact_check"
DEFAULT_RECORDS = "/home/vboxuser/runs/layouts30_shabbat/code/data/logs/stance_failures/checks.jsonl"
SEED = 20261213


def load(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def valid_orders():
    """All orders of the six parts with ik before place (the only dependency)."""
    out = []
    for perm in itertools.permutations(PARTS):
        if perm.index("ik") < perm.index("place"):
            out.append(perm)
    return out


def fail_cost(order, times, failing):
    """Time until the first failing part of the order (inclusive); all parts if none fails."""
    total = 0.0
    for p in order:
        total += times[p]
        if p in failing:
            return total
    return total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sample", default=os.path.join(DEFAULT_DIR, "sample100.jsonl"))
    ap.add_argument("--passers", default=os.path.join(DEFAULT_DIR, "passers.jsonl"))
    ap.add_argument("--records", default=DEFAULT_RECORDS)
    ap.add_argument("--boot", type=int, default=2000)
    ap.add_argument("--out", default="")
    args = ap.parse_args()

    sample = load(args.sample)
    passers = load(args.passers)

    # ---- per-candidate data: times and standalone fail flags for each part
    def times_of(r):
        return {p: float(r["parts"][p]["seconds"]) for p in PARTS}

    def fails_of(r):
        return {p for p in PARTS if not r["parts"][p]["ok"]}

    fail_recs = [r for r in sample if not r["recorded"]["ok"]]
    pass_recs = [r for r in sample if r["recorded"]["ok"]] + passers
    assert len(fail_recs) == 98 and len(pass_recs) == 17, (len(fail_recs), len(pass_recs))
    for r in fail_recs:
        assert fails_of(r), r["id"]
    # the two passers whose ik fails alone (open issue 2 of the profile report)
    ik_alone = [r["id"] for r in pass_recs if fails_of(r) == {"ik"}]

    orders = valid_orders()
    today = tuple(PARTS)
    cheapest = tuple(sorted(PARTS, key=lambda p: st.median(times_of(r)[p] for r in sample)))

    # cost matrix: rows = failing candidates, columns = valid orders
    F = np.array([[fail_cost(o, times_of(r), fails_of(r)) for o in orders] for r in fail_recs])
    P = np.array([[fail_cost(o, times_of(r), set()) for o in orders] for r in pass_recs])   # passers: all six
    # sensitivity: passers with their standalone ik failure taken at face value
    P_alt = np.array([[fail_cost(o, times_of(r), fails_of(r)) for o in orders] for r in pass_recs])

    N_FAIL, N_PASS = 894, 17
    N_ALL = N_FAIL + N_PASS
    fail_mean = F.mean(axis=0)
    pass_mean = P.mean(axis=0)
    weighted = (N_FAIL * fail_mean + N_PASS * pass_mean) / N_ALL
    weighted_alt = (N_FAIL * fail_mean + N_PASS * P_alt.mean(axis=0)) / N_ALL

    def row_of(order):
        i = orders.index(order)
        return {"order": " > ".join(order), "fail_mean": fail_mean[i], "fail_median": float(np.median(F[:, i])),
                "pass_mean": pass_mean[i], "pass_median": float(np.median(P[:, i])), "weighted": weighted[i],
                "hours_911": weighted[i] * N_ALL / 3600.0, "weighted_alt": weighted_alt[i]}

    print("== part timing (sample of 98 failures and 17 passers)")
    for p in PARTS:
        print(f"  {p:10s} median {st.median(times_of(r)[p] for r in sample):7.2f} s   mean {st.mean(times_of(r)[p] for r in sample):7.2f} s")
    print("  ik-alone passers (standalone ik fails, whole check passed):", ik_alone)

    print("\n== orders")
    print(f"  valid orders (ik before place): {len(orders)} of {len(list(itertools.permutations(PARTS)))}")
    rows = [row_of(today), row_of(cheapest)]
    print(f"  today   : {' > '.join(today)}")
    print(f"  cheapest: {' > '.join(cheapest)} (by median time)")
    hdr = f"{'order':60s} {'fail mean':>10s} {'fail med':>9s} {'pass mean':>10s} {'pass med':>9s} {'weighted':>9s} {'hours/911':>10s}"
    print(hdr)
    for r in rows:
        print(f"{r['order']:60s} {r['fail_mean']:10.2f} {r['fail_median']:9.2f} {r['pass_mean']:10.2f} {r['pass_median']:9.2f} {r['weighted']:9.2f} {r['hours_911']:10.2f}")

    best = int(np.argmin(weighted))
    best_row = row_of(orders[best])
    ranked = np.argsort(weighted)
    print("\n== fastest weighted mean (all valid orders)")
    print(f"  best: {best_row['order']}  weighted {best_row['weighted']:.2f} s  (fail mean {best_row['fail_mean']:.2f}, fail median {best_row['fail_median']:.2f})")
    print(f"  today's order weighted {row_of(today)['weighted']:.2f} s; saving {row_of(today)['weighted'] - best_row['weighted']:.2f} s per candidate")
    print("  top 5:")
    for i in ranked[:5]:
        r = row_of(orders[i])
        print(f"    {r['weighted']:7.2f}  fail mean {r['fail_mean']:7.2f}  fail med {r['fail_median']:6.2f}  {r['order']}")
    print("  worst 3:")
    for i in ranked[-3:]:
        r = row_of(orders[i])
        print(f"    {r['weighted']:7.2f}  fail mean {r['fail_mean']:7.2f}  {r['order']}")
    best_med = int(np.argmin(np.median(F, axis=0)))
    print(f"  order with the lowest failure MEDIAN: {' > '.join(orders[best_med])} (median {np.median(F[:, best_med]):.2f} s, mean {fail_mean[best_med]:.2f} s)")
    print(f"  sensitivity (ik-alone passers at face value): best {' > '.join(orders[int(np.argmin(weighted_alt))])}")

    # ---- bootstrap over the 98 sampled failures (order of the best-order frequency)
    rng = np.random.default_rng(SEED)
    idx = rng.integers(0, len(fail_recs), size=(args.boot, len(fail_recs)))
    W = np.zeros((args.boot, len(fail_recs)))              # resample counts per failing candidate
    np.add.at(W, (np.repeat(np.arange(args.boot), len(fail_recs)), idx.ravel()), 1.0)
    boot_means = (W @ F) / len(fail_recs)                 # (boot, orders)
    winners = np.argmin(boot_means, axis=1)
    counts = np.bincount(winners, minlength=len(orders))
    top = np.argsort(-counts)[:5]
    print(f"\n== bootstrap over the 98 failures ({args.boot} resamples): how often each order is fastest")
    for i in top:
        print(f"  {counts[i] / args.boot:6.1%}  {' > '.join(orders[i])}")
    print(f"  today's order fastest in {counts[orders.index(today)] / args.boot:.1%} of resamples")

    # ---- representativeness: first failing group under today's order, population vs sample
    recs = load(args.records)
    comp = [r for r in recs if "result" in r]
    pop_first = {}
    for r in comp:
        if not r["result"]["ok"]:
            groups = [NAME_TO_PART[n] for n in r["result"]["failed"]]
            first = min(groups, key=PARTS.index)
            pop_first[first] = pop_first.get(first, 0) + 1
    samp_first = {}
    for r in fail_recs:
        first = next(p for p in today if p in fails_of(r))
        samp_first[first] = samp_first.get(first, 0) + 1
    print("\n== first failing part under today's order: population (894 failures) vs sample (98)")
    for p in today:
        print(f"  {p:10s} population {pop_first.get(p, 0):4d} ({pop_first.get(p, 0) / N_FAIL:6.1%})   sample {samp_first.get(p, 0):3d} ({samp_first.get(p, 0) / len(fail_recs):6.1%})")
    # stratified estimate of today's fail mean: population weights x sample mean cost per first-failing group
    i_today = orders.index(today)
    strat = 0.0
    for p in today:
        sel = [k for k, r in enumerate(fail_recs) if next(q for q in today if q in fails_of(r)) == p]
        if sel:
            strat += pop_first.get(p, 0) / N_FAIL * F[sel, i_today].mean()
    print(f"  today's fail mean: simple sample {fail_mean[i_today]:.2f} s, stratified by population first-fail {strat:.2f} s")

    # ---- write the numbers the report uses
    if args.out:
        os.makedirs(os.path.dirname(args.out), exist_ok=True)
        out = {"today": row_of(today), "cheapest": row_of(cheapest), "best": best_row,
               "top5": [row_of(orders[i]) for i in ranked[:5]], "n_valid": len(orders), "bootstrap_best": {" > ".join(orders[i]): counts[i] / args.boot for i in top},
               "pop_first": pop_first, "samp_first": samp_first, "stratified_today_fail_mean": strat,
               "all_orders": [row_of(o) for o in orders]}
        tmp = args.out + ".tmp"
        with open(tmp, "w") as f:
            json.dump(out, f, indent=1, default=float)
        os.replace(tmp, args.out)
        print(f"\nwrote {args.out}")


if __name__ == "__main__":
    main()
