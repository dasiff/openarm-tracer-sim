"""The order of the exact check's parts (Dec 14 run, item 1a; decisions-log M640; design plan section 3.4).

The six parts of the exact check (src/full_check.py GROUPS) run in the order of a computed file, and a normal run stops at the first failed part.
The order is the one with the smallest expected time per candidate when the first failure ends the check: the parts sorted by mean cost / failure
rate, ascending (the ratio rule for independent tests). The MEAN cost (seconds, run alone; the expected time per candidate is a sum of means, so the
mean is the cost that minimises it; changed from the median by the run manager, row M643 note) and the failure rate (failures / runs, run alone) are
measured from the profile records of experiments/exact_check_profile.py. Nothing is typed by hand: experiments/exact_check_order_regen.py computes
the file from those records. A part that never failed in the records goes last, ordered by its median cost (PROVISIONAL, row M641).

Kept fixed: ik before place (place draws its random starts after the IK path check, src/full_check.py part 5).
If the file is missing or does not pass the checks below, the caller's fallback order is used (today's GROUPS order) and the choice is said.
"""
import json
import os
import statistics
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
PARTS = ("clearance", "body", "view", "occlusion", "ik", "place")       # the six parts (full_check.GROUPS)
FIXED_BEFORE = (("ik", "place"),)                                         # (earlier, later): these keep their order


def part_stats(records, parts=PARTS):
    """Per part, from profile records (dicts with "parts": {part: {"ok": True/False/None, "seconds": float}}).

    Returns {part: {"ran", "fails", "median_s", "mean_s", "fail_rate"}}. A record where the part did not run (ok None) is not counted. fail_rate is fails / ran.
    """
    out = {}
    for p in parts:
        secs, fails, ran = [], 0, 0
        for r in records:
            q = (r.get("parts") or {}).get(p)
            if not q or q.get("ok") is None:
                continue
            ran += 1
            fails += 0 if q["ok"] else 1
            if q.get("seconds") is not None:
                secs.append(float(q["seconds"]))
        out[p] = {"ran": ran, "fails": fails, "median_s": statistics.median(secs) if secs else None, "mean_s": statistics.fmean(secs) if secs else None,
                  "fail_rate": fails / ran if ran else None}
    return out


def validate_order(order, parts=PARTS):
    """Returns "" if the order is a permutation of the parts and keeps the fixed pairs, else the reason."""
    order = list(order)
    if sorted(order) != sorted(parts):
        return f"not a permutation of the {len(parts)} parts: {order}"
    pos = {p: i for i, p in enumerate(order)}
    for a, b in FIXED_BEFORE:
        if pos[a] > pos[b]:
            return f"{b} must come after {a}"
    return ""


def compute_order(stats, parts=PARTS):
    """The order from part_stats(): failing parts by mean_s / fail_rate ascending (ties: the parts' own order); then the parts that never failed,
    by mean_s ascending (PROVISIONAL). Raises ValueError when a part has no measured cost, or the order breaks the fixed pairs."""
    idx = {p: i for i, p in enumerate(parts)}
    for p in parts:
        if stats[p]["mean_s"] is None:
            raise ValueError(f"part {p} has no measured cost in the records")
    failing = [p for p in parts if stats[p]["fails"] > 0]          # fail_rate > 0 here, so no division by zero
    never = [p for p in parts if stats[p]["fails"] == 0]
    order = sorted(failing, key=lambda p: (stats[p]["mean_s"] / stats[p]["fail_rate"], idx[p])) + sorted(never, key=lambda p: (stats[p]["mean_s"], idx[p]))
    bad = validate_order(order, parts)
    if bad:
        raise ValueError(bad)
    return tuple(order)


def ratio(stats, p):
    """mean_s / fail_rate of a part (None when it never failed)."""
    s = stats[p]
    return None if not s["fails"] or s["mean_s"] is None else s["mean_s"] / s["fail_rate"]


def write_order(path, order, stats, meta):
    """Writes the order file atomically: a temporary file, then a rename over the old one (crash rule 4)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {"order": list(order), "method": "mean_s / fail_rate ascending (failing parts); never-failed parts last by mean_s (PROVISIONAL)",
           "generated": time.strftime("%Y-%m-%d %H:%M:%S"), "stats": stats, "ratio": {p: ratio(stats, p) for p in stats}, "meta": meta}
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w") as f:
        json.dump(doc, f, indent=1)
        f.write("\n")
    os.replace(tmp, path)
    return path


def load_part_order(path, fallback, say=print, print_computed=True):
    """The computed order, or the fallback (the caller's GROUPS order) when the file is missing or invalid. Returns (order tuple, source text).

    The source says which was used ("computed" or "fallback"), and why when it is the fallback. The file is read at each FullCheck start.
    A FALLBACK line is always printed (it is a warning). The COMPUTED line is printed only when print_computed is True (row M830: analysis mode or
    EXACT_ORDER_PRINT=1), so a normal run's output is the same as before the order existed.
    """
    p = Path(path)
    if not p.is_absolute():
        p = PROJECT_ROOT / p
    fallback = tuple(fallback)
    if not p.exists():
        say(f"exact check part order: FALLBACK {list(fallback)} (no file {p})")
        return fallback, "fallback: no file"
    try:
        doc = json.load(open(p))
        order = tuple(doc["order"])
    except (OSError, ValueError, KeyError) as e:
        say(f"exact check part order: FALLBACK {list(fallback)} (file {p} unreadable: {e})")
        return fallback, f"fallback: unreadable ({e})"
    bad = validate_order(order, fallback)
    if bad:
        say(f"exact check part order: FALLBACK {list(fallback)} (file {p} invalid: {bad})")
        return fallback, f"fallback: invalid ({bad})"
    if print_computed:
        say(f"exact check part order: COMPUTED {list(order)} (file {p.name}, generated {doc.get('generated', '?')})")
    return order, "computed"
