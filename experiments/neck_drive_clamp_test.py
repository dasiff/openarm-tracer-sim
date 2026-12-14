"""Clamp test for the neck while the base drives (NAV-81 to NAV-83, David 2026-12-14; src/neck_drive.py). Pure: reads the table file and the
config, no simulator, so it runs without run_capped.

Checks:
  1 the table file exists and has both variants; the variant in force is "without_pan_part_shoulder" (NAV-81: the M470 never-close pair left out).
  2 the clamp never outputs a disallowed angle: for a grid of commanded (pan, tilt) pairs (also outside the limits), every target it returns
    is inside an allowed interval of the variant in force, its tilt is inside the tilt range, and its pan inside the pan range.
  3 an allowed command is returned unchanged (checked on an interval's midpoint: the in-force table, or the candidate when the in-force table is empty).
  4 when the table has no allowed angle at all, the clamp holds for every command (no target).
  5 the other variant also loads and clamps the same way (a switch check: the variant name is the only difference).

    python experiments/neck_drive_clamp_test.py    (exit 0 = pass)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src import neck_drive as nd  # noqa: E402
from src import robot_specs  # noqa: E402

FAILS = []


def check(name, ok, detail):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}: {detail}")
    if not ok:
        FAILS.append(name)


def grid():
    for p in range(-120, 121, 7):
        for t in range(-5, 96, 3):
            yield float(p), float(t)


def main():
    spec = robot_specs.NECK_DRIVE_SPECS
    path = nd.ROOT / spec["table_file"]
    check("1a table file exists", path.exists(), str(path))
    variant = spec["variant_in_force"]
    check("1b variant in force is without_pan_part_shoulder", variant == "without_pan_part_shoulder", f"variant_in_force = {variant}")
    table = nd.load_table()
    cand = nd.load_table(variant="with_pan_part_shoulder")
    check("1c both variants load", len(table) > 0 and len(cand) > 0, f"tilts in table {len(table)}, candidate {len(cand)}")

    bad = []
    holds = 0
    t_lo, t_hi = (int(v) for v in robot_specs.HEAD_CFG["tilt_below_level_range_deg"])
    p_lo, p_hi = robot_specs.HEAD_CFG["pan_range_deg"]
    for pn, tl in grid():
        out = nd.clamp(pn, tl, table)
        if out["hold"]:
            holds += 1
            continue
        ok = (nd.is_allowed(out["pan_deg"], out["tilt_below_level_deg"], table) and t_lo <= out["tilt_below_level_deg"] <= t_hi
              and p_lo <= out["pan_deg"] <= p_hi)
        if not ok:
            bad.append((pn, tl, out))
    check("2 the clamp never outputs a disallowed angle", not bad, f"{len(bad)} bad of {sum(1 for _ in grid())}; holds {holds}; first {bad[:2]}")

    # check 3 uses the in-force table when it has allowed angles, else the candidate table (the unchanged rule is the same)
    src3 = table if any(table.values()) else cand
    mids = [(t, (lo + hi) / 2.0) for t, ivs in src3.items() for lo, hi in ivs]
    if mids:
        t, p = mids[0]
        out = nd.clamp(p, float(t), src3)
        check("3 an allowed command is unchanged", (not out["hold"]) and out["pan_deg"] == p and out["tilt_below_level_deg"] == float(t)
              and not out["changed"], f"command ({p}, {t}) -> {out}")
    else:
        print("  INFO  3 skipped: no allowed angle in either table")

    if not any(table.values()):
        check("4 no allowed angle: the clamp holds for every command", holds == sum(1 for _ in grid()),
              f"holds {holds} of {sum(1 for _ in grid())}")
    else:
        print(f"  INFO  4 skipped: the table in force has allowed angles at {sum(1 for v in table.values() if v)} tilts")

    cand_bad = []
    for pn, tl in grid():
        out = nd.clamp(pn, tl, cand)
        if not out["hold"] and not nd.is_allowed(out["pan_deg"], out["tilt_below_level_deg"], cand):
            cand_bad.append((pn, tl))
    check("5 the candidate variant clamps the same way", not cand_bad, f"{len(cand_bad)} bad")

    print("RESULT " + ("PASS" if not FAILS else "FAIL: " + ", ".join(FAILS)))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
