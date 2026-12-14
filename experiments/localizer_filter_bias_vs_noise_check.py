"""Filter bias versus noise (task F2, 2026-12-13): which part of the injected odometry error the filter's believed model misses.

    .venv/bin/python experiments/localizer_filter_bias_vs_noise_check.py --out <folder> [--seeds N]
        Part C (the six conditions of localizer_uncertainty_honesty_check, factor 1 as committed) for six cases: the injected odometry
        varied in three ways (bias only, random noise only, both) at two levels (realistic, harsh). Every condition runs at the case's level.
    .venv/bin/python experiments/localizer_filter_bias_vs_noise_check.py --staging bias|noise|both --out <folder>
        One staging drive (localizer_staging_run.py) at the harsh level with that variant, fixed seeds shared by the three variants.
    .venv/bin/python experiments/localizer_filter_bias_vs_noise_check.py --selftest     (arithmetic checks only; no simulator)

The three variants (what changes against the configured level; src/ is not changed, the variant lives only in this script):
    bias   the steady bias ratios of the level, random error scale 0 (the reported motion is the true motion times the bias, nothing random)
    noise  the bias ratios 1.0, random error scale as the level (random error only)
    both   the level as configured (bias and random error)

The filter is src/localizer.py, unchanged. Its believed model is the realistic random error times believed_error_factor (1) and has no bias term.
The "both" case at a level reproduces the Part C run (data/logs/localizer/partc_20261213_0431 in the ot-loc-calib worktree) for the same conditions:
the check at the end of the run compares the rows (same seeds, same drives, same lidar scans), and the number of rows that match is printed.

The scans do not depend on the odometry, so each drive's scans are made once and shared by the cases.
"""

import argparse
import csv
import io
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import localizer_uncertainty_honesty_check as H  # noqa: E402  (Part C: conditions, seed loop, coverage numbers; its header imports and sets the stand-in)
import localizer_position_error_diagnosis as PED  # noqa: E402  (LONG_LEGS)
import localizer_test as LT  # noqa: E402  (drives, PULL_IN_SEEDS, A_FILTER_SEED)
import localizer_variant_comparison_check as VC  # noqa: E402  (real_scans, SCAN_PERIOD_TICKS)
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402

VARIANTS = ["bias", "noise", "both"]
LEVELS = ["realistic", "harsh"]
# Part C's reference run (read only): the "both" cases must reproduce its rows.
PARTC_REF = Path("/home/vboxuser/projects/ot-loc-calib/data/logs/localizer/partc_20261213_0431/updates.csv")
# The staging drives: one seed set for all three variants (the odometry and lidar seeds; the filter seed is the odometry seed plus 1,
# as in Part C). Fixed, so the three staging runs compare with each other.
STAGING_SEED = LT.PULL_IN_SEEDS[0]
STAGING_LEVEL = "harsh"

CASE_FIELDS = ["variant", "level"]   # added in front of the Part C row fields


def variant_entry(variant, level):
    """The injected error entry of one level under one variant (a copy; robot_specs is not changed)."""
    base = dict(robot_specs.ODOMETRY_SPECS["levels"][level])
    if variant == "bias":
        base["random_error_scale"] = 0.0
    elif variant == "noise":
        base["distance_bias_ratio"] = 1.0
        base["turn_bias_ratio"] = 1.0
    elif variant != "both":
        raise ValueError(f"unknown variant {variant!r}")
    return base


def case_specs(variant, level):
    """The odometry specs for one case: a level named 'case' holding the variant's entry."""
    specs = dict(robot_specs.ODOMETRY_SPECS)
    levels = dict(robot_specs.ODOMETRY_SPECS["levels"])
    levels["case"] = variant_entry(variant, level)
    specs["levels"] = levels
    specs["odometry_error_level"] = "case"
    return specs


CURRENT = {"variant": "both"}


def _specs_for_current_case(level):
    """Replaces the Part C helper (H.run_seed calls it with the condition's level)."""
    return case_specs(CURRENT["variant"], level)


H.odometry_specs_for = _specs_for_current_case


def shape_of(name):
    """The drive shape of a Part C condition name (a2, long, standing, turn)."""
    return name.split("_")[0]


def build_path(drive, a2, half, maps):
    """The path of one drive (the same as Part C's build_path)."""
    if drive == "a2":
        return a2
    if drive == "standing":
        return a2 + [a2[-1]] * H.STANDING_TICKS
    if drive == "turn":
        path = LT.planned_path(a2[0], [("turn", math.radians(d)) for d in H.CONFIG["turn_plan_deg"]])
    else:
        path = LT.planned_path(a2[0], PED.LONG_LEGS)
    if not all(LT.free_clear(maps, x, y, half) for x, y, _ in path[::5]):
        raise SystemExit(f"the {drive} path leaves the free room of the localization map; not run")
    return path


def group_summary(rows):
    """Part C's group numbers (H.group_stats) for a list of rows."""
    return H.group_stats(rows)


def pass_line_line(g):
    """One line of the table: the 2-D position pass lines and the heading pass lines, and the median ratios."""
    p, h = g["pos"], g["head"]
    return (f"{100 * p['pass_cov_95']:6.1f} {100 * p['pass_cov_997']:6.1f} | {100 * h['pass_cov_95']:6.1f} {100 * h['pass_cov_997']:6.1f} | "
            f"{p['median_ratio']:5.2f} {h['median_ratio']:5.2f}")


def compare_with_partc(rows):
    """The 'both' rows against Part C's rows (same condition names, seeds, ticks and sources). Returns (matched, max abs difference)."""
    if not PARTC_REF.exists():
        return None, None, "reference file missing"
    ref = {}
    with PARTC_REF.open() as fh:
        for r in csv.DictReader(fh):
            ref[(r["condition"], int(r["seed"]), int(r["tick"]), r["source"])] = (float(r["pos_err_m"]), float(r["head_err_rad"]))
    matched, worst = 0, 0.0
    for r in rows:
        if r["variant"] != "both":
            continue
        key = (f"{r['condition']}_{r['level']}", int(r["seed"]), int(r["tick"]), r["source"])
        if key not in ref:
            continue
        matched += 1
        pe, he = ref[key]
        worst = max(worst, abs(pe - float(r["pos_err_m"])), abs(he - float(r["head_err_rad"])))
    return matched, worst, "ok"


def run_cases(args, out):
    """Part C for the six cases: one process, the drives built once, the scans shared."""
    import lidar_test as lt  # the scene loader (as Part C)
    seeds = LT.PULL_IN_SEEDS[:args.seeds]
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    geometry = Lidar(sim.model, seed=0, noise=False)
    a2 = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    half = float(maps["meta"]["base_half_width_m"])
    print(f"map source {source}; seeds {len(seeds)}; cases {[(v, L) for L in LEVELS for v in VARIANTS]}", flush=True)
    rows = []
    t0 = time.time()
    for drive in H.DRIVE_ORDER:
        conds = [c for c in H.CONDITIONS if c["drive"] == drive]
        if not conds:
            continue
        path = build_path(drive, a2, half, maps)
        tags = H.phase_tags(path)
        scan_ticks = list(range(0, len(path), VC.SCAN_PERIOD_TICKS))
        lidars = {seed: Lidar(sim.model, seed=seed, noise=True) for seed in seeds}
        t1 = time.time()
        scans = VC.real_scans(sim, lidars, path, scan_ticks, base_z)
        print(f"{drive}: {len(path)} ticks, {len(scan_ticks)} scans per seed, {time.time() - t1:.1f} s", flush=True)
        for level in LEVELS:
            for variant in VARIANTS:
                CURRENT["variant"] = variant
                for c in conds:
                    cond = dict(c, name=shape_of(c["name"]), level=level)
                    t2 = time.time()
                    n = 0
                    for seed in seeds:
                        seed_rows, _ = H.run_seed(cond, path, tags, scans[seed], maps, geometry, seed)
                        for r in seed_rows:
                            r["variant"] = variant
                            r["level"] = level
                        rows.extend(seed_rows)
                        n += len(seed_rows)
                    print(f"  {variant:<6} {level:<9} {cond['name']:<9} {n} rows ({time.time() - t2:.0f} s)", flush=True)
        del scans
    print(f"all cases {time.time() - t0:.0f} s", flush=True)

    cases = {}
    for level in LEVELS:
        for variant in VARIANTS:
            case_rows = [r for r in rows if r["variant"] == variant and r["level"] == level]
            entry = {"all": group_summary(case_rows), "by_condition": {}}
            for name in ["a2", "long", "standing", "turn"]:
                sub = [r for r in case_rows if r["condition"] == name]
                if sub:
                    entry["by_condition"][name] = group_summary(sub)
            cases[f"{variant}_{level}"] = entry
    matched, worst, note = compare_with_partc(rows)
    summary = {"seeds": seeds, "map_source": source, "config": {"pass_sd": H.CONFIG["pass_sd"], "believed_error_factor":
               robot_specs.LOCALIZER_SPECS["believed_error_factor"]}, "variants": {v: variant_entry(v, "harsh") for v in VARIANTS},
               "variant_levels": {f"{v}_{L}": variant_entry(v, L) for v in VARIANTS for L in LEVELS},
               "cases": cases, "partc_check": {"matched_rows": matched, "max_abs_diff": worst, "note": note},
               "calibrated_reference": H.calibrated_reference(), "time_s": round(time.time() - t0, 1)}
    fields = CASE_FIELDS + H.ROW_FIELDS
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=fields, extrasaction="ignore")
    w.writeheader()
    for r in rows:
        w.writerow(r)
    out.mkdir(parents=True, exist_ok=True)
    H.atomic_write(out / "updates.csv", buf.getvalue())
    H.atomic_write(out / "summary.json", json.dumps(H.clean(summary), indent=1))
    print("\ncase                 pos 2.45 pos 3.41 | head 2 head 3 | med pos med head  (% coverage; median ratio)")
    for key, entry in cases.items():
        print(f"{key:<20} {pass_line_line(entry['all'])}")
        for name, g in entry["by_condition"].items():
            print(f"   {name:<17} {pass_line_line(g)}")
    print(f"\nPart C determinism check: {matched} 'both' rows matched to {PARTC_REF.name}, max abs difference {worst} ({note})", flush=True)
    print(f"wrote {out / 'updates.csv'} ({len(rows)} rows) and {out / 'summary.json'}", flush=True)
    return True


def run_staging(args, out):
    """One staging drive at the harsh level with the variant. Only the in-process copy of the harsh entry is changed."""
    import localizer_staging_run as S  # the staging test (its main reads robot_specs at call time)
    robot_specs.ODOMETRY_SPECS["levels"][STAGING_LEVEL] = variant_entry(args.staging, STAGING_LEVEL)
    sys.argv = ["localizer_staging_run.py", "--level", STAGING_LEVEL, "--out", str(out), "--lidar-seed", str(STAGING_SEED),
                "--odometry-seed", str(STAGING_SEED), "--filter-seed", str(STAGING_SEED + 1)]
    print(f"staging variant {args.staging}: level entry {robot_specs.ODOMETRY_SPECS['levels'][STAGING_LEVEL]}; seeds {STAGING_SEED} "
          f"(lidar, odometry), {STAGING_SEED + 1} (filter)", flush=True)
    return bool(S.main())


def selftest():
    """Arithmetic checks of the variants (no simulator)."""
    ok = True

    def check(name, cond, detail=""):
        nonlocal ok
        ok = ok and bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {name} {detail}")

    for level in LEVELS:
        base = robot_specs.ODOMETRY_SPECS["levels"][level]
        b, n, both = variant_entry("bias", level), variant_entry("noise", level), variant_entry("both", level)
        check(f"{level} both is the configured entry", both == base)
        check(f"{level} bias keeps the ratios, no random error",
              b["distance_bias_ratio"] == base["distance_bias_ratio"] and b["turn_bias_ratio"] == base["turn_bias_ratio"]
              and b["random_error_scale"] == 0.0)
        check(f"{level} noise keeps the random error, ratios 1",
              n["distance_bias_ratio"] == 1.0 and n["turn_bias_ratio"] == 1.0 and n["random_error_scale"] == base["random_error_scale"])
    check("harsh bias about double the realistic bias (distance 0.5 % to 1 %, turn 1 % to 2 %)",
          abs((robot_specs.ODOMETRY_SPECS["levels"]["harsh"]["distance_bias_ratio"] - 1) / (robot_specs.ODOMETRY_SPECS["levels"]["realistic"]["distance_bias_ratio"] - 1) - 2) < 1e-9
          and abs((robot_specs.ODOMETRY_SPECS["levels"]["harsh"]["turn_bias_ratio"] - 1) / (robot_specs.ODOMETRY_SPECS["levels"]["realistic"]["turn_bias_ratio"] - 1) - 2) < 1e-9)
    specs = case_specs("bias", "harsh")
    check("case specs select the case level", specs["odometry_error_level"] == "case" and "case" in specs["levels"]
          and robot_specs.ODOMETRY_SPECS["odometry_error_level"] == "realistic")
    check("the factor is still the configured one (1.0)", robot_specs.LOCALIZER_SPECS["believed_error_factor"] == 1.0)
    print("SELFTEST " + ("PASS" if ok else "FAIL"))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="the output folder (created)")
    ap.add_argument("--seeds", type=int, default=len(LT.PULL_IN_SEEDS), help="how many of the twenty seeds (default all)")
    ap.add_argument("--staging", choices=VARIANTS, help="run one staging drive at the harsh level with this variant instead")
    ap.add_argument("--selftest", action="store_true", help="arithmetic checks only")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.out:
        ap.error("--out is required")
    out = Path(args.out)
    if args.staging:
        return run_staging(args, out)
    return run_cases(args, out)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
