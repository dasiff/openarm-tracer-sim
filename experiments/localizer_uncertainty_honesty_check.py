"""How honest is the particle filter's reported uncertainty? (navigation stage 4 follow-up; Job 7 Part C, David's spec of 2026-12-10.)

    .venv/bin/python experiments/localizer_uncertainty_honesty_check.py --out <output folder> [--seeds N] [--quick]
    bash experiments/run_capped.sh data/logs/uncertainty_honesty.log .venv/bin/python experiments/localizer_uncertainty_honesty_check.py --out data/logs/uncertainty_honesty
    .venv/bin/python experiments/localizer_uncertainty_honesty_check.py --selftest     (arithmetic checks only; no simulator scene is loaded)

Purpose: at every filter update, compare the TRUE errors with the filter's REPORTED spreads. The true position error (m) and heading error (rad) are
ORACLE values, for measurement only: the filter never reads them. The reported spreads are the filter's own: the position spread (m, one standard
deviation: the square root of the larger eigenvalue of the x-y covariance) and the heading spread (rad, one standard deviation). The filter is
src/localizer.py, unchanged. The configured filter is the one that runs (its believed alphas come from the realistic configuration).

Method: kinematic, the same as the stage 5 studies. No physics is stepped. The base is placed kinematically at each scan tick's true pose and scanned
with the stage 1 lidar (src/lidar.py, noise on, one lidar per seed seeded by the odometry seed), every 5 control ticks (0.1 s). The odometry is
synthesized from the true poses by src/odometry.py (OdometrySensor.step_true). Seeds: localizer_test.PULL_IN_SEEDS (the first N; odometry seed =
the seed; filter seed = the seed + 1).

Conditions (each over the same seeds):
  a2_realistic, a2_harsh          the A2 drive (1 m forward, 90 degrees left, 1 m forward; start 5 cm and 2 degrees off), at the odometry level
  long_realistic, long_harsh      the 8 m long drive (localizer_position_error_diagnosis.LONG_LEGS), at the odometry level
  standing_realistic              the A2 drive, then CONFIG["standing_s"] seconds of standing still (zero motion). Only the rows in the standing part
                                  are recorded (see run_seed: the filter does not update while the odometry is still, so each scan tick there
                                  records the filter's reported pose and spreads; the update-only subset is kept too)
  turn_realistic                  in-place turns from the A2 start pose (CONFIG["turn_plan_deg"]: +90, -180, +90), built with the drives' planned_path
The odometry level is chosen by passing a copy of robot_specs.ODOMETRY_SPECS with "odometry_error_level" set to the level to OdometrySensor (the
same way localizer_position_error_diagnosis does it). The filter does not know the level. If the harsh level makes a drive fail, that is recorded
(per-seed final errors in summary.json) and not tuned.

Phase tag of each tick, from the true path's motion: forward motion -> "driving"; rotation only -> "turning"; no motion -> "standing"; tick 0 -> "start".

Outputs (written atomically, tmp file then os.replace):
  <out>/updates.csv     one row per recorded filter update (and per standing scan tick, see source): condition, seed, tick, phase, source, the
                        estimate and truth, the true position and heading errors, the reported spreads, and the two ratios (error / spread).
  <out>/summary.json    per condition (all phases and per phase tag), per phase tag over all conditions, and overall. Each group: n, n_updates,
                        the median ratio, r95 and r997 (95th and 99.7th percentile of the ratio), the correction factors k2 = max(1, r95/2) and
                        k3 = max(1, r997/3) (position and heading), the raw r95/2 and r997/3 (below 1 means over-cautious), and the honest shares
                        (error <= 2 x spread, error <= 3 x spread). "one_factor_fits": max/min of k2 and k3 across conditions and across phase tags.
                        "calibrated_reference": what a perfectly calibrated filter gives under the same definitions (see its note).
Pass line (CONFIG["pass_sd"], David 2026-12-12, row NAV-50): the shares with error <= 2.45 sd (position, 95 %) and <= 3.41 sd (position, 99.7 %),
and <= 2 sd and <= 3 sd (heading). Reported as pass_cov_95 and pass_cov_997 in each group (the columns pass95 and pass997 in the table).
A table is printed at the end.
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
from statistics import NormalDist
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402

import lidar_test as lt  # noqa: E402  (the scene loader and the kinematic base placement, used through real_scans)
import localizer_position_error_diagnosis as PED  # noqa: E402  (LONG_LEGS: the long drive's legs)
import localizer_test as LT  # noqa: E402  (the drive helpers, PULL_IN_SEEDS, TICK_S, A_FILTER_SEED)
import localizer_variant_comparison_check as VC  # noqa: E402  (real_scans, START_OFFSET_M/DEG, SCAN_PERIOD_TICKS)
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

CONFIG = {
    # MEASUREMENT CHOICE (not a value from the spec): how long the base stands still after the A2 drive, in seconds. 10 s at the drive's scan
    # period (every 5 ticks = 0.1 s at the 0.02 s tick) is 500 ticks and 100 scans. Unit: seconds.
    "standing_s": 10.0,
    # MEASUREMENT CHOICE: in-place turns from the A2 start pose, degrees, left positive: +90, then -180, then +90. Built with the drives' planned_path,
    # so the turn rate is the drives' own: 0.5 degrees per control tick (localizer_test.TURN_STEP_RAD), 25 degrees per second at the 0.02 s tick.
    "turn_plan_deg": [90.0, -180.0, 90.0],
    # The odometry levels run: keys of robot_specs.ODOMETRY_SPECS["levels"]. "none" is not run here.
    "levels": ["realistic", "harsh"],
    # --quick: a smoke run with this many seeds and only these conditions (the A2-based ones; the standing condition uses the A2 drive too).
    "quick_seeds": 2,
    "quick_conditions": ["a2_realistic", "a2_harsh", "standing_realistic"],
    # The coverage levels of the spec: 2 standard deviations for 95 percent of the errors, 3 for 99.7 percent. Units: sd multiples; probabilities.
    "two_sd_multiple": 2.0,
    "two_sd_coverage": 95.0,
    "three_sd_multiple": 3.0,
    "three_sd_coverage": 99.7,
    # THE PASS LINE (David, 2026-12-12; row NAV-50). Position is 2-D, so its multiples are larger than the 1-D heading ones: a calibrated 2-D
    # Gaussian needs 2.45 sd for 95 percent (sqrt(-2 ln 0.05) = 2.448) and 3.41 sd for 99.7 percent (sqrt(-2 ln 0.003) = 3.408), the Mahalanobis
    # radius with 2 degrees of freedom. Heading is 1-D: 2 sd for 95 percent and 3 sd for 99.7 percent. Units: sd multiples. The old two_sd /
    # three_sd lines above are kept for the comparison with the Job 7C report.
    "pass_sd": {"pos": {"sd_95": 2.45, "sd_997": 3.41}, "head": {"sd_95": 2.0, "sd_997": 3.0}},
    # A tick with less motion than this (metres or radians) counts as no motion, for the phase tags. A numerical guard, not a value of the robot.
    "motion_eps": 1e-9,
}

STANDING_TICKS = int(round(CONFIG["standing_s"] / LT.TICK_S))   # ticks of standing still after the A2 drive (500 at the 0.02 s tick)
DRIVE_ORDER = ["a2", "standing", "turn", "long"]                 # the drives in the order they are built (one at a time, to limit memory)
# name, drive, odometry level, phases recorded (None = all), and whether standing scan ticks without an update are recorded as rows
CONDITIONS = [
    {"name": "a2_realistic", "drive": "a2", "level": "realistic", "phases": None, "scan_tick_rows": False},
    {"name": "a2_harsh", "drive": "a2", "level": "harsh", "phases": None, "scan_tick_rows": False},
    {"name": "long_realistic", "drive": "long", "level": "realistic", "phases": None, "scan_tick_rows": False},
    {"name": "long_harsh", "drive": "long", "level": "harsh", "phases": None, "scan_tick_rows": False},
    {"name": "standing_realistic", "drive": "standing", "level": "realistic", "phases": ("standing",), "scan_tick_rows": True},
    {"name": "turn_realistic", "drive": "turn", "level": "realistic", "phases": None, "scan_tick_rows": False},
]
PHASES = ["driving", "turning", "standing"]
ROW_FIELDS = ["condition", "seed", "tick", "time_s", "phase", "source", "odometry_level", "est_x_m", "est_y_m", "est_heading_rad",
              "true_x_m", "true_y_m", "true_heading_rad", "pos_err_m", "head_err_rad", "pos_spread_m", "head_spread_rad",
              "pos_ratio", "head_ratio"]


def odometry_specs_for(level):
    """A copy of the odometry specs with the given error level (the configuration itself is not changed)."""
    specs = dict(robot_specs.ODOMETRY_SPECS)
    specs["odometry_error_level"] = level
    return specs


def phase_tags(path):
    """The phase of each tick from the true path's motion: 'driving' (forward motion), 'turning' (rotation only), 'standing' (no motion).
    Tick 0 has no motion before it and is tagged 'start' (the filter makes no update there)."""
    eps = float(CONFIG["motion_eps"])
    tags = ["start"]
    for i in range(1, len(path)):
        step = math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        turn = abs(wrap_angle(path[i][2] - path[i - 1][2]))
        tags.append("driving" if step > eps else ("turning" if turn > eps else "standing"))
    return tags


def ratio(error, spread):
    """Error over reported spread. A spread of zero gives infinity (counted in zero_spread_rows)."""
    return error / spread if spread > 0 else math.inf


def make_row(cond_name, seed, i, path, phase, source, level, est, spreads):
    """One output row: the estimate against the TRUE (ORACLE) pose at the tick, and the reported spreads (position m, heading rad)."""
    tx, ty, th = path[i]
    ex, ey, eh = est
    pos_err = math.hypot(ex - tx, ey - ty)
    head_err = abs(wrap_angle(eh - th))
    pos_spread, head_spread = spreads
    return {"condition": cond_name, "seed": seed, "tick": i, "time_s": round(i * LT.TICK_S, 6), "phase": phase, "source": source,
            "odometry_level": level, "est_x_m": ex, "est_y_m": ey, "est_heading_rad": eh, "true_x_m": tx, "true_y_m": ty, "true_heading_rad": th,
            "pos_err_m": pos_err, "head_err_rad": head_err, "pos_spread_m": pos_spread, "head_spread_rad": head_spread,
            "pos_ratio": ratio(pos_err, pos_spread), "head_ratio": ratio(head_err, head_spread)}


def run_seed(cond, path, tags, scans, maps, geometry, seed):
    """One seed of one condition: the filter on the path with the real scans. Returns (rows to record, run info).

    Updates: one row per filter update in a recorded phase. Standing condition only: at each scan tick in the standing part that has no update,
    one row with source 'scan_tick', the filter's reported pose (ParticleLocalizer.reported_pose: the last update's estimate carried forward by
    the odometry) and the last update's spreads. This is needed because the filter does not update while the base is still (maybe_update runs
    only on travel, turn, or the stop rule), so the reported state would otherwise go unrecorded.
    """
    sensor = OdometrySensor(None, seed=seed, specs=odometry_specs_for(cond["level"]))
    sensor.reset(*path[0])
    start = (path[0][0] + VC.START_OFFSET_M, path[0][1], wrap_angle(path[0][2] + math.radians(VC.START_OFFSET_DEG)))
    loc = ParticleLocalizer(geometry, maps, start, seed=seed + 1)   # the configured filter: specs and believed alphas are the defaults
    rows = []
    last_rec = None
    last_update_row = None
    for i, pose in enumerate(path):
        loc.add_odometry(sensor.step_true(i * LT.TICK_S, pose[0], pose[1], pose[2]))
        if i in scans:
            ranges, states = scans[i]
            loc.add_scan(SimpleNamespace(ranges=ranges, states=states))
        rec = loc.maybe_update()
        phase = tags[i]
        recorded = cond["phases"] is None or phase in cond["phases"]
        if rec is not None:
            last_rec = rec
            row = make_row(cond["name"], seed, i, path, phase, "update", cond["level"],
                           (rec.estimate_x_m, rec.estimate_y_m, rec.estimate_heading_rad), (rec.position_spread_m, rec.heading_spread_rad))
            last_update_row = row
            if recorded:
                rows.append(row)
        elif cond["scan_tick_rows"] and recorded and i in scans and last_rec is not None:
            rows.append(make_row(cond["name"], seed, i, path, phase, "scan_tick", cond["level"], loc.reported_pose(),
                                 (last_rec.position_spread_m, last_rec.heading_spread_rad)))
    info = {"updates": int(loc.updates), "resamples": int(loc.resamples),
            "final_pos_err_m": None if last_update_row is None else last_update_row["pos_err_m"],
            "final_head_err_rad": None if last_update_row is None else last_update_row["head_err_rad"]}
    return rows, info


def group_stats(rows):
    """The coverage numbers of a group of rows (see the module docstring for each field)."""
    if not rows:
        return {"n": 0}
    n_updates = sum(1 for r in rows if r["source"] == "update")
    out = {"n": len(rows), "n_updates": n_updates, "n_scan_ticks": len(rows) - n_updates, "seeds": len({r["seed"] for r in rows})}
    keys = {"pos": ("pos_err_m", "pos_spread_m", "pos_ratio"), "head": ("head_err_rad", "head_spread_rad", "head_ratio")}
    for kind, (ek, sk, rk) in keys.items():
        err = np.array([r[ek] for r in rows], float)
        spread = np.array([r[sk] for r in rows], float)
        rat = np.array([r[rk] for r in rows], float)
        r95 = float(np.percentile(rat, CONFIG["two_sd_coverage"]))
        r997 = float(np.percentile(rat, CONFIG["three_sd_coverage"]))
        raw_k2 = r95 / CONFIG["two_sd_multiple"]
        raw_k3 = r997 / CONFIG["three_sd_multiple"]
        out[kind] = {"median_ratio": float(np.median(rat)), "r95": r95, "r997": r997,
                     "raw_k2": raw_k2, "raw_k3": raw_k3, "k2": max(1.0, raw_k2), "k3": max(1.0, raw_k3),
                     "honest_2sd": float(np.mean(err <= CONFIG["two_sd_multiple"] * spread)),
                     "honest_3sd": float(np.mean(err <= CONFIG["three_sd_multiple"] * spread)),
                     "pass_mult_95": CONFIG["pass_sd"][kind]["sd_95"], "pass_mult_997": CONFIG["pass_sd"][kind]["sd_997"],
                     "pass_cov_95": float(np.mean(rat <= CONFIG["pass_sd"][kind]["sd_95"])),
                     "pass_cov_997": float(np.mean(rat <= CONFIG["pass_sd"][kind]["sd_997"])),
                     "zero_spread_rows": int(np.sum(spread <= 0))}
    if n_updates < len(rows):
        out["updates_only"] = group_stats([r for r in rows if r["source"] == "update"])
    return out


def calibrated_reference():
    """What a perfectly calibrated filter gives under these definitions (analytic; checked by --selftest).

    Position: the true error is a 2-D error with each axis ~ N(0, s^2) and the reported spread is s (an isotropic cloud, so the square root of the
    larger eigenvalue is s). Then the radial error R has P(R <= x s) = 1 - exp(-x^2 / 2): so 2 spread covers 86.5 percent, not 95, and the 95th
    percentile of R / s is sqrt(-2 ln 0.05) = 2.45. The factor the spec's rule gives (k2 = r95 / 2) is therefore about 1.22 even for a calibrated
    filter. Heading: a 1-D error, |Z| with Z ~ N(0, s^2), no such gap: 2 spread covers 95.4 percent.
    """
    nd = NormalDist()
    p2, p3 = CONFIG["two_sd_coverage"] / 100.0, CONFIG["three_sd_coverage"] / 100.0
    pos_r95 = math.sqrt(-2.0 * math.log(1.0 - p2))
    pos_r997 = math.sqrt(-2.0 * math.log(1.0 - p3))
    head_r95 = nd.inv_cdf((1.0 + p2) / 2.0)
    head_r997 = nd.inv_cdf((1.0 + p3) / 2.0)
    head_median = nd.inv_cdf(0.75)
    pos_median = math.sqrt(2.0 * math.log(2.0))
    pp, hp = CONFIG["pass_sd"]["pos"], CONFIG["pass_sd"]["head"]
    pos_pass = {"pass_mult_95": pp["sd_95"], "pass_mult_997": pp["sd_997"], "pass_cov_95": 1.0 - math.exp(-pp["sd_95"] ** 2 / 2.0),
                "pass_cov_997": 1.0 - math.exp(-pp["sd_997"] ** 2 / 2.0)}
    head_pass = {"pass_mult_95": hp["sd_95"], "pass_mult_997": hp["sd_997"], "pass_cov_95": 2.0 * nd.cdf(hp["sd_95"]) - 1.0,
                 "pass_cov_997": 2.0 * nd.cdf(hp["sd_997"]) - 1.0}
    return {
        "position": {"median_ratio": pos_median, "r95": pos_r95, "r997": pos_r997, "raw_k2": pos_r95 / 2.0, "raw_k3": pos_r997 / 3.0,
                     "k2": max(1.0, pos_r95 / 2.0), "k3": max(1.0, pos_r997 / 3.0), "honest_2sd": 1.0 - math.exp(-2.0),
                     "honest_3sd": 1.0 - math.exp(-4.5), **pos_pass},
        "heading": {"median_ratio": head_median, "r95": head_r95, "r997": head_r997, "raw_k2": head_r95 / 2.0, "raw_k3": head_r997 / 3.0,
                    "k2": max(1.0, head_r95 / 2.0), "k3": max(1.0, head_r997 / 3.0), "honest_2sd": 2.0 * nd.cdf(2.0) - 1.0,
                    "honest_3sd": 2.0 * nd.cdf(3.0) - 1.0, **head_pass},
        "note": "position: 2-D isotropic Gaussian, spread = one sd. heading: 1-D Gaussian. Compare the measured numbers with these.",
    }


def spread_ratio(values):
    """max / min of the positive values (None when there are none)."""
    v = [x for x in values.values() if x is not None and x > 0]
    return max(v) / min(v) if v else None


def fit_check(summary):
    """One factor fits? The max / min of each factor across conditions and across phase tags."""
    out = {}
    for kind in ("pos", "head"):
        out[kind] = {}
        for key in ("k2", "k3", "raw_k2", "raw_k3"):
            by_cond = {n: e["all"][kind][key] for n, e in summary["conditions"].items() if e["all"]["n"] > 0}
            by_phase = {p: g[kind][key] for p, g in summary["phases"].items() if g["n"] > 0}
            out[kind][key] = {"max_over_min_conditions": spread_ratio(by_cond), "max_over_min_phases": spread_ratio(by_phase),
                              "values_conditions": by_cond, "values_phases": by_phase}
    return out


def build_summary(rows, selected, info, seeds, path_info, meta):
    """The summary dict: per condition (and per phase tag inside it), per phase tag over all conditions, overall, and the fit check."""
    summary = {"meta": meta, "seeds": seeds, "config": CONFIG, "standing_ticks": STANDING_TICKS,
               "calibrated_reference": calibrated_reference(), "paths": path_info, "conditions": {}, "phases": {}}
    for c in selected:
        name = c["name"]
        cond_rows = [r for r in rows if r["condition"] == name]
        entry = {"drive": c["drive"], "odometry_level": c["level"],
                 "recorded_phases": "all" if c["phases"] is None else list(c["phases"]),
                 "all": group_stats(cond_rows), "by_phase": {}, "per_seed": []}
        for ph in PHASES:
            sub = [r for r in cond_rows if r["phase"] == ph]
            if sub:
                entry["by_phase"][ph] = group_stats(sub)
        for seed in seeds:
            si = info[name].get(seed, {})
            entry["per_seed"].append({"seed": seed, "updates": si.get("updates"), "resamples": si.get("resamples"),
                                      "final_pos_err_cm": None if si.get("final_pos_err_m") is None else 100 * si["final_pos_err_m"],
                                      "final_head_err_deg": None if si.get("final_head_err_rad") is None
                                      else math.degrees(si["final_head_err_rad"])})
        summary["conditions"][name] = entry
    for ph in PHASES:
        sub = [r for r in rows if r["phase"] == ph]
        summary["phases"][ph] = group_stats(sub)
    summary["overall"] = group_stats(rows)
    summary["one_factor_fits"] = fit_check(summary)
    return summary


def clean(obj):
    """JSON-safe copy: NaN becomes null, infinity becomes the string 'inf'."""
    if isinstance(obj, dict):
        return {k: clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    if isinstance(obj, (float, np.floating)):
        if math.isnan(obj):
            return None
        if math.isinf(obj):
            return "inf"
        return float(obj)
    if isinstance(obj, (np.integer,)):
        return int(obj)
    return obj


def atomic_write(path, text):
    """Writes text to a temporary file next to path, then renames it over path (an interrupted run leaves the old file intact)."""
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def _fmt(value, width, digits=2):
    if value is None:
        return f"{'-':>{width}}"
    if isinstance(value, str):
        return f"{value:>{width}}"
    return f"{value:>{width}.{digits}f}"


def _line(label, g, kind):
    if not g or g.get("n", 0) == 0:
        return f"{label:<30}{'-':>7}"
    k = g[kind]
    return (f"{label:<30}{g['n']:>7}{g['n_updates']:>6}{_fmt(k['median_ratio'], 8)}{_fmt(k['r95'], 8)}{_fmt(k['r997'], 8)}"
            f"{_fmt(k['raw_k2'], 8)}{_fmt(k['k2'], 7)}{_fmt(k['raw_k3'], 8)}{_fmt(k['k3'], 7)}{_fmt(k['honest_2sd'], 8, 3)}{_fmt(k['honest_3sd'], 8, 3)}"
            f"{_fmt(k['pass_cov_95'], 9, 3)}{_fmt(k['pass_cov_997'], 9, 3)}")


def print_table(summary):
    """The readable table: one block per kind (position, heading)."""
    head = (f"{'group':<30}{'n':>7}{'upd':>6}{'median':>8}{'r95':>8}{'r997':>8}{'r95/2':>8}{'k2':>7}{'r997/3':>8}{'k3':>7}"
            f"{'<=2sd':>8}{'<=3sd':>8}{'pass95':>9}{'pass997':>9}")
    ref = summary["calibrated_reference"]
    for kind, title in (("pos", "POSITION: ratio = true position error / reported position spread"),
                        ("head", "HEADING: ratio = true heading error / reported heading spread")):
        print(f"\n{title}")
        print(head)
        for name, entry in summary["conditions"].items():
            print(_line(name, entry["all"], kind))
            for ph, g in entry["by_phase"].items():
                print(_line(f"   {ph}", g, kind))
        for ph, g in summary["phases"].items():
            print(_line(f"all conditions: {ph}", g, kind))
        print(_line("OVERALL", summary["overall"], kind))
        r = ref["position" if kind == "pos" else "heading"]
        print(f"{'calibrated reference':<30}{'':>7}{'':>6}{_fmt(r['median_ratio'], 8)}{_fmt(r['r95'], 8)}{_fmt(r['r997'], 8)}"
              f"{_fmt(r['raw_k2'], 8)}{_fmt(r['k2'], 7)}{_fmt(r['raw_k3'], 8)}{_fmt(r['k3'], 7)}{_fmt(r['honest_2sd'], 8, 3)}"
              f"{_fmt(r['honest_3sd'], 8, 3)}{_fmt(r['pass_cov_95'], 9, 3)}{_fmt(r['pass_cov_997'], 9, 3)}")
    print("\none factor fits? max/min across conditions and across phase tags (1.00 = the same factor everywhere):")
    for kind in ("pos", "head"):
        for key in ("k2", "k3"):
            f = summary["one_factor_fits"][kind][key]
            print(f"  {'position' if kind == 'pos' else 'heading'} {key}: conditions {_fmt(f['max_over_min_conditions'], 6)}, "
                  f"phases {_fmt(f['max_over_min_phases'], 6)}")


def selftest():
    """Arithmetic checks: the coverage numbers, the calibrated reference, the phase tags, the odometry level choice. No simulator scene."""
    fails = []

    def check(name, ok, detail=""):
        print(f"{'PASS' if ok else 'FAIL'}  {name} {detail}", flush=True)
        if not ok:
            fails.append(name)

    rng = np.random.default_rng(12345)
    n = 60000
    ref = calibrated_reference()
    e = rng.standard_normal((n, 2))
    pos_rows = [{"condition": "x", "seed": 0, "tick": i, "phase": "driving", "source": "update", "pos_err_m": float(np.hypot(a, b)),
                 "pos_spread_m": 1.0, "head_err_rad": 0.0, "head_spread_rad": 1.0, "pos_ratio": 0.0, "head_ratio": 0.0}
                for i, (a, b) in enumerate(e)]
    for r in pos_rows:
        r["pos_ratio"] = r["pos_err_m"]
    g = group_stats(pos_rows)["pos"]
    check("calibrated 2-D Gaussian: r95 matches the analytic value", abs(g["r95"] - ref["position"]["r95"]) < 0.03,
          f"measured {g['r95']:.3f}, analytic {ref['position']['r95']:.3f}")
    check("calibrated 2-D Gaussian: r997 matches the analytic value", abs(g["r997"] - ref["position"]["r997"]) < 0.12,
          f"measured {g['r997']:.3f}, analytic {ref['position']['r997']:.3f}")
    check("calibrated 2-D Gaussian: honest share at 2 sd is 1 - exp(-2)", abs(g["honest_2sd"] - ref["position"]["honest_2sd"]) < 0.005,
          f"measured {g['honest_2sd']:.4f}, analytic {ref['position']['honest_2sd']:.4f}")
    h = np.abs(rng.standard_normal(n))
    head_rows = [{"condition": "x", "seed": 0, "tick": i, "phase": "turning", "source": "update", "pos_err_m": 0.0, "pos_spread_m": 1.0,
                  "head_err_rad": float(v), "head_spread_rad": 1.0, "pos_ratio": 0.0, "head_ratio": float(v)} for i, v in enumerate(h)]
    gh = group_stats(head_rows)["head"]
    check("calibrated 1-D Gaussian (heading): r95 matches the analytic value", abs(gh["r95"] - ref["heading"]["r95"]) < 0.03,
          f"measured {gh['r95']:.3f}, analytic {ref['heading']['r95']:.3f}")
    check("calibrated 1-D Gaussian (heading): honest share at 2 sd is 0.9545", abs(gh["honest_2sd"] - ref["heading"]["honest_2sd"]) < 0.005,
          f"measured {gh['honest_2sd']:.4f}, analytic {ref['heading']['honest_2sd']:.4f}")
    def constant_ratio_rows(value):
        return [{"condition": "x", "seed": 0, "tick": i, "phase": "driving", "source": "update", "pos_err_m": value, "pos_spread_m": 1.0,
                 "head_err_rad": value, "head_spread_rad": 1.0, "pos_ratio": value, "head_ratio": value} for i in range(50)]
    big = group_stats(constant_ratio_rows(4.0))["pos"]
    small = group_stats(constant_ratio_rows(1.0))["pos"]
    check("k2 = max(1, r95 / 2): ratio 4 gives k2 2.0; ratio 1 gives k2 1.0 with raw 0.5 kept",
          abs(big["k2"] - 2.0) < 1e-12 and abs(big["raw_k2"] - 2.0) < 1e-12 and small["k2"] == 1.0 and abs(small["raw_k2"] - 0.5) < 1e-12,
          f"big k2 {big['k2']}, small k2 {small['k2']} raw {small['raw_k2']}")
    check("calibrated reference: position k2 is about 1.22 (the gap between 2 sd and 95 percent in 2-D)",
          abs(ref["position"]["k2"] - 1.2240) < 0.002, f"k2 {ref['position']['k2']:.4f}")
    tiny = [(0.0, 0.0, 0.0), (0.004, 0.0, 0.0), (0.008, 0.0, 0.0), (0.008, 0.0, 0.01), (0.008, 0.0, 0.02), (0.008, 0.0, 0.02)]
    tags = phase_tags(tiny)
    check("phase tags: start, driving, driving, turning, turning, standing",
          tags == ["start", "driving", "driving", "turning", "turning", "standing"], str(tags))
    spec = odometry_specs_for("harsh")
    check("odometry level choice does not change the configuration",
          spec["odometry_error_level"] == "harsh" and robot_specs.ODOMETRY_SPECS["odometry_error_level"] == "realistic")
    check("standing ticks are 10 s at 0.02 s", STANDING_TICKS == 500, f"{STANDING_TICKS} ticks")
    cal = calibrated_reference()
    check("calibrated reference is written with both coverage levels", "r997" in cal["position"] and "r997" in cal["heading"])
    check("calibrated reference at the pass line: position 2.45 sd covers 95 percent, 3.41 sd covers 99.7 percent (2-D)",
          abs(cal["position"]["pass_cov_95"] - 0.95) < 0.002 and abs(cal["position"]["pass_cov_997"] - 0.997) < 0.001,
          f"{cal['position']['pass_cov_95']:.4f} and {cal['position']['pass_cov_997']:.4f}")
    check("calibrated reference at the pass line: heading 2 and 3 sd cover 95.4 and 99.7 percent (1-D)",
          abs(cal["heading"]["pass_cov_95"] - 0.9545) < 0.001 and abs(cal["heading"]["pass_cov_997"] - 0.9973) < 0.001,
          f"{cal['heading']['pass_cov_95']:.4f} and {cal['heading']['pass_cov_997']:.4f}")
    ok = len(fails) == 0
    print("SELFTEST " + ("PASS" if ok else f"FAIL ({', '.join(fails)})"), flush=True)
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="the output folder (created): updates.csv and summary.json")
    ap.add_argument("--seeds", type=int, default=len(LT.PULL_IN_SEEDS), help="how many of the twenty seeds to run (default all twenty)")
    ap.add_argument("--quick", action="store_true", help="smoke run: two seeds and the A2-based conditions only")
    ap.add_argument("--selftest", action="store_true", help="arithmetic checks only; no simulator run")
    args = ap.parse_args()
    if args.selftest:
        raise SystemExit(selftest())
    if not args.out:
        ap.error("--out is required")
    t0 = time.time()
    seeds = LT.PULL_IN_SEEDS[:CONFIG["quick_seeds"]] if args.quick else LT.PULL_IN_SEEDS[:args.seeds]
    selected = [c for c in CONDITIONS if not args.quick or c["name"] in CONFIG["quick_conditions"]]
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    geometry = Lidar(sim.model, seed=0, noise=False)    # mount, beam angles and range limit only (no scans come from it)
    a2 = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    half = float(maps["meta"]["base_half_width_m"])

    def build_path(drive):
        if drive == "a2":
            return a2
        if drive == "standing":
            return a2 + [a2[-1]] * STANDING_TICKS
        if drive == "turn":
            path = LT.planned_path(a2[0], [("turn", math.radians(d)) for d in CONFIG["turn_plan_deg"]])
        else:
            path = LT.planned_path(a2[0], PED.LONG_LEGS)
        if not all(LT.free_clear(maps, x, y, half) for x, y, _ in path[::5]):
            raise SystemExit(f"the {drive} path leaves the free room of the localization map; not run")
        return path

    print(f"map source {source}; seeds {len(seeds)}; conditions {[c['name'] for c in selected]}; "
          f"scan every {VC.SCAN_PERIOD_TICKS} ticks; standing {STANDING_TICKS} ticks", flush=True)
    rows, info, path_info = [], {c["name"]: {} for c in selected}, {}
    for drive in DRIVE_ORDER:
        conds = [c for c in selected if c["drive"] == drive]
        if not conds:
            continue
        path = build_path(drive)
        tags = phase_tags(path)
        path_info[drive] = {"ticks": len(path), "seconds": round(len(path) * LT.TICK_S, 3),
                            "phase_ticks": {p: tags.count(p) for p in ["driving", "turning", "standing", "start"]}}
        scan_ticks = list(range(0, len(path), VC.SCAN_PERIOD_TICKS))
        lidars = {seed: Lidar(sim.model, seed=seed, noise=True) for seed in seeds}
        t1 = time.time()
        scans = VC.real_scans(sim, lidars, path, scan_ticks, base_z)
        print(f"{drive}: {len(path)} ticks, {len(scan_ticks)} real scans per seed x {len(seeds)} seeds, {time.time() - t1:.1f} s", flush=True)
        for cond in conds:
            t2 = time.time()
            n_rows = 0
            for seed in seeds:
                seed_rows, seed_info = run_seed(cond, path, tags, scans[seed], maps, geometry, seed)
                rows.extend(seed_rows)
                info[cond["name"]][seed] = seed_info
                n_rows += len(seed_rows)
            print(f"  {cond['name']:<20} {n_rows} rows ({time.time() - t2:.0f} s)", flush=True)
        del scans

    meta = {"map_source": source, "standing_s": CONFIG["standing_s"], "turn_plan_deg": CONFIG["turn_plan_deg"], "quick": bool(args.quick),
            "filter": "src/localizer.py unchanged; believed alphas from the configured (realistic) odometry"}
    summary = build_summary(rows, selected, info, seeds, path_info, meta)
    summary["time_s"] = round(time.time() - t0, 1)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=ROW_FIELDS)
    writer.writeheader()
    for r in rows:
        writer.writerow({k: r[k] for k in ROW_FIELDS})
    atomic_write(out / "updates.csv", buf.getvalue())
    atomic_write(out / "summary.json", json.dumps(clean(summary), indent=1))
    print_table(summary)
    print(f"\nwrote {out / 'updates.csv'} ({len(rows)} rows) and {out / 'summary.json'} ({summary['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
