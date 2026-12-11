"""Read-only diagnosis (navigation stage 4 follow-up): what drives the final position error of the particle filter.

    python experiments/localizer_position_error_diagnosis.py <output folder>

Synthetic scans (ray-marched through the localization map) and synthetic motion only. Nothing is stepped, no simulator physics runs, and no
config value or filter code is changed: each variant is built here, by passing different alphas, start poses or odometry settings to the filter.

Variants, each over the same twenty odometry seeds as the pull-in sweep (localizer_test.PULL_IN_SEEDS; filter seed = odometry seed + 1), on the
same synthetic drive (start 5 cm and 2 degrees off, 1 m forward, 90 degrees left, 1 m forward), unless stated:
  current_settings        the current configuration (the baseline; must reproduce the sweep's numbers)
  cross_terms_off         alpha2 = alpha4 = 0, everything else current
  old_cross_terms         alpha2 = 3.8077e-5, alpha4 = 4.0528e-5 (the values before the fix), everything else current
  perfect_start           the filter starts exactly at the true pose; its start spread (the configured 5 cm and 2 degrees) is unchanged
  no_odometry_error       the odometry level "none" (no injected odometry error), current settings
  long_drive_current      current settings, 8 m in total (the A2 drive, then the forward-turn-forward pattern repeated), error every metre

For each variant: median, worst and count under 2 cm of the final position error; median and worst heading error; the error along and across the
true heading (medians); the honest-uncertainty share (final error within twice the reported position spread) and the median reported spread.
For current_settings also the mean error vector (world frame) and its length against the median error length. For long_drive_current, the
median error and median reported spread at each metre from 1 to 8.

Reports only: no pass line is applied to these numbers.
"""

import argparse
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

import numpy as np  # noqa: E402

import localizer_test as LT  # noqa: E402  (the drive helpers, the seeds and the scene loader; its checks do not run on import)
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import load_or_build_localization_map  # noqa: E402
from src.localizer import ParticleLocalizer, believed_alphas  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

FIXED_OLD_ALPHA2 = 3.8077e-5   # the values before the cross-term fix (commit a1b8927 and before), for the old_cross_terms variant
FIXED_OLD_ALPHA4 = 4.0528e-5
LONG_LEGS = [("forward", 1.0)] + [item for _ in range(7) for item in (("turn", math.pi / 2), ("forward", 1.0))]  # 8 m in total
TICK_S = LT.TICK_S
SCAN_EVERY = LT.SCAN_EVERY_TICKS


def scans_for_path(maps, lidar, path):
    """The synthetic scans along a path, one per scan tick (computed once and shared by every variant and seed)."""
    return {i: LT.synthetic_scan(maps, lidar, path[i], i * TICK_S) for i in range(0, len(path), SCAN_EVERY)}


def run_variant(maps, lidar, path, scans, seed, alphas=None, start_pose=None, odometry_level=None):
    """One run of the filter on a path. Returns the list of (tick index, UpdateRecord)."""
    specs = None
    if odometry_level is not None:
        specs = dict(robot_specs.ODOMETRY_SPECS)
        specs["odometry_error_level"] = odometry_level
    sensor = OdometrySensor(None, seed=seed, specs=specs)
    sensor.reset(*path[0])
    if start_pose is None:
        start_pose = (path[0][0] + 0.05, path[0][1], wrap_angle(path[0][2] + math.radians(2.0)))  # the sweep's start: 5 cm and 2 degrees off
    loc = ParticleLocalizer(lidar, maps, start_pose, seed=seed + 1, alphas=alphas)
    records = []
    for i, pose in enumerate(path):
        t = i * TICK_S
        loc.add_odometry(sensor.step_true(t, pose[0], pose[1], pose[2]))
        if i % SCAN_EVERY == 0:
            loc.add_scan(scans[i])
        rec = loc.maybe_update()
        if rec is not None:
            records.append((i, rec))
    return records


def error_at(record, index, path):
    """The estimate's error at an update against the true pose at that update: along, across (metres), position (metres), heading (radians), dx, dy."""
    tx, ty, th = path[index]
    dx = record.estimate_x_m - tx
    dy = record.estimate_y_m - ty
    along = math.cos(th) * dx + math.sin(th) * dy
    across = -math.sin(th) * dx + math.cos(th) * dy
    head = wrap_angle(record.estimate_heading_rad - th)
    return {"along_m": along, "across_m": across, "position_m": math.hypot(dx, dy), "heading_rad": head, "dx_m": dx, "dy_m": dy,
            "spread_m": record.position_spread_m, "heading_spread_rad": record.heading_spread_rad}


def summarise(per_seed):
    """The per-variant numbers from the list of per-seed final errors."""
    pos = np.array([r["position_m"] for r in per_seed]) * 100.0
    head = np.array([abs(r["heading_rad"]) for r in per_seed]) * 180.0 / math.pi
    along = np.array([r["along_m"] for r in per_seed]) * 100.0
    across = np.array([r["across_m"] for r in per_seed]) * 100.0
    spread = np.array([r["spread_m"] for r in per_seed]) * 100.0
    honest = np.array([r["position_m"] <= 2.0 * r["spread_m"] for r in per_seed])
    return {"runs": len(per_seed), "median_position_cm": float(np.median(pos)), "worst_position_cm": float(np.max(pos)),
            "under_2cm": int(np.sum(pos < 2.0)), "median_heading_deg": float(np.median(head)), "worst_heading_deg": float(np.max(head)),
            "median_along_cm": float(np.median(along)), "median_across_cm": float(np.median(across)),
            "honest_share": float(np.mean(honest)), "honest_count": int(np.sum(honest)), "median_reported_spread_cm": float(np.median(spread))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="the output folder (created): the JSON of the results")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = LT.lt.load_task()
    maps, source, build_s = load_or_build_localization_map(sim.model, sim.data)
    lidar = Lidar(sim.model, seed=0, noise=False)
    path = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    long_path = LT.planned_path(path[0], LONG_LEGS)
    half = float(maps["meta"]["base_half_width_m"])
    long_clear = all(LT.free_clear(maps, x, y, half) for x, y, _ in long_path[::5])
    print(f"map source {source}; drive {len(path)} ticks; long drive {len(long_path)} ticks, {sum(1 for _ in LONG_LEGS if _[0] == 'forward')} forward legs, "
          f"free space along it: {long_clear}", flush=True)
    scans = scans_for_path(maps, lidar, path)
    long_scans = scans_for_path(maps, lidar, long_path) if long_clear else None
    base = believed_alphas()
    variant_alphas = {
        "current_settings": None,
        "cross_terms_off": {**base, "alpha2": 0.0, "alpha4": 0.0},
        "old_cross_terms": {**base, "alpha2": FIXED_OLD_ALPHA2, "alpha4": FIXED_OLD_ALPHA4},
    }
    results = {"variants": {}, "long_drive": None, "checks": {}, "alphas": {k: base[k] for k in ("alpha1", "alpha2", "alpha3", "alpha4")}}
    details = {}
    for name in ("current_settings", "cross_terms_off", "old_cross_terms", "perfect_start", "no_odometry_error"):
        rows = []
        for seed in LT.PULL_IN_SEEDS:
            if name == "perfect_start":
                records = run_variant(maps, lidar, path, scans, seed, start_pose=path[0])
            elif name == "no_odometry_error":
                records = run_variant(maps, lidar, path, scans, seed, odometry_level="none")
            else:
                records = run_variant(maps, lidar, path, scans, seed, alphas=variant_alphas[name])
            if not records:
                raise RuntimeError(f"{name} seed {seed}: no updates")
            i, rec = records[-1]
            rows.append({"seed": seed, **error_at(rec, i, path), "updates": len(records)})
        details[name] = rows
        results["variants"][name] = summarise(rows)
        print(f"{name}: median {results['variants'][name]['median_position_cm']:.2f} cm, worst {results['variants'][name]['worst_position_cm']:.2f} cm, "
              f"under 2 cm {results['variants'][name]['under_2cm']} of 20", flush=True)
    # the mean error vector of the current settings (world frame), against the median error length
    cur = details["current_settings"]
    mean_dx = float(np.mean([r["dx_m"] for r in cur]))
    mean_dy = float(np.mean([r["dy_m"] for r in cur]))
    med_len = float(np.median([r["position_m"] for r in cur]))
    results["current_mean_error_vector"] = {"mean_dx_cm": 100 * mean_dx, "mean_dy_cm": 100 * mean_dy,
                                            "mean_length_cm": 100 * math.hypot(mean_dx, mean_dy), "median_length_cm": 100 * med_len,
                                            "resultant_fraction": math.hypot(mean_dx, mean_dy) / float(np.mean([r["position_m"] for r in cur]))}
    # the long drive: every metre
    if long_clear:
        long_rows = []
        for seed in LT.PULL_IN_SEEDS:
            records = run_variant(maps, lidar, long_path, long_scans, seed, alphas=None)
            cum = np.concatenate([[0.0], np.cumsum([math.hypot(long_path[k + 1][0] - long_path[k][0], long_path[k + 1][1] - long_path[k][1])
                                                    for k in range(len(long_path) - 1)])])
            per_metre = {}
            for metre in range(1, 9):
                best = min(records, key=lambda ir: abs(cum[ir[0]] - metre))
                per_metre[metre] = {**error_at(best[1], best[0], long_path), "travelled_m": float(cum[best[0]])}
            long_rows.append({"seed": seed, "metres": per_metre})
            print(f"long drive seed {seed}: final {100 * per_metre[8]['position_m']:.2f} cm", flush=True)
        table = []
        for metre in range(1, 9):
            pos = np.array([r["metres"][metre]["position_m"] for r in long_rows]) * 100.0
            spr = np.array([r["metres"][metre]["spread_m"] for r in long_rows]) * 100.0
            table.append({"metre": metre, "median_position_cm": float(np.median(pos)), "median_spread_cm": float(np.median(spr)),
                          "median_travelled_m": float(np.median([r["metres"][metre]["travelled_m"] for r in long_rows]))})
        results["long_drive"] = table
        details["long_drive_current"] = long_rows
    else:
        results["long_drive"] = "NOT RUN: the 8 m pattern leaves the free space of the localization map"
    results["time_s"] = time.time() - t0
    results["map_source"] = source
    results["path_ticks"] = len(path)
    results["sweep_reference_median_cm"] = 2.613
    (out / "position_error_diagnosis.json").write_text(json.dumps({"results": results, "details": details}, indent=1, default=float))
    print(json.dumps(results["current_mean_error_vector"], indent=1), flush=True)
    print(f"wrote {out / 'position_error_diagnosis.json'} ({time.time() - t0:.1f} s)", flush=True)
    return results


if __name__ == "__main__":
    main()
