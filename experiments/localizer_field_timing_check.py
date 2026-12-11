"""Field and scan-timing check (navigation stage 4; NAV-5 field rule, NAV-6 scan timing). Read-only: no src/ or config file is changed.

    python experiments/localizer_field_timing_check.py --out <output folder> --label <name> [--seeds N] [--skip-long]

What it runs (the same drives, seeds, scans and metrics as localizer_variant_comparison_check.py, with the current settings):
  * the map is the one the config builds (its field rule is LOCALIZATION_MAP_SPECS["field_rule"]; the cache is rebuilt by itself);
  * the filter is the current one (LOCALIZER_SPECS: hit sd 0.04 m, 60 beams, the floor, the cross terms, the update rule: unchanged);
  * A2 drive (start 5 cm and 2 degrees off; 1 m forward, 90 degrees left, 1 m forward) and the 8 m long drive, 20 seeds, realistic odometry;
  * lidar scans with noise, one lidar per seed, placed kinematically at each scan tick (every 5 control ticks, 10 Hz). Nothing is stepped.

Scan age: at each update, the age of the scan the update uses (the update's tick minus the tick of the last scan that arrived). A scan
arrives at its own tick and is the newest one until an update uses it, so the age is 0 to 4 ticks (0 to 0.08 s).

The output is a JSON file in the output folder (field_timing_<label>.json) and a printed summary.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import numpy as np  # noqa: E402

import lidar_test as lt  # noqa: E402
import localizer_test as LT  # noqa: E402
import localizer_variant_comparison_check as V  # noqa: E402
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

METRES = list(range(1, 9))  # the long drive's metres, 1 to 8


def run_drive(maps, specs, geometry, path, scans, seed):
    """One filter run on a drive with the real scans. Returns the updates (with the scan's tick and age) and the resample count."""
    sensor = OdometrySensor(None, seed=seed)
    sensor.reset(*path[0])
    start = (path[0][0] + V.START_OFFSET_M, path[0][1], wrap_angle(path[0][2] + math.radians(V.START_OFFSET_DEG)))
    loc = V.PreResampleLocalizer(geometry, maps, start, seed=seed + 1, specs=specs, alphas=V.ALPHAS)
    updates = []
    last_scan_tick = None
    for i, pose in enumerate(path):
        loc.add_odometry(sensor.step_true(i * LT.TICK_S, pose[0], pose[1], pose[2]))
        if i in scans:
            ranges, states = scans[i]
            loc.add_scan(SimpleNamespace(ranges=ranges, states=states))
            last_scan_tick = i
        t0 = time.perf_counter()
        rec = loc.maybe_update()
        seconds = time.perf_counter() - t0
        if rec is not None:
            particles, weights = loc.pre_resample
            k = int(np.argmax(weights))
            updates.append({"tick": i, "scan_tick": last_scan_tick, "scan_age_s": (i - last_scan_tick) * LT.TICK_S,
                            "est_x": rec.estimate_x_m, "est_y": rec.estimate_y_m, "est_h": rec.estimate_heading_rad,
                            "spread": rec.position_spread_m, "effective": rec.effective_particles, "resampled": bool(rec.resampled),
                            "best_x": float(particles[k, 0]), "best_y": float(particles[k, 1]), "best_h": float(particles[k, 2]),
                            "seconds": seconds})
    return {"updates": updates, "resamples": int(loc.resamples)}


def metre_ticks_of(path):
    """The first tick at which the distance travelled along the path reaches each metre (1 to 8)."""
    cum = V.cumulative_forward(path)
    return {m: int(np.argmax(cum >= m - 1e-9)) for m in METRES}


def per_metre_rows(per_seed, path, metre_ticks):
    """For each metre: the update nearest that metre's tick, for each seed, and the metrics over the seeds."""
    rows = {}
    for m in METRES:
        target = metre_ticks[m]
        errs = []
        for runs in per_seed:
            ticks = np.array([u["tick"] for u in runs["updates"]])
            k = int(np.argmin(np.abs(ticks - target)))
            errs.append(V.error_row(runs["updates"][k], path))
        pos = np.array([r["position"] for r in errs])
        dxdy = np.array([[r["dx"], r["dy"]] for r in errs])
        rows[str(m)] = {
            "median_position_cm": 100 * float(np.median(pos)),
            "worst_position_cm": 100 * float(pos.max()),
            "under_2cm_count": int(np.sum(pos * 100 < V.UNDER_CM)),
            "median_heading_deg": math.degrees(float(np.median([r["heading"] for r in errs]))),
            "median_along_mm": 1000 * float(np.median([r["along"] for r in errs])),
            "median_across_mm": 1000 * float(np.median([r["across"] for r in errs])),
            "mean_error_vector_mm": 1000 * float(np.hypot(*dxdy.mean(axis=0))),
            "median_error_size_mm": 1000 * float(np.median(pos)),
            "median_effective": float(np.median([r["effective"] for r in errs])),
        }
    return rows


def scan_age_stats(per_seed):
    """The scan age at every update of every seed: median and worst (seconds), and the share of updates that used a scan of age 0."""
    ages = np.array([u["scan_age_s"] for runs in per_seed for u in runs["updates"]])
    return {"updates": int(ages.size), "median_s": float(np.median(ages)), "worst_s": float(ages.max()),
            "share_age_zero_pct": 100.0 * float(np.mean(ages == 0.0))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="the output folder (created)")
    ap.add_argument("--label", required=True, help="a short name for this run (in the file name and the JSON)")
    ap.add_argument("--seeds", type=int, default=len(LT.PULL_IN_SEEDS), help="how many of the twenty seeds to run (default all)")
    ap.add_argument("--skip-long", action="store_true", help="run the A2 drive only")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    seeds = LT.PULL_IN_SEEDS[:args.seeds]
    sim = lt.load_task()
    maps, source, build_s = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    geometry = Lidar(sim.model, seed=0, noise=False)     # mount, beam angles and range limit only
    specs = dict(robot_specs.LOCALIZER_SPECS)
    a2_path = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    long_path = LT.planned_path(a2_path[0], V.LONG_LEGS)
    half = float(maps["meta"]["base_half_width_m"])
    long_clear = all(LT.free_clear(maps, x, y, half) for x, y, _ in long_path[::5])
    print(f"label {args.label}; field rule {maps['meta']['field_rule']}; map source {source} ({build_s} s); "
          f"A2 drive {len(a2_path)} ticks; long drive {len(long_path)} ticks, free along it: {long_clear}; seeds {len(seeds)}", flush=True)
    drives = {"A2": a2_path}
    if not args.skip_long:
        if not long_clear:
            raise SystemExit("the long drive crosses a wall or the base half width; not run")
        drives["long"] = long_path
    results = {"label": args.label, "field_rule": maps["meta"]["field_rule"], "map_source": source, "seeds": seeds,
               "specs": specs, "alphas": V.ALPHAS, "drives": {}}
    for name, path in drives.items():
        scan_ticks = list(range(0, len(path), V.SCAN_PERIOD_TICKS))
        lidars = {seed: Lidar(sim.model, seed=seed, noise=True) for seed in seeds}
        scans = V.real_scans(sim, lidars, path, scan_ticks, base_z)
        per_seed = [run_drive(maps, specs, geometry, path, scans[seed], seed) for seed in seeds]
        everything = [V.error_row(u, path) for runs in per_seed for u in runs["updates"]]
        entry = {"ticks": len(path), "scan_ticks": len(scan_ticks), "scan_age": scan_age_stats(per_seed),
                 "time_per_update": V.timing(per_seed),
                 "honest_share_all_updates": float(np.mean([r["position"] <= 2 * r["spread"] for r in everything])),
                 "median_reported_spread_cm_all_updates": 100 * float(np.median([r["spread"] for r in everything])),
                 "median_resamples": float(np.median([runs["resamples"] for runs in per_seed])),
                 "updates_total": len(everything)}
        if name == "A2":
            entry["last_update"] = V.a2_metrics(per_seed, path)
        else:
            entry["by_metre"] = per_metre_rows(per_seed, path, metre_ticks_of(path))
        results["drives"][name] = entry
        a = entry.get("last_update")
        if a:
            print(f"A2   median {a['median_position_cm']:.2f} cm, worst {a['worst_position_cm']:.2f}, <2cm {a['under_2cm_count']}/{a['seeds']}, "
                  f"heading {a['median_heading_deg']:.3f} deg, along {a['median_along_mm']:.2f} mm, across {a['median_across_mm']:.2f} mm, "
                  f"lean {a['mean_error_vector_mm']:.2f} mm vs median size {a['median_error_size_mm']:.2f} mm, honest {entry['honest_share_all_updates']:.3f}, "
                  f"spread {entry['median_reported_spread_cm_all_updates']:.2f} cm, effective {a['median_effective_after_last_update']:.1f}, "
                  f"resamples {entry['median_resamples']}, time {entry['time_per_update']['average_ms']:.2f} ms", flush=True)
        else:
            for m, r in entry["by_metre"].items():
                print(f"long m{m}: median {r['median_position_cm']:.2f} cm, worst {r['worst_position_cm']:.2f}, <2cm {r['under_2cm_count']}/{len(seeds)}, "
                      f"lean {r['mean_error_vector_mm']:.2f} mm, size {r['median_error_size_mm']:.2f} mm, across {r['median_across_mm']:.2f} mm, "
                      f"along {r['median_along_mm']:.2f} mm, heading {r['median_heading_deg']:.3f} deg, effective {r['median_effective']:.1f}", flush=True)
        print(f"{name} scan age: median {entry['scan_age']['median_s']:.3f} s, worst {entry['scan_age']['worst_s']:.3f} s over "
              f"{entry['scan_age']['updates']} updates; resamples median {entry['median_resamples']}; "
              f"time {entry['time_per_update']['average_ms']:.2f} ms average, {entry['time_per_update']['worst_ms']:.2f} ms worst", flush=True)
    results["time_s"] = round(time.time() - t0, 1)
    target = out / f"field_timing_{args.label}.json"
    tmp = target.with_name(target.stem + ".tmp.json")
    tmp.write_text(json.dumps(results, indent=1, default=float))
    tmp.replace(target)
    print(f"wrote {target} ({results['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
