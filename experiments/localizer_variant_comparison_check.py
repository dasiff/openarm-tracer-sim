"""Read-only comparison of particle-filter scoring variants on real lidar scans (navigation stage 4; the lean follow-up).

    python experiments/localizer_variant_comparison_check.py --out <output folder> [--seeds N] [--skip-long]

Two drives, the same twenty odometry seeds as the pull-in sweep (localizer_test.PULL_IN_SEEDS; filter seed = odometry seed + 1), realistic odometry:
  A2 drive   start 5 cm and 2 degrees off; 1 m forward, 90 degrees left, 1 m forward.
  long drive 8 m: the A2 drive's first metre, then seven forward-turn-forward legs (localizer_position_error_diagnosis.LONG_LEGS).

Scans: the stage 1 lidar (src/lidar.py, Lidar.scan), noise on, one lidar per seed (seeded by the odometry seed), the robot placed kinematically
at each true pose where a scan is due, every 5 control ticks (0.1 s at the 0.02 s tick, i.e. 10 Hz). Nothing is stepped.

Variants (only the scoring changes; floor, sum of cubes, cross terms, resampling rule and update rule are the filter's):
  current_sd0p04_60beams                 hit sd 0.04 m, 60 beams, the AMCL field (zero distance inside obstacles)
  sharper_sd0p03_60beams                 hit sd 0.03 m, 60 beams
  sharper_sd0p02_60beams                 hit sd 0.02 m, 60 beams
  sharper_sd0p03_120beams                hit sd 0.03 m, 120 beams
  sharper_sd0p02_120beams                hit sd 0.02 m, 120 beams
  penalised_passthrough_sd0p04_60beams   the distance field inside obstacles holds the distance to the nearest free cell (a beam ending
                                         inside a wall is penalised like one falling short); hit sd 0.04 m, 60 beams
  penalised_passthrough_sd0p03_120beams  as the previous one, with hit sd 0.03 m and 120 beams

The variants are built here, from the filter's class and the config values with overrides. No src/ or config file is changed. The filter's
output is unchanged by this script; the best-scoring particle is reported alongside the weighted mean for information only.
"""

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402

import lidar_test as lt  # noqa: E402
import localizer_test as LT  # noqa: E402
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import OCCUPIED, base_rest_height, load_or_build_localization_map  # noqa: E402
from src.localizer import ParticleLocalizer, believed_alphas  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

SCAN_PERIOD_TICKS = 5          # a scan every 5 control ticks: 0.1 s at the 0.02 s tick, 10 Hz
LONG_LEGS = [("forward", 1.0)] + [item for _ in range(7) for item in (("turn", math.pi / 2), ("forward", 1.0))]   # 8 m in total
START_OFFSET_M = 0.05
START_OFFSET_DEG = 2.0
UNDER_CM = 2.0
ALPHAS = believed_alphas()     # the believed alphas of the current configuration (unchanged by the variants)

VARIANTS = [
    {"key": "current_sd0p04_60beams", "hit_sd_m": 0.04, "beam_count": 60, "penalised_passthrough": False},
    {"key": "sharper_sd0p03_60beams", "hit_sd_m": 0.03, "beam_count": 60, "penalised_passthrough": False},
    {"key": "sharper_sd0p02_60beams", "hit_sd_m": 0.02, "beam_count": 60, "penalised_passthrough": False},
    {"key": "sharper_sd0p03_120beams", "hit_sd_m": 0.03, "beam_count": 120, "penalised_passthrough": False},
    {"key": "sharper_sd0p02_120beams", "hit_sd_m": 0.02, "beam_count": 120, "penalised_passthrough": False},
    {"key": "penalised_passthrough_sd0p04_60beams", "hit_sd_m": 0.04, "beam_count": 60, "penalised_passthrough": True},
    {"key": "penalised_passthrough_sd0p03_120beams", "hit_sd_m": 0.03, "beam_count": 120, "penalised_passthrough": True},
]


class PreResampleLocalizer(ParticleLocalizer):
    """The filter, keeping the cloud and weights of each update before any resampling (the state the update's estimate is made from)."""

    def estimate(self):
        self.pre_resample = (self.particles.copy(), self.weights.copy())
        return super().estimate()


def pass_through_penalised_maps(maps):
    """The localization map with the distance field inside obstacles set to the distance to the nearest free cell (the depth), not zero.

    Free cells keep their distance to the nearest obstacle, as in the filter's own map. A beam that ends inside a wall is then penalised like one
    that falls short of it by the same distance.
    """
    occupied = maps["state"] == OCCUPIED
    cell = float(maps["meta"]["cell_m"])
    depth = ndimage.distance_transform_edt(occupied) * cell
    field = np.where(occupied, depth, np.asarray(maps["distance"], float))
    return dict(maps, distance=field)


def variant_specs(variant):
    """LOCALIZER_SPECS with this variant's hit sd and beam stride (360 beams / beam count). Everything else is the configuration's."""
    specs = dict(robot_specs.LOCALIZER_SPECS)
    specs["hit_sd_m"] = float(variant["hit_sd_m"])
    specs["beam_stride"] = 360 // int(variant["beam_count"])
    return specs


def real_scans(sim, lidars, path, scan_ticks, base_z):
    """Places the robot kinematically at each scan tick's true pose, then scans it with every seed's lidar (noise on, seeded per seed).

    Returns {seed: {tick: (ranges, states)}}.
    """
    out = {seed: {} for seed in lidars}
    for tick in scan_ticks:
        x, y, h = path[tick]
        lt.place(sim, x, y, h, base_z, TASK_CFG["pedestal_q"])
        for seed, lidar in lidars.items():
            scan = lidar.scan(sim.data)
            out[seed][tick] = (np.array(scan.ranges, float), np.array(scan.states))
    return out


def run_filter(maps, specs, lidar_geometry, path, scans, seed):
    """One run of the filter on a drive with the real scans. Returns the updates (one row each) and the resample count."""
    sensor = OdometrySensor(None, seed=seed)
    sensor.reset(*path[0])
    start = (path[0][0] + START_OFFSET_M, path[0][1], wrap_angle(path[0][2] + math.radians(START_OFFSET_DEG)))
    loc = PreResampleLocalizer(lidar_geometry, maps, start, seed=seed + 1, specs=specs, alphas=ALPHAS)
    updates = []
    for i, pose in enumerate(path):
        loc.add_odometry(sensor.step_true(i * LT.TICK_S, pose[0], pose[1], pose[2]))
        if i in scans:
            ranges, states = scans[i]
            loc.add_scan(SimpleNamespace(ranges=ranges, states=states))
        t0 = time.perf_counter()
        rec = loc.maybe_update()
        seconds = time.perf_counter() - t0
        if rec is not None:
            particles, weights = loc.pre_resample
            k = int(np.argmax(weights))
            updates.append({"tick": i, "est_x": rec.estimate_x_m, "est_y": rec.estimate_y_m, "est_h": rec.estimate_heading_rad,
                            "spread": rec.position_spread_m, "effective": rec.effective_particles, "resampled": bool(rec.resampled),
                            "best_x": float(particles[k, 0]), "best_y": float(particles[k, 1]), "best_h": float(particles[k, 2]),
                            "seconds": seconds})
    return {"updates": updates, "resamples": int(loc.resamples)}


def error_row(update, path):
    """An update's errors against the true pose of its tick: position, along and across (metres, the true heading), heading (rad), and the best
    particle's position error."""
    tx, ty, th = path[update["tick"]]
    dx, dy = update["est_x"] - tx, update["est_y"] - ty
    bx, by = update["best_x"] - tx, update["best_y"] - ty
    c, s = math.cos(th), math.sin(th)
    return {"dx": dx, "dy": dy, "position": math.hypot(dx, dy), "along": c * dx + s * dy, "across": -s * dx + c * dy,
            "heading": abs(wrap_angle(update["est_h"] - th)), "spread": update["spread"], "effective": update["effective"],
            "best_position": math.hypot(bx, by), "best_along": c * bx + s * by, "best_across": -s * bx + c * by}


def cumulative_forward(path):
    """The distance travelled along the path, metres, at each tick (turns add none)."""
    steps = [0.0] + [math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]) for i in range(1, len(path))]
    return np.cumsum(steps)


def a2_metrics(per_seed, path):
    """The A2 drive: the errors at each seed's last update, and the honest share over all updates."""
    last = [error_row(runs["updates"][-1], path) for runs in per_seed]
    everything = [error_row(u, path) for runs in per_seed for u in runs["updates"]]
    pos = np.array([r["position"] for r in last])
    dxdy = np.array([[r["dx"], r["dy"]] for r in last])
    mean_vector = dxdy.mean(axis=0)
    return {
        "seeds": len(per_seed),
        "median_position_cm": 100 * float(np.median(pos)),
        "worst_position_cm": 100 * float(pos.max()),
        "under_2cm_count": int(np.sum(pos * 100 < UNDER_CM)),
        "median_heading_deg": math.degrees(float(np.median([r["heading"] for r in last]))),
        "median_along_mm": 1000 * float(np.median([r["along"] for r in last])),
        "median_across_mm": 1000 * float(np.median([r["across"] for r in last])),
        "mean_error_vector_mm": 1000 * float(np.hypot(*mean_vector)),
        "median_error_size_mm": 1000 * float(np.median(pos)),
        "honest_share_all_updates": float(np.mean([r["position"] <= 2 * r["spread"] for r in everything])),
        "median_reported_spread_cm_all_updates": 100 * float(np.median([r["spread"] for r in everything])),
        "median_effective_after_last_update": float(np.median([r["effective"] for r in last])),
        "median_resamples": float(np.median([runs["resamples"] for runs in per_seed])),
        "updates_total": len(everything),
        "best_particle_median_position_cm": 100 * float(np.median([r["best_position"] for r in last])),
        "best_particle_median_across_mm": 1000 * float(np.median([r["best_across"] for r in last])),
    }


def long_metrics(per_seed, path, metre_ticks):
    """The long drive at metres 4 to 8: for each seed and metre, the update nearest that metre's tick (the diagnosis's rule)."""
    points = []
    for runs in per_seed:
        ticks = np.array([u["tick"] for u in runs["updates"]])
        for m, target in metre_ticks.items():
            k = int(np.argmin(np.abs(ticks - target)))
            points.append((m, error_row(runs["updates"][k], path)))
    everything = [error_row(u, path) for runs in per_seed for u in runs["updates"]]
    pos = np.array([r["position"] for _, r in points])
    lean = []
    for m in metre_ticks:
        vec = np.array([[r["dx"], r["dy"]] for mm, r in points if mm == m])
        lean.append(float(np.hypot(*vec.mean(axis=0))))
    last = [error_row(runs["updates"][-1], path) for runs in per_seed]
    return {
        "points": len(points),
        "median_position_cm": 100 * float(np.median(pos)),
        "worst_position_cm": 100 * float(pos.max()),
        "under_2cm_count": int(np.sum(pos * 100 < UNDER_CM)),
        "median_heading_deg": math.degrees(float(np.median([r["heading"] for _, r in points]))),
        "median_along_mm": 1000 * float(np.median([r["along"] for _, r in points])),
        "median_across_mm": 1000 * float(np.median([r["across"] for _, r in points])),
        "mean_error_vector_mm_metres_4_to_8": 1000 * float(np.mean(lean)),
        "mean_error_vector_mm_by_metre": {str(m): 1000 * v for m, v in zip(metre_ticks, lean)},
        "median_error_size_mm": 1000 * float(np.median(pos)),
        "honest_share_all_updates": float(np.mean([r["position"] <= 2 * r["spread"] for r in everything])),
        "median_reported_spread_cm_all_updates": 100 * float(np.median([r["spread"] for r in everything])),
        "median_effective_after_last_update": float(np.median([r["effective"] for r in last])),
        "median_resamples": float(np.median([runs["resamples"] for runs in per_seed])),
        "updates_total": len(everything),
        "best_particle_median_position_cm_metres_4_to_8": 100 * float(np.median([r["best_position"] for _, r in points])),
    }


def timing(per_seed):
    seconds = np.array([u["seconds"] for runs in per_seed for u in runs["updates"]])
    return {"updates_timed": int(seconds.size), "average_ms": 1000 * float(seconds.mean()), "worst_ms": 1000 * float(seconds.max())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="the output folder (created): the JSON of the results")
    ap.add_argument("--seeds", type=int, default=len(LT.PULL_IN_SEEDS), help="how many of the twenty seeds to run (default all)")
    ap.add_argument("--skip-long", action="store_true", help="run the A2 drive only (a quick test)")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    seeds = LT.PULL_IN_SEEDS[:args.seeds]
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    geometry = Lidar(sim.model, seed=0, noise=False)     # mount, beam angles and range limit only (no scans come from it)
    a2_path = LT.choose_path(maps, seed=LT.A_FILTER_SEED)
    long_path = LT.planned_path(a2_path[0], LONG_LEGS)
    half = float(maps["meta"]["base_half_width_m"])
    long_clear = all(LT.free_clear(maps, x, y, half) for x, y, _ in long_path[::5])
    print(f"map source {source}; A2 drive {len(a2_path)} ticks; long drive {len(long_path)} ticks, free along it: {long_clear}; "
          f"scan every {SCAN_PERIOD_TICKS} ticks ({SCAN_PERIOD_TICKS * LT.TICK_S:.2f} s); seeds {len(seeds)}", flush=True)
    drives = {"A2": a2_path}
    if not args.skip_long:
        if not long_clear:
            raise SystemExit("the long drive crosses a wall or the base half width; not run")
        drives["long"] = long_path

    maps_variant_plain = maps
    maps_variant_penalised = pass_through_penalised_maps(maps)
    results = {"map_source": source, "seeds": seeds, "scan_period_ticks": SCAN_PERIOD_TICKS, "alphas": ALPHAS, "variants": {}, "drives": {}}
    for name, path in drives.items():
        scan_ticks = list(range(0, len(path), SCAN_PERIOD_TICKS))
        lidars = {seed: Lidar(sim.model, seed=seed, noise=True) for seed in seeds}
        t1 = time.time()
        scans = real_scans(sim, lidars, path, scan_ticks, base_z)
        print(f"{name}: {len(scan_ticks)} real scans per seed x {len(seeds)} seeds, {time.time() - t1:.1f} s", flush=True)
        cum = cumulative_forward(path)
        metre_ticks = {m: int(np.argmax(cum >= m - 1e-9)) for m in range(4, 9)}
        results["drives"][name] = {"ticks": len(path), "scan_ticks": len(scan_ticks), "metre_ticks": metre_ticks}
        for variant in VARIANTS:
            maps_v = maps_variant_penalised if variant["penalised_passthrough"] else maps_variant_plain
            specs = variant_specs(variant)
            t2 = time.time()
            per_seed = [run_filter(maps_v, specs, geometry, path, scans[seed], seed) for seed in seeds]
            if name == "A2":
                metrics = a2_metrics(per_seed, path)
            else:
                metrics = long_metrics(per_seed, path, metre_ticks)
            metrics["time_per_update"] = timing(per_seed)
            results["variants"].setdefault(variant["key"], {"settings": {"hit_sd_m": variant["hit_sd_m"], "beam_count": variant["beam_count"],
                                                                           "penalised_passthrough": variant["penalised_passthrough"]}})
            results["variants"][variant["key"]][name] = metrics
            m = metrics
            print(f"  {name:4s} {variant['key']:<40s} median {m['median_position_cm']:.2f} cm, worst {m['worst_position_cm']:.2f}, "
                  f"<2cm {m['under_2cm_count']}, lean {m.get('mean_error_vector_mm', m.get('mean_error_vector_mm_metres_4_to_8')):.1f} mm, "
                  f"honest {m['honest_share_all_updates']:.3f}, time {m['time_per_update']['average_ms']:.2f} ms ({time.time() - t2:.0f} s)", flush=True)
    results["time_s"] = round(time.time() - t0, 1)
    (out / "variant_comparison.json").write_text(json.dumps(results, indent=1, default=float))
    print(f"wrote {out / 'variant_comparison.json'} ({results['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
