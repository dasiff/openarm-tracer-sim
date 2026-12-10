"""Test C (navigation stage 4): the particle filter in a staging drive, at one odometry error level.

    MUJOCO_GL=egl python experiments/localizer_staging_run.py --level none|realistic|harsh --out data/logs/localizer/<run name>

The staging of the beaker task runs as it does today (the scripted DRIVE on the true pose; NAV_CFG follow off). The filter is a PASSIVE source: it
commands nothing. Its start is the true start, read through the oracle (the stage 4 stand-in; stage 5 replaces it). Lidar noise is on (the configured
2 cm). The odometry error level is the argument; the lidar and odometry seeds and the filter's seed are drawn and saved (--lidar-seed, --odometry-seed, --filter-seed replay a saved run: NAV-9 before and after with the same noise).

Writes, in --out: the episode files of run_episode; localizer_log.npz (every tick, and every update: the truth through the oracle, the odometry, the
estimate, the spreads, the covariance, the loose-furniture share of the scan beams, ORACLE); map_state.npz (the map's occupancy grid and meta, for the
picture); meta.json (the settings and seeds, so the run replays); summary.json (the report numbers, src/localizer_log.summarize()).

Reports (no threshold is applied here; the numbers are compared with the scoring plan's parking line, under 2 cm and 1 degree, in the report, without
a verdict): the parking error at the handoff (filter and odometry alone), the driving error (mean and worst), the honest-uncertainty shares (target 95%),
the loose-furniture share along the drive, and the update and resample counts. Pass: the staging run reaches the handoff.

Run it alone: no other simulation may run on this VM (see experiments/localizer_staging_runs.sh, which waits and checks).
"""

import argparse
import json
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402

from src import robot_specs  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import load_or_build_localization_map  # noqa: E402
from src.localizer_log import load_localizer_log, make_localizer_monitor, summarize, write_localizer_log  # noqa: E402
from src.odometry import OdometrySensor  # noqa: E402
from src.task_beaker_hotplate import load_task, make_task  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")


def write_json(path, obj):
    """Writes a JSON file through a temporary name, so an interrupted write leaves the old file intact."""
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True, default=str)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", required=True, choices=sorted(robot_specs.ODOMETRY_SPECS["levels"]), help="the odometry error level")
    ap.add_argument("--out", required=True, help="the run folder (created)")
    ap.add_argument("--lidar-seed", type=int, default=None, help="replay: the lidar seed (default: drawn)")
    ap.add_argument("--odometry-seed", type=int, default=None, help="replay: the odometry seed (default: drawn)")
    ap.add_argument("--filter-seed", type=int, default=None, help="replay: the filter seed (default: drawn)")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if NAV_CFG.get("follow"):
        sys.exit("NAV_CFG follow is on; this test is the scripted staging (follow off)")

    sim = load_task(cameras=True)
    task = make_task(None)
    maps, map_source, map_build_s = load_or_build_localization_map(sim.model, sim.data)
    lidar = Lidar(sim.model, seed=args.lidar_seed, noise=True)                       # the seed is drawn now and saved below
    odometry_specs = dict(robot_specs.ODOMETRY_SPECS)
    odometry_specs["odometry_error_level"] = args.level
    odometry = OdometrySensor(sim.model, seed=args.odometry_seed, specs=odometry_specs)  # the seed is drawn now and saved below
    holder = {}

    def extra(model, data):
        holder["monitor"] = make_localizer_monitor(model, data, odometry, lidar, maps, filter_seed=args.filter_seed)
        return {"localizer": holder["monitor"]}

    summary = run_episode(task, sim.model, sim.data, out_dir=out, extra_sources=extra, stop_after_handoff_s=0.5)
    monitor = holder["monitor"]
    loc = monitor["state"]["loc"]
    handoff = summary.get("handoff_time")
    meta = {"test": "navigation stage 4, test C: the particle filter in the staging drive", "level": args.level,
            "filter_seed": loc.seed, "odometry_seed": odometry.seed, "lidar_seed": lidar.seed,
            "odometry_levels": robot_specs.ODOMETRY_SPECS["levels"][args.level], "localizer_specs": loc.specs,
            "alphas": loc.alphas, "start": "the true start pose through the oracle (stage 4 stand-in; stage 5 replaces it)",
            "map_source": map_source, "map_build_s": map_build_s, "outcome": summary["outcome"], "handoff_time_s": handoff,
            "sim_time_end_s": summary.get("sim_time_end")}
    write_localizer_log(monitor, out / "localizer_log.npz", meta)
    np.savez_compressed(out / "map_state.npz.tmp.npz", state=maps["state"], meta=np.array(json.dumps(maps["meta"], default=str)))
    os.replace(out / "map_state.npz.tmp.npz", out / "map_state.npz")
    write_json(out / "meta.json", meta)

    log = load_localizer_log(out / "localizer_log.npz")
    report = summarize(log, handoff)
    report.update({"level": args.level, "filter_seed": loc.seed, "odometry_seed": odometry.seed, "outcome": summary["outcome"]})
    write_json(out / "summary.json", report)

    p, o, d = report["parking_filter"], report["parking_odometry_only"], report["driving_filter"]
    print(f"run folder: {out}", flush=True)
    print(f"level {args.level}, outcome {summary['outcome']}, handoff at {handoff} s, filter seed {loc.seed}, odometry seed {odometry.seed}, "
          f"lidar seed {lidar.seed}", flush=True)
    print(f"  parking (filter):        along {p['along_cm']:+.2f} cm, across {p['across_cm']:+.2f} cm, position {p['position_cm']:.2f} cm, "
          f"heading {p['heading_deg']:+.3f} deg", flush=True)
    print(f"  parking (odometry only): along {o['along_cm']:+.2f} cm, across {o['across_cm']:+.2f} cm, position {o['position_cm']:.2f} cm, "
          f"heading {o['heading_deg']:+.3f} deg", flush=True)
    print(f"  driving (filter): position mean {d['position_mean_cm']:.2f} cm, worst {d['position_worst_cm']:.2f} cm; heading mean "
          f"{d['heading_mean_deg']:.3f} deg, worst {d['heading_worst_deg']:.3f} deg", flush=True)
    print(f"  honest uncertainty: position {100 * report['honest_position_share']:.1f} %, heading {100 * report['honest_heading_share']:.1f} % "
          f"(target 95 %)", flush=True)
    print(f"  loose furniture along the drive (ORACLE): mean {100 * report['loose_share_mean']:.2f} %, worst {100 * report['loose_share_worst']:.2f} %",
          flush=True)
    print(f"  updates {report['updates_to_handoff']}, resamples {report['resamples_to_handoff']}, scans {report['scans_to_handoff']}, "
          f"true distance {report['true_distance_m']:.3f} m", flush=True)
    ok = summary["outcome"] == "STAGING_COMPLETE" and handoff is not None
    print(f"{'PASS' if ok else 'FAIL'}  the staging run reaches the handoff", flush=True)
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
