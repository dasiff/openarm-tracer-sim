"""Test 6 (navigation stage 3): the simulated odometry against the true pose during the staging run in the simulator.

    MUJOCO_GL=egl python experiments/odometry_staging_run.py --out data/logs/odometry/<run name>

The staging of the beaker task runs as it does today (the scripted DRIVE, NAV_CFG follow off), with the odometry sensor at the configured level (realistic)
as a passive source: it commands nothing. Writes, in --out: the episode files of run_episode, odometry_log.npz (every tick: the reported motion, the odometry
pose, the true pose through the oracle, the true sideways motion, the level and the seed) and meta.json (the seed and the level, so the run replays).

Reports (no threshold was set for these; they are reported, not judged): the odometry error at the handoff and at the end of the run (position in metres,
along and across the true heading; heading in degrees), and the largest true sideways motion in one tick.
Pass: the staging run reaches the handoff (outcome STAGING_COMPLETE and a handoff time).

Run it alone: no other simulation may run on this VM (check with pgrep first; see docs/progress.md for the tmux and log rules).
"""

import argparse
import json
import math
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402

from src.episode_runner import run_episode  # noqa: E402
from src.odometry import OdometrySensor, random_error_sizes, wrap_angle  # noqa: E402
from src.odometry_log import COLUMNS, make_odometry_monitor, write_odometry_log  # noqa: E402
from src.task_beaker_hotplate import load_task, make_task  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402
from src import robot_specs  # noqa: E402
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
    ap.add_argument("--out", required=True, help="the run folder (created); holds the episode files, the odometry log and meta.json")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if NAV_CFG.get("follow"):
        sys.exit("NAV_CFG follow is on; this test is the scripted staging (follow off)")

    sim = load_task(cameras=True)
    task = make_task(None)
    holder = {}

    def extra(model, data):
        holder["sensor"] = OdometrySensor(model, seed=None)            # the seed is drawn now and saved below
        holder["monitor"] = make_odometry_monitor(model, data, holder["sensor"])
        return {"odometry": holder["monitor"]}

    summary = run_episode(task, sim.model, sim.data, out_dir=out, extra_sources=extra, stop_after_handoff_s=0.5)
    sensor, monitor = holder["sensor"], holder["monitor"]
    sigma_d, sigma_t = random_error_sizes()
    meta = {"test": "navigation stage 3, test 6: odometry in the staging run", "seed": sensor.seed, "error_level": sensor.level_name,
            "levels": robot_specs.ODOMETRY_SPECS["levels"][sensor.level_name], "sigma_distance_m_per_sqrt_m": sigma_d,
            "sigma_turn_rad_per_sqrt_rad": sigma_t, "outcome": summary["outcome"], "handoff_time_s": summary.get("handoff_time"),
            "sim_time_end_s": summary.get("sim_time_end")}
    write_odometry_log(monitor, out / "odometry_log.npz", meta)
    write_json(out / "meta.json", meta)

    rows = np.array(monitor["state"]["rows"], dtype=float)
    col = {name: i for i, name in enumerate(COLUMNS)}
    t = rows[:, col["sim_time_s"]]

    def error_at(i):
        r = rows[i]
        dx = r[col["odometry_x_m"]] - r[col["true_x_m"]]
        dy = r[col["odometry_y_m"]] - r[col["true_y_m"]]
        h = r[col["true_heading_rad"]]
        along = math.cos(h) * dx + math.sin(h) * dy
        across = -math.sin(h) * dx + math.cos(h) * dy
        heading = wrap_angle(r[col["odometry_heading_rad"]] - h)
        return {"time_s": float(t[i]), "position_error_m": math.hypot(dx, dy), "along_m": along, "across_m": across,
                "heading_error_deg": math.degrees(heading)}

    handoff = summary.get("handoff_time")
    handoff_i = int(np.argmax(t >= handoff)) if handoff is not None else None
    end_i = len(rows) - 1
    sideways = rows[:, col["true_sideways_m"]]
    worst = int(np.argmax(np.abs(sideways)))
    report = {"at_handoff": error_at(handoff_i) if handoff_i is not None else None, "at_end": error_at(end_i),
              "largest_true_sideways_mm": 1000 * float(abs(sideways[worst])), "largest_true_sideways_time_s": float(t[worst]),
              "true_distance_driven_m": float(np.sum(rows[:, col["true_forward_m"]])), "ticks": int(len(rows)),
              "outcome": summary["outcome"], "seed": sensor.seed, "error_level": sensor.level_name}
    write_json(out / "test6_summary.json", report)

    print(f"run folder: {out}", flush=True)
    print(f"outcome {summary['outcome']}, handoff at {handoff} s, ticks {len(rows)}, seed {sensor.seed}, level {sensor.level_name}", flush=True)
    for label, e in (("at the handoff", report["at_handoff"]), ("at the end of the run", report["at_end"])):
        if e is None:
            print(f"  {label}: no handoff", flush=True)
            continue
        print(f"  {label} (t = {e['time_s']:.2f} s): position error {100 * e['position_error_m']:.2f} cm "
              f"(along the path {100 * e['along_m']:+.2f} cm, across it {100 * e['across_m']:+.2f} cm); heading error {e['heading_error_deg']:+.3f} deg", flush=True)
    print(f"  largest true sideways motion in one tick: {report['largest_true_sideways_mm']:.4f} mm at t = {report['largest_true_sideways_time_s']:.2f} s", flush=True)
    print(f"  true distance driven {report['true_distance_driven_m']:.3f} m", flush=True)
    ok = summary["outcome"] == "STAGING_COMPLETE" and handoff is not None
    print(f"{'PASS' if ok else 'FAIL'}  the staging run reaches the handoff", flush=True)
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
