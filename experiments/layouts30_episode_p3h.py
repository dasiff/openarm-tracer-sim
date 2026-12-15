"""Dec 14 run item 3h (David): the layout episode of experiments/layouts30_episode.py with two changes, both made from outside src/:

  1. perception ON: the episode's world model reads the objects from the perception chain (perception_source.set_setting("perception")).
     The stance search keeps simulator truth (it passes source="sim_truth" itself), so the stance is chosen as before.
  2. LOGGING ONLY: the localizer is built with a truth callable (oracle.base_pose), so every tick of the localizer carries the true pose
     beside its estimate, and every filter update is recorded with the true pose and the size of its correction. Nothing reads the truth
     in the robot's control (the truth is read only by the log rows and the update records below).

Writes, next to the episode's result.json:
  p3h/p3h_meta.json          the settings in use (perception, base pose source, commit)
  p3h/localizer_ticks.csv    the localizer's rows, 10 Hz plus every scan tick: sim time, phase, estimate (reported pose), truth, error
  p3h/localizer_updates.csv  one row per filter update: sim time, truth, pose before the update (carried by the odometry), estimate after
                             the update, the correction (position and heading), spreads

    source .venv/bin/activate
    python experiments/layouts30_episode_p3h.py --layout <index> --out <folder>
"""
import csv
import json
import math
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

STATE = {"active": False, "truth": None, "runtime": None}
UPDATES = []
TICK_COLUMNS = ("sim_time_s", "phase", "state", "scanned", "held", "est_x_m", "est_y_m", "est_h_rad", "true_x_m", "true_y_m", "true_h_rad",
                "err_xy_m", "err_heading_rad", "sd_xy_m", "sd_heading_rad")
UPDATE_COLUMNS = ("sim_time_s", "true_x_m", "true_y_m", "true_h_rad", "pre_x_m", "pre_y_m", "pre_h_rad", "post_x_m", "post_y_m", "post_h_rad",
                  "jump_xy_m", "jump_heading_rad", "post_err_xy_m", "post_err_heading_rad", "sd_xy_m", "sd_heading_rad", "usable_beams",
                  "effective_particles", "resampled")


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def install():
    """Patches, for this process only: the localizer's truth, the episode's flag, and the update record."""
    from src import episode_runner, localizer_setup, oracle
    from src.localizer import ParticleLocalizer

    orig_make = localizer_setup.make_localizer_runtime

    def make_with_truth(model, data, seed=None, level=None, maps=None, truth=None):
        """Same runtime as src/localizer_setup, with the log's truth callable (oracle.base_pose); the truth is read for the log only."""
        def read_truth():
            return oracle.base_pose(model, data)
        rt = orig_make(model, data, seed=seed, level=level, maps=maps, truth=read_truth)
        STATE["runtime"], STATE["truth"] = rt, read_truth
        return rt

    episode_runner.make_localizer_runtime = make_with_truth

    orig_run = episode_runner.run_episode

    def run_flagged(*args, **kwargs):
        """Only the episode itself (not the stance search) records the updates."""
        STATE["active"] = True
        try:
            return orig_run(*args, **kwargs)
        finally:
            STATE["active"] = False

    episode_runner.run_episode = run_flagged

    orig_update = ParticleLocalizer.maybe_update

    def maybe_update(self):
        pre = self.reported_pose() if (STATE["active"] and self.anchor_pose is not None and self.odometry_now is not None) else None
        rec = orig_update(self)
        if rec is not None and STATE["active"] and STATE["truth"] is not None and pre is not None:
            tx, ty, th = STATE["truth"]()
            px, py, ph = pre
            qx, qy, qh = rec.estimate_x_m, rec.estimate_y_m, rec.estimate_heading_rad
            UPDATES.append({"sim_time_s": round(rec.time, 4), "true_x_m": tx, "true_y_m": ty, "true_h_rad": th,
                            "pre_x_m": px, "pre_y_m": py, "pre_h_rad": ph, "post_x_m": qx, "post_y_m": qy, "post_h_rad": qh,
                            "jump_xy_m": math.hypot(qx - px, qy - py), "jump_heading_rad": _wrap(qh - ph),
                            "post_err_xy_m": math.hypot(qx - tx, qy - ty), "post_err_heading_rad": _wrap(qh - th),
                            "sd_xy_m": rec.position_spread_m, "sd_heading_rad": rec.heading_spread_rad, "usable_beams": rec.usable_beams,
                            "effective_particles": rec.effective_particles, "resampled": rec.resampled})
        return rec

    ParticleLocalizer.maybe_update = maybe_update


def write_logs(out):
    d = out / "p3h"
    d.mkdir(parents=True, exist_ok=True)
    rt = STATE["runtime"]
    rows = rt.rows if rt is not None else []
    with open(d / "localizer_ticks.csv.tmp", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(TICK_COLUMNS)
        last = None
        for r in rows:
            k = int(round(r["t"] * 10))
            if not (r["scanned"] or k != last):
                continue
            last = k
            w.writerow([round(r["t"], 4), r["phase"], r["state"], int(r["scanned"]), int(r["held"]), r["x"], r["y"], r["h"], r["tx"], r["ty"],
                        r["th"], r["err_xy_m"], math.radians(r["err_heading_deg"]) if r["err_heading_deg"] == r["err_heading_deg"] else float("nan"),
                        r["sd_xy_m"], r["sd_heading_rad"]])
    (d / "localizer_ticks.csv.tmp").replace(d / "localizer_ticks.csv")
    with open(d / "localizer_updates.csv.tmp", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=UPDATE_COLUMNS)
        w.writeheader()
        for u in UPDATES:
            w.writerow(u)
    (d / "localizer_updates.csv.tmp").replace(d / "localizer_updates.csv")
    try:
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True, text=True).stdout.strip()
    except OSError:
        commit = None
    from src import base_pose_source, perception_source
    meta = {"perception_source": perception_source.setting(), "base_pose_source": base_pose_source.setting(), "commit": commit,
            "ticks_rows": len(rows), "updates": len(UPDATES), "written": time.strftime("%Y-%m-%d %H:%M:%S")}
    (d / "p3h_meta.json.tmp").write_text(json.dumps(meta, indent=1))
    (d / "p3h_meta.json.tmp").replace(d / "p3h_meta.json")


def main():
    from src import perception_source
    sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
    import layouts30_episode

    install()
    perception_source.set_setting("perception")                  # item 3h: perception ON for the episodes
    out = Path(sys.argv[sys.argv.index("--out") + 1])
    try:
        layouts30_episode.main()
    finally:
        write_logs(out)


if __name__ == "__main__":
    main()
