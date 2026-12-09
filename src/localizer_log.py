"""Logging and summary of the particle filter in the staging drives (navigation stage 4). ORACLE: this module compares the filter with the true pose,
for the logs, the picture and the report only. Nothing in the robot's control may read its output. The estimate is logged; it is not written into the
world model (stage 6 drives on it).
NAV-9: the logged estimate is the reported pose every tick (the last update carried forward by the odometry), not the last update's estimate.

STAGE 4 TEST STAND-IN: the filter's start pose is the true start, read through the oracle at the first tick. Stage 5 (self-orientation) replaces it.

make_localizer_monitor(model, data, odometry, lidar, maps, specs=None): a passive source for run_episode(extra_sources=...). It resets the odometry to the
true start, makes the filter there (the filter's seed is drawn and kept), then each tick: the odometry is read from the live base (sensor door), a new
lidar scan is taken every scan_due() ticks (the filter's scan), and the filter updates when its rule says so. The true pose and the labels of the scan
beams (which geom each beam hit) are read through the oracle, for the log.

write_localizer_log(monitor, path, meta) / load_localizer_log(path): the per-tick rows, the per-update rows and the settings, as one compressed file,
written through a temporary name.

summarize(log, handoff_time_s): the numbers the report needs (see the function).
"""

import json
import math
import os

import numpy as np

from src import oracle
from src.lidar import RANGE, scan_due
from src.localizer import ParticleLocalizer
from src.odometry import ERROR_LEVEL_CODES, wrap_angle

ROW_COLUMNS = ("sim_time_s", "reported_forward_m", "reported_turn_rad", "odometry_x_m", "odometry_y_m", "odometry_heading_rad",
               "true_x_m", "true_y_m", "true_heading_rad", "estimate_x_m", "estimate_y_m", "estimate_heading_rad",
               "position_spread_m", "heading_spread_rad", "scanned", "loose_share", "error_level_code")
UPDATE_COLUMNS = ("sim_time_s", "true_x_m", "true_y_m", "true_heading_rad", "estimate_x_m", "estimate_y_m", "estimate_heading_rad",
                  "position_spread_m", "heading_spread_rad", "cov_xx_m2", "cov_xy_m2", "cov_yy_m2", "travelled_m", "turned_rad",
                  "usable_beams", "effective_particles", "resampled")


def _beam_loose_share(scan, beams, loose):
    """ORACLE label: the share of the filter's usable beams (every beam_stride-th RANGE beam) whose true hit is loose furniture. NaN if none."""
    idx = beams[np.asarray(scan.states)[beams] == RANGE]
    if idx.size == 0:
        return float("nan")
    return float(np.mean(loose[np.asarray(scan.hit_geom)[idx]]))


def make_localizer_monitor(model, data, odometry, lidar, maps, specs=None, filter_seed=None):
    """Builds the logging source (see the module docstring).

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The simulation data; the filter reads it only through the lidar and the odometry sensor, and the oracle for the log.
        odometry (OdometrySensor): Made with this model; reset to the true start on the first tick.
        lidar (Lidar): The robot's lidar (noise as configured).
        maps (dict): The localization map (src/localization_map.py).
        specs (dict or None): LOCALIZER_SPECS overrides (tests only). None uses the config.

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["loc"] is the filter (made on the first tick), state["rows"] and state["updates"] the logs.
    """
    state = {"n": 0, "loc": None, "rows": [], "updates": [], "est": None, "beams": None, "loose": None}
    level_code = float(ERROR_LEVEL_CODES[odometry.level_name])

    def step(obs):
        t = float(obs["time"])
        n = state["n"]
        if n == 0:
            x, y, h = oracle.base_pose(model, data)                  # ORACLE: the true start pose (the stage 4 stand-in)
            odometry.reset(x, y, h)
            loc = ParticleLocalizer(lidar, maps, (x, y, h), seed=filter_seed, specs=specs)
            state["loc"] = loc
            state["beams"] = np.arange(0, lidar.specs["beam_count"], int(loc.specs["beam_stride"]))
            state["loose"] = oracle.loose_furniture_geom_mask(model)  # ORACLE: which geoms are loose furniture (labels only)
            e = loc.estimate()
            state["est"] = (e["x_m"], e["y_m"], e["heading_rad"], e["position_spread_m"], e["heading_spread_rad"])
        state["n"] += 1
        loc = state["loc"]
        tick = odometry.update(data, t)                                 # the sensor door: the live base, then the sensor's own maths
        loc.add_odometry(tick)
        scanned, loose_share = 0.0, float("nan")
        if scan_due(n):
            scan = lidar.scan(data)
            loc.add_scan(scan)
            scanned = 1.0
            loose_share = _beam_loose_share(scan, state["beams"], state["loose"])
        record = loc.maybe_update()
        tx, ty, th = oracle.base_pose(model, data)                     # ORACLE: the true pose at this instant (log only)
        if record is not None:
            state["est"] = (record.estimate_x_m, record.estimate_y_m, record.estimate_heading_rad, record.position_spread_m,
                            record.heading_spread_rad)
            state["updates"].append((t, tx, ty, th, record.estimate_x_m, record.estimate_y_m, record.estimate_heading_rad,
                                     record.position_spread_m, record.heading_spread_rad, record.cov_xx_m2, record.cov_xy_m2,
                                     record.cov_yy_m2, record.travelled_m, record.turned_rad, float(record.usable_beams),
                                     record.effective_particles, float(record.resampled)))
        ex, ey, eh = loc.reported_pose()                                # NAV-9: the reported pose this tick (last update carried forward by odometry)
        _, _, _, ps, hs = state["est"]                                  # the spreads are the last update's
        state["rows"].append((t, tick.reported_forward_m, tick.reported_turn_rad, tick.odometry_x_m, tick.odometry_y_m,
                              tick.odometry_heading_rad, tx, ty, th, ex, ey, eh, ps, hs, scanned, loose_share, level_code))

    return {"name": "localizer log", "step": step, "state": state}


def write_localizer_log(monitor, path, meta):
    """Writes the rows, the updates and the settings to one compressed file, through a temporary name.

    Args:
        monitor (dict): From make_localizer_monitor(); at least one tick logged.
        path (str): Target file name, ending in ".npz".
        meta (dict): JSON-serialisable settings (seeds, levels, specs, outcome).

    Raises:
        ValueError: If the name does not end in .npz or nothing was logged.
    """
    if not str(path).endswith(".npz"):
        raise ValueError("the localizer log file name must end in .npz")
    rows = np.array(monitor["state"]["rows"], dtype=float)
    if rows.size == 0:
        raise ValueError("no ticks were logged")
    updates = np.array(monitor["state"]["updates"], dtype=float).reshape(-1, len(UPDATE_COLUMNS))
    full_meta = dict(meta)
    full_meta["row_columns"] = list(ROW_COLUMNS)
    full_meta["update_columns"] = list(UPDATE_COLUMNS)
    tmp = str(path)[:-4] + ".tmp.npz"
    np.savez_compressed(tmp, rows=rows, updates=updates, meta=np.array(json.dumps(full_meta, sort_keys=True, default=str)))
    os.replace(tmp, path)


def load_localizer_log(path):
    """Reads a file written by write_localizer_log(): {"rows", "updates", "meta"}."""
    with np.load(path) as f:
        return {"rows": np.array(f["rows"]), "updates": np.array(f["updates"]), "meta": json.loads(str(f["meta"]))}


def _errors(est_x, est_y, est_h, true_x, true_y, true_h):
    """The estimate's errors against the truth: along and across the true heading (m), position distance (m), heading error (rad)."""
    dx = est_x - true_x
    dy = est_y - true_y
    along = np.cos(true_h) * dx + np.sin(true_h) * dy
    across = -np.sin(true_h) * dx + np.cos(true_h) * dy
    head = np.mod(est_h - true_h + math.pi, 2.0 * math.pi) - math.pi
    return along, across, np.hypot(dx, dy), head


def summarize(log, handoff_time_s):
    """The report numbers for one staging drive.

    Args:
        log (dict): From load_localizer_log().
        handoff_time_s (float or None): The handoff time of the run; None if the run did not reach it (then the last tick is used).

    Returns:
        dict: parking errors at the handoff (the filter and the odometry alone: along, across in cm, position in cm, heading in deg),
        the driving errors up to the handoff (filter: mean and worst position in cm, mean and worst heading in deg), the honest-uncertainty
        shares over the updates up to the handoff (position: |error| within 2 x position spread; heading: within 2 x heading spread), the
        loose-furniture share over the scans up to the handoff (ORACLE; mean and worst), the update and resample counts, and the true distance.
    """
    rows, ups = log["rows"], log["updates"]
    col = {name: i for i, name in enumerate(ROW_COLUMNS)}
    ucol = {name: i for i, name in enumerate(UPDATE_COLUMNS)}
    t = rows[:, col["sim_time_s"]]
    end = len(rows) - 1 if handoff_time_s is None else int(np.argmax(t >= handoff_time_s))
    upto = slice(0, end + 1)
    tru = (rows[upto, col["true_x_m"]], rows[upto, col["true_y_m"]], rows[upto, col["true_heading_rad"]])
    along, across, pos, head = _errors(rows[upto, col["estimate_x_m"]], rows[upto, col["estimate_y_m"]], rows[upto, col["estimate_heading_rad"]], *tru)
    o_along, o_across, o_pos, o_head = _errors(rows[upto, col["odometry_x_m"]], rows[upto, col["odometry_y_m"]],
                                               rows[upto, col["odometry_heading_rad"]], *tru)
    h = end
    park = {"along_cm": 100 * float(along[h]), "across_cm": 100 * float(across[h]), "position_cm": 100 * float(pos[h]),
            "heading_deg": math.degrees(float(head[h]))}
    odom_park = {"along_cm": 100 * float(o_along[h]), "across_cm": 100 * float(o_across[h]), "position_cm": 100 * float(o_pos[h]),
                 "heading_deg": math.degrees(float(o_head[h]))}
    drive = {"position_mean_cm": 100 * float(np.mean(pos)), "position_worst_cm": 100 * float(np.max(pos)),
             "heading_mean_deg": math.degrees(float(np.mean(np.abs(head)))), "heading_worst_deg": math.degrees(float(np.max(np.abs(head))))}
    tu = ups[:, ucol["sim_time_s"]] <= t[end]
    u = ups[tu]
    _, _, upos, uhead = _errors(u[:, ucol["estimate_x_m"]], u[:, ucol["estimate_y_m"]], u[:, ucol["estimate_heading_rad"]],
                                  u[:, ucol["true_x_m"]], u[:, ucol["true_y_m"]], u[:, ucol["true_heading_rad"]])
    honest_pos = float(np.mean(upos <= 2.0 * u[:, ucol["position_spread_m"]])) if len(u) else float("nan")
    honest_head = float(np.mean(np.abs(uhead) <= 2.0 * u[:, ucol["heading_spread_rad"]])) if len(u) else float("nan")
    loose = rows[upto, col["loose_share"]]
    loose = loose[np.isfinite(loose)]
    scans = int(np.sum(rows[upto, col["scanned"]]))
    resampled = int(np.sum(u[:, ucol["resampled"]])) if len(u) else 0
    dist = float(np.sum(np.hypot(np.diff(tru[0]), np.diff(tru[1]))))
    return {"handoff_index": end, "handoff_time_s": float(t[end]), "parking_filter": park, "parking_odometry_only": odom_park,
            "driving_filter": drive, "updates_to_handoff": int(len(u)), "resamples_to_handoff": resampled, "scans_to_handoff": scans,
            "honest_position_share": honest_pos, "honest_heading_share": honest_head,
            "loose_share_mean": float(np.mean(loose)) if loose.size else float("nan"),
            "loose_share_worst": float(np.max(loose)) if loose.size else float("nan"),
            "true_distance_m": dist}
