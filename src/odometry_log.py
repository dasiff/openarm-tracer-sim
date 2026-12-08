"""Logging of the simulated odometry against the true pose (navigation stage 3). ORACLE: this module only logs and compares. It commands nothing, and nothing in
the robot's control may read its output.

make_odometry_monitor(model, data, sensor): a passive source for run_episode(extra_sources=...). The control loop steps an unrouted source but gives it no
command. On the first tick the odometry starts at the true start pose; then each tick the sensor reads the live base (src/odometry.py) and the true pose is
read through the oracle door (oracle.base_pose) for the log.

write_odometry_log(monitor, path, meta): writes the rows as a compressed .npz, with the sensor's settings (the seed and the error level, so the run replays)
in the file, through a temporary name so an interrupted write leaves the old file intact. load_odometry_log(path) reads it back.
"""

import json
import os

import numpy as np

from src import oracle
from src.odometry import ERROR_LEVEL_CODES

COLUMNS = ("sim_time_s", "reported_forward_m", "reported_turn_rad", "odometry_x_m", "odometry_y_m", "odometry_heading_rad",
           "true_x_m", "true_y_m", "true_heading_rad", "true_sideways_m", "true_forward_m", "true_turn_rad", "error_level_code", "seed")


def make_odometry_monitor(model, data, sensor):
    """Builds the logging source.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The simulation data, read only.
        sensor (OdometrySensor): The odometry sensor made with this model (OdometrySensor(model, ...)). Its pose is reset to the true start pose on the first tick.

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["rows"] is the list of the logged ticks (one tuple per tick, the columns of COLUMNS).
    """
    state = {"rows": [], "n": 0}
    level_code = float(ERROR_LEVEL_CODES[sensor.level_name])

    def step(obs):
        t = float(obs["time"])
        if state["n"] == 0:
            x, y, heading = oracle.base_pose(model, data)                  # ORACLE (logs only): the true start pose
            sensor.reset(x, y, heading)
        state["n"] += 1
        tick = sensor.update(data, t)                                       # the sensor reads the live base (src/odometry.py)
        true_x, true_y, true_heading = oracle.base_pose(model, data)       # ORACLE (logs only): the true pose at the same instant
        state["rows"].append((tick.time, tick.reported_forward_m, tick.reported_turn_rad, tick.odometry_x_m, tick.odometry_y_m,
                              tick.odometry_heading_rad, true_x, true_y, true_heading, tick.true_sideways_m, tick.true_forward_m,
                              tick.true_turn_rad, level_code, float(sensor.seed)))

    return {"name": "odometry log", "step": step, "state": state}


def write_odometry_log(monitor, path, meta):
    """Writes the logged ticks and the settings to one compressed file, through a temporary name.

    Args:
        monitor (dict): The monitor from make_odometry_monitor(); at least one tick logged.
        path (str): Target file name, ending in ".npz".
        meta (dict): Settings to keep with the rows (JSON-serialisable): the seed, the level, the specs and the derived sizes.

    Raises:
        ValueError: If the path does not end in ".npz" or nothing was logged.
    """
    if not str(path).endswith(".npz"):
        raise ValueError("the odometry log file name must end in .npz")
    rows = np.array(monitor["state"]["rows"], dtype=float)
    if rows.size == 0:
        raise ValueError("no odometry ticks were logged")
    full_meta = dict(meta)
    full_meta["columns"] = list(COLUMNS)
    tmp = str(path)[:-4] + ".tmp.npz"
    np.savez_compressed(tmp, rows=rows, meta=np.array(json.dumps(full_meta, sort_keys=True)))
    os.replace(tmp, path)


def load_odometry_log(path):
    """Reads a file written by write_odometry_log().

    Args:
        path (str): The file name.

    Returns:
        dict: "rows" (numpy array, one row per tick, the columns of COLUMNS) and "meta" (dict).
    """
    with np.load(path) as f:
        return {"rows": np.array(f["rows"]), "meta": json.loads(str(f["meta"]))}
