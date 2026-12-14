"""PERCEPTION LOG: a passive source that writes the perception chain's numbers, one row per detection frame (design plan section 18; Job 13 step 2).

make_perception_log(model, data, path) is a source for run_episode(extra_sources=...). Each tick, once the simulator clock reaches the next detection
frame (1 / rate_hz), it appends one row to the CSV file at path (flushed at once, so a crash keeps every row written before it). It reads the
registered perception source (src/perception_source.active()); if none is registered the status column says "absent".

CAMERA (design plan 18.8; decided Dec 14, logging only): the camera_* columns are the camera pose the ROBOT BELIEVES at the latest detection frame
(position in metres, world frame, and the forward direction: a unit vector, world frame). camera_capture_t_s is that frame's simulator time; it equals
sim_time_s when the frame ran on this row's tick, and is earlier otherwise (rows are written at the log's rate, the frames at the detector's rate).
The oracle_camera_* columns are the TRUE camera pose of that same frame (src/oracle.camera_pose), ORACLE like the beaker truth. Blank until the first
detection frame, and blank in every row when no perception source is registered.

ORACLE: the column oracle_* and error_m are the TRUE beaker position (src/oracle.beaker_position) and its distance from the estimate. They are for the
chart only. Nothing in the robot's software reads this file or those columns.
"""

import csv

import numpy as np

from src import oracle, perception_source
from src.task_config import PERCEPTION_CFG

BEAKER_COLUMNS = ("sim_time_s", "status", "held", "detections_ready", "frames_total", "beaker_est_x_m", "beaker_est_y_m", "beaker_est_z_m", "beaker_sigma_m",
                  "beaker_moved_flag", "beaker_sightings", "oracle_beaker_x_m", "oracle_beaker_y_m", "oracle_beaker_z_m", "error_m")
CAMERA_COLUMNS = ("camera_capture_t_s", "camera_x_m", "camera_y_m", "camera_z_m", "camera_fwd_x", "camera_fwd_y", "camera_fwd_z",
                  "oracle_camera_x_m", "oracle_camera_y_m", "oracle_camera_z_m", "oracle_camera_fwd_x", "oracle_camera_fwd_y", "oracle_camera_fwd_z")
COLUMNS = BEAKER_COLUMNS + CAMERA_COLUMNS                 # the camera columns come last, so the earlier columns keep their places


def _camera_cells(src):
    """The CAMERA_COLUMNS cells of one row: the latest detection frame's camera (the robot's belief, then the ORACLE truth), or blanks when there is none."""
    cap = None if src is None else src.last_capture
    if cap is None:
        return [""] * len(CAMERA_COLUMNS)
    believed = [float(v) for v in cap["cam_pos"]] + [float(v) for v in cap["forward"]]
    if cap["oracle_cam_pos"] is None:
        truth = [""] * 6
    else:
        truth = [float(v) for v in cap["oracle_cam_pos"]] + [float(v) for v in cap["oracle_forward"]]
    return [cap["t"]] + believed + truth


def _status(src):
    """(status, the beaker object or None) of the registered source: absent, tentative or confirmed (the fusion's view)."""
    objs = [o for o in src.fusion.objects.values() if o.label == "beaker"]
    confirmed = sorted((o for o in objs if o.status == "confirmed"), key=lambda o: o.name)
    o = confirmed[0] if confirmed else (sorted(objs, key=lambda o: o.name)[0] if objs else None)
    if o is None:
        return "absent", None
    return ("confirmed" if o.status == "confirmed" else "tentative"), o


def make_perception_log(model, data, path):
    """The passive log source (see the module docstring). Writes the header now; the rows follow as the episode runs.

    Args:
        model (mujoco.MjModel): The compiled model (the oracle's beaker site).
        data (mujoco.MjData): The live state (the oracle read).
        path (str or pathlib.Path): The CSV file (the run folder's perception_log.csv).

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["rows"] counts the rows written. The file is closed when the process ends.
    """
    f = open(path, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(COLUMNS)
    f.flush()
    period = 1.0 / float(PERCEPTION_CFG["rate_hz"])
    state = {"next": 0.0, "rows": 0, "last_detections": 0}

    def step(obs):
        t = float(obs["time"])
        if t + 1e-9 < state["next"]:
            return
        state["next"] = t + period
        src = perception_source.active()
        ox, oy, oz = (float(v) for v in oracle.beaker_position(model, data))       # ORACLE: the chart only
        if src is None:
            row = [t, "absent", "", "", "", "", "", "", "", "", "", ox, oy, oz, ""]
        else:
            status, o = _status(src)
            held = src._held is not None
            det_now = src.stats["detections"] - state["last_detections"]
            state["last_detections"] = src.stats["detections"]
            if o is None:
                row = [t, status, held, det_now, src.stats["frames"], "", "", "", "", "", "", ox, oy, oz, ""]
            else:
                e = o.estimate
                err = float(np.linalg.norm(np.asarray(e, float) - np.array([ox, oy, oz])))
                row = [t, status, held, det_now, src.stats["frames"], float(e[0]), float(e[1]), float(e[2]), float(o.sigma_m),
                       o.moved_flag or "", o.n_sightings, ox, oy, oz, err]
        writer.writerow(row + _camera_cells(src))
        f.flush()
        state["rows"] += 1

    return {"name": "perception log", "step": step, "state": state}
