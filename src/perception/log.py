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

KINDS LOG (row M723, item 2c): make_kinds_log(model, data, path) is the second passive source. It writes perception_kinds_log.csv, one row per detection
of a known kind other than the beaker (the hotplate), with its box, its located position on the bench top (known height; the source's record), and the ORACLE columns: the true body position of that kind and the horizontal distance from the located point. Seven columns at the end
(rows M921, M923) give the kind's fused estimate after that frame (position, sigma, status, sightings) and its horizontal error against the ORACLE body. Rows are written on the tick
after their frame is ready. Nothing in the robot's software reads this file.

SIGHTING COLUMNS (row M990, Step 3c, David, Dec 20; logging only): the sighting_* columns are the latest BEAKER sighting the chain made (its frame's
capture time, the chain's estimate and sd, and which path the chain used), next to the classic-CV stand-in estimate of the same box and the distance
between the two. The stand-in is the box-centre ray to the bench top with no height, radius or occlusion correction (src/perception/source.py
_disagreement_record); there is no classic-CV locator in src/perception (row M332's hotplate tracker is not built). The columns are the latest
sighting at each row, like the camera columns: a row can repeat an earlier sighting, and a sighting between two rows is not in the log (the log's rate).
The full list of sightings is src.sighting_rows.
"""

import csv
import json

import numpy as np

from src import oracle, perception_source
from src.task_config import PERCEPTION_CFG

BEAKER_COLUMNS = ("sim_time_s", "status", "held", "detections_ready", "frames_total", "beaker_est_x_m", "beaker_est_y_m", "beaker_est_z_m", "beaker_sigma_m",
                  "beaker_moved_flag", "beaker_sightings", "oracle_beaker_x_m", "oracle_beaker_y_m", "oracle_beaker_z_m", "error_m")
CAMERA_COLUMNS = ("camera_capture_t_s", "camera_x_m", "camera_y_m", "camera_z_m", "camera_fwd_x", "camera_fwd_y", "camera_fwd_z",
                  "oracle_camera_x_m", "oracle_camera_y_m", "oracle_camera_z_m", "oracle_camera_fwd_x", "oracle_camera_fwd_y", "oracle_camera_fwd_z")
SIGHTING_COLUMNS = ("sighting_capture_t_s", "sighting_chain_x_m", "sighting_chain_y_m", "sighting_chain_z_m", "sighting_chain_sigma_m",
                    "sighting_chain_path", "sighting_classic_x_m", "sighting_classic_y_m", "sighting_classic_z_m", "sighting_classic_sigma_m",
                    "sighting_disagree_xy_m", "sighting_disagree_3d_m", "sighting_classic_method")     # row M990: the latest beaker sighting (see the docstring)
COLUMNS = BEAKER_COLUMNS + CAMERA_COLUMNS + SIGHTING_COLUMNS   # the camera columns come after the beaker's, and the sighting columns last, so the earlier columns keep their places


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


def _sighting_cells(src):
    """The SIGHTING_COLUMNS cells of one row (row M990): the latest beaker sighting of the registered source, or blanks when there is none
    (or the source has no sighting record, as in the stubs that never see a beaker)."""
    rec = None if src is None else getattr(src, "last_sighting", None)
    if rec is None:
        return [""] * len(SIGHTING_COLUMNS)

    def cells(v):
        return [""] * 3 if v is None else [float(x) for x in v]

    chain = cells(rec["chain"])
    classic = cells(rec["classic"])
    return [rec["capture_t"]] + chain + [rec["chain_sigma_m"], rec["chain_path"]] + classic + [rec["classic_sigma_m"],
            "" if rec["disagree_xy_m"] is None else rec["disagree_xy_m"], "" if rec["disagree_3d_m"] is None else rec["disagree_3d_m"],
            rec["classic_method"]]


def _status(src):
    """(status, the beaker object or None) of the registered source: absent, tentative or confirmed (the fusion's view)."""
    objs = [o for o in src.fusion.objects.values() if o.label == "beaker"]
    confirmed = sorted((o for o in objs if o.status == "confirmed"), key=lambda o: o.name)
    o = confirmed[0] if confirmed else (sorted(objs, key=lambda o: o.name)[0] if objs else None)
    if o is None:
        return "absent", None
    return ("confirmed" if o.status == "confirmed" else "tentative"), o


KINDS_COLUMNS = ("sim_time_s", "capture_t_s", "kind", "box_u0_px", "box_v0_px", "box_u1_px", "box_v1_px", "px", "center_u_px", "center_v_px", "sigma_px",
                 "located_x_m", "located_y_m", "located_z_m", "sigma_m", "grazing_deg", "oracle_x_m", "oracle_y_m", "oracle_z_m", "error_xy_m",
                 "fused_x_m", "fused_y_m", "fused_z_m", "fused_sigma_m", "fused_status", "fused_n", "fused_error_xy_m")   # the last seven (rows M921, M923): the kind's fused estimate after this frame, and its error against the ORACLE body


def make_kinds_log(model, data, path):
    """The passive kinds log (row M723; see the module docstring). Writes the header now; a row per new kind record (src.kind_rows) on each tick.

    Args:
        model (mujoco.MjModel): The compiled model (the kinds' scene bodies, for the ORACLE columns).
        data (mujoco.MjData): The live state (the ORACLE read).
        path (str or pathlib.Path): The CSV file (the run folder's perception_kinds_log.csv).

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["rows"] counts the rows written.
    """
    bodies = dict(PERCEPTION_CFG["kind_bodies"])                         # the scene body of each known kind other than the beaker (row M720)
    f = open(path, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(KINDS_COLUMNS)
    f.flush()
    state = {"rows": 0, "index": 0, "src": None}

    def step(obs):
        src = perception_source.active()
        if src is None or not hasattr(src, "kind_rows"):
            return
        if state["src"] is not src:                                    # a new source (a new simulation): its records start at the top
            state["src"], state["index"] = src, 0
        for rec in src.kind_rows[state["index"]:]:
            if rec["kind"] == "beaker":
                continue                                               # the beaker's rows are in perception_log.csv
            ox = oy = oz = ""
            err = ""
            if rec["kind"] in bodies:
                p = oracle.body_position(model, data, bodies[rec["kind"]])          # ORACLE: the chart only
                ox, oy, oz = float(p[0]), float(p[1]), float(p[2])
                if rec["located"] is not None:
                    err = float(np.hypot(rec["located"][0] - p[0], rec["located"][1] - p[1]))
            loc = rec["located"] or ("", "", "")
            u0, v0, u1, v1 = rec["box"]
            cu, cv = rec["center_uv"]
            fu = rec.get("fused")
            ferr = ""
            if fu is not None and ox != "":
                ferr = float(np.hypot(fu[0] - ox, fu[1] - oy))
            fcells = ["", "", "", "", "", "", ""] if fu is None else [fu[0], fu[1], fu[2], rec["fused_sigma_m"], rec["fused_status"], rec["fused_n"], ferr]
            writer.writerow([rec["sim_t"], rec["capture_t"], rec["kind"], u0, v0, u1, v1, rec["px"], cu, cv, rec["sigma_px"],
                             loc[0], loc[1], loc[2], "" if rec["sigma_m"] is None else rec["sigma_m"],
                             "" if rec["grazing_deg"] is None else rec["grazing_deg"], ox, oy, oz, err] + fcells)
            state["rows"] += 1
        state["index"] = len(src.kind_rows)
        f.flush()

    return {"name": "perception kinds log", "step": step, "state": state}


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
            name = src._beaker_name()                                  # the chain's beaker (confirmed, by name), as source._chain takes it
            held = name is not None and src.moves.is_held(name)        # grasp evidence (RobotMoves, row M947); replaces the old world-driven hold attribute
            det_now = src.stats["detections"] - state["last_detections"]
            state["last_detections"] = src.stats["detections"]
            if o is None:
                row = [t, status, held, det_now, src.stats["frames"], "", "", "", "", "", "", ox, oy, oz, ""]
            else:
                e = o.estimate
                err = float(np.linalg.norm(np.asarray(e, float) - np.array([ox, oy, oz])))
                row = [t, status, held, det_now, src.stats["frames"], float(e[0]), float(e[1]), float(e[2]), float(o.sigma_m),
                       o.moved_flag or "", o.n_sightings, ox, oy, oz, err]
        writer.writerow(row + _camera_cells(src) + _sighting_cells(src))
        f.flush()
        state["rows"] += 1

    return {"name": "perception log", "step": step, "state": state}


def make_sighting_log(path):
    """The passive sighting log (logging only, the run flag --sighting-log): writes sighting_log.jsonl, one JSON object per beaker sighting of the
    registered perception source (its sighting_diag_rows, in order). The first tick that sees a source switches its diagnostics on (diag_enabled, and
    the frames' oracle fields when the frames have them). Nothing in the robot's software reads this file.

    Args:
        path (str or pathlib.Path): The JSON Lines file (the run folder's sighting_log.jsonl).

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["rows"] counts the rows written.
    """
    f = open(path, "w", newline="")
    f.flush()
    state = {"rows": 0, "index": 0, "src": None}

    def step(obs):
        src = perception_source.active()
        if src is None:
            return
        if state["src"] is not src:                                    # a new source (a new simulation): its rows start at the top
            state["src"], state["index"] = src, 0
            src.diag_enabled = True
            frames = getattr(src, "frames", None)
            if getattr(frames, "oracle_diag", None) is not None:
                frames.oracle_diag = True
        for row in src.sighting_diag_rows[state["index"]:]:
            f.write(json.dumps(row, default=float) + "\n")
            state["rows"] += 1
        state["index"] = len(src.sighting_diag_rows)
        f.flush()

    return {"name": "sighting log", "step": step, "state": state}


PICK_GAP_COLUMNS = ("t_s", "object", "est_x", "est_y", "est_z", "true_x", "true_y", "true_z", "gap_m", "gap_dx", "gap_dy", "gap_dz", "source")


def pick_gap_row(t_s, obj, est, true, source):
    """One row of pick_gap_log.csv (row M930): the world model's estimate of a pick's object against its true pose, at the pick plan.

    Args:
        t_s (float): The simulator time of the pick plan, seconds.
        obj (str): The object's world-model id (e.g. "beaker").
        est (array-like): The estimate's position (3,), metres, world frame (the world model's object_pose position).
        true (array-like or None): The true position (3,), metres, world frame (ORACLE). None writes blank truth and gap cells (no truth for this object).
        source (str): The object source in use, from perception_source.setting() ("perception" or "sim_truth").

    Returns:
        list: The 13 cells of PICK_GAP_COLUMNS. gap_m is the 3-D distance |est - true|; gap_dx, gap_dy, gap_dz are est - true per axis (metres).
    """
    e = [float(v) for v in est]
    if true is None:
        return [float(t_s), obj, e[0], e[1], e[2], "", "", "", "", "", "", "", source]
    t = [float(v) for v in true]
    d = [e[i] - t[i] for i in range(3)]
    gap = float(np.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2))
    return [float(t_s), obj, e[0], e[1], e[2], t[0], t[1], t[2], gap, d[0], d[1], d[2], source]


def make_pick_gap_log(path, get_records):
    """The passive pick gap log (row M930): writes pick_gap_log.csv, one row per pick plan, from the records the manipulation module keeps.

    Args:
        path (str or pathlib.Path): The CSV file (the run folder's pick_gap_log.csv).
        get_records (callable): () -> the list of rows (pick_gap_row results) recorded so far, in plan order. Read once per tick; rows not yet written are written.

    Returns:
        dict: {"name", "step": step(obs), "state"}; state["rows"] counts the rows written. Logging only: nothing in the robot's software reads this file.
    """
    f = open(path, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(PICK_GAP_COLUMNS)
    f.flush()
    state = {"rows": 0, "index": 0}

    def step(obs):
        records = get_records()
        for rec in records[state["index"]:]:
            writer.writerow(rec)
            state["rows"] += 1
        state["index"] = len(records)
        f.flush()

    return {"name": "pick gap log", "step": step, "state": state}
