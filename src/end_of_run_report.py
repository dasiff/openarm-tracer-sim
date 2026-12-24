"""The END-OF-RUN REPORT (David, Dec 20, task 2c-i; row M943): what the world model believes about each task object when the episode ends,
next to the simulator's truth, for scoring only.

Files in the run folder: end_of_run_report.json (the full record) and end_of_run_report.txt (the same numbers, short).
For each object:
  world_position_m   the world model's position (the entry's position: an object's bottom centre, a fixture's top centre), metres
  sd_m               the position's standard deviation, metres, horizontal: Entry.position_sd_m (the fused sigma of an estimate; 0 for a truth entry)
  status             "found", "moved" or "lost" (row M953). Given by the fusion's object (status_of_object: "lost" after a clear look on a bare spot,
                     "moved" after a moved look; row M950) when the caller passes it; otherwise "found", or "lost" when the world model has no entry
  oracle_position_m  ORACLE: the simulator's true position (for scoring only; the robot's software never reads it), None when the simulator has no
                     position for the entry (a fixture without a body or site)
  error_xy_mm        the horizontal distance between the world's position and the ORACLE position, millimetres
  error_in_sd        error_xy_mm / 1000 / sd_m (None when sd_m is 0)
The objects are the task's two (beaker, hotplate) and every entry the plan grounded (the pipeline's state["grounded"]).
"""

import json
import math
import os
from pathlib import Path

from src.task_config import BEAKER_ID, HOTPLATE_ID

STATUS_FOUND = "found"
STATUS_MOVED = "moved"
STATUS_LOST = "lost"
TASK_OBJECTS = (BEAKER_ID, HOTPLATE_ID)


def status_of_object(fusion_object):
    """The report status of a fusion object (row M953): "lost" when its status is lost (row M950), "moved" when its moved_flag is "moved", else "found".

    Args:
        fusion_object (WorldObject): the object of the PerceptionFusion.

    Returns:
        str: STATUS_LOST, STATUS_MOVED or STATUS_FOUND.
    """
    if fusion_object.status == "lost":
        return STATUS_LOST
    if fusion_object.moved_flag == "moved":
        return STATUS_MOVED
    return STATUS_FOUND


def object_ids(grounded):
    """The ids of the task's objects: beaker and hotplate first, then every entry the plan grounded (each once, in order of first use).

    Args:
        grounded (list of dict): The orchestrator's state["grounded"]: {"segment": int, role: entry id, ...}.

    Returns:
        list of str: The entry ids.
    """
    ids = list(TASK_OBJECTS)
    for rec in grounded or []:
        for key, value in rec.items():
            if key != "segment" and isinstance(value, str) and value not in ids:
                ids.append(value)
    return ids


def _vec(p):
    """A (3,) position as a list of floats, or None."""
    return None if p is None else [float(v) for v in p]


def object_row(world, oid, oracle_position, status=None):
    """One object's row of the report (see the module docstring).

    Args:
        world (WorldModel): The pipeline's world model (refreshed by the caller).
        oid (str): The entry id.
        oracle_position (numpy.ndarray or None): The simulator's true position, or None.
        status (str or None): The status from the fusion (status_of_object), or None: then "found", or "lost" when the world has no entry.

    Returns:
        dict: The row.
    """
    try:
        e = world.get(oid)
    except KeyError:
        return {"id": oid, "world_position_m": None, "sd_m": None, "status": STATUS_LOST, "oracle_position_m": _vec(oracle_position),
                "error_xy_mm": None, "error_in_sd": None, "note": "the world model has no entry for this object"}
    sd = float(getattr(e, "position_sd_m", 0.0))
    row = {"id": oid, "world_position_m": _vec(e.position), "sd_m": sd, "status": STATUS_FOUND if status is None else status,
           "oracle_position_m": _vec(oracle_position), "error_xy_mm": None, "error_in_sd": None, "note": ""}
    if oracle_position is not None:
        dx = float(e.position[0]) - float(oracle_position[0])
        dy = float(e.position[1]) - float(oracle_position[1])
        err_mm = 1000.0 * math.hypot(dx, dy)
        row["error_xy_mm"] = err_mm
        row["error_in_sd"] = None if sd <= 0.0 else err_mm / (1000.0 * sd)
    else:
        row["note"] = "no ORACLE position for this entry"
    return row


def build(world, ids, oracle_positions, result, result_reason, episode_end_time_s, skipped_steps=(), home_move=None, statuses=None):
    """The report record.

    Args:
        world (WorldModel): The pipeline's world model.
        ids (list of str): The objects (see object_ids).
        oracle_positions (dict): id -> (3,) true position or None (ORACLE, for scoring only).
        result (str): "success" or "failure" (the episode's result).
        result_reason (str): The failure's reason ("" for a success).
        episode_end_time_s (float): The simulator's time at the episode end, seconds.
        skipped_steps (list of dict): The steps skipped after a failed pick (row M944: {"segment", "description", "reason"}); empty when none.
        home_move (dict or None): The failed pick's home move (row M944: "started", "at_home", "error"); None when there was none.
        statuses (dict or None): entry id -> status from the fusion (status_of_object, row M953); ids not given keep the world's status.

    Returns:
        dict: The report.
    """
    rows = [object_row(world, oid, oracle_positions.get(oid), (statuses or {}).get(oid)) for oid in ids]
    return {"result": result, "result_reason": result_reason, "episode_end_time_s": float(episode_end_time_s), "objects": rows,
            "skipped_steps": list(skipped_steps or []), "home_move": home_move,
            "note": "ORACLE positions are the simulator's truth, for scoring only. The sd is horizontal (1 sd)."}


def to_text(report):
    """The short text version of the report (one block per object)."""
    lines = [f"END-OF-RUN REPORT: result {report['result']}" + (f" ({report['result_reason']})" if report["result_reason"] else ""),
             f"episode end {report['episode_end_time_s']:.2f} s (sim time)"]
    for s in report.get("skipped_steps") or []:
        lines.append(f"skipped: segment {s['segment'] + 1} ({s['description']}): {s['reason']}")
    hm = report.get("home_move")
    if hm is not None:
        lines.append("home move after the failed pick: " + ("the arm is at its home pose" if hm.get("at_home") else f"NOT at home ({hm.get('error')})"))
    lines.append("")
    for r in report["objects"]:
        lines.append(f"{r['id']}: status {r['status']}")
        if r["world_position_m"] is None:
            lines.append("  world model: no entry")
        else:
            p = r["world_position_m"]
            lines.append(f"  world    ({p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}) m   sd {r['sd_m'] * 1000:.2f} mm")
        if r["oracle_position_m"] is not None:
            q = r["oracle_position_m"]
            lines.append(f"  ORACLE   ({q[0]:.4f}, {q[1]:.4f}, {q[2]:.4f}) m")
        if r["error_xy_mm"] is not None:
            in_sd = "n/a (sd 0)" if r["error_in_sd"] is None else f"{r['error_in_sd']:.2f} sd"
            lines.append(f"  error    {r['error_xy_mm']:.2f} mm horizontal = {in_sd}")
        if r["note"]:
            lines.append(f"  note: {r['note']}")
    lines += ["", report["note"]]
    return "\n".join(lines) + "\n"


def write(out_dir, report):
    """Writes end_of_run_report.json and end_of_run_report.txt in out_dir, each through a temporary name (an interrupted write leaves the old file)."""
    out = Path(out_dir)
    for name, text in (("end_of_run_report.json", json.dumps(report, indent=1, sort_keys=True, default=str)), ("end_of_run_report.txt", to_text(report))):
        tmp = out / (name + ".tmp")
        tmp.write_text(text)
        os.replace(tmp, out / name)
