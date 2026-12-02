"""The stop rules of one waypoint move, shared so that the real run, the trial run and the full check's IK acceptance cannot drift apart (task 4d5f, item 3).

Users:
  - src/mpvi_modules.py (the scripted routine, the real run): move_class, and the stop tolerances read from PICK_PLACE_CFG.
  - src/trajectory_dryrun.py (the trial run): move_class and arrival_bound.
  - src/full_check.py (the IK and place-window acceptance of a skill stop): move_class and arrival_bound.

Every value is read from PICK_PLACE_CFG (src/task_config.py). No value is copied here.

Stop classes (David, 2026-12-02, M360 DECIDED):
  "transit"    open-air moves: pick OVER, UP; place OVER, BACK; the recovery's BACK and HOME. Stop tolerance stop_tol_transit_m (15 mm).
  "pick"       precise moves: pick DOWN and IN. Stop tolerance stop_tol_pick_m (5 mm).
  "place_down" place DOWN: the real run judges it by the landing (the load drops, or the hand is blocked), not by a distance. No distance rule.
"""

from src.task_config import PICK_PLACE_CFG


def move_class(name, primitive):
    """The stop class of a move, from its skill step name and the skill's primitive ("pick" or "place").

    Args:
        name (str): The step name: "OVER", "DOWN", "IN", "UP", "OPEN", "BACK", "LIFT", "HOME", ...
        primitive (str): "pick" or "place".

    Returns:
        str: "place_down", "pick" or "transit".
    """
    if primitive == "place" and name == "DOWN":
        return "place_down"
    if primitive == "pick" and name in ("DOWN", "IN"):
        return "pick"
    return "transit"


def stop_tolerance(cls, cfg=PICK_PLACE_CFG):
    """The distance (m) within which a stopped move is accepted by the real run, or None where the real run has no distance rule (place DOWN).

    Args:
        cls (str): A stop class from move_class.
        cfg (dict): PICK_PLACE_CFG.
    """
    if cls == "place_down":
        return None
    return cfg["stop_tol_pick_m"] if cls == "pick" else cfg["stop_tol_transit_m"]


def arrival_bound(cls, cfg=PICK_PLACE_CFG):
    """The distance (m) that the trial run and the full check's IK judge a stop against.

    For the classes with a stop tolerance this is that tolerance. For place DOWN the real run has no distance rule (the landing decides, and the trial run has no
    load to see a landing), so the transit tolerance is the bound (DECIDED, David 2026-12-02, M380: the trial run is a reach rehearsal and cannot sense a landing)."""
    tol = stop_tolerance(cls, cfg)
    return cfg["stop_tol_transit_m"] if tol is None else tol
