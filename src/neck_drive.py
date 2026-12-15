"""The neck's allowed (pan, tilt) while the base drives (NAV-81 to NAV-83, David 2026-12-14). Pure functions, no simulator.

The table (src/neck_allowed_angles.json, written by experiments/neck_allowed_angles.py) gives, per whole degree of tilt below level, the pan
intervals [lo, hi] (deg, inclusive) at which the neck keeps the filter's robot-robot margin from both arms' shoulder and upper-arm shapes at
the zombie pose. The clamp moves a commanded (pan, tilt) to the nearest allowed one:
  * the commanded tilt (rounded to whole degrees, inside the tilt range) has allowed pans: the nearest allowed pan at that tilt;
  * it has none: the nearest allowed (tilt, pan) over all tilts that have any, by the distance sqrt(dtilt^2 + dpan^2) in degrees;
  * no tilt has any allowed pan: HOLD (the clamp returns no target; the neck keeps its setpoint).
The variant read is NECK_DRIVE_SPECS["variant_in_force"] (robot_specs), "without_pan_part_shoulder" (the head_pan_part vs shoulder_mount pair is already on the never-close list, M470).
"""

import json
import math
from pathlib import Path

from src import robot_specs

ROOT = Path(__file__).resolve().parents[1]


def load_table(path=None, variant=None):
    """The table for one variant: {tilt (int, deg below level): [[lo, hi], ...]}. Reads the file named in NECK_DRIVE_SPECS unless a path is given.

    Raises FileNotFoundError when the table has not been made, ValueError when the variant is not in the file.
    """
    spec = robot_specs.NECK_DRIVE_SPECS
    doc = json.loads((ROOT / (spec["table_file"] if path is None else path)).read_text(encoding="utf-8"))
    name = spec["variant_in_force"] if variant is None else variant
    if name not in doc:
        raise ValueError(f"neck table variant {name!r} not in the table file")
    return {int(k): [list(map(int, iv)) for iv in v] for k, v in doc[name].items()}


def nearest_in(pan, intervals):
    """The pan nearest to `pan` inside the intervals (pan itself when it is inside one). None when there are no intervals."""
    best = None
    for lo, hi in intervals:
        p = min(max(pan, lo), hi)
        if best is None or abs(p - pan) < abs(best - pan):
            best = p
    return best


def clamp(pan_deg, tilt_below_level_deg, table=None):
    """The allowed target nearest to the commanded (pan, tilt) (both degrees; tilt below level).

    Returns a dict: "hold" (bool; True when no allowed target exists at all), "pan_deg" and "tilt_below_level_deg" (the target; None when
    holding), "changed" (bool: the target differs from the command, rounding of the tilt included).
    """
    t_lo, t_hi = (int(v) for v in robot_specs.HEAD_CFG["tilt_below_level_range_deg"])
    p_lo, p_hi = (float(v) for v in robot_specs.HEAD_CFG["pan_range_deg"])
    table = load_table() if table is None else table
    pan = min(max(float(pan_deg), p_lo), p_hi)
    tilt = min(max(float(tilt_below_level_deg), t_lo), t_hi)
    t_int = int(round(tilt))
    iv = table.get(t_int, [])
    p = nearest_in(pan, iv)
    if p is not None:
        out = (float(p), float(t_int))
    else:
        best = None
        for t, ivs in table.items():
            if not ivs:
                continue
            q = nearest_in(pan, ivs)
            d = math.hypot(t - tilt, q - pan)
            if best is None or d < best[0]:
                best = (d, q, t)
        if best is None:
            return {"hold": True, "pan_deg": None, "tilt_below_level_deg": None, "changed": False}
        out = (float(best[1]), float(best[2]))
    changed = abs(out[0] - float(pan_deg)) > 1e-9 or abs(out[1] - float(tilt_below_level_deg)) > 1e-9
    return {"hold": False, "pan_deg": out[0], "tilt_below_level_deg": out[1], "changed": bool(changed)}


def is_allowed(pan_deg, tilt_below_level_deg, table):
    """True when the (pan, tilt) pair (whole-degree tilt) lies inside an allowed interval of the table."""
    ivs = table.get(int(round(tilt_below_level_deg)), [])
    return any(lo <= pan_deg <= hi for lo, hi in ivs)


# ---------------------------------------------------------------- the aim at the bench (NAV-110, David 2026-12-15 item 1)
# While the base drives, the neck is aimed at the target bench: its top centre from the lab map (data/safety_filter/lab_map.json, the fixture
# "bench_top", the same map the safety filter reads; the map frame is the scene world). The aim is computed from the neck's pivot (the
# neck frame origin: base pose, the pedestal height and HEAD_CFG base_pos_m) and then clamped with clamp() like any neck command.


def bench_top_centre(path=None):
    """The target bench's top centre (x, y, z) in the scene world (m), from the lab map's fixture "bench_top" (centre plus half height in z)."""
    import json
    from src.safety_filter import config as sfcfg
    doc = json.loads((ROOT / (sfcfg.LAB_MAP_FILE if path is None else path)).read_text(encoding="utf-8"))
    for f in doc["fixtures"]:
        if f.get("name") == "bench_top":
            cx, cy, cz = (float(v) for v in f["center"])
            return (cx, cy, cz + float(f["half"][2]))
    raise ValueError("the lab map has no fixture named bench_top")


def neck_pivot(base_x, base_y, base_yaw, base_z, pedestal_m, cfg=None):
    """The neck frame's origin (m, world): the base pose plus the pedestal lift plus HEAD_CFG base_pos_m (the torso frame's offset, rotated by the
    base yaw). The pedestal lift is added to the height, as the torso rides on the pedestal."""
    cfg = robot_specs.HEAD_CFG if cfg is None else cfg
    bx, by, bz = (float(v) for v in cfg["base_pos_m"])
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    return (base_x + c * bx - s * by, base_y + s * bx + c * by, base_z + float(pedestal_m) + bz)


def aim_angles(pivot, base_yaw, target):
    """The (pan, tilt below level) in degrees that point the neck at the target from the pivot (world m). Pan is measured from the base's
    forward direction, positive to the left (the neck's convention); tilt below level is positive down."""
    dx, dy, dz = (float(target[i]) - float(pivot[i]) for i in range(3))
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    fx, fy = c * dx + s * dy, -s * dx + c * dy              # the target in the base frame (x forward, y left)
    pan = math.degrees(math.atan2(fy, fx))
    tilt = math.degrees(math.atan2(-dz, math.hypot(fx, fy)))
    return pan, tilt


# ---------------------------------------------------------------- the path inside the table (NAV-111, David 2026-12-15 manager review)
# The neck moves in whole-degree cells (pan -90..90, tilt 0..82 below level). Every step goes from a cell to a neighbour that differs in ONE
# joint by one degree, so the path is a sequence of axis-aligned moves. A step is sent only when its target cell is in the table, so the
# path stays inside the table. The one exception: a neck that starts OUTSIDE the table (the working pose, pan 0 tilt 50, is outside it) leaves
# along the shortest exit (each step reduces the grid distance to the table). Whether that exit is accepted is a decision for David (NAV-111).

_GRID_CACHE = {}


def _grid_range(cfg=robot_specs.HEAD_CFG):
    p_lo, p_hi = (int(round(v)) for v in cfg["pan_range_deg"])
    t_lo, t_hi = (int(round(v)) for v in cfg["tilt_below_level_range_deg"])
    return p_lo, p_hi, t_lo, t_hi


def _grid_for(table):
    """The grid of one table, cached: the allowed cells, the distance to the table over the whole grid (multi-source BFS, 4 neighbours) and
    the BFS maps to each goal cell (built on demand)."""
    key = id(table)
    if key not in _GRID_CACHE or _GRID_CACHE[key]["table"] is not table:
        allowed = set()
        for t, ivs in table.items():
            for lo, hi in ivs:
                allowed.update((p, int(t)) for p in range(int(lo), int(hi) + 1))
        p_lo, p_hi, t_lo, t_hi = _grid_range()
        dist = {c: 0 for c in allowed}
        frontier = list(allowed)
        while frontier:
            nxt = []
            for p, t in frontier:
                for q, u in ((p + 1, t), (p - 1, t), (p, t + 1), (p, t - 1)):
                    if p_lo <= q <= p_hi and t_lo <= u <= t_hi and (q, u) not in dist:
                        dist[(q, u)] = dist[(p, t)] + 1
                        nxt.append((q, u))
            frontier = nxt
        _GRID_CACHE[key] = {"table": table, "allowed": allowed, "dist": dist, "goal": {}}
    return _GRID_CACHE[key]


def _neighbours(cell):
    p, t = cell
    return ((p + 1, t), (p - 1, t), (p, t + 1), (p, t - 1))


def cell_of(pan_deg, tilt_below_level_deg):
    """The grid cell (int pan, int tilt below level) of a pose (rounded to whole degrees)."""
    return (int(round(pan_deg)), int(round(tilt_below_level_deg)))


def is_inside(cell, table):
    """True when the cell is in the allowed table."""
    return tuple(cell) in _grid_for(table)["allowed"]


def plan_next(cur, goal, table):
    """The next cell on a path from cur toward goal, or None (hold).

    * cur inside the table and goal inside the table: the next neighbour (inside the table) on a shortest path to goal; None if goal cannot
      be reached through the table; cur itself if cur == goal.
    * cur outside the table: the neighbour that is nearer to the table (an exit step), returned with kind "exit".
    Returns (cell, kind) with kind "path" or "exit", or None.
    """
    cur, goal = tuple(cur), tuple(goal)
    g = _grid_for(table)
    if cur == goal:
        return cur, "path"
    if cur not in g["allowed"]:
        best = None
        for n in _neighbours(cur):
            if n in g["dist"] and g["dist"][n] < g["dist"][cur] and (best is None or g["dist"][n] < g["dist"][best]):
                best = n
        return None if best is None else (best, "exit")
    if goal not in g["allowed"]:
        return None
    if goal not in g["goal"]:
        d = {goal: 0}
        frontier = [goal]
        while frontier:
            nxt = []
            for c in frontier:
                for n in _neighbours(c):
                    if n in g["allowed"] and n not in d:
                        d[n] = d[c] + 1
                        nxt.append(n)
            frontier = nxt
        g["goal"][goal] = d
    d = g["goal"][goal]
    if cur not in d:
        return None
    for n in _neighbours(cur):
        if n in d and d[n] == d[cur] - 1:
            return n, "path"
    return None


def step_ok(cur, nxt, table):
    """True when the step cur -> nxt is one cell in one joint and is allowed: nxt inside the table, or (exit) cur outside the table and nxt
    nearer to it. The loop applies a neck step only when this holds; otherwise it clamps the command as before."""
    cur, nxt = tuple(cur), tuple(nxt)
    if abs(cur[0] - nxt[0]) + abs(cur[1] - nxt[1]) != 1:
        return False
    g = _grid_for(table)
    if nxt in g["allowed"]:
        return True
    return cur not in g["allowed"] and g["dist"].get(nxt, 1e9) < g["dist"].get(cur, -1)


def inside_with_tolerance(pan_deg, tilt_below_level_deg, table, tol_deg=0.1):
    """For ACTUAL (continuous) joint angles: True when the pose lies inside the table, with a pan tolerance of tol_deg on each side of an
    interval. The tilt is taken at the two whole degrees around it (floor and ceil)."""
    import math
    lo_t, hi_t = math.floor(tilt_below_level_deg), math.ceil(tilt_below_level_deg)
    for t in {lo_t, hi_t}:
        for lo, hi in table.get(int(t), []):
            if lo - tol_deg <= pan_deg <= hi + tol_deg:
                return True
    return False
