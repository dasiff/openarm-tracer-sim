"""The stance finder core (design plan §3.4): where can the robot stand so that every task point is reachable, ranked by how far from the edge of the valid region.


Given task points (world positions, each labelled "left", "right" or "either" arm, optionally with a required approach bin), the grasp maps (src/reach_map.ReachMap per arm and bin) and the
layered furniture map (src/furniture_map.FurnitureMap), it works on a floor grid around the points. For a heading and a pedestal height, a point is reachable by an arm from a floor spot p
when the point, expressed in that arm's shoulder frame, lies in a reachable cube of the map; seen from the point that is the map's horizontal slice at the point's height, flipped around the
point and turned by the heading, so the region of valid spots for all points is the overlap of the flipped slices (done here by gathering: for every floor cell the point's position relative to
the shoulder is looked up in the slice). The region loses the cells the furniture blocks, and is made robust to the heading error by intersecting it with the regions at the heading plus and
minus a small angle. The score of a spot is its distance to the nearest edge of the valid region (a distance transform; the edges include the borders of holes in the maps and the
furniture); because the region is the overlap of all the points' regions this is the minimum over the points. For each spot the valid pedestal heights are recorded and the middle of the
contiguous range around the best one is chosen. Stances at which both arms reach every point rank above stances at which only one does (the VLA chooses the hand, so a stance should work for
either). The output lists ranked, spread-out stances; the arm rule of the demo generator (design plan §5) is arm_for(): the arm with the better score rounded to 1 cm, ties to the left.

Floor grids are indexed [iy, ix] as in src/furniture_map.py. Verification of the top stances (IK along the paths, link-to-furniture checks, B2.12) is not part of this module.

Contents:
    robot_geometry(model): shoulders, mast, base height, footprint and the torso-and-pedestal column's cross-section function read from the model.
    column_polygon_fn(model, ...): the column's horizontal cross-section at a height band, for any pedestal command (what the arm layer of the furniture map is grown by).
    find_stances(points, maps, furniture, robot, ...): the search.
    region_scores(...): the valid-region scores of one heading (for inspection and tests).
    arm_for(stance, resolution): the arm the generator picks at a stance.
"""

import math

import mujoco
import numpy as np
from scipy import ndimage

from src import robot_specs
from src.arm_kinematics import arm_chain, shoulder_origin
from scipy.spatial import ConvexHull

from src.furniture_map import footprint_polygon, geom_points_world
from src.fixture_map import fixtures                                  # Part 2 (task aa62 follow-up): the bench top's slab is a fixed fixture's, read from the lab map
from src.task_config import FURNITURE_CFG, STANCE_CFG


def _slab_points(P, z_lo, z_hi):
    """The points of the convex hull of P (N, 3) that lie in the height band z_lo..z_hi: its vertices inside the band and where its edges cross the band's two planes (the cross-section's corners)."""
    hull = ConvexHull(P)
    V = P[hull.vertices]
    out = [V[(V[:, 2] >= z_lo) & (V[:, 2] <= z_hi)]]
    edges = {tuple(sorted((int(a), int(b)))) for tri in hull.simplices for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0]))}
    for a, b in edges:
        za, zb = P[a, 2], P[b, 2]
        for z in (z_lo, z_hi):
            if (za - z) * (zb - z) < 0:
                out.append((P[a] + (P[b] - P[a]) * (z - za) / (zb - za))[None])
    return np.concatenate(out) if out else np.zeros((0, 3))


def column_polygon_fn(model, z_lo, z_hi, margin, base_z):
    """Makes the function that gives the torso and pedestal column's horizontal cross-section in a height band, for a pedestal command (David 2026-10-19: replaces the 25 cm disc).

    The column is the collision geoms of the torso (openarm_body_link0) and the pedestal sections (pedestal_*); the arms, the camera box, the base and the battery are not part of it (the arms are
    checked by the IK verification, the base is in the base layer). At a pedestal command q the parts are placed by kinematics (the base at the origin, resting on the floor: base_z), each
    geom's convex hull is cut to the height band above the floor, and the hull of all the cross-sections, grown by `margin`, is the polygon.

    Args:
        model (mujoco.MjModel): The compiled model with the pedestal joints.
        z_lo (float): Lower end of the band, metres above the floor (the bench top's underside).
        z_hi (float): Upper end (the bench top's surface).
        margin (float): Added all round, metres.
        base_z (float): The base origin's resting height above the floor.

    Returns:
        callable: f(q) -> polygon (K, 2) in the base frame (x forward, y left), metres: the convex cross-section grown by margin; a single point if no part of the column is in the band.
    """
    d = mujoco.MjData(model)
    root = model.body("base_link").id
    names = {g: model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)}
    parts = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g]) and (names[g] == "openarm_body_link0" or names[g].startswith("pedestal_"))]
    ring = margin * np.array([[math.cos(t), math.sin(t)] for t in np.linspace(0, 2 * math.pi, 16, endpoint=False)])

    def polygon(q):
        for jn in robot_specs.PEDESTAL_SPECS["joints"]:
            d.qpos[model.joint(jn).qposadr[0]] = q
        mujoco.mj_kinematics(model, d)
        R, o = d.xmat[root].reshape(3, 3), d.xpos[root]
        pts = []
        for g in parts:
            P = geom_points_world(model, d, g)
            if P is None:
                continue
            L = (P - o) @ R                                                        # base frame
            L[:, 2] += base_z                                                      # height above the floor
            if L[:, 2].max() < z_lo or L[:, 2].min() > z_hi:
                continue
            pts.append(_slab_points(L, z_lo, z_hi)[:, :2])
        if not pts:
            return np.zeros((1, 2))
        xy = np.concatenate(pts)
        xy = (xy[:, None, :] + ring[None]).reshape(-1, 2)
        return xy[ConvexHull(xy).vertices]

    return polygon


def robot_geometry(model):
    """Reads what the stance finder needs to know about the robot from the compiled model.

    Args:
        model (mujoco.MjModel): The compiled model (with the pedestal lift joints; the battery is part of the footprint if the model has it).

    Returns:
        dict: "shoulder" ({"left": (x, y, z), "right": ...}: each arm's shoulder in the torso frame, metres), "torso_z0" (the torso frame's height above the base origin at pedestal
        command 0, fully collapsed), "lift_factor" (torso height change per metre of pedestal command: 1 for the one slide joint), "base_z" (the base origin's resting height above the floor), "footprint" (convex
        polygon (K, 2) of the base and the battery in the base frame).
    """
    d = mujoco.MjData(model)
    root, torso = model.body("base_link").id, model.body("openarm_body_link0").id

    def torso_height(q):
        for jn in robot_specs.PEDESTAL_SPECS["joints"]:
            d.qpos[model.joint(jn).qposadr[0]] = q
        mujoco.mj_kinematics(model, d)
        return float(d.xpos[torso][2] - d.xpos[root][2])

    z0, z1 = torso_height(0.0), torso_height(0.1)
    for jn in robot_specs.PEDESTAL_SPECS["joints"]:
        d.qpos[model.joint(jn).qposadr[0]] = 0.0
    mujoco.mj_kinematics(model, d)
    bodies = [root] + ([model.body("battery").id] if any(model.body(b).name == "battery" for b in range(model.nbody)) else [])
    bc = robot_specs.BASE_CONTACT_SPECS
    base_z = -min(v[2] for v in bc["points"].values()) + bc["radius"]
    column = None
    slab = FURNITURE_CFG.get("column_slab")
    if slab is None and fixtures().has("bench_top"):
        fx = fixtures()
        slab = (float(fx.centre("bench_top")[2] - fx.half("bench_top")[2]), fx.top_z("bench_top"))        # the bench top's underside and surface (Part 2: from the lab map)
    if slab is not None and FURNITURE_CFG.get("column_margin") is not None:
        column = column_polygon_fn(model, slab[0], slab[1], FURNITURE_CFG["column_margin"], float(base_z))
    return {"column": column, "column_slab": slab, "shoulder": {sd: shoulder_origin(arm_chain(model, sd)) for sd in ("left", "right")}, "torso_z0": z0, "lift_factor": (z1 - z0) / 0.1, "base_z": float(base_z),
            "footprint": footprint_polygon(model, d, bodies)}


def _torso_z(robot, q):
    return robot["base_z"] + robot["torso_z0"] + robot["lift_factor"] * q


def _pick_height(S, valid):
    """For each cell, the middle of the contiguous run of valid pedestal heights around the best one.

    Args:
        S (numpy.ndarray): Scores (nq, ncells), zero where not valid.
        valid (numpy.ndarray): Bool (nq, ncells).

    Returns:
        tuple: (index of the chosen height (ncells,), lowest valid index of the run, highest, the score at the chosen height, whether the cell has any valid height).
    """
    nq, n = S.shape
    cells = np.arange(n)
    best = S.argmax(axis=0)
    lo, hi = best.copy(), best.copy()
    for _ in range(nq):
        lo = np.where((lo > 0) & valid[np.maximum(lo - 1, 0), cells], lo - 1, lo)
        hi = np.where((hi < nq - 1) & valid[np.minimum(hi + 1, nq - 1), cells], hi + 1, hi)
    mid = (lo + hi) // 2
    return mid, lo, hi, S[mid, cells], valid.any(axis=0)


def _region(points, arm, maps, furniture, robot, theta, qs, X, Y, blocked_w, cfg_res):
    """The valid floor cells for one arm at one heading, for every pedestal command: (nq, ncells) bool."""
    nq = len(qs)
    V = np.ones((nq, X.size), bool)
    sx, sy, sz = robot["shoulder"][arm]
    c, s = math.cos(theta), math.sin(theta)
    zt = np.array([_torso_z(robot, q) + sz for q in qs])
    for pt in points:
        if pt["arm"] not in (arm, "either"):
            return np.zeros_like(V)
        keys = [(arm, pt["bin"])] if pt["bin"] is not None else [k for k in maps if k[0] == arm]
        rmaps = [maps[k] for k in keys if k in maps]
        if not rmaps:
            return np.zeros_like(V)
        P = np.asarray(pt["p"], float)
        dx, dy = (P[0] - X).ravel(), (P[1] - Y).ravel()
        rx, ry = c * dx + s * dy - sx, -s * dx + c * dy - sy                  # the point in the shoulder frame (xy): the torso frame is turned by the heading
        zr = P[2] - zt                                                        # (nq,) height of the point above the shoulder, per pedestal command
        any_q = np.zeros_like(V)
        for rm in rmaps:
            ix = np.floor((rx - rm.origin[0]) / rm.cube).astype(int)
            iy = np.floor((ry - rm.origin[1]) / rm.cube).astype(int)
            inb = (ix >= 0) & (ix < rm.cubes.shape[0]) & (iy >= 0) & (iy < rm.cubes.shape[1])
            for qi in range(nq):
                iz = int(np.floor((zr[qi] - rm.origin[2]) / rm.cube))
                if 0 <= iz < rm.cubes.shape[2]:
                    m = np.zeros(X.size, bool)
                    m[inb] = rm.cubes[ix[inb], iy[inb], iz]
                    any_q[qi] |= m
        V &= any_q
        if not V.any():
            return V
    V &= ~(blocked_w.reshape(nq, -1) if blocked_w.ndim == 3 else blocked_w.ravel()[None, :])
    return V


def _window(furniture, points, cfg, centre):
    """The floor window searched: cell bounds and the cell centre coordinates (X, Y), each (wy, wx)."""
    res = furniture.res
    P = np.array([pt["p"] for pt in points], float)
    cxy = P[:, :2].mean(axis=0) if centre is None else np.asarray(centre, float)
    half = int(round(cfg["window"] / res))
    cx, cy = int(round((cxy[0] - furniture.origin[0]) / res)), int(round((cxy[1] - furniture.origin[1]) / res))
    ix0, ix1 = max(cx - half, 0), min(cx + half, furniture.shape[1])
    iy0, iy1 = max(cy - half, 0), min(cy + half, furniture.shape[0])
    X = furniture.origin[0] + (np.arange(ix0, ix1) + 0.5) * res
    Y = furniture.origin[1] + (np.arange(iy0, iy1) + 0.5) * res
    X, Y = np.meshgrid(X, Y)
    return (iy0, iy1, ix0, ix1), X, Y


def _facing_mask(theta, facing, X, Y):
    """Which cells face the targets at this heading: the heading is within the window of the bearing from the cell to the targets' centre. facing = (cx, cy, window radians)."""
    cx, cy, win = facing
    bearing = np.arctan2(cy - Y, cx - X)
    diff = np.abs((theta - bearing + math.pi) % (2 * math.pi) - math.pi)
    return (diff <= win) | (np.hypot(cx - X, cy - Y) < 1e-6)


def _heading_scores(points, arms, maps, furniture, robot, theta, qs, X, Y, win, cfg, facing=None):
    """Scores of every floor cell of the window for each allowed arm at a heading, robust to the heading error: {arm: (nq, ncells)}.

    Two optional restrictions (both off by default, so the old results do not change): `facing` = (cx, cy, window radians) keeps only the cells whose bearing to (cx, cy) is within the window of
    the heading (R2h, decisions-log M138); robot["home_clear"] (src/home_clearance_map.HomeClearanceMap.clear_mask) keeps only the cells and pedestal commands where the arms at home are clear of the
    furniture (R4, M142), so the valid pedestal range means "reachable and clear"."""
    iy0, iy1, ix0, ix1 = win
    res = furniture.res
    delta = math.radians(cfg["heading_robust_deg"])
    thetas = [theta] if delta == 0 else [theta - delta, theta, theta + delta]
    region = {a: np.ones((len(qs), X.size), bool) for a in arms}
    for th in thetas:
        col = robot.get("column")
        if col is None:
            blocked = furniture.blocked(th, robot["footprint"])[iy0:iy1, ix0:ix1]
        else:                                                                  # the arm layer is grown by the column's cross-section, which depends on the pedestal height
            blocked = np.stack([furniture.blocked(th, robot["footprint"], col(float(q)))[iy0:iy1, ix0:ix1] for q in qs])
        for a in arms:
            region[a] &= _region(points, a, maps, furniture, robot, th, qs, X, Y, blocked, res)
    if facing is not None:
        fm = _facing_mask(theta, facing, X, Y).ravel()[None, :]
        for a in arms:
            region[a] &= fm
    hc = robot.get("home_clear")
    if hc is not None:
        clear = hc(theta, qs, X, Y).reshape(len(qs), -1)
        for a in arms:
            region[a] &= clear
    S = {}
    for a in arms:
        Sa = np.zeros((len(qs), X.size))
        for qi in range(len(qs)):
            if region[a][qi].any():
                Sa[qi] = (ndimage.distance_transform_edt(np.pad(region[a][qi].reshape(X.shape), 1, constant_values=False))[1:-1, 1:-1] * res).ravel()
        S[a] = Sa
    return S


def _allowed_arms(points):
    return [a for a in ("left", "right") if all(pt["arm"] in (a, "either") for pt in points)]


def region_scores(points, maps, furniture, robot, heading, pedestal_qs, cfg=STANCE_CFG, centre=None):
    """Gives the valid-region scores of one heading (what find_stances ranks), for inspection and tests.

    Args:
        points (list of dict): The task points, as in find_stances.
        maps (dict): {(side, bin): ReachMap}.
        furniture (src.furniture_map.FurnitureMap): The furniture map.
        robot (dict): From robot_geometry.
        heading (float): The heading, radians.
        pedestal_qs (iterable of float): The pedestal commands.
        cfg (dict): STANCE_CFG. Defaults to it.
        centre (array-like or None): The window's centre. Defaults to None, the mean of the points' xy.

    Returns:
        tuple: (X, Y, S): the window's cell centre coordinates (wy, wx) and {arm: scores (nq, wy, wx)} in metres: the distance of each valid cell to the nearest edge of that arm's valid
        region, 0 where the cell is not valid.
    """
    win, X, Y = _window(furniture, points, cfg, centre)
    qs = np.asarray(sorted(pedestal_qs), float)
    S = _heading_scores(points, _allowed_arms(points), maps, furniture, robot, heading, qs, X, Y, win, cfg)
    return X, Y, {a: v.reshape(len(qs), *X.shape) for a, v in S.items()}


def find_stances(points, maps, furniture, robot, cfg=STANCE_CFG, headings=None, pedestal_qs=None, centre=None, heading_window_deg=None):
    """Finds and ranks stances for a set of task points.

    Args:
        points (list of dict): The task points: {"p": (x, y, z) world metres, "arm": "left" | "right" | "either", "bin": approach bin or None (any bin)}.
        maps (dict): {(side, bin): ReachMap} (src/reach_map.ReachMap).
        furniture (src.furniture_map.FurnitureMap): The layered furniture map.
        robot (dict): From robot_geometry (or made up for a synthetic case).
        cfg (dict): STANCE_CFG. Defaults to it.
        headings (iterable of float or None): Headings to search, radians. Defaults to None, every cfg["heading_step_deg"] degrees around the circle.
        pedestal_qs (iterable of float or None): Pedestal stage commands to search, metres. Defaults to None, from the lowest command to 0 in steps of cfg["pedestal_step"].
        centre (array-like or None): The centre (x, y) of the searched floor window, metres. Defaults to None, the mean of the points' xy.
        heading_window_deg (float or None): Keep only the cells whose heading is within this many degrees of facing the points' centre (R2h). Defaults to None: every heading, as before.

    Returns:
        list of dict: Ranked, spread-out stances (best first, at most cfg["max_stances"]), each with "x", "y", "heading" (radians), "heading_deg", "q" (the chosen pedestal command), "q_lo",
        "q_hi" (the valid contiguous range around it), "torso_z" (the torso frame's height at q), "arm" ("both", "left" or "right": the arms that reach every point), "score_left" and
        "score_right" (distance to the region's edge at the chosen pedestal command, metres; None for an arm that does not reach), "score" (the ranking score: the smaller of the two for
        "both") and "tier" (1 for both arms, 0 for one).
    """
    if headings is None:
        headings = np.radians(np.arange(0.0, 360.0, cfg["heading_step_deg"]))
    if pedestal_qs is None:
        pedestal_qs = np.arange(robot_specs.PEDESTAL_SPECS["lowest_command"], robot_specs.PEDESTAL_SPECS["range"][1] + 1e-9, cfg["pedestal_step"])
    qs = np.asarray(sorted(pedestal_qs), float)
    win, X, Y = _window(furniture, points, cfg, centre)
    Xr, Yr = X.ravel(), Y.ravel()
    arms = _allowed_arms(points)
    cand = []
    P_all = np.array([pt["p"] for pt in points], float)
    facing = None if heading_window_deg is None else (float(P_all[:, 0].mean()), float(P_all[:, 1].mean()), math.radians(heading_window_deg))
    for theta in headings:
        S = _heading_scores(points, arms, maps, furniture, robot, theta, qs, X, Y, win, cfg, facing)
        combos = []
        if len(arms) == 2:
            Sb = np.minimum(S["left"], S["right"])
            combos.append(("both", Sb, Sb > 0))
        combos += [(a, S[a], S[a] > 0) for a in arms]
        for name, Sc, valid in combos:
            mid, lo, hi, score, ok = _pick_height(Sc, valid)
            idx = np.nonzero(ok & (score > 0))[0]
            if len(idx) == 0:
                continue
            for c in idx[np.argsort(-score[idx])[:300]]:
                q = float(qs[mid[c]])
                sl = float(S["left"][mid[c], c]) if "left" in S and S["left"][mid[c], c] > 0 else None
                sr = float(S["right"][mid[c], c]) if "right" in S and S["right"][mid[c], c] > 0 else None
                cand.append({"x": float(Xr[c]), "y": float(Yr[c]), "heading": float(theta), "heading_deg": math.degrees(theta), "q": q, "q_lo": float(qs[lo[c]]), "q_hi": float(qs[hi[c]]),
                             "torso_z": _torso_z(robot, q), "arm": name, "score_left": sl, "score_right": sr, "score": float(score[c]), "tier": 1 if name == "both" else 0})
    cand.sort(key=lambda c: (-c["tier"], -c["score"], -(c["q_hi"] - c["q_lo"])))
    out = []
    for c in cand:
        if len(out) >= cfg["max_stances"]:
            break
        if all(math.hypot(c["x"] - o["x"], c["y"] - o["y"]) > cfg["nms_distance"] or abs((c["heading_deg"] - o["heading_deg"] + 180) % 360 - 180) > cfg["nms_heading_deg"] for o in out):
            out.append(c)
    return out


def arm_for(stance, resolution=STANCE_CFG["score_resolution"]):
    """Gives the arm the demo generator uses at a stance: the arm with the better reach score, the scores rounded to `resolution` so that near-ties go to the left arm.

    Args:
        stance (dict): A stance from find_stances ("score_left" and "score_right", None for an arm that does not reach).
        resolution (float): The rounding step, metres. Defaults to STANCE_CFG["score_resolution"] (1 cm).

    Returns:
        str: "left" or "right".

    Raises:
        ValueError: If neither arm reaches.
    """
    sl, sr = stance["score_left"], stance["score_right"]
    if sl is None and sr is None:
        raise ValueError("neither arm reaches at this stance")
    if sr is None:
        return "left"
    if sl is None:
        return "right"
    return "right" if round(sr / resolution) > round(sl / resolution) else "left"


def find_stances_windowed(points, maps, furniture, robot, cfg=STANCE_CFG, headings=None, pedestal_qs=None, centre=None):
    """The quick search with the heading window first (R2h, decisions-log M138): the cells within cfg["heading_window_deg"] of facing the targets first; all headings only if that gives none.

    Returns:
        tuple: (stances as find_stances gives them, window_used (bool): True when the windowed search gave the result).
    """
    win = cfg.get("heading_window_deg")
    if win is not None:
        found = find_stances(points, maps, furniture, robot, cfg, headings, pedestal_qs, centre, heading_window_deg=win)
        if found:
            return found, True
    return find_stances(points, maps, furniture, robot, cfg, headings, pedestal_qs, centre), False
