"""Viewpoint plan for the look (design plan 14.5; decisions M850 to M859). A PLANNING module: it is not wired into the episode.

    plan = plan_viewpoints("bench_top")          # {"viewpoints": [...], "coverage": share, "reached": bool, ...}

The plan answers: which few stands (base pose) and neck angles (pan, tilt below level) let the eagle camera see at least VIEWPOINT_CFG["coverage_min"]
of a work surface's area, with every neck angle inside the built range and the allowed table (src/neck_allowed_angles.json, read through
src/neck_drive.load_table). It uses MAP DATA ONLY: the fixed fixtures of data/safety_filter/lab_map.json (src/fixture_map.py). It never reads the
simulator's state, and it does not check the robot's own body, the arms, or loose furniture (the look study found loose furniture blocks some
bench cells from the approach side: docs/reports/20261213_1205_look_coverage.md; that is not counted here).

Method (greedy, simple on purpose; the simplifications are on the later list in the report):
  1. Work surfaces: the map's fixtures whose names end in a surface suffix and whose top is between the heights in VIEWPOINT_CFG (the bench top,
     the back counter top, the fume hood's worktop).
  2. Base positions: a grid, flood-filled from the approach (the spawn) through the floor cells that keep base_radius_m from every fixed fixture.
     Candidate stands are the reachable cells within base_search_m of the surface's centre, with 8 headings.
  3. Neck candidates: for each tilt (0 to 82 deg below level), the pans inside the allowed table's intervals (their ends and a pan_step grid).
  4. Camera: from the robot's own numbers (src/head.py camera_geometry, robot_specs HEAD_CFG and EAGLE_FOVY_DEG / EAGLE_RESOLUTION), with the
     base pose, the pedestal command and the neck angles. The camera model is checked against the simulator by experiments/viewpoint_camera_check.py.
  5. A surface point counts as seen when it is inside the image (the full frame, no edge margin), farther than near_depth_m, and no fixed fixture box
     lies on the segment from the camera to the point.
  6. Greedy: each step takes the stand that adds the most new points on the coarse grid (cell_select_m), minus travel_share_per_m times the drive
     from the last stand (or the approach). The stop test uses the check grid (cell_check_m): stop when the coverage reaches coverage_min, when no
     stand adds anything, or after max_viewpoints.

Contents:
    work_surfaces(fm): the work surfaces of the map.
    camera_pose(base_xy_yaw, pedestal_m, pan_deg, tilt_below_deg): the eagle camera's position and axes (world, m).
    neck_candidates(table): the (pan, tilt) candidates inside the allowed table.
    plan_viewpoints(surface_name, ...): the plan (the dict above).
"""

import math

import numpy as np
from scipy import ndimage

from src import head, neck_drive, robot_specs
from src.fixture_map import fixtures
from src.task_config import FURNITURE_CFG, TASK_CFG, VIEWPOINT_CFG


def _rot_z(theta):
    """Rotation about up by theta (rad): positive turns +x toward +y (left)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rot_y(theta):
    """Rotation about left by theta (rad): positive turns +x down."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def work_surfaces(fm=None):
    """The work surfaces of the map: {name: {"centre", "half", "rot", "top_z"}}, from the fixtures whose names end in a surface suffix and whose top is
    between VIEWPOINT_CFG surface_top_min_m and surface_top_max_m above the floor."""
    fm = fixtures() if fm is None else fm
    out = {}
    for n in fm.names():
        if not n.endswith(tuple(VIEWPOINT_CFG["surface_suffixes"])):
            continue
        top = fm.top_z(n)
        if not (VIEWPOINT_CFG["surface_top_min_m"] <= top <= VIEWPOINT_CFG["surface_top_max_m"]):
            continue
        out[n] = {"centre": fm.centre(n), "half": fm.half(n), "rot": fm.rot(n), "top_z": top}
    return out


def fixture_boxes(fm=None):
    """Every fixed fixture as an oriented box: [{"name", "centre", "half", "rot", "top_z"}]. The map's fixtures are all boxes (FixtureMap.shape)."""
    fm = fixtures() if fm is None else fm
    boxes = []
    for n in fm.names():
        if fm.shape(n) != "box":
            raise NotImplementedError(f"fixture {n}: shape {fm.shape(n)} (the plan reads box fixtures only)")
        boxes.append({"name": n, "centre": fm.centre(n), "half": fm.half(n), "rot": fm.rot(n), "top_z": fm.top_z(n)})
    return boxes


def footprint_halves(box):
    """The half extents of a box's shadow on the floor (x, y), metres: the box's extent along x and y after its rotation (the axis-aligned bound of
    the box's footprint). Exact for level boxes; for a turned box (the faucet spout) it is the bound, which is slightly larger."""
    R = np.abs(np.asarray(box["rot"], float))
    h = np.asarray(box["half"], float)
    return float(R[0] @ h), float(R[1] @ h)


def surface_points(surf, cell_m):
    """Centres of the cells of a work surface's top face, metres, shape (N, 3); the cells tile the face (cell_m, or the nearest even split)."""
    hx, hy, hz = (float(v) for v in surf["half"])
    nx, ny = max(1, int(round(2 * hx / cell_m))), max(1, int(round(2 * hy / cell_m)))
    u = -hx + (np.arange(nx) + 0.5) * (2 * hx / nx)
    v = -hy + (np.arange(ny) + 0.5) * (2 * hy / ny)
    U, V = np.meshgrid(u, v, indexing="ij")
    local = np.c_[U.ravel(), V.ravel(), np.full(U.size, hz)]
    return surf["centre"] + local @ np.asarray(surf["rot"], float).T


_GEO = {}


def _geometry():
    """The neck's camera numbers (from src/head.py camera_geometry and HEAD_CFG), read once: the optical centre in the neck frame at tilt zero,
    the tilt axis, its height and yaw, and the camera's pitch offset."""
    if not _GEO:
        geo = head.camera_geometry()
        _GEO.update(opt=np.asarray(geo["optical_neck"], float), psi=float(geo["yaw"]), h=float(geo["axis_height"]),
                    pitch=float(robot_specs.HEAD_CFG["camera_pitch_deg"]))
        _GEO["axis"] = _rot_z(_GEO["psi"]) @ np.array([0.0, 1.0, 0.0])
    return _GEO


def _rot_z_batch(theta):
    """Rotations about up for an array of angles (rad): (V, 3, 3)."""
    c, s = np.cos(theta), np.sin(theta)
    R = np.zeros(theta.shape + (3, 3))
    R[..., 0, 0], R[..., 0, 1], R[..., 1, 0], R[..., 1, 1], R[..., 2, 2] = c, -s, s, c, 1.0
    return R


def _rot_y_batch(theta):
    """Rotations about left for an array of angles (rad): (V, 3, 3)."""
    c, s = np.cos(theta), np.sin(theta)
    R = np.zeros(theta.shape + (3, 3))
    R[..., 0, 0], R[..., 0, 2], R[..., 1, 1], R[..., 2, 0], R[..., 2, 2] = c, s, 1.0, -s, c
    return R


def camera_poses(bases, pedestal_m, pans_deg, tilts_deg):
    """The eagle camera's poses for V views at once (the vector form of camera_pose).

    Args:
        bases (array, (V, 3)): the base's x, y (m) and yaw (rad) of each view.
        pedestal_m (float): the pedestal command (m), the same for all views.
        pans_deg, tilts_deg (arrays, (V,)): the neck's pan and tilt below level (deg).

    Returns:
        tuple: (centre (V, 3), forward (V, 3), right (V, 3), up (V, 3)): world metres and unit vectors.
    """
    g = _geometry()
    bases = np.asarray(bases, float).reshape(-1, 3)
    pans = np.radians(np.asarray(pans_deg, float))
    tilts = np.asarray(tilts_deg, float)
    delta = np.radians(tilts - g["pitch"])
    c_axis = np.array([0.0, 0.0, g["h"]])
    v = g["opt"] - c_axis
    cd, sd = np.cos(delta)[:, None], np.sin(delta)[:, None]
    v_rot = v * cd + np.cross(g["axis"], v) * sd + g["axis"] * float(g["axis"] @ v) * (1.0 - cd)
    p_neck = c_axis + v_rot                                             # (V, 3) the optical centre in the neck frame, pan zero
    R_neck = _rot_z_batch(np.full(len(tilts), g["psi"])) @ _rot_y_batch(np.radians(tilts))
    R_pan = _rot_z_batch(pans)
    torso = np.array([0.0, 0.0, VIEWPOINT_CFG["torso_above_base_m"] + float(pedestal_m)])
    plate = torso + np.asarray(robot_specs.HEAD_CFG["base_pos_m"], float)
    Rb = _rot_z_batch(bases[:, 2])
    rel = plate + np.einsum("vij,vj->vi", R_pan, p_neck)
    centre = np.c_[bases[:, 0], bases[:, 1], np.full(len(bases), VIEWPOINT_CFG["base_rest_height_m"])] + np.einsum("vij,vj->vi", Rb, rel)
    R = Rb @ R_pan @ R_neck
    return centre, R[:, :, 0], -R[:, :, 1], R[:, :, 2]


def camera_pose(base_xy_yaw, pedestal_m, pan_deg, tilt_below_deg):
    """The eagle camera's pose in the world: (centre (3,), forward (3,), right (3,), up (3,)), metres and unit vectors.

    The chain: the base at its rest height and heading; the torso above the base by torso_above_base_m + pedestal_m; the neck's mounting plate at
    HEAD_CFG base_pos_m in the torso frame; the pan about the vertical axis at the plate; the tilt about the tilt axis (tilt_axis_height_m above the
    pan axis), with the camera's own 17 deg offset from camera_geometry. The image: right is the robot's right, up is up, forward is the lens axis.
    """
    x, y, yaw = (float(v) for v in base_xy_yaw)
    C, F, Rt, U = camera_poses(np.array([[x, y, yaw]]), pedestal_m, [pan_deg], [tilt_below_deg])
    return C[0], F[0], Rt[0], U[0]


def neck_candidates(table, pan_step_deg=None, tilt_step_deg=None):
    """The (pan, tilt) candidates inside the allowed table, for the built range: tilts from 0 to 82 deg below level in tilt_step steps (82 always in),
    and for each allowed interval the pans from its low end to its high end in pan_step steps (both ends always in). Returns [(pan, tilt)], in order."""
    pan_step = float(VIEWPOINT_CFG["pan_step_deg"] if pan_step_deg is None else pan_step_deg)
    tilt_step = float(VIEWPOINT_CFG["tilt_step_deg"] if tilt_step_deg is None else tilt_step_deg)
    t_lo, t_hi = (float(v) for v in robot_specs.HEAD_CFG["tilt_below_level_range_deg"])
    p_lo, p_hi = (float(v) for v in robot_specs.HEAD_CFG["pan_range_deg"])
    tilts = sorted(set(np.arange(t_lo, t_hi + 1e-9, tilt_step).tolist()) | {t_hi})
    out = []
    for t in tilts:
        for lo, hi in table.get(int(round(t)), []):
            lo, hi = max(float(lo), p_lo), min(float(hi), p_hi)
            pans = sorted(set(np.arange(lo, hi + 1e-9, pan_step).tolist()) | {lo, hi})
            out.extend((float(p), float(t)) for p in pans)
    return out


def _free_grid(boxes, approach_xy):
    """The base grid (x, y), its floor-free mask (base_radius_m clear of every fixed fixture, inside the furniture bounds) and the approach's cell."""
    step = float(VIEWPOINT_CFG["base_grid_m"])
    x0, x1, y0, y1 = FURNITURE_CFG["bounds"]
    r = float(VIEWPOINT_CFG["base_radius_m"])
    xs = np.arange(x0 + r, x1 - r + 1e-9, step)
    ys = np.arange(y0 + r, y1 - r + 1e-9, step)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    free = np.ones(X.shape, bool)
    for b in boxes:
        hx, hy = footprint_halves(b)                                  # the box's shadow on the floor: distance from each grid point
        dx = np.maximum(np.abs(X - b["centre"][0]) - hx, 0.0)
        dy = np.maximum(np.abs(Y - b["centre"][1]) - hy, 0.0)
        free &= np.hypot(dx, dy) >= r
    ia = int(np.argmin(np.abs(xs - approach_xy[0])))
    ja = int(np.argmin(np.abs(ys - approach_xy[1])))
    if not free[ia, ja]:
        raise ValueError(f"approach {approach_xy} is not a free base position (nearest grid cell is blocked)")
    lab, _ = ndimage.label(free)
    reach = lab == lab[ia, ja]
    return xs, ys, reach


def _visible(C, F, Rt, U, P, tan_v, tan_h, near, occluders):
    """Visibility of points P (N, 3) from cameras C (V, 3) with axes F, Rt, U (V, 3) each: bool (V, N).

    A point is seen when it is inside the image and no occluder box lies on the segment from the camera to the point. The occluder test is the
    exact slab test in each box's frame, run only on the pairs that are inside the image (the rest are not seen anyway). A point exactly on a
    box's top face is not blocked by that box (the segment ends there).
    """
    D = P[None, :, :] - C[:, None, :]                                 # (V, N, 3)
    depth = np.einsum("vnk,vk->vn", D, F)
    safe = np.where(depth > 1e-9, depth, 1e-9)
    xr = np.einsum("vnk,vk->vn", D, Rt) / safe
    yu = np.einsum("vnk,vk->vn", D, U) / safe
    vis = (depth > near) & (np.abs(xr) <= tan_h) & (np.abs(yu) <= tan_v)
    if not occluders:
        return vis
    eps = 1e-6
    vi, ni = np.nonzero(vis)
    if vi.size == 0:
        return vis
    Cv = C[vi]
    Dv = P[ni] - Cv                                                   # (M, 3): the segments, camera to point (t in [0, 1])
    blocked = np.zeros(vi.size, bool)
    for b in occluders:
        R = np.asarray(b["rot"], float)
        h = np.asarray(b["half"], float)
        o = (Cv - b["centre"]) @ R                                    # the camera in the box frame
        dd = Dv @ R
        dd = np.where(np.abs(dd) < 1e-12, 1e-12, dd)
        t1 = (-h - o) / dd
        t2 = (h - o) / dd
        t_in = np.minimum(t1, t2).max(axis=1)
        t_out = np.maximum(t1, t2).min(axis=1)
        blocked |= (t_out >= t_in) & (np.maximum(t_in, 0.0) < np.minimum(t_out, 1.0 - eps))
    vis[vi[blocked], ni[blocked]] = False
    return vis


def _occluders_for(surf, boxes):
    """The boxes that can block a sight line to this surface: the boxes whose top is not below the surface (a segment to the surface stays above it),
    and whose footprint lies within reach of the surface: every point of a sight line is within max(base_search_m, the surface's half diagonal)
    of the surface's centre in plan, plus 0.3 m for the camera's offset from the base origin."""
    reach = max(float(VIEWPOINT_CFG["base_search_m"]), math.hypot(surf["half"][0], surf["half"][1])) + 0.3
    out = []
    for b in boxes:
        if b["top_z"] < surf["top_z"] - 1e-9:
            continue
        hx, hy = footprint_halves(b)
        dx = max(abs(b["centre"][0] - surf["centre"][0]) - hx, 0.0)
        dy = max(abs(b["centre"][1] - surf["centre"][1]) - hy, 0.0)
        if math.hypot(dx, dy) <= reach:
            out.append(b)
    return out


def _camera_optics():
    """(tan_v, tan_h) of the eagle camera: the vertical half tangent from EAGLE_FOVY_DEG, the horizontal from the aspect (EAGLE_RESOLUTION)."""
    W, H = robot_specs.EAGLE_RESOLUTION
    tan_v = math.tan(math.radians(robot_specs.EAGLE_FOVY_DEG) / 2.0)
    return tan_v, tan_v * W / H


def _stands(xs, ys, reach, surf):
    """Candidate stands: [(x, y, yaw_deg)] for the reachable grid cells within base_search_m of the surface's centre, with each heading."""
    cx, cy = surf["centre"][0], surf["centre"][1]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    near = reach & (np.hypot(X - cx, Y - cy) <= VIEWPOINT_CFG["base_search_m"])
    heads = np.arange(0.0, 360.0 - 1e-9, VIEWPOINT_CFG["heading_step_deg"])
    out = []
    for i, j in zip(*np.nonzero(near)):
        for hd in heads:
            out.append((float(xs[i]), float(ys[j]), float(hd)))
    return out


def plan_viewpoints(surface_name, approach_xy=None, pedestal_m=None, table=None, fm=None, edge_margin=None):
    """The viewpoint plan for one work surface of the map.

    Args:
        surface_name (str): a work surface's fixture name (work_surfaces()).
        approach_xy (tuple or None): the robot's start on the floor (m). None: TASK_CFG spawn_xy.
        pedestal_m (float or None): the pedestal command for every stand (m). None: VIEWPOINT_CFG pedestal_m.
        table (dict or None): the neck table as neck_drive.load_table() returns it. None: the loader's default (the file in force).
        fm (FixtureMap or None): the map. None: the default lab map.
        edge_margin (float or None): the share of the image a point must be inside the edges (0 = the full frame). None: VIEWPOINT_CFG edge_margin.

    Returns:
        dict: "surface", "top_z", "viewpoints" (list, in order: {"order", "base_xy", "base_yaw_deg", "pan_deg", "tilt_below_level_deg",
        "new_share" (new share of the surface's check cells), "coverage" (the running share)}), "coverage" (the final share of the check cells),
        "coverage_min", "reached" (bool), "n_viewpoints", "check_cells", "select_cells", "candidates" (counts), "table_variant" (the table's variant),
        "reason" (text when not reached).
    """
    fm = fixtures() if fm is None else fm
    surfs = work_surfaces(fm)
    if surface_name not in surfs:
        raise KeyError(f"{surface_name!r} is not a work surface of the map (have {sorted(surfs)})")
    surf = surfs[surface_name]
    table = neck_drive.load_table() if table is None else table
    approach = tuple(TASK_CFG["spawn_xy"]) if approach_xy is None else tuple(approach_xy)
    ped = float(VIEWPOINT_CFG["pedestal_m"] if pedestal_m is None else pedestal_m)
    boxes = fixture_boxes(fm)
    occ = _occluders_for(surf, boxes)
    tan_v, tan_h = _camera_optics()
    m = float(VIEWPOINT_CFG["edge_margin"] if edge_margin is None else edge_margin)
    tan_v, tan_h = tan_v * (1.0 - 2.0 * m), tan_h * (1.0 - 2.0 * m)     # a point at the margin's edge: |u| = 1 - 2m (src/eagle_view.py margin rule)
    near = float(VIEWPOINT_CFG["near_depth_m"])
    P_sel = surface_points(surf, float(VIEWPOINT_CFG["cell_select_m"]))
    P_chk = surface_points(surf, float(VIEWPOINT_CFG["cell_check_m"]))
    xs, ys, reach = _free_grid(boxes, approach)
    stands = _stands(xs, ys, reach, surf)
    necks = neck_candidates(table)
    if not stands or not necks:
        return {"surface": surface_name, "top_z": round(float(surf["top_z"]), 4), "viewpoints": [], "coverage": 0.0,
                "coverage_min": VIEWPOINT_CFG["coverage_min"], "reached": False, "n_viewpoints": 0, "check_cells": len(P_chk),
                "select_cells": len(P_sel), "candidates": {"stands": len(stands), "necks": len(necks), "views": 0}, "table_variant": "",
                "reason": "no candidate stand or neck angle"}
    st = np.asarray(stands, float)                                     # (S, 3): x, y, heading deg
    nk = np.asarray(necks, float)                                      # (K, 2): pan, tilt below level
    idx_s = np.repeat(np.arange(len(st)), len(nk))                     # views: stands outer, necks inner (a fixed order)
    idx_k = np.tile(np.arange(len(nk)), len(st))
    view_xy = st[idx_s, :2]
    C, F, Rt, U = camera_poses(np.c_[st[idx_s, :2], np.radians(st[idx_s, 2])], ped, nk[idx_k, 0], nk[idx_k, 1])
    vis = np.zeros((len(idx_s), len(P_sel)), bool)
    chunk = 2000
    for a in range(0, len(idx_s), chunk):
        sl = slice(a, a + chunk)
        vis[sl] = _visible(C[sl], F[sl], Rt[sl], U[sl], P_sel, tan_v, tan_h, near, occ)
    covered = np.zeros(len(P_sel), bool)
    covered_chk = np.zeros(len(P_chk), bool)
    last = np.asarray(approach, float)
    picked = []
    reason = ""
    target = float(VIEWPOINT_CFG["coverage_min"])
    travel = float(VIEWPOINT_CFG["travel_share_per_m"])
    while True:
        if len(picked) >= int(VIEWPOINT_CFG["max_viewpoints"]):
            reason = f"stopped at max_viewpoints ({VIEWPOINT_CFG['max_viewpoints']}) below the target"
            break
        gain = (vis & ~covered[None, :]).sum(axis=1) / float(len(P_sel))
        d = np.hypot(view_xy[:, 0] - last[0], view_xy[:, 1] - last[1])     # the drive from the last stand (or the approach)
        score = gain - travel * d
        score = np.where(gain > 0, score, -np.inf)
        k = int(np.argmax(score))
        if not np.isfinite(score[k]):
            reason = "no stand adds new cells; the target is not reached"
            break
        s = stands[int(idx_s[k])]
        n = necks[int(idx_k[k])]
        covered |= vis[k]
        # the check grid decides when to stop: this view's check-cell visibility
        cv = _visible(C[k:k + 1], F[k:k + 1], Rt[k:k + 1], U[k:k + 1], P_chk, tan_v, tan_h, near, occ)[0]
        new_chk = float((cv & ~covered_chk).sum()) / float(len(P_chk))
        covered_chk |= cv
        share = float(covered_chk.mean())
        picked.append({"order": len(picked) + 1, "base_xy": (round(s[0], 3), round(s[1], 3)), "base_yaw_deg": round(s[2], 3),
                       "pan_deg": round(n[0], 3), "tilt_below_level_deg": round(n[1], 3), "new_share": round(new_chk, 4), "coverage": round(share, 4)})
        last = np.asarray(s[:2], float)
        if share >= target:
            break
    coverage = float(covered_chk.mean()) if picked else 0.0
    return {"surface": surface_name, "top_z": round(float(surf["top_z"]), 4), "viewpoints": picked, "coverage": round(coverage, 4),
            "coverage_min": target, "reached": bool(coverage >= target), "n_viewpoints": len(picked), "check_cells": int(len(P_chk)),
            "select_cells": int(len(P_sel)), "candidates": {"stands": len(stands), "necks": len(necks), "views": int(len(idx_s))},
            "table_variant": str(robot_specs.NECK_DRIVE_SPECS["variant_in_force"]), "edge_margin": m, "reason": reason}
