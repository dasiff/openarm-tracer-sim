"""Known occluders (row M989, David Dec 21; PROVISIONAL, sim NOT run): predict partial occlusion of the beaker from what the robot already knows.

The shapes (simple boxes and spheres, as src/scratch_state.py makes them; nothing here reads the simulator) come from the caller:
  (a) the robot's own arm and hand links at the sensed joint angles on the world model's base pose (scratch_state.robot_occluders on the sensed scratch state);
  (b) the fixtures of the lab map (data/safety_filter/lab_map.json; the microscope base micro_base is NOT on it, so it is not predicted);
  (c) the world model's objects and loose furniture at their estimated positions with catalogue shapes (the beaker itself excluded).
This module projects them into the image and decides, for the beaker's expected outline, which edges a known occluder overlaps and how big a strip it covers.

Rules (M989):
  * only the parts of a shape closer to the camera than the beaker's axis at mid-height count (depth along the optical axis);
  * an edge (left, top, right, bottom) of the expected outline is HIDDEN when a known occluder overlaps the outline within edge_band_px of that edge's
    extreme, whatever the size of the overlap (the cut tolerance still decides about edges no known occluder touches);
  * cut_px = half of the larger covered strip (px) measured from the overlapped edges, the same bound as the M901 rule (a lost strip of d px moves the
    box centre by at most d / 2); the caller multiplies it by occlusion_coef and widens the sd, whether or not an edge was dropped.
"""

from __future__ import annotations

import math

import numpy as np

from src.perception.visible_features import _hull

_AREA_EPS_PX2 = 1.0e-6       # px^2: an overlap smaller than this is none (numerical, not a decided value)
_FACE_GRID = 6               # count: sample points per box face side used to find the part of a box closer than the beaker (numerical)
_CIRCLE_PTS = 24             # count: points of a projected sphere's circle (numerical)


_SUPPORT_EPS_M = 1.0e-3      # m: a shape whose top is no higher than the beaker's base plus this is the support, not an occluder (numerical)


def drop_camera_shapes(shapes, cam_pos, housing_geoms):
    """Split the shapes into (kept, removed), original order kept (row M989 amended, David Dec 21).

    A shape is removed when it is part of the camera's own housing, or when the camera's optical centre (cam_pos, world metres) lies inside it:
      * by name: its "geom" name (set by scratch_state.robot_occluders) is in housing_geoms (the MuJoCo geom names, e.g. the camera box);
      * by volume: a sphere contains cam_pos when the distance to its centre is at most its radius; a box contains it when, in the box's own frame,
        the camera is within the box's half sizes along each side.
    A shape that contains the camera would cover the whole image, so it cannot be an occluder of the beaker. Shapes of any other kind are kept.
    """
    cam = np.asarray(cam_pos, float)
    housing = set(housing_geoms)
    kept, removed = [], []
    for s in shapes:
        if s.get("geom") in housing:
            inside = True
        elif s["kind"] == "sphere":
            inside = float(np.linalg.norm(cam - np.asarray(s["centre"], float))) <= float(s["r"])
        elif s["kind"] == "box":
            local = np.asarray(s["R"], float).T @ (cam - np.asarray(s["centre"], float))
            inside = bool(np.all(np.abs(local) <= np.asarray(s["half"], float)))
        else:
            inside = False
        (removed if inside else kept).append(s)
    return kept, removed


def _top_z(shape):
    c = np.asarray(shape["centre"], float)
    if shape["kind"] == "box":
        return float(c[2] + np.abs(np.asarray(shape["R"], float)[2, :]) @ np.asarray(shape["half"], float))
    return float(c[2] + float(shape["r"]))


def _focal(height, fovy_deg):
    return 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)


def _to_image(points, cam_pos, cam_R, fovy_deg, width, height):
    """(u, v, depth) of world points; depth along the optical axis (m)."""
    f = _focal(height, fovy_deg)
    rel = (np.asarray(points, float) - np.asarray(cam_pos, float)) @ np.asarray(cam_R, float)
    depth = -rel[:, 2]
    safe = np.where(depth > 1e-6, depth, np.nan)
    return width / 2.0 + f * rel[:, 0] / safe, height / 2.0 - f * rel[:, 1] / safe, depth


def _box_points(shape):
    c, R, h = np.asarray(shape["centre"], float), np.asarray(shape["R"], float), np.asarray(shape["half"], float)
    g = np.linspace(-1.0, 1.0, _FACE_GRID)
    pts = []
    for ax in range(3):
        a, b = [k for k in range(3) if k != ax]
        for sgn in (-1.0, 1.0):
            for x in g:
                for y in g:
                    loc = np.zeros(3)
                    loc[ax], loc[a], loc[b] = sgn * h[ax], x * h[a], y * h[b]
                    pts.append(c + R @ loc)
    return np.array(pts)


def shape_polygon(shape, cam_pos, cam_R, fovy_deg, width, height, depth_ref):
    """The convex image polygon (list of (u, v)) of the part of one shape closer than depth_ref, or None (not in front, or nothing closer)."""
    if shape["kind"] == "box":
        u, v, d = _to_image(_box_points(shape), cam_pos, cam_R, fovy_deg, width, height)
        keep = (d > 1e-3) & (d < depth_ref)
        if int(keep.sum()) < 3:
            return None
        hull = _hull(np.stack([u[keep], v[keep]], axis=1))
    else:                                                    # sphere: its circle seen from the camera
        c = np.asarray(shape["centre"], float)
        r = float(shape["r"])
        _, _, dc = _to_image(c[None, :], cam_pos, cam_R, fovy_deg, width, height)
        if not (dc[0] > r + 1e-3 and dc[0] - r < depth_ref):
            return None
        axis = np.asarray(cam_R, float)[:, 2]               # the camera looks along -z of its frame
        e1 = np.cross(axis, [0.0, 0.0, 1.0])
        if np.linalg.norm(e1) < 1e-9:
            e1 = np.cross(axis, [0.0, 1.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(axis, e1)
        ang = np.linspace(0.0, 2.0 * math.pi, _CIRCLE_PTS, endpoint=False)
        ring = c[None, :] + r * (np.cos(ang)[:, None] * e1[None, :] + np.sin(ang)[:, None] * e2[None, :])
        u, v, d = _to_image(ring, cam_pos, cam_R, fovy_deg, width, height)
        if not np.all(np.isfinite(u)):
            return None
        hull = _hull(np.stack([u, v], axis=1))
    return hull if len(hull) >= 3 else None


def outline_polygon(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, n_rim=48):
    """The expected outline of the beaker (convex hull of the projected rim circles, unclipped), and the depth of its axis at mid-height; None when
    a rim point is not in front of the camera."""
    ang = np.linspace(0.0, 2.0 * math.pi, int(n_rim), endpoint=False)
    ring = np.stack([float(r) * np.cos(ang), float(r) * np.sin(ang), np.zeros_like(ang)], axis=1)
    base = np.array([float(base_xy[0]), float(base_xy[1]), float(surface_z)])
    pts = np.concatenate([ring, ring + np.array([0.0, 0.0, float(h)])]) + base
    u, v, d = _to_image(pts, cam_pos, cam_R, fovy_deg, width, height)
    if np.any(d <= 1e-3):
        return None
    mid = base + np.array([0.0, 0.0, 0.5 * float(h)])
    _, _, dm = _to_image(mid[None, :], cam_pos, cam_R, fovy_deg, width, height)
    return _hull(np.stack([u, v], axis=1)), float(dm[0])


def _area(poly):
    if len(poly) < 3:
        return 0.0
    a = np.asarray(poly, float)
    return 0.5 * float(np.sum(a[:, 0] * np.roll(a[:, 1], -1) - np.roll(a[:, 0], -1) * a[:, 1]))


def _clip_half_plane(poly, axis, sign, limit):
    """The polygon part with sign * (p[axis] - limit) >= 0."""
    out = []
    for i, p in enumerate(poly):
        q = poly[i - 1]
        p_in, q_in = sign * (p[axis] - limit) >= 0.0, sign * (q[axis] - limit) >= 0.0
        if p_in != q_in:
            t = (limit - q[axis]) / (p[axis] - q[axis])
            out.append((q[0] + t * (p[0] - q[0]), q[1] + t * (p[1] - q[1])))
        if p_in:
            out.append(p)
    return out


def clip_convex(subject, clip):
    """Sutherland-Hodgman: the convex polygon `subject` cut to the convex polygon `clip` (both counter-clockwise by _hull's convention; the sign of the
    area is used, so the orientation does not matter). [] when they do not overlap."""
    orient = 1.0 if _area(clip) >= 0.0 else -1.0
    out = list(subject)
    for i in range(len(clip)):
        a, b = clip[i - 1], clip[i]
        nxt = []
        for j, p in enumerate(out):
            q = out[j - 1]
            sp = orient * ((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]))
            sq = orient * ((b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0]))
            if (sp >= 0.0) != (sq >= 0.0):
                t = sq / (sq - sp)
                nxt.append((q[0] + t * (p[0] - q[0]), q[1] + t * (p[1] - q[1])))
            if sp >= 0.0:
                nxt.append(p)
        out = nxt
        if not out:
            return []
    return out


def predict(shapes, base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, edge_band_px):
    """Predicted partial occlusion of the beaker at base_xy by the known shapes.

    Returns a dict: hidden [left, top, right, bottom] (bool: a known occluder overlaps the expected outline within edge_band_px of that edge's extreme),
    cut_px (half of the larger covered strip, px, the M901 bound; 0 without overlap), covered_frac (the overlapped share of the outline's area), n (how
    many shapes overlap). No overlap, or no outline: all False, zeros."""
    none = dict(hidden=[False] * 4, cut_px=0.0, covered_frac=0.0, n=0)
    o = outline_polygon(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r)
    if o is None or not shapes:
        return none
    outline, depth_ref = o
    a_out = abs(_area(outline))
    if a_out <= 0.0:
        return none
    us = [p[0] for p in outline]
    vs = [p[1] for p in outline]
    u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
    m = float(edge_band_px)
    bands = [_clip_half_plane(outline, 0, -1.0, u0 + m), _clip_half_plane(outline, 1, -1.0, v0 + m),          # left, top: u <= u0 + m, v <= v0 + m
             _clip_half_plane(outline, 0, 1.0, u1 - m), _clip_half_plane(outline, 1, 1.0, v1 - m)]            # right, bottom
    hidden = [False] * 4
    lost = [0.0] * 4
    covered = 0.0
    n = 0
    for s in shapes:
        if _top_z(s) <= float(surface_z) + _SUPPORT_EPS_M:
            continue                                         # the support surface and anything not above it cannot hide a beaker standing on it
        poly = shape_polygon(s, cam_pos, cam_R, fovy_deg, width, height, depth_ref)
        if poly is None:
            continue
        ov = clip_convex(outline, poly)
        a = abs(_area(ov))
        if a <= _AREA_EPS_PX2:
            continue
        n += 1
        covered = max(covered, a)
        ou = [p[0] for p in ov]
        ov_v = [p[1] for p in ov]
        for k in range(4):
            if len(bands[k]) >= 3 and abs(_area(clip_convex(bands[k], poly))) > _AREA_EPS_PX2:
                hidden[k] = True
                lost[k] = max(lost[k], (max(ou) - u0) if k == 0 else (max(ov_v) - v0) if k == 1 else (u1 - min(ou)) if k == 2 else (v1 - min(ov_v)))
    cut = 0.5 * max(max(lost[0], lost[2]), max(lost[1], lost[3]))
    return dict(hidden=hidden, cut_px=float(cut), covered_frac=float(covered / a_out), n=n)
