"""Visible-feature positioning: live occlusion correction for a beaker box (Step 3b, David, Dec 20; rows M983 to M985; PROVISIONAL, sim NOT run).

Why. Something in front of the object (an arm) can cut its detection box short. The box centre then moves, and the position taken from the centre is
biased. The old path (src/perception/source.py _sighting) keeps the centre and widens the sd with the occlusion term (occlusion_coef, row M901).
This module instead uses the parts of the box that are still clearly visible: when one dimension of the box is cut short and the other is not,
the edges of the uncut dimension have a known place on the object, and the position is fitted to them.

  - a VERTICAL cut (the height of the box short by more than visible_feature_tol_px, the width not cut): the LEFT and RIGHT edges are used
    (the silhouette's two sides; the width gives the range and the centre the across position);
  - a sideways cut (the width short, the height not): NOT used. The top and bottom edges fix the range but not the across position, which is
    the error a sideways cut causes, and the box does not say which side is cut (a limit, PROVISIONAL; the old path is kept, the sd widened);
  - both dimensions cut, neither cut, or a dimension that touches the image edge (clipped, so its size says nothing): no feature.

The detector gives only a box (no mask; src/perception/detector.py), so the box edges stand in for the object's parts. The model of the box is the
rim model of src/perception/locator.py (expected_box_px), here unclipped, so that its edges can be compared with the seen edges.

The fit: the base position (x, y, on the support surface) that makes the model's edges match the seen edges, Levenberg-Marquardt from the centre
estimate, with a numeric Jacobian. A step that moves the base more than visible_feature_max_shift_m is refused (the old path is kept).

Sigma: the detection's pixel sd (sigma_px for the position, offset_sigma_px for the floor) through the Jacobian, (J^T J)^-1 sigma^2, the largest
axis taken (conservative), with the box-centre bias term of the old path (row M710, locator.locate) in quadrature. Simplification (PROVISIONAL): the
detection's error is a shift of the whole box, so the edges are correlated; the independent-pixel formula is used anyway, as the old path does.

No world truth: only the camera pose the source already reads (fr.cam_pos, fr.cam_R), the box, the catalogue height and radius, and the start
estimate from the centre.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.perception.locator import locate

LM_MAX_ITER = 30            # count: Levenberg-Marquardt iterations at most (a numerical limit, not a decided value)
LM_STEP_TOL_M = 1.0e-7      # m: a step this small ends the fit (numerical, not a decided value)
LM_EPS_M = 1.0e-5           # m: the numeric Jacobian's step (numerical, not a decided value)


@dataclass
class VisibleFix:
    """The position from the visible features of one detection (see visible_fix)."""
    pos: np.ndarray             # (3,) base position, world frame: (x, y) fitted, z the support surface
    sigma_m: float              # m: the position sd (pixel part and bias part, in quadrature)
    floor_m: float              # m: the steady-offset part (the fusion's floor), same formula with offset_sigma_px
    dimension: str              # "width": the left and right edges were used (a vertical cut); the only value so far
    shift_m: float              # m: how far the fit moved the base from the centre estimate


def model_edges(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, n_rim=48):
    """The unclipped box (u0, v0, u1, v1), pixels, of an upright cylinder of radius r and height h standing at base_xy on the plane surface_z.
    The same rim model as locator.expected_box_px (the bounding box of the projected rim points). None when a rim point is not in front of the camera."""
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    ang = np.linspace(0.0, 2.0 * math.pi, int(n_rim), endpoint=False)
    ring = np.stack([float(r) * np.cos(ang), float(r) * np.sin(ang), np.zeros_like(ang)], axis=1)
    base = np.array([float(base_xy[0]), float(base_xy[1]), float(surface_z)])
    pts = np.concatenate([ring, ring + np.array([0.0, 0.0, float(h)])]) + base
    rel = (pts - np.asarray(cam_pos, dtype=float)) @ np.asarray(cam_R, dtype=float)
    depth = -rel[:, 2]
    if np.any(depth <= 1e-6):
        return None
    u = width / 2.0 + f * rel[:, 0] / depth
    v = height / 2.0 - f * rel[:, 1] / depth
    return np.array([float(u.min()), float(v.min()), float(u.max()), float(v.max())])


def _project(p, cam):
    """Pixel (u, v) of a world point for cam = (cam_pos, cam_R, fovy, width, height); None when it is not in front of the camera."""
    cam_pos, cam_R, fovy, width, height = cam
    rel = (np.asarray(p, float) - cam_pos) @ cam_R
    if -rel[2] <= 1e-6:
        return None
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy)) / 2.0)
    return width / 2.0 + f * rel[0] / -rel[2], height / 2.0 - f * rel[1] / -rel[2]


def _residuals(base_xy, idx, seen, surface_z, cam, h, r):
    """seen minus model for the edges idx (u0, v0, u1, v1 indices); None when the model is not defined there."""
    cam_pos, cam_R, fovy, width, height = cam
    e = model_edges(base_xy, surface_z, cam_pos, cam_R, fovy, width, height, h, r)
    if e is None:
        return None
    return np.array([seen[k] - e[k] for k in idx], dtype=float)


def _jacobian(base_xy, idx, seen, surface_z, cam, h, r, res0):
    """d residual / d (x, y) by forward differences (LM_EPS_M); None when a shifted model is not defined."""
    cols = []
    for d in (np.array([LM_EPS_M, 0.0]), np.array([0.0, LM_EPS_M])):
        rp = _residuals(np.asarray(base_xy, float) + d, idx, seen, surface_z, cam, h, r)
        if rp is None:
            return None
        cols.append((rp - res0) / LM_EPS_M)
    return np.stack(cols, axis=1)


def visible_fix(box, sigma_px, offset_sigma_px, cam_pos, cam_R, fovy_deg, width, height, surface_z, h, r, bias_coef, start_xy,
                tol_px, max_shift_m):
    """The position fitted to the clearly visible edges of one beaker box, or None (the caller keeps the old path).

    box: (u0, v0, u1, v1) of the detection, pixels. sigma_px, offset_sigma_px: the detection's pixel sd (total and steady-offset part).
    h, r: the catalogue height and radius (m). surface_z: the support surface (m). bias_coef: the old path's box-centre coefficient (row M710).
    start_xy: the centre estimate's base (x, y), m. tol_px: the shortfall (px) that counts as a cut. max_shift_m: the largest move (m) the fit may make.
    """
    if not (float(h) > 0.0 and float(r) > 0.0):
        return None
    cam = (np.asarray(cam_pos, float), np.asarray(cam_R, float), float(fovy_deg), float(width), float(height))
    start = np.asarray(start_xy, float)
    e0 = model_edges(start, surface_z, *cam[:2], cam[2], cam[3], cam[4], h, r)
    if e0 is None:
        return None
    u0, v0, u1, v1 = (float(x) for x in box)
    clip_u = u0 <= 0.0 or u1 >= float(width)          # the box touches the left or right image edge: its width says nothing
    clip_v = v0 <= 0.0 or v1 >= float(height)
    cut_w = (not clip_u) and ((e0[2] - e0[0]) - (u1 - u0)) > float(tol_px)
    cut_h = (not clip_v) and ((e0[3] - e0[1]) - (v1 - v0)) > float(tol_px)
    ok_w = (not clip_u) and not cut_w
    ok_h = (not clip_v) and not cut_h
    if cut_h and ok_w:
        idx, dimension = (0, 2), "width"           # vertical cut: the left and right edges (the sideways cut is not used, see the module docstring)
    else:
        return None
    seen = np.array([u0, v0, u1, v1], dtype=float)
    base = start.copy()
    lam = 1e-6                                   # damping (numerical): keeps the step finite when one direction is weakly seen
    res = _residuals(base, idx, seen, surface_z, cam, h, r)
    if res is None:
        return None
    cost = float(res @ res)
    jac = None
    for _ in range(LM_MAX_ITER):
        jac = _jacobian(base, idx, seen, surface_z, cam, h, r, res)
        if jac is None:
            return None
        a = jac.T @ jac + lam * np.eye(2)
        delta = -np.linalg.solve(a, jac.T @ res)
        cand = base + delta
        rc = _residuals(cand, idx, seen, surface_z, cam, h, r)
        if rc is not None and float(rc @ rc) < cost:
            base, res, cost = cand, rc, float(rc @ rc)
            lam = max(lam / 3.0, 1e-9)
            if float(np.linalg.norm(delta)) < LM_STEP_TOL_M:
                break
        else:
            lam *= 10.0
            if lam > 1e6:
                break
    shift = float(np.linalg.norm(base - start))
    if shift > float(max_shift_m):
        return None
    jac = _jacobian(base, idx, seen, surface_z, cam, h, r, _residuals(base, idx, seen, surface_z, cam, h, r))
    if jac is None:
        return None
    # Sigma: the old path's sigma for an unobstructed box at the fitted point (locate, no occlusion term). A box shift does not change the
    # widths, so the fit's own propagation would understate nothing but would be a different model; this keeps one convention (PROVISIONAL).
    mid = np.array([base[0], base[1], float(surface_z) + 0.5 * float(h)])
    uv = _project(mid, cam)
    if uv is None:
        return None
    fit_pos = locate(uv, float(sigma_px), cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), float(r), float(bias_coef))
    fit_floor = locate(uv, float(offset_sigma_px), cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), float(r), float(bias_coef))
    if fit_pos is None or fit_floor is None:
        return None
    sigma_m, floor_m = float(fit_pos[1]), float(fit_floor[1])
    return VisibleFix(pos=np.array([base[0], base[1], float(surface_z)]), sigma_m=sigma_m, floor_m=floor_m, dimension=dimension, shift_m=shift)
