"""Visible-feature positioning: live occlusion correction for a beaker box (Step 3b, David, Dec 20; rows M983 to M985; M986 replaces the rule of M983 and M985; PROVISIONAL, sim NOT run).

The decision (David, Dec 20): use any part of the object that is clearly visible and whose place on the object is known from the catalogue to work back to the
object's centre, using the known bench height. An edge cut off by the image border counts as hidden on that side, just like an edge hidden by an object in
front. If no feature can be used, leave the position as it is and widen the uncertainty.

What it does (M986). The detector gives only a box (no mask; src/perception/detector.py), so the box's four edges (left, top, right, bottom) are the features:
the catalogue shape (an upright cylinder, height h, radius r) standing at the base (x, y) on the support surface has a known box, the bounding box of its two
projected rim circles (model_edges). The position is the (x, y) whose model box matches the clearly visible edges:
  - an edge is HIDDEN BY THE IMAGE BORDER when the seen edge is within visible_feature_tol_px of the border, or when the model's edge (at the current position)
    lies outside the image. A noisy detector shifts the whole box, so the model test is needed as well as the seen one;
  - an edge hidden by something in front (an arm) is found by the fit: the edges are fitted together and the fit is accepted only when every edge it uses
    agrees with the model within visible_feature_tol_px; if not, the largest agreeing group of at least visible_feature_min_edges edges is searched for
    (all four, then every three; the edge that disagrees is the hidden one). A cut on ANY side is therefore used (top, bottom, left, right);
  - fewer than visible_feature_min_edges usable edges (or no group that agrees): None, the caller keeps the position of the box centre and widens the
    uncertainty (image_cut_px below, for the part cut off by the image border; the arm's part is the old occlusion term, row M901).
A box with no cut at all is fitted with its four edges (the model then agrees with the box centre convention, which has a pull along the line of sight, row M710).

Levenberg-Marquardt on the base (x, y) from the centre estimate, numeric Jacobian. A move longer than visible_feature_max_shift_m is refused (None).

Sigma: the detection's pixel sd (sigma_px for the position, offset_sigma_px for the floor) through locate() at the fitted point, with the box-centre bias
term of the old path (row M710). Simplification (PROVISIONAL): the same sigma as an uncut box, whatever number of edges was used. M710 (David, Dec 28): a box whose edge fit succeeded has no box-centre bias term; a round object keeps it.
With cfg (M997): the live covariance is the straight-line (linear) covariance of the fit (edge_covariance). The shifted-box covariance (M988) is used only when
PERCEPTION_CFG shifted_box_covariance is True (offline studies only).

No world truth: only the camera pose the source already reads (fr.cam_pos, fr.cam_R), the box, the catalogue height and radius, and the start estimate.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import numpy as np

from src.perception.locator import footprint_points, footprint_size, locate

LM_MAX_ITER = 30            # count: Levenberg-Marquardt iterations at most (a numerical limit, not a decided value)
LM_STEP_TOL_M = 1.0e-7      # m: a step this small ends the fit (numerical, not a decided value)
LM_EPS_M = 1.0e-5           # m: the numeric Jacobian's step (numerical, not a decided value)
EDGE_NAMES = ("left", "top", "right", "bottom")      # the order of a box (u0, v0, u1, v1)


@dataclass
class VisibleFix:
    """The position from the visible features of one detection (see visible_fix)."""
    pos: np.ndarray             # (3,) base position, world frame: (x, y) fitted, z the support surface
    sigma_m: float              # m: the position sd (pixel part and bias part, in quadrature)
    floor_m: float              # m: the steady-offset part (the fusion's floor), same formula with offset_sigma_px
    edges: tuple                # the edges the fit used, of ("left", "top", "right", "bottom")
    shift_m: float              # m: how far the fit moved the base from the centre estimate
    cov: object = None          # (2, 2) m^2: the position covariance from the edges used (M987, M997: the straight-line covariance of the fit by default; the shifted-box spread of M988 only when shifted_box_covariance is on; plus the M710 term along the line of sight); None when visible_fix was called without cfg
    bias_m: float = 0.0         # m: the box-centre bias term (M710) that is inside cov, along los (0 without cfg)
    los: object = None          # (2,) unit vector, camera to base, horizontal: the line of sight
    mean_shift: object = None   # (2,) m: the mean of the shifted-box fits minus the fit itself (M988; offline use only, M997: zeros when the linear covariance was used)
    n_fits: int = 0             # count: extra fits the covariance took (M988); 0 when the linear covariance was used (the default, M997)


def model_edges(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, n_rim=48):
    """The unclipped box (u0, v0, u1, v1), pixels, of an upright object of height h standing at base_xy on the plane surface_z: a cylinder of radius r,
    or (row M1075) a box whose footprint r is the tuple (hx, hy), square to the bench (locator.footprint_points).
    The same rim model as locator.expected_box_px (the bounding box of the projected rim points). None when a rim point is not in front of the camera."""
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    ring = footprint_points(r, n_rim)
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


def _hull(points):
    """Convex hull of 2-D points (Andrew's monotone chain), counter-clockwise, as a list of (u, v)."""
    pts = sorted(set((float(a), float(b)) for a, b in points))
    if len(pts) < 3:
        return pts

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and (out[-1][0] - out[-2][0]) * (p[1] - out[-2][1]) - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0]) <= 0.0:
                out.pop()
            out.append(p)
        return out
    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def _clip_polygon(poly, width, height):
    """Sutherland-Hodgman: the convex polygon cut to the image rectangle [0, width] x [0, height]."""
    sides = ((0, 1.0, 0.0), (0, -1.0, float(width)), (1, 1.0, 0.0), (1, -1.0, float(height)))      # (axis, sign, limit): keep sign * (p[axis] - limit) >= 0
    for axis, sign, limit in sides:
        out = []
        for i, p in enumerate(poly):
            q = poly[i - 1]
            p_in, q_in = sign * (p[axis] - limit) >= 0.0, sign * (q[axis] - limit) >= 0.0
            if p_in != q_in:
                t = (limit - q[axis]) / (p[axis] - q[axis])
                out.append((q[0] + t * (p[0] - q[0]), q[1] + t * (p[1] - q[1])))
            if p_in:
                out.append(p)
        poly = out
        if not poly:
            return []
    return poly


def visible_box(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, n_rim=48):
    """The box the image can show of the catalogue cylinder: the bounding box of its silhouette (the hull of the two projected rim circles) cut to the image.
    Where the cylinder is inside the image this is model_edges exactly. Where the image border cuts it, the box's other edges follow the cut silhouette: a top
    cut that takes away the widest part of the rim also narrows the box (by 4 to 6 px for a small, far beaker), which the unclipped box does not say
    (M986). None when a rim point is not in front of the camera, or nothing of the cylinder is in the image."""
    e = model_edges(base_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r, n_rim)
    if e is None:
        return None
    if e[0] >= 0.0 and e[1] >= 0.0 and e[2] <= float(width) and e[3] <= float(height):
        return e
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    ring = footprint_points(r, n_rim)
    base = np.array([float(base_xy[0]), float(base_xy[1]), float(surface_z)])
    pts = np.concatenate([ring, ring + np.array([0.0, 0.0, float(h)])]) + base
    rel = (pts - np.asarray(cam_pos, dtype=float)) @ np.asarray(cam_R, dtype=float)
    depth = -rel[:, 2]
    uv = np.stack([width / 2.0 + f * rel[:, 0] / depth, height / 2.0 - f * rel[:, 1] / depth], axis=1)
    poly = _clip_polygon(_hull(uv), width, height)
    if len(poly) < 3:
        return None
    a = np.array(poly)
    return np.array([float(a[:, 0].min()), float(a[:, 1].min()), float(a[:, 0].max()), float(a[:, 1].max())])


def _residuals(base_xy, idx, seen, surface_z, cam, h, r):
    """seen minus model for the edges idx (u0, v0, u1, v1 indices); the model is the visible box (cut to the image); None when it is not defined there."""
    cam_pos, cam_R, fovy, width, height = cam
    e = visible_box(base_xy, surface_z, cam_pos, cam_R, fovy, width, height, h, r)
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


def _hidden_by_border(seen, e, tol_px, width, height):
    """[left, top, right, bottom] flags: the edge is cut off by the image border. seen: the detection's box; e: the model's unclipped box at the current position."""
    return [seen[0] <= tol_px or e[0] < 0.0, seen[1] <= tol_px or e[1] < 0.0,
            seen[2] >= float(width) - tol_px or e[2] > float(width), seen[3] >= float(height) - tol_px or e[3] > float(height)]


def _on_border(seen, tol_px, width, height):
    """[left, top, right, bottom] flags (M988): the seen edge lies on the image border (within tol_px). The detector's box never leaves the image."""
    return [seen[0] <= tol_px, seen[1] <= tol_px, seen[2] >= float(width) - tol_px, seen[3] >= float(height) - tol_px]


def image_cut_px(start_xy, cam_pos, cam_R, fovy_deg, width, height, surface_z, h, r):
    """How far the image border cuts the beaker's box, as the centre-shift bound the old occlusion term uses (row M901, M986): half the larger of the
    width and height the model box loses past the border (a lost strip of d px moves the box centre by at most d / 2). 0 when the whole model box is in the
    image, or when it is not defined. The caller multiplies it by occlusion_coef (the same widening as an arm's cut: 0.577 x this, in pixels of sd)."""
    e = model_edges(start_xy, surface_z, cam_pos, cam_R, fovy_deg, width, height, h, r)
    if e is None:
        return 0.0
    lost_w = max(0.0, -e[0]) + max(0.0, e[2] - float(width))
    lost_h = max(0.0, -e[1]) + max(0.0, e[3] - float(height))
    return 0.5 * max(lost_w, lost_h)


def _fit(start, idx, seen, surface_z, cam, h, r):
    """Levenberg-Marquardt from start on the edges idx. Returns (base, residuals), or None when the model is not defined along the way."""
    base = np.asarray(start, float).copy()
    lam = 1e-6                                   # damping (numerical): keeps the step finite when one direction is weakly seen
    res = _residuals(base, idx, seen, surface_z, cam, h, r)
    if res is None:
        return None
    cost = float(res @ res)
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
    return base, res


def _agreeing_fit(start, usable, seen, surface_z, cam, h, r, tol_px, min_edges):
    """The fit on the largest group of the usable edges that all agree with the model within tol_px (all of them, then every group one smaller, down to
    min_edges). tol_px: one number, or one per edge (left, top, right, bottom). Among the groups of one size that agree, the one whose edges are
    nearest their tolerances. (group, base), or None when no group agrees."""
    tol = np.broadcast_to(np.asarray(tol_px, float), (4,))
    for size in range(len(usable), int(min_edges) - 1, -1):
        best = None
        for group in itertools.combinations(usable, size):
            out = _fit(start, group, seen, surface_z, cam, h, r)
            if out is None:
                continue
            worst = float(np.max(np.abs(out[1]) / tol[list(group)]))
            if worst <= 1.0 and (best is None or worst < best[0]):
                best = (worst, group, out[0])
        if best is not None:
            return best[1], best[2]
    return None


def edge_covariance(base, used, seen, surface_z, cam, h, r, edge_sd_px, corr, raster_px):
    """The 2-D covariance (m^2, world x y) of the fitted position from the box edges actually used (M987, David Dec 20 D2).
    The edge errors: R = edge_sd_px^2 x corr + raster_px^2 x I over the used edges (corr: the measured correlation of the edge errors; the stand-in moves
    the whole box, so left-right and top-bottom are fully correlated), J: the sensitivity of each used edge (px) to the position (numeric, at the fit).
    The fit is an unweighted least squares, so the covariance is the sandwich A R A^T with A = (J^T J)^-1 J^T. (With weights R^-1 it is (J^T R^-1 J)^-1,
    the same formula as David's; the measured R is singular without the raster term, so the sandwich of the estimator actually used is built.)
    None when the used edges do not fix both coordinates."""
    jac = _jacobian(base, used, seen, surface_z, cam, h, r, _residuals(base, used, seen, surface_z, cam, h, r))
    if jac is None:
        return None
    jtj = jac.T @ jac
    if abs(np.linalg.det(jtj)) < 1e-12 * max(float(np.trace(jtj)) ** 2, 1e-30):
        return None
    idx = list(used)
    rmat = float(edge_sd_px) ** 2 * np.asarray(corr, float)[np.ix_(idx, idx)] + float(raster_px) ** 2 * np.eye(len(idx))
    a = np.linalg.solve(jtj, jac.T)
    return a @ rmat @ a.T


def shifted_box_covariance(base, used, seen, surface_z, cam, h, r, edge_cov, raster_px):
    """The 2-D covariance (m^2, world x y) of the position by shifted boxes (unscented transform, M988, David Dec 21 D): the same fit is rerun on boxes whose
    used edges are moved along the principal directions of the per-look edge covariance (edge_cov, 4 x 4 px^2, restricted to the used edges, plus
    raster_px^2 on each), and the covariance is the spread of the fitted positions. 2n sigma points for n used edges (n up to 4), equal weights 1/(2n),
    centre weight 0 (alpha 1, kappa 0, beta 0: the spread is exact for a linear fit, and the centre point needs no fit). Each fit starts from `base`
    and uses exactly the edges in `used` (no agreement test). Returns (cov, mean_shift, n_fits): mean_shift is the mean of the fits minus base.
    None when a fit fails (the caller then uses the linear covariance)."""
    idx = list(used)
    n = len(idx)
    rmat = np.asarray(edge_cov, float)[np.ix_(idx, idx)] + float(raster_px) ** 2 * np.eye(n)
    lam, vec = np.linalg.eigh(rmat)
    pts = []
    for j in range(n):
        step = math.sqrt(n * max(float(lam[j]), 0.0)) * vec[:, j]
        for sign in (1.0, -1.0):
            shifted = np.array(seen, float)
            for a, k in enumerate(idx):
                shifted[k] += sign * step[a]
            out = _fit(base, idx, shifted, surface_z, cam, h, r)
            if out is None:
                return None
            pts.append(out[0])
    pts = np.array(pts)
    mean = pts.mean(axis=0)
    dev = pts - mean
    return dev.T @ dev / len(pts), mean - np.asarray(base, float), len(pts)


def visible_fix(box, sigma_px, offset_sigma_px, cam_pos, cam_R, fovy_deg, width, height, surface_z, h, r, bias_coef, start_xy,
                tol_px, max_shift_m, min_edges=3, cfg=None, edge_cov=None, edge_cov_floor=None, hidden_extra=None, occ_px=0.0):
    """The position fitted to the clearly visible edges of one beaker box, or None (the caller keeps the box-centre position and widens the sd).

    box: (u0, v0, u1, v1) of the detection, pixels. sigma_px, offset_sigma_px: the detection's pixel sd (total and steady-offset part).
    h, r: the catalogue height (m) and footprint: a cylinder's radius (m), or a box's (hx, hy) half sizes (m, square to the bench; row M1075).
    surface_z: the support surface (m). bias_coef: the old path's box-centre coefficient (row M710).
    start_xy: the centre estimate's base (x, y), m. tol_px: px, how far an edge may differ from the model and still count as seen, and how near the image
    border an edge counts as cut off by it (visible_feature_tol_px, PROVISIONAL). max_shift_m: the largest move (m) the fit may make.
    min_edges: the fewest edges a fit may use (3: one more than the two unknowns, so that one edge's disagreement shows; visible_feature_min_edges).
    cfg (PERCEPTION_CFG, M987): when given, (D1) an edge agrees when its residual is within the larger of tol_px and visible_feature_edge_tol_frac x the
    model box's longer side (per edge: the measured post-fit jitter of that edge scales with the box), and an edge counts as cut off by the image border
    when the seen edge is within visible_feature_border_sigmas x the detection's per-look sd of the border; (D2) the sd and the floor come from the
    covariance of the edges used (plus the box-centre bias term of M710 along the line of sight), sigma_m = the larger axis of its ellipse, and the
    covariance is returned in VisibleFix.cov. The covariance is the straight-line (linear) one of edge_covariance by default (M997); the shifted-box
    covariance (shifted_box_covariance, M988) is used only when cfg["shifted_box_covariance"] is True (offline studies only). An edge counts as cut off
    by the image border only when the seen edge is within visible_feature_border_tol_px of the border (M988). edge_cov, edge_cov_floor: the detection's per-look and steady 4 x 4 edge covariances (px^2; None:
    sigma_px^2 and offset_sigma_px^2 times visible_feature_edge_corr). hidden_extra: [left, top, right, bottom] edges a known occluder overlaps (M989; they count
    as hidden like the border's); occ_px: the pixel sd the predicted occlusion adds (occlusion_coef x cut_px, the M901 rule), widening the covariance along the
    line of sight and across it as locate() does. Without cfg: the single tolerance tol_px, and the old path's sigma at the fitted point. M710 (David, Dec 28): for a box (r a (hx, hy) tuple or list) whose edge fit succeeded, the box-centre bias term is dropped in both the covariance and the sigma, while a round object keeps it and a failed fit keeps it in the box-centre locate.
    """
    if not (float(h) > 0.0 and footprint_size(r) > 0.0):
        return None
    cam = (np.asarray(cam_pos, float), np.asarray(cam_R, float), float(fovy_deg), float(width), float(height))
    start = np.asarray(start_xy, float)
    seen = np.array([float(x) for x in box], dtype=float)
    box_shaped = isinstance(r, (tuple, list))     # a box's footprint (hx, hy), not a round object's radius (the M710 rule below)
    base, used = start.copy(), None
    for _ in range(3):                           # the hidden edges are decided at the current position, and again at the fitted one
        e = model_edges(base, surface_z, *cam[:2], cam[2], cam[3], cam[4], h, r)
        if e is None:
            return None
        if cfg is None:
            tol_edges, margin = float(tol_px), float(tol_px)
        else:
            longer = max(float(e[2] - e[0]), float(e[3] - e[1]))
            tol_edges = np.maximum(float(tol_px), np.asarray(cfg["visible_feature_edge_tol_frac"], float) * longer)
            margin = float(cfg["visible_feature_border_tol_px"])
        hidden = _hidden_by_border(seen, e, margin, width, height) if cfg is None else _on_border(seen, margin, width, height)
        if cfg is not None and hidden_extra is not None:
            hidden = [bool(a) or bool(b) for a, b in zip(hidden, hidden_extra)]        # M989: an edge a known occluder overlaps counts as hidden
        usable = [k for k in range(4) if not hidden[k]]
        if len(usable) < int(min_edges):
            return None
        out = _agreeing_fit(base, usable, seen, surface_z, cam, h, r, tol_edges, min_edges)
        if out is None:
            return None
        new_used, base = out
        if new_used == used:
            break
        used = new_used
    shift = float(np.linalg.norm(base - start))
    if shift > float(max_shift_m):
        return None
    if cfg is not None:
        # D2 (M987, M988): the covariance of the edges actually used, by shifted boxes; M710's box-centre term is added along the line of sight (restored, M988).
        raster = float(cfg["visible_feature_raster_px"])
        corr = np.asarray(cfg["visible_feature_edge_corr"], float)
        ec = np.asarray(edge_cov, float) if edge_cov is not None else float(sigma_px) ** 2 * corr
        ef = np.asarray(edge_cov_floor, float) if edge_cov_floor is not None else float(offset_sigma_px) ** 2 * corr
        mid = np.array([base[0], base[1], float(surface_z) + 0.5 * float(h)])
        uv_mid = _project(mid, cam)
        bias_hit = None if uv_mid is None else locate(uv_mid, 0.0, cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), r, float(bias_coef))
        # M710 (David, Dec 28): a box whose edge fit succeeded has no box-centre term (the four edges already remove the pull); a round object keeps it. The fit's failure keeps the term in the box-centre locate.
        bias_m = 0.0 if (bias_hit is None or box_shaped) else float(bias_hit[1])
        los = np.asarray(base, float) - cam[0][:2]
        los = los / max(float(np.linalg.norm(los)), 1e-12)
        use_shifted = bool(cfg.get("shifted_box_covariance", False))         # M997: the shifted-box covariance only when the switch is on (default off)
        ut = shifted_box_covariance(base, used, seen, surface_z, cam, h, r, ec, raster) if use_shifted else None
        ut_floor = shifted_box_covariance(base, used, seen, surface_z, cam, h, r, ef, raster) if use_shifted else None
        n_fits = 0 if ut is None or ut_floor is None else ut[2] + ut_floor[2]
        if ut is not None and ut_floor is not None:
            cov, mean_shift, cov_floor = ut[0], ut[1], ut_floor[0]
        else:
            mean_shift = np.zeros(2)
            cov = edge_covariance(base, used, seen, surface_z, cam, h, r, 1.0, ec, raster)
            cov_floor = edge_covariance(base, used, seen, surface_z, cam, h, r, 1.0, ef, raster)
        if cov is not None and cov_floor is not None:
            cov = cov + bias_m ** 2 * np.outer(los, los)
            cov_floor = cov_floor + bias_m ** 2 * np.outer(los, los)
            if float(occ_px) > 0.0 and uv_mid is not None:
                occ_hit = locate(uv_mid, float(occ_px), cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), r, 0.0)
                if occ_hit is not None:
                    along = float(occ_hit[1])
                    across = along * math.sin(float(occ_hit[2]))
                    acr = np.array([-los[1], los[0]])
                    extra = along ** 2 * np.outer(los, los) + across ** 2 * np.outer(acr, acr)
                    cov = cov + extra
                    cov_floor = cov_floor + extra
            return VisibleFix(pos=np.array([base[0], base[1], float(surface_z)]), sigma_m=math.sqrt(float(np.linalg.eigvalsh(cov)[-1])),
                              floor_m=math.sqrt(float(np.linalg.eigvalsh(cov_floor)[-1])), edges=tuple(EDGE_NAMES[k] for k in used), shift_m=shift,
                              cov=cov, bias_m=bias_m, los=los, mean_shift=mean_shift, n_fits=n_fits)
    # Sigma: the old path's sigma for an unobstructed box at the fitted point (locate, no occlusion term). One convention (PROVISIONAL).
    mid = np.array([base[0], base[1], float(surface_z) + 0.5 * float(h)])
    uv = _project(mid, cam)
    if uv is None:
        return None
    fit_pos = locate(uv, float(sigma_px), cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), r, 0.0 if box_shaped else float(bias_coef))
    fit_floor = locate(uv, float(offset_sigma_px), cam[0], cam[1], cam[2], cam[3], cam[4], float(surface_z), float(h), r, 0.0 if box_shaped else float(bias_coef))
    if fit_pos is None or fit_floor is None:
        return None
    sigma_m, floor_m = float(fit_pos[1]), float(fit_floor[1])
    return VisibleFix(pos=np.array([base[0], base[1], float(surface_z)]), sigma_m=sigma_m, floor_m=floor_m,
                      edges=tuple(EDGE_NAMES[k] for k in used), shift_m=shift)
