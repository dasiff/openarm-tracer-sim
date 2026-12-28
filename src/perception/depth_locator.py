"""Depth locator for objects of UNKNOWN size or kind (design plan 18.12; decision row M772; rows M910 to M915). Pure numpy, no simulator.

LOCATOR: turns a box into a position.

A catalogue kind is located from its known height (src/perception/locator.py). An object with no catalogue entry has no height, so this module
uses the depth instead (M772: the sim's direct depth image with added noise; the helper add_depth_noise adds the noise to a clean image).

Method, per viewpoint (the only algorithm):
  1. depth = the median of the finite, positive depth values inside the CENTRAL part of the detection box (DEPTH_LOCATOR_CFG center_frac of the
     box width and height, centred on the box centre). The depth is planar (z-depth along the camera axis), like MuJoCo's depth render.
  2. Back-project the box-centre pixel at that depth: the front surface of the object, a world point. Camera convention as src/perception/locator.py
     (the camera looks along its own -z; cam_R columns are the camera's x, y, z axes in world; pinhole, f = (height/2) / tan(fovy/2)).
  3. Radius estimate = half the box's metric width (box width in pixels x depth / f / 2). Push the point back along the unit ray by it: the centre.
  4. sigma_i = sqrt(depth_sigma^2 + (radius_sigma_frac x radius)^2), depth_sigma = sigma_base_m + sigma_per_m x range (the ray length to the front point).
Fusion: only viewpoints that differ from every one already kept by the fusion's new-viewpoint test (turned more than redraw_angle_deg OR moved more
than redraw_move_m; the same test as src/perception/fusion.py _same_viewpoint) count; inverse-variance weighting of the 3-D points, sigma = 1/sqrt(sum 1/sigma_i^2).

LARGER UNCERTAINTY THAN THE CATALOGUE PATH (guaranteed by construction): each viewpoint's sigma_i is floored at what the catalogue path's
locate() would give for that viewpoint (the pixel term, at the support plane surface_z when given, with the box-centre bias term using the radius
estimate; without surface_z the lower bound range x sigma_px / f, which is the catalogue formula with sin(alpha) = 1). The catalogue fusion is the same
inverse-variance sum, and the sum is monotone in each sigma_i, so the fused depth sigma is never below the catalogue-equivalent fused sigma
(returned as sigma_catalogue_m). Not included: fusion.py's extra steady-offset floor floor_m / sqrt(n), which needs the split of the pixel error.

Disagreement: compare_with_catalogue flags when the horizontal (x, y) distance of the two estimates exceeds disagree_sd x sqrt(s1^2 + s2^2).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from src.perception.locator import locate
from src.task_config import DEPTH_LOCATOR_CFG, PERCEPTION_CFG


@dataclass
class Viewpoint:
    """One look at the object.

    cam_pos (3,), cam_R (3x3), fovy_deg, width, height: the camera, as in locator.locate.
    box: (u0, v0, u1, v1) pixel rectangle of the detection (u1 - u0 is the width).
    depth: (height, width) planar depth image in metres (NaN or <= 0 where nothing is seen), or None.
    depth_samples: alternative to depth: 1-D array of depth values already sampled inside the box (the central-part rule is then the caller's).
    sigma_px: the detection's pixel sd (Detection.sigma_px); used only for the catalogue-equivalent floor. None = 0 (no floor beyond the model).
    """
    cam_pos: np.ndarray
    cam_R: np.ndarray
    fovy_deg: float
    width: int
    height: int
    box: tuple
    depth: np.ndarray | None = None
    depth_samples: np.ndarray | None = None
    sigma_px: float | None = None


@dataclass
class DepthEstimate:
    pos3: np.ndarray            # fused centre estimate, world metres
    sigma_m: float              # fused sd (per axis; isotropic model), metres; never below sigma_catalogue_m
    sigma_catalogue_m: float    # the catalogue path's sigma for the same viewpoints (the floor)
    radius_m: float             # mean radius estimate of the kept viewpoints
    n_used: int                 # viewpoints fused
    n_input: int                # viewpoints given
    per_view: list              # (pos3, sigma_i) of each fused viewpoint


def depth_sigma(range_m, cfg=None):
    """Depth noise sd (m) at a range (m): sigma_base_m + sigma_per_m x range (row M911)."""
    cfg = cfg or DEPTH_LOCATOR_CFG
    return float(cfg["sigma_base_m"]) + float(cfg["sigma_per_m"]) * np.asarray(range_m, dtype=float)


def add_depth_noise(depth, rng, cfg=None):
    """A copy of a clean depth image (m) with the depth noise model added: Gaussian, sd = depth_sigma(depth), drawn from the seeded numpy
    Generator rng. NaN, inf and non-positive pixels (no surface) are left as they are. This is how the sim's direct depth image becomes the
    source (M772); the renderer is not called here."""
    d = np.array(depth, dtype=float)
    ok = np.isfinite(d) & (d > 0)
    noise = rng.normal(0.0, 1.0, d.shape) * depth_sigma(np.where(ok, d, 0.0), cfg)
    return np.where(ok, d + noise, d)


def _focal(vp):
    return 0.5 * float(vp.height) / math.tan(math.radians(float(vp.fovy_deg)) / 2.0)


def _forward(vp):
    return -np.asarray(vp.cam_R, dtype=float)[:, 2]


def new_viewpoints(viewpoints, pcfg=None):
    """Indices of the viewpoints kept: in order, one is dropped when it is within redraw_angle_deg AND redraw_move_m of an already kept one
    (the fusion's same-viewpoint test)."""
    pcfg = pcfg or PERCEPTION_CFG
    kept = []
    for i, vp in enumerate(viewpoints):
        fwd, cam = _forward(vp), np.asarray(vp.cam_pos, dtype=float)
        same = False
        for j in kept:
            fj, cj = _forward(viewpoints[j]), np.asarray(viewpoints[j].cam_pos, dtype=float)
            turn = math.degrees(math.acos(float(np.clip(np.dot(fwd, fj), -1.0, 1.0))))
            if turn <= float(pcfg["redraw_angle_deg"]) and float(np.linalg.norm(cam - cj)) <= float(pcfg["redraw_move_m"]):
                same = True
                break
        if not same:
            kept.append(i)
    return kept


def _median_depth(vp, cfg):
    """Median of the finite positive depths in the central part of the box, or None."""
    if vp.depth_samples is not None:
        vals = np.asarray(vp.depth_samples, dtype=float).ravel()
    else:
        u0, v0, u1, v1 = (float(x) for x in vp.box)
        cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
        hw, hh = 0.5 * float(cfg["center_frac"]) * (u1 - u0), 0.5 * float(cfg["center_frac"]) * (v1 - v0)
        ua, ub = max(int(math.floor(cu - hw)), 0), min(int(math.ceil(cu + hw)), int(vp.width))
        va, vb = max(int(math.floor(cv - hh)), 0), min(int(math.ceil(cv + hh)), int(vp.height))
        if ub <= ua or vb <= va:
            return None
        vals = np.asarray(vp.depth, dtype=float)[va:vb, ua:ub].ravel()
    vals = vals[np.isfinite(vals) & (vals > 0)]
    return float(np.median(vals)) if vals.size else None


def locate_one(vp, cfg=None, surface_z=None):
    """(pos3, sigma_i, sigma_floor_i, radius_m) for one viewpoint, or None when no depth is available in the box."""
    cfg = cfg or DEPTH_LOCATOR_CFG
    z = _median_depth(vp, cfg)
    if z is None:
        return None
    f = _focal(vp)
    u0, v0, u1, v1 = (float(x) for x in vp.box)
    uc, vc = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    d_cam = np.array([(uc - vp.width / 2.0) / f, -(vc - vp.height / 2.0) / f, -1.0])
    ray = np.asarray(vp.cam_R, dtype=float) @ d_cam            # world ray, z-component (camera axis) of length 1 along -z_cam
    rng_len = z * float(np.linalg.norm(ray))                   # range from the camera to the front point
    d = ray / np.linalg.norm(ray)
    cam = np.asarray(vp.cam_pos, dtype=float)
    front = cam + rng_len * d
    radius = 0.5 * (u1 - u0) * z / f                           # half the box's metric width (M913)
    pos = front + radius * d                                   # pushed back along the ray to the centre
    s_depth = float(depth_sigma(rng_len, cfg))
    s_i = math.hypot(s_depth, float(cfg["radius_sigma_frac"]) * radius)
    # catalogue-equivalent floor
    spx = float(vp.sigma_px or 0.0)
    floor = rng_len * spx / f                                  # lower bound: sin(alpha) = 1
    if surface_z is not None:
        hit = locate((uc, vc), spx, cam, vp.cam_R, vp.fovy_deg, vp.width, vp.height, float(surface_z), 0.0, radius, float(PERCEPTION_CFG["box_bias_coef"]))
        if hit is not None:
            floor = max(floor, float(hit[1]))
    return pos, max(s_i, floor), floor, radius


def estimate(viewpoints, cfg=None, pcfg=None, surface_z=None):
    """Fuse the viewpoints into a DepthEstimate, or None when no viewpoint has a usable depth.

    surface_z: optional support height (m); only sharpens the catalogue-equivalent floor (see the module docstring)."""
    cfg = cfg or DEPTH_LOCATOR_CFG
    kept = new_viewpoints(viewpoints, pcfg)
    rows = []
    for i in kept:
        r = locate_one(viewpoints[i], cfg, surface_z)
        if r is not None:
            rows.append(r)
    if not rows:
        return None
    pts = np.array([r[0] for r in rows])
    w = np.array([1.0 / r[1] ** 2 for r in rows])
    fused = (pts * w[:, None]).sum(axis=0) / w.sum()
    wf = np.array([1.0 / max(r[2], 1e-9) ** 2 for r in rows])
    return DepthEstimate(fused, 1.0 / math.sqrt(w.sum()), 1.0 / math.sqrt(wf.sum()), float(np.mean([r[3] for r in rows])),
                         len(rows), len(viewpoints), [(r[0], r[1]) for r in rows])


def compare_with_catalogue(depth_estimate, catalogue_estimate, catalogue_sigma_m=None, cfg=None):
    """Disagreement flag between the depth estimate and a catalogue-path estimate.

    depth_estimate: a DepthEstimate or (pos3, sigma). catalogue_estimate: (pos3, sigma) or pos3 with catalogue_sigma_m given.
    Returns (flag, distance_m, limit_m): flag True when the horizontal (x, y) distance exceeds disagree_sd x sqrt(s1^2 + s2^2)
    (2.45 = the 2-D 95 percent line, row M914)."""
    cfg = cfg or DEPTH_LOCATOR_CFG
    p1, s1 = (depth_estimate.pos3, depth_estimate.sigma_m) if isinstance(depth_estimate, DepthEstimate) else depth_estimate
    if catalogue_sigma_m is None:
        p2, s2 = catalogue_estimate
    else:
        p2, s2 = catalogue_estimate, catalogue_sigma_m
    dist = float(np.linalg.norm(np.asarray(p1, dtype=float)[:2] - np.asarray(p2, dtype=float)[:2]))
    limit = float(cfg["disagree_sd"]) * math.hypot(float(s1), float(s2))
    return dist > limit, dist, limit
