"""Clear depth pixels (row M993, David Dec 21; PROVISIONAL, sim NOT run): the depth of an unsettled object is read only from pixels that no known occluder covers.

Two steps, both pure functions of the caller's inputs (nothing here reads the simulator):
  1. occluder_mask: paints the image area of every known occluder shape that is closer to the camera than the reference point (the shape's part in
     front of depth_ref, from known_occluders.shape_polygon). The result is a True/False image: True where a known occluder covers the pixel.
  2. clear_depth_samples: the depth values of the box's central part (the same central-part rule as depth_locator._median_depth), keeping only the
     pixels the mask does not cover, and only finite positive depths.
The depth locator then takes its median over these samples, so an arm or a fixture in front of the object does not set the depth.
"""

from __future__ import annotations

import math

import cv2
import numpy as np

from src.perception import known_occluders as ko


def occluder_mask(shapes, cam_pos, cam_R, fovy_deg, width, height, depth_ref):
    """Bool image (height, width): True at the pixels covered by any of the shapes' parts closer than depth_ref (m, along the optical axis).

    Each shape gives a convex image polygon (known_occluders.shape_polygon); a shape with no part in front (None) paints nothing. The polygon is
    filled with cv2.fillConvexPoly on a uint8 canvas, its corners rounded to whole pixels. The corners are clipped to +-1e6 px before the int32 cast
    so a shape very close to the camera cannot overflow the cast (a numerical guard, not a decided value); OpenCV clips the fill to the image itself.
    With no shapes the mask is all False.
    """
    canvas = np.zeros((int(height), int(width)), dtype=np.uint8)
    for shape in shapes:
        poly = ko.shape_polygon(shape, cam_pos, cam_R, fovy_deg, width, height, depth_ref)
        if poly is None:
            continue
        pts = np.clip(np.round(np.asarray(poly, dtype=float)), -1.0e6, 1.0e6).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillConvexPoly(canvas, pts, 1)
    return canvas.astype(bool)


def clear_depth_samples(depth, box, mask, center_frac):
    """1-D float array of the depth values (m) in the central part of box that no known occluder covers.

    depth: (height, width) planar depth image. box: (u0, v0, u1, v1) pixel rectangle of the detection. mask: the bool image from occluder_mask,
    or None for no masking. center_frac: the share of the box width and height that is the central part (depth_locator's rule: half-width
    = 0.5 * center_frac * box width, centred on the box centre, floor and ceil of the edges, clipped to the image). Only pixels where the mask is
    False and the depth is finite and > 0 are kept. An empty array when the central part is empty.
    """
    d = np.asarray(depth, dtype=float)
    img_h, img_w = d.shape[0], d.shape[1]
    u0, v0, u1, v1 = (float(x) for x in box)
    cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
    hw, hh = 0.5 * float(center_frac) * (u1 - u0), 0.5 * float(center_frac) * (v1 - v0)
    ua, ub = max(int(math.floor(cu - hw)), 0), min(int(math.ceil(cu + hw)), img_w)
    va, vb = max(int(math.floor(cv - hh)), 0), min(int(math.ceil(cv + hh)), img_h)
    if ub <= ua or vb <= va:
        return np.zeros(0)
    vals = d[va:vb, ua:ub]
    keep = np.isfinite(vals) & (vals > 0)
    if mask is not None:
        keep &= ~np.asarray(mask, dtype=bool)[va:vb, ua:ub]
    return vals[keep].ravel()
