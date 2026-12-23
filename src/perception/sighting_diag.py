"""SIGHTING DIAGNOSTIC (logging only): how much of the beaker the other objects hide, from the simulator's true geometry.

Used by camera_frames.py only when the sighting log is switched on (the --sighting-log run flag). It changes no robot behaviour and
no detector output. The inputs are the segmentation image, the clean (noise-free) depth image, the beaker's true base position and
the camera's true pose. Pure numpy; cv2 is imported inside the function.
"""

from __future__ import annotations

import numpy as np

from src.perception import known_occluders as ko


def truth_occlusion(seg, depth, beaker_geoms, support_geoms, geom_names, truth_base, cam_pos, cam_R, fovy_deg, width, height, h, r, band_px=1.84):
    """Pixels of the beaker's expected outline that a closer, non-beaker, non-support geom covers. Returns a dict, or None when the outline is not
    defined (a rim point is behind the camera).

    The dict: mask_px (outline pixels), occ_px (outline pixels covered by another geom), occ_edges (covered pixels in the left, top, right and
    bottom bands of width band_px), occ_geoms ({geom name: covered pixels}), outline ([u0, v0, u1, v1] of the expected outline).
    """
    import cv2

    o = ko.outline_polygon(truth_base[:2], truth_base[2], cam_pos, cam_R, fovy_deg, width, height, h, r)
    if o is None:
        return None
    poly, dref = o
    mask = np.zeros((height, width), np.uint8)
    cv2.fillPoly(mask, [np.round(np.array(poly)).astype(np.int32)], 1)
    gid = np.asarray(seg).astype(int)                      # geom id per pixel, -1 = no geom
    other = (gid >= 0) & ~np.isin(gid, list(set(beaker_geoms) | set(support_geoms))) & (depth < dref) & (depth > 0)
    occ = other & (mask == 1)
    us = [p[0] for p in poly]
    vs = [p[1] for p in poly]
    u0, u1, v0, v1 = min(us), max(us), min(vs), max(vs)
    uu, vv = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    bands = [uu <= u0 + band_px, vv <= v0 + band_px, uu >= u1 - band_px, vv >= v1 - band_px]      # left, top, right, bottom
    ids = {geom_names.get(int(g), str(int(g))): int((occ & (gid == g)).sum()) for g in np.unique(gid[occ])}
    return dict(mask_px=int(mask.sum()), occ_px=int(occ.sum()), occ_edges=[int((occ & b).sum()) for b in bands], occ_geoms=ids, outline=[u0, v0, u1, v1])
