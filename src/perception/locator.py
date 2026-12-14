"""3-D locator: an image point -> a position on a known surface (design plan section 18.3; row M478). Real code, kept when the real detector arrives.

Camera convention (MuJoCo): the camera looks along its own -z axis; its +x points to the right in the image and its +y points up.
cam_R is the 3x3 rotation whose columns are the camera's x, y and z axes in world coordinates (MuJoCo's cam_xmat as a 3x3).
Pixels: (u, v), u to the right and v down from the top-left corner; the image is width x height pixels and the
principal point is at (width/2, height/2). Pinhole model, square pixels:
    f = (height / 2) / tan(fovy / 2)          focal length in pixels; fovy = MuJoCo's VERTICAL field of view
    camera-frame ray  d_cam = ((u - width/2) / f, -(v - height/2) / f, -1)
    world ray         d = cam_R @ d_cam       (normalised to length 1)
The hit point is where the ray meets the plane z = surface_z; the ray must point down and the hit must be in front of the camera.

Uncertainty (derivation): an error of sigma_px pixels is an angle of sigma_px / f radians. At range R (camera to hit point)
the ray moves sideways by R * sigma_px / f. A ray that meets the plane at angle alpha (sin alpha = |d_z| for a unit ray)
moves its hit point along the plane by that sideways move divided by sin(alpha). So
    sigma_m = (R * sigma_px / f) / sin(alpha)
A grazing ray (small alpha) therefore gives a large position error, and a far object gives a large one, with nothing added by hand.
sin(alpha) is floored at GRAZING_SIN_FLOOR only to avoid a division by zero (a numerical guard, not a decided value).
"""

from __future__ import annotations

import math

import numpy as np

GRAZING_SIN_FLOOR = 1e-3    # numerical guard for sin(alpha) near 0; not a decided value


def locate(center_uv, sigma_px, cam_pos, cam_R, fovy_deg, width, height, surface_z):
    """Return (pos3, sigma_m, grazing_angle_rad) for an image point, or None if the ray does not hit the surface in front.

    pos3: the hit point (x, y, surface_z), metres, world frame.
    sigma_m: the position's sd along the surface, metres, from sigma_px (the total pixel sd of the detection).
    grazing_angle_rad: the angle between the ray and the surface, radians (pi/2 = looking straight down).
    """
    u, v = float(center_uv[0]), float(center_uv[1])
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    d_cam = np.array([(u - width / 2.0) / f, -(v - height / 2.0) / f, -1.0])
    d = np.asarray(cam_R, dtype=float) @ d_cam
    d = d / np.linalg.norm(d)
    if d[2] >= -1e-12:                       # level or pointing up: the ray never reaches the surface
        return None
    cam = np.asarray(cam_pos, dtype=float)
    t = (float(surface_z) - cam[2]) / d[2]   # distance along the unit ray (the range R)
    if t <= 0.0:                             # the surface is behind the camera
        return None
    pos = cam + t * d
    pos[2] = float(surface_z)
    sin_alpha = -d[2]                        # sin of the angle between the ray and the surface
    grazing = math.asin(min(1.0, sin_alpha))
    sigma_m = (t * float(sigma_px) / f) / max(sin_alpha, GRAZING_SIN_FLOOR)
    return pos, sigma_m, grazing
