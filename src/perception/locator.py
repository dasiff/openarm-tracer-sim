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
This is the ALONG-the-line-of-sight part (a vertical pixel error moves the hit along the line of sight). A horizontal pixel error moves it
ACROSS the line of sight by R * sigma_px / f, i.e. sin(alpha) times the along part. sigma_m is the along part; the across part is
sigma_m * sin(alpha) (the fusion takes sigma_m as one number, so it is conservative across).

Box-centre bias (item 2b, row M710): the box centre of a round object is not exactly the projection of its axis: the top and bottom rims
differ in perspective, so the box centre is pulled ALONG the line of sight. A cylinder model (the beaker's radius, any height) gives a
pull of about BOX_BIAS_COEF x radius / R at grazing angles of 10 degrees and more (it changes sign near 35 degrees and is small at steep
views). It is treated as one more error in quadrature with the pixel part: sigma_along = sqrt(pixel_along^2 + (coef x radius / R)^2).
coef is PERCEPTION_CFG["box_bias_coef"] (PROVISIONAL); radius is the known object's radius (known_radius); both default to 0, which
gives back the pixel-only formula exactly.

Known objects (row M700, decided by David 2026-12-14): the box centre of an object of known height h is at its mid-height, so for a KNOWN
kind the ray is traced to the plane raised by h/2 above the support surface (surface_z + h/2), and the position is that hit point dropped
straight down by h/2: (x, y, surface_z). This is a 3-D change, not a pixel shift. The same raised plane gives the sigma (the range and the
angle are taken to the raised plane). An unknown kind passes object_height_m = 0 and keeps the support-plane ray exactly as before.
"""

from __future__ import annotations

import math

import numpy as np

from src.safety_filter.config import OBJECT_CATALOG

GRAZING_SIN_FLOOR = 1e-3    # numerical guard for sin(alpha) near 0; not a decided value


def known_height(kind):
    """The catalogue height (m) of a KNOWN object kind, or None for an unknown kind (row M700).

    Read from OBJECT_CATALOG (src/safety_filter/config.py): a cylinder's height is 2 x half_height_m, a box's is 2 x its z half size.
    The caller (src/perception/source.py) passes the result to locate() as object_height_m; locate() itself does no lookup.
    """
    spec = OBJECT_CATALOG.get(kind)
    if spec is None:
        return None
    if spec["shape"] == "cylinder":
        return 2.0 * float(spec["half_height_m"])
    if spec["shape"] == "box":
        return 2.0 * float(spec["half_m"][2])
    return None


def known_radius(kind):
    """The catalogue radius (m) of a KNOWN round kind, or 0.0 for any other kind (row M710). Read from OBJECT_CATALOG like known_height.

    Only a cylinder has a radius here; a box gives 0.0 (its bias is not modelled, see the module docstring).
    """
    spec = OBJECT_CATALOG.get(kind)
    if spec is None or spec["shape"] != "cylinder":
        return 0.0
    return float(spec["radius_m"])


def locate(center_uv, sigma_px, cam_pos, cam_R, fovy_deg, width, height, surface_z, object_height_m=0.0, object_radius_m=0.0, bias_coef=0.0):
    """Return (pos3, sigma_m, grazing_angle_rad) for an image point, or None if the ray does not hit the surface in front.

    surface_z: the height (m) of the support surface the object stands on.
    object_height_m: m, the catalogue height of a known object (known_height); 0 (the default, and the unknown kind) aims at the surface itself.
        Above 0 the ray meets the plane surface_z + object_height_m / 2 (the box centre is at mid-height, row M700).
    object_radius_m, bias_coef: m and a count; the box-centre bias term (row M710). Both 0 (the default) give the pixel-only sigma.
    pos3: the base position (x, y, surface_z), metres, world frame: the hit point on the traced plane, dropped by object_height_m / 2.
    sigma_m: the position's sd along the line of sight (horizontal), metres: the pixel part (from sigma_px, the total pixel sd of the
        detection) and the box-centre bias part (bias_coef x object_radius_m / range), in quadrature.
    grazing_angle_rad: the angle between the ray and the traced plane, radians (pi/2 = looking straight down).
    """
    u, v = float(center_uv[0]), float(center_uv[1])
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    d_cam = np.array([(u - width / 2.0) / f, -(v - height / 2.0) / f, -1.0])
    d = np.asarray(cam_R, dtype=float) @ d_cam
    d = d / np.linalg.norm(d)
    if d[2] >= -1e-12:                       # level or pointing up: the ray never reaches the surface
        return None
    cam = np.asarray(cam_pos, dtype=float)
    plane_z = float(surface_z) + 0.5 * float(object_height_m)    # the traced plane: the surface itself, or the mid-height plane of a known object
    t = (plane_z - cam[2]) / d[2]            # distance along the unit ray (the range R)
    if t <= 0.0:                             # the plane is behind the camera
        return None
    pos = cam + t * d
    pos[2] = float(surface_z)                # the base: the hit point dropped by half the height (zero for an unknown kind)
    sin_alpha = -d[2]                        # sin of the angle between the ray and the traced plane
    grazing = math.asin(min(1.0, sin_alpha))
    pixel_m = (t * float(sigma_px) / f) / max(sin_alpha, GRAZING_SIN_FLOOR)
    bias_m = float(bias_coef) * float(object_radius_m) / t          # row M710: the box-centre pull along the line of sight
    sigma_m = math.sqrt(pixel_m * pixel_m + bias_m * bias_m)
    return pos, sigma_m, grazing


def _project(p, cam_pos, cam_R, fovy_deg, width, height):
    """Pixel (u, v) of a world point through the pinhole model above, or None if the point is not in front of the camera."""
    rel = np.asarray(cam_R, dtype=float).T @ (np.asarray(p, dtype=float) - np.asarray(cam_pos, dtype=float))
    depth = -float(rel[2])
    if depth <= 0.0:
        return None
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    return width / 2.0 + f * float(rel[0]) / depth, height / 2.0 - f * float(rel[1]) / depth


def _silhouette_centre(x, y, base_z, half, cam_pos, cam_R, fovy_deg, width, height):
    """The image centre (u, v) of the bounding box of the 8 projected corners of an axis-aligned box (half sizes half, base at base_z, centre (x, y)).
    The convex hull of the corners is the box's silhouette, so this is the centre of the box as the camera sees it (no hidden-face test needed)."""
    hx, hy, hz = (float(v) for v in half)
    us, vs = [], []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                uv = _project((x + sx * hx, y + sy * hy, base_z + hz + sz * hz), cam_pos, cam_R, fovy_deg, width, height)
                if uv is None:
                    return None
                us.append(uv[0])
                vs.append(uv[1])
    return 0.5 * (min(us) + max(us)), 0.5 * (min(vs) + max(vs))


def locate_flat_box(center_uv, sigma_px, cam_pos, cam_R, fovy_deg, width, height, base_z, half_m, iters=12):
    """Base position of a FLAT (or any axis-aligned) box from the centre of its image box, with the catalogue size (row M822, PROVISIONAL).

    The mid-height ray (locate with object_height_m = 2 x half z) assumes the box centre projects to the centre of the image box. For a flat box
    seen from above that is not so: the top face and the base project to different places, and the error is 0.3 to 6 cm (docs/reports/20261215_*).
    Here the correction is geometric: the image centre of the box's silhouette (the box of the 8 projected corners, half_m from the catalogue,
    axis-aligned, base on base_z) is computed for a trial (x, y), and (x, y) is moved (Gauss-Newton, numeric Jacobian) until that centre
    equals the detected centre. The silhouette of a box is the hull of its corners, so this is the image box's centre without a face test; the
    top face is seen for the hotplate, and the fit uses the whole silhouette either way.

    Args:
        center_uv: (u, v), px: the detected box centre.
        sigma_px: the total pixel sd of that centre (detector sigma_px); the position sd follows from the Jacobian.
        cam_pos, cam_R, fovy_deg, width, height: the camera (as locate()).
        base_z: m, the support's height (the box's bottom).
        half_m: (hx, hy, hz) m, the catalogue half sizes (OBJECT_CATALOG "half_m" for a box).
        iters: the most Gauss-Newton steps.

    Returns:
        (pos3, sigma_m, None) with pos3 = (x, y, base_z) (the base point, as locate() gives), sigma_m the position sd in metres (the
        square root of half the trace of the covariance: an average of the two axes), or None when the fit does not converge in front of the camera.
        The third entry is kept for the same shape as locate() (the grazing angle is not computed here; the caller takes it from locate()).
    """
    start = locate(center_uv, sigma_px, cam_pos, cam_R, fovy_deg, width, height, base_z, 2.0 * float(half_m[2]))
    if start is None:
        return None
    x, y = float(start[0][0]), float(start[0][1])
    target = (float(center_uv[0]), float(center_uv[1]))
    h = 1e-5                                                  # m: the numeric Jacobian's step
    J = None
    for _ in range(iters):
        c = _silhouette_centre(x, y, base_z, half_m, cam_pos, cam_R, fovy_deg, width, height)
        if c is None:
            return None
        r = np.array([c[0] - target[0], c[1] - target[1]])
        cx = _silhouette_centre(x + h, y, base_z, half_m, cam_pos, cam_R, fovy_deg, width, height)
        cy = _silhouette_centre(x, y + h, base_z, half_m, cam_pos, cam_R, fovy_deg, width, height)
        if cx is None or cy is None:
            return None
        J = np.array([[(cx[0] - c[0]) / h, (cy[0] - c[0]) / h], [(cx[1] - c[1]) / h, (cy[1] - c[1]) / h]])
        if abs(np.linalg.det(J)) < 1e-12:
            return None
        step = np.linalg.solve(J, -r)
        x, y = x + float(step[0]), y + float(step[1])
        if float(np.hypot(step[0], step[1])) < 1e-9:
            break
    else:
        return None
    # the position's covariance: sigma_px^2 (J^-1 J^-T) (J maps metres to pixels, so its inverse maps the pixel error to metres)
    Ji = np.linalg.inv(J)
    cov = float(sigma_px) ** 2 * (Ji @ Ji.T)
    sigma_m = math.sqrt(max(0.5 * float(np.trace(cov)), 0.0))
    return np.array([x, y, float(base_z)]), sigma_m, None
