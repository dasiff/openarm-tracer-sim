"""3-D locator: an image point -> a position on a known surface (design plan section 18.3; row M478). Real code, kept when the real detector arrives.

LOCATOR: turns a box into a position.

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
gives back the pixel-only formula exactly. A box-shaped known kind (row M1075) uses the same term with its half extent along the line of sight
(footprint_along of the catalogue (hx, hy)), the box taken square to the bench because its facing is unknown.

Known objects (row M700, decided by David 2026-12-14): the box centre of an object of known height h is at its mid-height, so for a KNOWN
kind the ray is traced to the plane raised by h/2 above the support surface (surface_z + h/2), and the position is that hit point dropped
straight down by h/2: (x, y, surface_z). This is a 3-D change, not a pixel shift. The same raised plane gives the sigma (the range and the
angle are taken to the raised plane). An unknown kind passes object_height_m = 0 and keeps the support-plane ray exactly as before.
"""

from __future__ import annotations

import math

import numpy as np

from src.safety_filter.config import OBJECT_CATALOG
from src.task_config import PERCEPTION_KIND_CATALOG

GRAZING_SIN_FLOOR = 1e-3    # numerical guard for sin(alpha) near 0; not a decided value


def catalog_spec(kind):
    """The shape entry of a KNOWN kind (row M980): OBJECT_CATALOG first (the safety filter's, unchanged), then the perception-side
    PERCEPTION_KIND_CATALOG (task_config; stools and carts). None for an unknown kind."""
    spec = OBJECT_CATALOG.get(kind)
    return PERCEPTION_KIND_CATALOG.get(kind) if spec is None else spec


def known_height(kind):
    """The catalogue height (m) of a KNOWN object kind, or None for an unknown kind (row M700).

    Read from OBJECT_CATALOG (src/safety_filter/config.py), or from PERCEPTION_KIND_CATALOG for the kinds that are not there (row M980): a cylinder's height is 2 x half_height_m, a box's is 2 x its z half size.
    The caller (src/perception/source.py) passes the result to locate() as object_height_m; locate() itself does no lookup.
    """
    spec = catalog_spec(kind)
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
    spec = catalog_spec(kind)
    if spec is None or spec["shape"] != "cylinder":
        return 0.0
    return float(spec["radius_m"])


def known_footprint(kind):
    """The footprint of a KNOWN kind (row M1075), or 0.0 for an unknown kind. Read from the catalogue like known_radius.

    A cylinder: its radius (m, a float; the same value as known_radius). A box: (half_m[0], half_m[1]), its catalogue half sizes along x and y
    (m, a tuple of two floats). A box is taken square to the bench (its facing is unknown, so its sides are parallel to the world x and y axes).
    The caller (src/perception/source.py) passes this to locate() and visible_fix() as the footprint r.
    """
    spec = catalog_spec(kind)
    if spec is None:
        return 0.0
    if spec["shape"] == "cylinder":
        return float(spec["radius_m"])
    if spec["shape"] == "box":
        return (float(spec["half_m"][0]), float(spec["half_m"][1]))
    return 0.0


def footprint_points(fp, n_rim=24):
    """The outline of an upright object's footprint at z = 0, centred on the base point: an (n, 3) float array (row M1075).

    fp a number (a cylinder's radius, m): n_rim points on the circle of that radius, angles np.linspace(0, 2 pi, n_rim, endpoint=False).
    fp a tuple or list (hx, hy) (a box's half sizes, m, square to the bench): its four corners (+-hx, +-hy, 0).
    """
    if isinstance(fp, (tuple, list)):
        hx, hy = float(fp[0]), float(fp[1])
        return np.array([[sx * hx, sy * hy, 0.0] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)])
    ang = np.linspace(0.0, 2.0 * math.pi, int(n_rim), endpoint=False)
    r = float(fp)
    return np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(ang)], axis=1)


def footprint_size(fp):
    """The largest half extent of a footprint (m): the radius for a number, max(hx, hy) for a tuple. Used for the "> 0" tests (row M1075)."""
    if isinstance(fp, (tuple, list)):
        return max(float(fp[0]), float(fp[1]))
    return float(fp)


def footprint_along(fp, dir_xy):
    """The footprint's half extent along a horizontal direction dir_xy (m, row M1075): the radius for a number; for a box (hx, hy),
    hx |ux| + hy |uy| with (ux, uy) = dir_xy normalised. A zero direction (length below 1e-9) gives max(hx, hy)."""
    if not isinstance(fp, (tuple, list)):
        return float(fp)
    hx, hy = float(fp[0]), float(fp[1])
    ux, uy = float(dir_xy[0]), float(dir_xy[1])
    n = math.hypot(ux, uy)
    if n < 1e-9:
        return max(hx, hy)
    return hx * abs(ux / n) + hy * abs(uy / n)


def expected_box_px(base_pos, cam_pos, cam_R, fovy_deg, width, height, object_height_m, object_radius_m, n_rim=24):
    """The box (width, height in pixels) the camera would see of an unobstructed upright cylinder or box standing at base_pos, or None.

    object_radius_m: the cylinder's radius (m), or the (hx, hy) half sizes of a box square to the bench (row M1075; footprint_points).
    The silhouette of an upright cylinder is bounded by its two rim circles, so the box is the bounding box of the projected rim points
    (n_rim points on the bottom rim and on the top rim; a box's 4 corners on the bottom and top), clipped to the image (a cylinder cut by the image edge is not an occlusion).
    None when a rim point is not in front of the camera, or when the clipped box has no area. Used for the occlusion term (row M901).
    """
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    ring = footprint_points(object_radius_m, n_rim)
    pts = np.concatenate([ring, ring + np.array([0.0, 0.0, float(object_height_m)])]) + np.asarray(base_pos, dtype=float)
    rel = (pts - np.asarray(cam_pos, dtype=float)) @ np.asarray(cam_R, dtype=float)      # rows: the points in camera coordinates (x right, y up, z back)
    depth = -rel[:, 2]
    if np.any(depth <= 1e-6):
        return None
    u = width / 2.0 + f * rel[:, 0] / depth
    v = height / 2.0 - f * rel[:, 1] / depth
    w = min(float(u.max()), float(width)) - max(float(u.min()), 0.0)
    h = min(float(v.max()), float(height)) - max(float(v.min()), 0.0)
    if w <= 0.0 or h <= 0.0:
        return None
    return w, h


def occlusion_px(box, expected):
    """The largest the box centre can have moved, in pixels, because part of the object is hidden: half the larger shortfall of the seen box against
    the expected one (a missing strip of d pixels moves the centre by at most d / 2). 0 when the expected box is unknown or the seen box is as large (row M901)."""
    if expected is None:
        return 0.0
    u0, v0, u1, v1 = (float(x) for x in box)
    return 0.5 * max(0.0, expected[0] - (u1 - u0), expected[1] - (v1 - v0))


def locate(center_uv, sigma_px, cam_pos, cam_R, fovy_deg, width, height, surface_z, object_height_m=0.0, object_radius_m=0.0, bias_coef=0.0, occlusion_px_=0.0):
    """Return (pos3, sigma_m, grazing_angle_rad) for an image point, or None if the ray does not hit the surface in front.

    surface_z: the height (m) of the support surface the object stands on.
    object_height_m: m, the catalogue height of a known object (known_height); 0 (the default, and the unknown kind) aims at the surface itself.
        Above 0 the ray meets the plane surface_z + object_height_m / 2 (the box centre is at mid-height, row M700).
    object_radius_m, bias_coef: m and a count; the box-centre bias term (row M710). object_radius_m is a radius (m), or a box's (hx, hy)
        footprint (row M1075: its half extent along the line of sight is used, footprint_along). Both 0 (the default) give the pixel-only sigma.
    occlusion_px_: pixels (default 0); extra pixel sd of the box centre because part of the object is hidden (occlusion_px, row M901); it is added in
        quadrature to sigma_px before the pixel part is turned into metres. 0 gives the formula without it exactly.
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
    sigma_px_total = math.sqrt(float(sigma_px) ** 2 + float(occlusion_px_) ** 2)      # row M901: the hidden part's centre shift, in quadrature
    pixel_m = (t * sigma_px_total / f) / max(sin_alpha, GRAZING_SIN_FLOOR)
    bias_m = float(bias_coef) * footprint_along(object_radius_m, d[:2]) / t          # row M710: the box-centre pull along the line of sight (row M1075: a box's half extent along it)
    sigma_m = math.sqrt(pixel_m * pixel_m + bias_m * bias_m)
    return pos, sigma_m, grazing
