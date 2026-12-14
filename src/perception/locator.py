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
