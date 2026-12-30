"""PERCEPTION box footprint (row M1075, David Dec 28): the locator's box-centre correction for box-shaped catalogue kinds. Pure numpy, no scene.

The box-centre bias term (row M710) and the visible-edge fit (rows M983, M986) now take a box's catalogue footprint (hx, hy), square to the bench.
Checks:
  (a) known_footprint: a cylinder gives its radius (the same as known_radius); a box gives its catalogue half sizes as two floats; an unknown kind
      gives 0.0; known_radius of a box is still 0.0.
  (b) footprint_points: a number gives the old circle ring exactly (np.linspace, n_rim points); a tuple gives its four corners (+-hx, +-hy, 0).
      footprint_size and footprint_along give the largest half extent and the half extent along a horizontal direction.
  (c) expected_box_px: for a cylinder, the bounding box of the projected rim points; for a box, the bounding box of the projected 8 corners.
      Both are recomputed here from the camera pose, not taken from the locator.
  (d) locate() with a box footprint: sigma squared minus the pixel-only sigma squared equals (bias_coef x half extent along the horizontal line of
      sight / range)^2. Along +x the half extent is hx; along +y it is hy. A scalar radius gives the old formula.
  (e) visible_fix on a noise-free, uncut synthetic box (the hotplate, a box) and on the beaker (a cylinder): the fitted base is within 0.5 mm of the truth.

Camera convention (MuJoCo): the camera looks along its -z; +x is right in the image, +y is up. cam_R columns = the camera's x, y, z in world.
Run: python experiments/perception_box_footprint_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.locator import (  # noqa: E402
    catalog_spec, expected_box_px, footprint_along, footprint_points, footprint_size, known_footprint, known_height, known_radius, locate,
)
from src.perception.visible_features import model_edges, visible_fix  # noqa: E402

FAILS = []
W, H = 640, 480
FOVY = 50.0
F = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)      # focal length in pixels, the locator's formula
BASE = np.array([0.30, 0.0, 0.0])                     # the object's base point (x, y, surface z)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def look_at(pos, target):
    """cam_R (columns: the camera's x to the right, y up, z back) for a camera at pos looking at target, world z up."""
    z = np.asarray(pos, float) - np.asarray(target, float)
    z = z / np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def project(points, cam_pos, cam_R):
    """Unclipped pixels (u, v) of world points, the same pinhole model as src/perception/locator.py. Rows: one per point."""
    rel = (np.asarray(points, float) - np.asarray(cam_pos, float)) @ np.asarray(cam_R, float)
    depth = -rel[:, 2]
    return np.stack([W / 2.0 + F * rel[:, 0] / depth, H / 2.0 - F * rel[:, 1] / depth], axis=1)


def clipped_box_size(uv):
    """(width, height) of the bounding box of the pixels uv, clipped to the image (the same clip as expected_box_px)."""
    u0, v0 = uv.min(axis=0)
    u1, v1 = uv.max(axis=0)
    return min(u1, W) - max(u0, 0.0), min(v1, H) - max(v0, 0.0)


def inside_image(uv):
    return bool(np.all(uv[:, 0] >= 0.0) and np.all(uv[:, 0] <= W) and np.all(uv[:, 1] >= 0.0) and np.all(uv[:, 1] <= H))


def check_a():
    print("(a) known_footprint")
    kf_beaker = known_footprint("beaker")
    check("beaker: known_footprint is its radius, the same as known_radius, and > 0",
          kf_beaker == known_radius("beaker") and kf_beaker > 0.0, str(kf_beaker))
    kf_plate = known_footprint("hotplate")
    want = tuple(float(v) for v in catalog_spec("hotplate")["half_m"][:2])
    check("hotplate: known_footprint is a tuple of two floats equal to the catalogue half sizes",
          isinstance(kf_plate, tuple) and len(kf_plate) == 2 and all(isinstance(v, float) for v in kf_plate) and kf_plate == want, str(kf_plate))
    check("unknown kind: known_footprint is 0.0", known_footprint("no_such_kind") == 0.0)
    check("known_radius of a box (hotplate) is still 0.0", known_radius("hotplate") == 0.0)


def check_b():
    print("(b) footprint_points, footprint_size, footprint_along")
    ang = np.linspace(0.0, 2.0 * math.pi, 24, endpoint=False)
    old_ring = np.stack([0.035 * np.cos(ang), 0.035 * np.sin(ang), np.zeros_like(ang)], axis=1)
    check("a number gives the old 24-point ring exactly", np.array_equal(footprint_points(0.035, 24), old_ring))
    check("the default n_rim is 24", np.array_equal(footprint_points(0.035), old_ring))
    pts = footprint_points((0.09, 0.09))
    want = [(sx * 0.09, sy * 0.09, 0.0) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)]
    check("a box gives 4 corners (+-0.09, +-0.09, 0)", pts.shape == (4, 3) and all(any(np.allclose(p, q, atol=1e-15) for q in pts) for p in want),
          str(pts.round(4).tolist()))
    check("footprint_size: the radius for a number, the larger half for a box",
          footprint_size(0.035) == 0.035 and footprint_size((0.09, 0.05)) == 0.09 and footprint_size((0.05, 0.09)) == 0.09)
    check("footprint_along: a number is itself; a box is hx |ux| + hy |uy| (normalised); a zero direction gives max(hx, hy)",
          footprint_along(0.035, (1.0, 0.0)) == 0.035 and footprint_along((0.09, 0.05), (1.0, 0.0)) == 0.09
          and footprint_along((0.09, 0.05), (0.0, -3.0)) == 0.05
          and math.isclose(footprint_along((0.09, 0.05), (1.0, 1.0)), 0.14 / math.sqrt(2.0), rel_tol=1e-12)
          and footprint_along((0.09, 0.05), (0.0, 0.0)) == 0.09)


def check_c():
    print("(c) expected_box_px")
    cam = np.array([0.0, -0.7, 0.9])
    R = look_at(cam, BASE)
    # a cylinder (the beaker): 24 points on the bottom rim and on the top rim, recomputed here
    ang = np.linspace(0.0, 2.0 * math.pi, 24, endpoint=False)
    ring = np.stack([0.035 * np.cos(ang), 0.035 * np.sin(ang), np.zeros_like(ang)], axis=1)
    cyl_uv = project(np.concatenate([ring, ring + [0.0, 0.0, 0.10]]) + BASE, cam, R)
    got = expected_box_px(BASE, cam, R, FOVY, W, H, 0.10, 0.035)
    check("cylinder: the view holds the object inside the image", inside_image(cyl_uv))
    check("cylinder: expected_box_px equals the bounding box of its projected rim points",
          got is not None and np.allclose(got, clipped_box_size(cyl_uv), atol=1e-9, rtol=0), str(got))
    # a box (the hotplate, catalogue size): 8 corners, bottom and top, recomputed here
    h_plate, fp_plate = known_height("hotplate"), known_footprint("hotplate")
    corners = np.array([[sx * fp_plate[0], sy * fp_plate[1], z] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for z in (0.0, h_plate)]) + BASE
    box_uv = project(corners, cam, R)
    got = expected_box_px(BASE, cam, R, FOVY, W, H, h_plate, fp_plate)
    check("hotplate: the view holds the object inside the image", inside_image(box_uv))
    check("hotplate: expected_box_px equals the bounding box of its projected 8 corners",
          got is not None and np.allclose(got, clipped_box_size(box_uv), atol=1e-9, rtol=0), str(got))
    # a non-square box (test values): the same check
    corners = np.array([[sx * 0.09, sy * 0.05, z] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for z in (0.0, 0.10)]) + BASE
    box_uv = project(corners, cam, R)
    got = expected_box_px(BASE, cam, R, FOVY, W, H, 0.10, (0.09, 0.05))
    check("non-square box (0.09, 0.05): expected_box_px equals its projected 8-corner bounding box",
          got is not None and np.allclose(got, clipped_box_size(box_uv), atol=1e-9, rtol=0), str(got))


def bias_check(label, cam, target, fp, expect_half):
    """Looks at the bench from cam at target. The centre pixel's horizontal line of sight is along the chosen axis, so the box's half extent along it
    is expect_half. Checks sigma^2 - sigma_pixel^2 == (0.25 * half / range)^2, and that a scalar radius gives the old formula."""
    cam = np.asarray(cam, float)
    R = look_at(cam, target)
    uv = np.array([W / 2.0, H / 2.0])
    d = R @ np.array([0.0, 0.0, -1.0])            # the centre pixel's ray (unit length)
    t = (0.0 - cam[2]) / d[2]                     # range to the plane z = 0 (no object height), recomputed here
    s_pix = locate(uv, 2.0, cam, R, FOVY, W, H, 0.0, 0.0, 0.0, 0.25)[1]
    s_box = locate(uv, 2.0, cam, R, FOVY, W, H, 0.0, 0.0, fp, 0.25)[1]
    want_sq = (0.25 * expect_half / t) ** 2
    check(f"{label}: sigma^2 - pixel sigma^2 = (0.25 x {expect_half:.3f} / {t:.4f})^2",
          abs((s_box ** 2 - s_pix ** 2) - want_sq) < 1e-9, f"diff {s_box ** 2 - s_pix ** 2:.9f} want {want_sq:.9f}")
    s_round = locate(uv, 2.0, cam, R, FOVY, W, H, 0.0, 0.0, 0.035, 0.25)[1]
    old = math.sqrt(s_pix ** 2 + (0.25 * 0.035 / t) ** 2)
    check(f"{label}: a scalar radius 0.035 gives the old formula", abs(s_round - old) < 1e-12, f"{s_round:.12f} vs {old:.12f}")


def check_d():
    print("(d) locate() with a box footprint")
    bias_check("line of sight along +x, box (0.09, 0.05)", (-0.5, 0.0, 0.9), (0.3, 0.0, 0.0), (0.09, 0.05), 0.09)
    bias_check("line of sight along +y, box (0.09, 0.05)", (0.0, -0.5, 0.9), (0.0, 0.3, 0.0), (0.09, 0.05), 0.05)


def check_e():
    print("(e) visible_fix on noise-free synthetic objects")
    cam = np.array([0.0, -0.7, 0.9])
    R = look_at(cam, BASE)
    start = BASE[:2] + np.array([0.02, -0.015])          # the centre estimate, 2.5 cm off
    h_plate, fp_plate = known_height("hotplate"), known_footprint("hotplate")
    seen = model_edges(BASE, 0.0, cam, R, FOVY, W, H, h_plate, fp_plate)
    check("hotplate box lies inside the image, clear of the border by more than the 3 px tolerance",
          seen is not None and seen[0] > 3.0 and seen[1] > 3.0 and seen[2] < W - 3.0 and seen[3] < H - 3.0, str(None if seen is None else seen.round(2).tolist()))
    fix = visible_fix(seen, 0.5, 0.3, cam, R, FOVY, W, H, 0.0, h_plate, fp_plate, 0.25, start_xy=start, tol_px=3.0, max_shift_m=0.1, min_edges=3)
    err = None if fix is None else float(np.linalg.norm(fix.pos[:2] - BASE[:2]))
    check("hotplate (box footprint): the fitted base is within 0.5 mm of the truth, using all 4 edges",
          fix is not None and err < 5e-4 and len(fix.edges) == 4, "" if fix is None else f"err {err * 1e3:.6f} mm, edges {fix.edges}")
    h_cyl, r_cyl = known_height("beaker"), known_radius("beaker")
    seen = model_edges(BASE, 0.0, cam, R, FOVY, W, H, h_cyl, r_cyl)
    check("beaker box lies inside the image, clear of the border by more than the 3 px tolerance",
          seen is not None and seen[0] > 3.0 and seen[1] > 3.0 and seen[2] < W - 3.0 and seen[3] < H - 3.0, str(None if seen is None else seen.round(2).tolist()))
    fix = visible_fix(seen, 0.5, 0.3, cam, R, FOVY, W, H, 0.0, h_cyl, r_cyl, 0.25, start_xy=start, tol_px=3.0, max_shift_m=0.1, min_edges=3)
    err = None if fix is None else float(np.linalg.norm(fix.pos[:2] - BASE[:2]))
    check("beaker (scalar radius, the old path): the fitted base is within 0.5 mm of the truth, using all 4 edges",
          fix is not None and err < 5e-4 and len(fix.edges) == 4, "" if fix is None else f"err {err * 1e3:.6f} mm, edges {fix.edges}")


def main():
    check_a()
    check_b()
    check_c()
    check_d()
    check_e()
    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
