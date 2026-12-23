"""PERCEPTION 3-D locator (design plan section 18.3; row M478). Pure numpy, no scene.

Checks the ray-to-plane hit against hand-computed geometry (top-down, pitched 30 and 60 deg, off-centre pixels), the
sigma's growth with range and with grazing angle (sigma = (range * sigma_px / f) / sin(angle to the surface)), and the
None cases (ray up, surface behind the camera).

Camera convention (MuJoCo): the camera looks along its -z; +x is right in the image, +y is up. cam_R columns = the camera's x, y, z in world.
Run: python experiments/perception_locator_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.locator import expected_box_px, known_height, known_radius, locate, occlusion_px  # noqa: E402
from src.task_config import PERCEPTION_CFG  # noqa: E402

FAILS = []
W = H = 200
FOVY = 90.0            # tan(45 deg) = 1, so f = H / 2 = 100 px
F = 100.0
C = W / 2.0            # principal point (100, 100)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def rot_pitched_down(deg):
    """Camera at a height, pitched down by deg: forward = (cos, 0, -sin). Returns cam_R (columns x, y, z in world)."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    z_cam = np.array([-c, 0.0, s])       # the camera looks along -z_cam = (c, 0, -s)
    y_cam = np.array([s, 0.0, c])        # up in the image
    x_cam = np.cross(y_cam, z_cam)       # right in the image; comes out as (0, -1, 0)
    return np.column_stack([x_cam, y_cam, z_cam])


def main():
    top = np.eye(3)                      # looks straight down: z_cam = world z
    cam_top = np.array([0.0, 0.0, 1.0])

    print("straight down")
    r = locate((C, C), 1.0, cam_top, top, FOVY, W, H, 0.0)
    check("centre pixel hits the floor below the camera", r is not None and np.allclose(r[0], [0, 0, 0]), str(None if r is None else r[0]))
    check("centre pixel: grazing angle 90 deg", r is not None and math.isclose(r[2], math.pi / 2, rel_tol=1e-12))
    # pixel u = 110, v = 80: camera-frame ray (0.1, 0.2, -1); hit (0.1, 0.2, 0)
    r = locate((C + 10, C - 20), 1.0, cam_top, top, FOVY, W, H, 0.0)
    check("pixel 10 right and 20 up hits (0.1, 0.2, 0)", r is not None and np.allclose(r[0], [0.1, 0.2, 0.0]),
          str(None if r is None else r[0].round(6).tolist()))
    # range n = sqrt(1.05); sin(angle) = 1 / n; sigma = n^2 / f = 1.05 / 100
    check("its sigma = 1.05 / 100 = 0.0105 m for 1 px", r is not None and math.isclose(r[1], 0.0105, rel_tol=1e-9),
          str(None if r is None else round(r[1], 6)))

    print("pitched 30 deg down, camera 1 m high")
    cam = np.array([0.0, 0.0, 1.0])
    R30 = rot_pitched_down(30.0)
    check("camera axes: right is -y, up is (sin, 0, cos)", np.allclose(R30[:, 0], [0, -1, 0]) and np.allclose(R30[:, 1], [0.5, 0, math.sqrt(3) / 2]))
    r = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0)
    check("centre pixel hits (1/tan30, 0, 0) = (1.7321, 0, 0)", r is not None and np.allclose(r[0], [math.sqrt(3), 0, 0], atol=1e-9),
          str(None if r is None else r[0].round(6).tolist()))
    check("centre: range 2 m, grazing 30 deg (pi/6)", r is not None and math.isclose(r[2], math.pi / 6, rel_tol=1e-12))
    check("centre: sigma = (2 / 100) / 0.5 = 0.04 m for 1 px", r is not None and math.isclose(r[1], 0.04, rel_tol=1e-9),
          str(None if r is None else round(r[1], 6)))
    # pixel 100 to the right (u = 200): the ray hits (2c, -2, 0) with c = cos 30
    r = locate((200.0, C), 1.0, cam, R30, FOVY, W, H, 0.0)
    check("pixel at the right edge hits (2 cos30, -2, 0)", r is not None and np.allclose(r[0], [2 * math.cos(math.radians(30)), -2.0, 0.0], atol=1e-9),
          str(None if r is None else r[0].round(6).tolist()))
    check("right edge: sigma = 0.08 m (range 2 sqrt2, sin = 1/(2 sqrt2))", r is not None and math.isclose(r[1], 0.08, rel_tol=1e-9),
          str(None if r is None else round(r[1], 6)))

    print("growth with range and with grazing angle")
    r_near = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0)
    r_far = locate((C, C), 1.0, np.array([0.0, 0.0, 2.0]), R30, FOVY, W, H, 0.0)     # same pitch, twice the height
    check("twice the range (camera twice as high) gives twice the sigma", r_near is not None and r_far is not None
          and math.isclose(r_far[1], 2 * r_near[1], rel_tol=1e-9), f"{r_near[1]:.4f} -> {r_far[1]:.4f}")
    r60 = locate((C, C), 1.0, cam, rot_pitched_down(60.0), FOVY, W, H, 0.0)
    check("60 deg down (steeper): sigma = (1.1547 / 100) / 0.866 = 0.01333 m", r60 is not None and math.isclose(r60[1], 0.0133333, rel_tol=1e-4),
          str(None if r60 is None else round(r60[1], 6)))
    r10 = locate((C, C), 1.0, cam, rot_pitched_down(10.0), FOVY, W, H, 0.0)
    check("grazing 10 deg: sigma larger than at 30 deg", r10 is not None and r10[1] > r_near[1], f"{r10[1]:.4f} > {r_near[1]:.4f}")
    check("sigma grows as the grazing angle shrinks (10 > 30 > 60 deg)", r10 is not None and r60 is not None and r10[1] > r_near[1] > r60[1])
    check("grazing angle returned: 10 deg", r10 is not None and math.isclose(r10[2], math.radians(10), rel_tol=1e-12))

    print("None cases")
    up = locate((C, 0.0), 1.0, cam, R30, FOVY, W, H, 0.0)     # top of the image: the ray goes up (30 deg pitch, 90 deg up edge)
    check("a ray pointing up does not hit the surface", up is None)
    behind = locate((C, C), 1.0, np.array([0.0, 0.0, 1.0]), top, FOVY, W, H, 2.0)   # looking down, surface above the camera
    check("surface above the camera (behind): None", behind is None)

    print("known object: the box centre is at mid-height; the ray meets the plane raised by h/2 (row M700)")
    H_BEAKER = 0.10                      # m: the catalogue height of the beaker (known_height("beaker"))
    check("known_height: beaker 0.10 m from the catalogue", known_height("beaker") is not None and math.isclose(known_height("beaker"), H_BEAKER, rel_tol=1e-12),
          str(known_height("beaker")))
    check("known_height: unknown kind is None", known_height("no_such_kind") is None)

    def project(p, cam_p, R, fovy, w, h):
        """Forward pinhole projection of a world point to pixels: the inverse of the ray formula above (noise-free box centre)."""
        f_ = 0.5 * h / math.tan(math.radians(fovy) / 2.0)
        pc = np.asarray(R, float).T @ (np.asarray(p, float) - np.asarray(cam_p, float))
        return (w / 2.0 + f_ * pc[0] / (-pc[2]), h / 2.0 - f_ * pc[1] / (-pc[2]))

    base = np.array([0.30, 0.10, 0.05])  # m: the beaker's bottom centre on a support surface at z = 0.05
    mid = base + np.array([0.0, 0.0, H_BEAKER / 2.0])
    print("noise-free box centre, known beaker: the base is recovered to < 1 mm")
    for name, cam_p, R in [("top-down, 1 m up", np.array([0.0, 0.0, 1.0]), top),
                           ("pitched 30 deg, 1 m up", np.array([0.0, 0.0, 1.0]), R30),
                           ("pitched 60 deg, 1 m up", np.array([0.0, 0.0, 1.0]), rot_pitched_down(60.0))]:
        uv = project(mid, cam_p, R, FOVY, W, H)
        in_frame = 0.0 <= uv[0] <= W and 0.0 <= uv[1] <= H
        r = locate(uv, 0.0, cam_p, R, FOVY, W, H, float(base[2]), H_BEAKER)
        err = None if r is None else float(np.hypot(*(r[0][:2] - base[:2])))
        check(f"{name}: pixel in frame and base recovered (< 1 mm)", in_frame and r is not None and err < 1e-3 and math.isclose(r[0][2], base[2], abs_tol=1e-12),
              f"pixel ({uv[0]:.2f}, {uv[1]:.2f}), error {None if err is None else round(err * 1000, 6)} mm")
        if name.startswith("pitched"):
            old = locate(uv, 0.0, cam_p, R, FOVY, W, H, float(base[2]))      # the same pixel, aimed at the surface (the old answer)
            old_err = None if old is None else float(np.hypot(*(old[0][:2] - base[:2])))
            check(f"{name}: the old answer (surface plane) is biased by more than 1 cm", old_err is not None and old_err > 0.01,
                  f"old error {None if old_err is None else round(old_err * 100, 3)} cm")
    # the sigma uses the same raised plane: range R = |mid - cam|, sin(angle) = (cam_z - mid_z) / R, sigma = (R / f) / sin
    cam_p = np.array([0.0, 0.0, 1.0])
    uv = project(mid, cam_p, R30, FOVY, W, H)
    r = locate(uv, 1.0, cam_p, R30, FOVY, W, H, float(base[2]), H_BEAKER)
    Rr = float(np.linalg.norm(mid - cam_p))
    f_px = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
    sin_mid = (cam_p[2] - mid[2]) / Rr
    check("sigma from the raised plane: (R / f) / sin(angle to the raised plane)", r is not None and math.isclose(r[1], (Rr / f_px) / sin_mid, rel_tol=1e-9),
          str(None if r is None else round(r[1], 6)))
    check("the traced plane's grazing angle is the mid-height ray's", r is not None and math.isclose(r[2], math.asin(sin_mid), rel_tol=1e-9))
    # unknown kind: object_height_m 0 is the support plane exactly as before
    u0 = locate((C + 10, C - 20), 1.0, cam_top, top, FOVY, W, H, 0.0, 0.0)
    check("unknown kind (height 0): the same hit as the support-plane call", u0 is not None and np.allclose(u0[0], [0.1, 0.2, 0.0], atol=1e-12, rtol=0) and u0[1] == locate((C + 10, C - 20), 1.0, cam_top, top, FOVY, W, H, 0.0)[1])

    print("box-centre bias term (row M710): radius 0 or coefficient 0 keeps the pixel-only sigma; the bias adds in quadrature")
    check("known_radius: beaker 0.035 m from the catalogue", math.isclose(known_radius("beaker"), 0.035, rel_tol=1e-12), str(known_radius("beaker")))
    check("known_radius: a box kind and an unknown kind give 0", known_radius("hotplate") == 0.0 and known_radius("no_such_kind") == 0.0)
    r_pix = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0)
    r_coef0 = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0, 0.0, 0.035, 0.0)
    r_rad0 = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0, 0.0, 0.0, 0.25)
    check("coefficient 0: the same sigma as the pixel-only formula", math.isclose(r_coef0[1], r_pix[1], rel_tol=1e-12))
    check("radius 0: the same sigma as the pixel-only formula", math.isclose(r_rad0[1], r_pix[1], rel_tol=1e-12))
    r_bias = locate((C, C), 1.0, cam, R30, FOVY, W, H, 0.0, 0.0, 0.035, PERCEPTION_CFG["box_bias_coef"])
    bias_m = PERCEPTION_CFG["box_bias_coef"] * 0.035 / 2.0            # the centre pixel's range is 2 m (cam 1 m high, 30 deg pitch)
    check("with the bias: sigma^2 = pixel^2 + (coef x r / R)^2 at R = 2 m",
          math.isclose(r_bias[1] ** 2, r_pix[1] ** 2 + bias_m ** 2, rel_tol=1e-12), f"{r_bias[1]:.6f} vs {math.sqrt(r_pix[1] ** 2 + bias_m ** 2):.6f}")
    check("the bias term is added, never subtracted", r_bias[1] > r_pix[1])
    check("the hit point is unchanged by the bias term (it only widens the sigma)", np.allclose(r_bias[0], r_pix[0], atol=0, rtol=0))

    # The box centre of a beaker-sized cylinder, projected with the eagle camera's numbers (640 x 360, 67.67 deg), is pulled along the line of
    # sight by at most coef x r / R (checked over the viewing angles 10 to 75 deg and ranges 0.3 to 1.8 m; pure numpy, no scene).
    print("cylinder model: the box-centre pull is inside the bias bound at 10 to 75 deg grazing, 0.3 to 1.8 m")
    W_E, H_E, FOVY_E = 640, 360, 67.67
    F_E = 0.5 * H_E / math.tan(math.radians(FOVY_E) / 2)
    CYL_R, CYL_H = 0.035, 0.10
    coef = PERCEPTION_CFG["box_bias_coef"]

    def cyl_pull(R_range, alpha_deg):
        base = np.zeros(3)
        mid = base + np.array([0, 0, CYL_H / 2])
        a = math.radians(alpha_deg)
        cam_e = mid + R_range * np.array([math.cos(a), 0.0, math.sin(a)])
        zc = -(mid - cam_e) / np.linalg.norm(mid - cam_e)
        xc = np.cross(np.array([0.0, 0.0, 1.0]), zc)
        xc /= np.linalg.norm(xc)
        Rm = np.column_stack([xc, np.cross(zc, xc), zc])
        th = np.linspace(0, 2 * np.pi, 360, endpoint=False)
        uv = []
        for t in th:
            for z in (0.0, CYL_H):
                q = Rm.T @ (np.array([CYL_R * math.cos(t), CYL_R * math.sin(t), z]) - cam_e)
                uv.append((W_E / 2 + F_E * q[0] / (-q[2]), H_E / 2 - F_E * q[1] / (-q[2])))
        uv = np.array(uv)
        uc = 0.5 * (uv[:, 0].min() + uv[:, 0].max())
        vc = 0.5 * (uv[:, 1].min() + uv[:, 1].max())
        out = locate((uc, vc), 0.0, cam_e, Rm, FOVY_E, W_E, H_E, 0.0, CYL_H, CYL_R, 0.0)
        los = -(cam_e[:2] - base[:2]) / np.linalg.norm(cam_e[:2] - base[:2])     # from the camera to the beaker, horizontal
        return float((out[0][:2] - base[:2]) @ los), R_range

    worst = 0.0
    print("  pull along the line of sight x R / radius (the model's value; the bound is coef = %.2f):" % coef)
    print("  alpha " + "".join(f"  R={R_range:3.1f}" for R_range in (0.3, 0.5, 0.8, 1.2, 1.8)))
    for alpha in (10, 15, 20, 30, 45, 60, 75):
        row = []
        for R_range in (0.3, 0.5, 0.8, 1.2, 1.8):
            pull, Rr = cyl_pull(R_range, alpha)
            bound = coef * CYL_R / Rr
            worst = max(worst, abs(pull) / bound)
            row.append(pull * Rr / CYL_R)
            if abs(pull) > bound:
                check(f"pull within the bound at R {R_range} m, {alpha} deg", False, f"pull {abs(pull) * 100:.3f} cm > bound {bound * 100:.3f} cm")
        print(f"  {alpha:5d} " + "".join(f"  {v:+6.3f}" for v in row))
    check("pull within the bound in all 35 cylinder views", worst <= 1.0, f"largest pull / bound = {worst:.3f}")

    # ---- Row M900/M901: the occlusion term (a box cut short by something in front) ----
    print("occlusion term: expected box, shortfall, sigma")
    cam_e = np.array([0.0, 0.0, 1.0]) + 1.0 * np.array([math.cos(math.radians(45)), 0.0, math.sin(math.radians(45))])
    zc = -(np.array([0.0, 0.0, 1.0]) - cam_e)
    zc /= np.linalg.norm(zc)
    xc = np.cross(np.array([0.0, 0.0, 1.0]), zc)
    xc /= np.linalg.norm(xc)
    R_cam = np.column_stack([xc, np.cross(zc, xc), zc])
    exp = expected_box_px(np.array([0.0, 0.0, 0.95]), cam_e, R_cam, FOVY_E, W_E, H_E, 0.10, 0.035)
    check("expected box of an upright cylinder is found and has a sensible size (a beaker at 1 m: 15 to 60 px)", exp is not None and 15 < exp[0] < 60 and 20 < exp[1] < 90, f"{exp}")
    check("expected box is None when the object is behind the camera", expected_box_px(np.array([5.0, 0.0, 0.95]), cam_e, R_cam, FOVY_E, W_E, H_E, 0.10, 0.035) is None)
    cx, cy = W_E / 2.0, H_E / 2.0
    full = (cx - exp[0] / 2, cy - exp[1] / 2, cx + exp[0] / 2, cy + exp[1] / 2)
    check("occlusion_px is 0 for a box as large as expected", occlusion_px(full, exp) == 0.0)
    check("occlusion_px is 0 for a larger box and for an unknown expected box", occlusion_px((0, 0, 500, 300), exp) == 0.0 and occlusion_px(full, None) == 0.0)
    cut = (full[0], full[1], full[2] - 10.0, full[3])                    # 10 px missing from the width
    check("occlusion_px is half the larger shortfall (10 px missing -> 5 px)", math.isclose(occlusion_px(cut, exp), 5.0, rel_tol=1e-12), f"{occlusion_px(cut, exp)}")
    base_hit = locate((cx, cy), 3.0, cam_e, R_cam, FOVY_E, W_E, H_E, 0.95, 0.10, 0.035, PERCEPTION_CFG["box_bias_coef"])
    occ_hit = locate((cx, cy), 3.0, cam_e, R_cam, FOVY_E, W_E, H_E, 0.95, 0.10, 0.035, PERCEPTION_CFG["box_bias_coef"], 4.0)
    zero_hit = locate((cx, cy), 3.0, cam_e, R_cam, FOVY_E, W_E, H_E, 0.95, 0.10, 0.035, PERCEPTION_CFG["box_bias_coef"], 0.0)
    check("zero occlusion pixels give the sigma without the term exactly", zero_hit[1] == base_hit[1])
    check("the occlusion pixels widen the sigma and leave the hit point alone", occ_hit[1] > base_hit[1] and np.array_equal(occ_hit[0], base_hit[0]))
    # sigma_px 3 and 4 occlusion px add in quadrature to 5 px before the bias: with the bias subtracted, the pixel parts scale as 5 / 3
    bias_part = PERCEPTION_CFG["box_bias_coef"] * 0.035 / math.dist(cam_e, np.array([0.0, 0.0, 1.0]))
    pix_base, pix_occ = math.sqrt(base_hit[1] ** 2 - bias_part ** 2), math.sqrt(occ_hit[1] ** 2 - bias_part ** 2)
    check("the occlusion pixels add in quadrature to the pixel sd (3 and 4 px -> 5 px)", math.isclose(pix_occ / pix_base, 5.0 / 3.0, rel_tol=1e-9), f"{pix_occ / pix_base:.9f}")
    check("occlusion_coef and frame_pose_gate_m are in PERCEPTION_CFG and positive", PERCEPTION_CFG["occlusion_coef"] > 0 and PERCEPTION_CFG["frame_pose_gate_m"] > 0)

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
