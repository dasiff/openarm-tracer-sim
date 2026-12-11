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

from src.perception.locator import locate  # noqa: E402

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

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
