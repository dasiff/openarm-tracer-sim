"""Camera housing is not a known occluder (row M989 amended, David Dec 21; PROVISIONAL). Pure synthetic shapes, no MuJoCo model, no simulation.

  1. "the camera housing is not an occluder": known_occluders.drop_camera_shapes removes
     (i) a box named eagle_cam_body_box that contains the camera's optical centre,
     (ii) an unnamed box that contains the camera's optical centre,
     (iii) a sphere that contains the camera's optical centre,
     and keeps (iv) a box beside the camera and a sphere not containing it;
     (v) kept plus removed together equal the input in count.

Run: python experiments/perception_postplace_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import known_occluders as ko  # noqa: E402

FAILS = []
HOUSING = ("eagle_cam_body_box",)
CAM = np.array([0.0, 0.0, 0.0])


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def box(centre, half, geom="", R=None):
    return {"kind": "box", "centre": np.asarray(centre, float), "R": np.eye(3) if R is None else np.asarray(R, float),
            "half": np.asarray(half, float), "geom": geom}


def sphere(centre, r, geom=""):
    return {"kind": "sphere", "centre": np.asarray(centre, float), "r": float(r), "geom": geom}


def main():
    print("1. the camera housing is not an occluder")
    named_box = box([0.0, 0.0, 0.0], [0.05, 0.05, 0.05], geom="eagle_cam_body_box")
    unnamed_box = box([0.01, 0.0, 0.0], [0.05, 0.05, 0.05], geom="")
    cam_sphere = sphere([0.0, 0.01, 0.0], 0.05, geom="some_link")
    beside_box = box([0.5, 0.0, 0.0], [0.05, 0.05, 0.05], geom="arm_link")
    far_sphere = sphere([0.5, 0.0, 0.0], 0.05, geom="arm_link_sphere")
    shapes = [named_box, unnamed_box, cam_sphere, beside_box, far_sphere]

    kept, removed = ko.drop_camera_shapes(shapes, CAM, HOUSING)
    check("(i) a box named eagle_cam_body_box that contains the camera is removed", any(s is named_box for s in removed) and not any(s is named_box for s in kept), "")
    check("(ii) an unnamed box that contains the camera is removed", any(s is unnamed_box for s in removed) and not any(s is unnamed_box for s in kept), "")
    check("(iii) a sphere that contains the camera is removed", any(s is cam_sphere for s in removed) and not any(s is cam_sphere for s in kept), "")
    check("(iv) a box beside the camera is kept", any(s is beside_box for s in kept), "")
    check("(iv) a sphere not containing the camera is kept", any(s is far_sphere for s in kept), "")
    check("(v) kept plus removed equal the input in count", len(kept) + len(removed) == len(shapes), f"({len(kept)} + {len(removed)} vs {len(shapes)})")
    check("kept keeps the original order", [id(s) for s in kept] == [id(beside_box), id(far_sphere)], "")

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
