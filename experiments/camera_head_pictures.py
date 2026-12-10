"""Pictures for the camera-head report (docs/reports/<date>_camera_head.md): (1) the robot at the default candidate with the bracket and the
head drawn, a side view and a close view of the head; (2) the head camera's image at the working pose (pan 0, tilt 50 deg) on the default layout.

    MUJOCO_GL=egl python experiments/camera_head_pictures.py [--out DIR]

Changes nothing: it only renders. The stance is the default candidate of the stance search (x 1.0314, y 1.1156, heading -123 deg, pedestal 0.0657),
the head at its working pose, the arms at home. Writes PNG files and prints the image size and the camera's pose used.
"""
import argparse
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src.head import camera_state  # noqa: E402
from src.stance_checks import StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

CANDIDATE = (1.0314, 1.1156, math.radians(-123.0), 0.0657)


def save(path, rgb):
    cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    print("wrote", path, rgb.shape[1], "x", rgb.shape[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "reports" / "camera_head_images"))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sim = load_task(TASK_CFG, cameras=True)
    m = sim.model
    rg = robot_geometry(m)
    chk = StanceChecks(m, None, rg["base_z"], occluders="all")
    chk.place(CANDIDATE)
    mujoco.mj_forward(m, chk.d)
    mujoco.mj_camlight(m, chk.d)
    d = chk.d
    head_centre = np.array(d.xpos[m.body("head_pan").id])
    pos, R = camera_state(m, d)
    print("camera (from readings): pos", np.round(pos, 4).tolist(), "forward", np.round(-R[:, 2], 4).tolist())

    # (1) side view of the robot and the head, from outside (free camera)
    W, H = 640, 480
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = head_centre + np.array([0.05, 0.0, -0.25])
    cam.distance = 1.0
    cam.azimuth = 150.0
    cam.elevation = -12.0
    r.update_scene(d, camera=cam)
    save(out / "robot_side_view.png", r.render())
    # (1b) close view of the head from the front-left, where the bracket and the head sit
    cam.lookat[:] = head_centre
    cam.distance = 0.55
    cam.azimuth = 120.0
    cam.elevation = -15.0
    r.update_scene(d, camera=cam)
    save(out / "head_close_view.png", r.render())
    r.close()

    # (2) the head camera's image at the working pose, the default layout (the eagle_cam, the same lens as the old camera)
    rc = mujoco.Renderer(m, 360, 640)
    rc.update_scene(d, camera="eagle_cam")
    save(out / "head_camera_working_pose_default_layout.png", rc.render())
    rc.close()


if __name__ == "__main__":
    main()
