"""Cross-check (test) of the viewpoint plan's camera model against the simulator (src/viewpoint_plan.camera_pose; decision M853).

The plan computes the eagle camera's pose from the robot's numbers (no simulator). This script sets the same base pose, pedestal command and neck
angles in the simulator, takes the camera's pose from MuJoCo (mj_camlight after mj_forward), and compares. Pass: the position within 1 mm and the
three axes within 0.1 deg, at every test pose. Run it through run_capped (one scene load):

    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/<log> python experiments/viewpoint_camera_test.py

Exit 0 = pass.
"""

import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, viewpoint_plan as vp  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import VIEWPOINT_CFG  # noqa: E402

# (base x, base y, base yaw deg, pedestal command m, pan deg, tilt below level deg)
POSES = [
    (0.0, 0.0, 0.0, 0.155, 0.0, 50.0),          # the working pose at the bench centre (first look)
    (-1.1, 1.2, -90.0, 0.155, 45.0, 30.0),
    (1.5, -1.6, 135.0, 0.0, -80.0, 5.0),
    (0.7, 3.4, 90.0, 0.418, 90.0, 70.0),
    (-2.0, 1.5, 20.0, 0.2052, -30.0, 0.0),
    (2.1, 0.9, -60.0, 0.1252, 10.0, 82.0),
]
POS_TOL_M = 0.001
ANG_TOL_DEG = 0.1


def sim_camera(sim, pose):
    m, d = sim.model, sim.data
    x, y, yaw, ped, pan, tilt = pose
    adr_base = int(m.joint("base_float").qposadr[0])
    adr_ped = int(m.joint("pedestal_joint").qposadr[0])
    adr_pan = int(m.jnt_qposadr[m.joint(head.PAN_JOINT).id])
    adr_tilt = int(m.jnt_qposadr[m.joint(head.TILT_JOINT).id])
    h = math.radians(yaw)
    d.qpos[adr_base:adr_base + 7] = [x, y, VIEWPOINT_CFG["base_rest_height_m"], math.cos(h / 2), 0.0, 0.0, math.sin(h / 2)]
    d.qpos[adr_ped] = ped
    d.qpos[adr_pan] = math.radians(pan)
    d.qpos[adr_tilt] = math.radians(head.tilt_joint_from_below_level(tilt))
    mujoco.mj_forward(m, d)
    mujoco.mj_camlight(m, d)
    cid = m.camera("eagle_cam").id
    C = np.array(d.cam_xpos[cid], float)
    R = np.array(d.cam_xmat[cid], float).reshape(3, 3)
    return C, R[:, 0], R[:, 1], -R[:, 2]          # right, up, forward (MuJoCo's camera looks along -z)


def angle_deg(a, b):
    return math.degrees(math.acos(float(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)), -1.0, 1.0))))


def main():
    sim = load_task(cameras=True)
    fails = []
    for pose in POSES:
        x, y, yaw, ped, pan, tilt = pose
        C, r, u, f = sim_camera(sim, pose)
        Cp, fp, rp, up = vp.camera_pose((x, y, math.radians(yaw)), ped, pan, tilt)
        pos_err = float(np.linalg.norm(C - Cp))
        ang = max(angle_deg(r, rp), angle_deg(u, up), angle_deg(f, fp))
        ok = pos_err <= POS_TOL_M and ang <= ANG_TOL_DEG
        print(f"  {'PASS' if ok else 'FAIL'}  pose {pose}: position error {pos_err * 1000:.3f} mm, axes {ang:.4f} deg "
              f"(sim C={np.round(C, 4).tolist()}, plan C={np.round(Cp, 4).tolist()})")
        if not ok:
            fails.append(str(pose))
    print("RESULT " + ("PASS" if not fails else "FAIL: " + ", ".join(fails)))
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
