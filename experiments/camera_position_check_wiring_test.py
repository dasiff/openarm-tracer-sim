"""Wiring test for the camera position check in the live localizer (NAV-75, David 2026-12-14; switch LOCALIZER_SPECS "camera_position_check",
ON by default, row NAV-80). Checks what the wiring builds and reaches; the neck command is NOT checked here because the live loop has no
route from the localizer to the neck (docs/reports/20261214_3g_camera_wiring.md, "Needs a decision").

Checks:
  1 switch ON (the default): make_localizer_runtime builds the depth camera (src/depth_camera.py SimDepthCamera) and the procedure's
    depth checker is built from it (SelfOrientation.depth is not None), in the first procedure.
  2 the camera check is REACHED: the procedure's confirmation runs the camera (the render counter goes up) and returns the check's result.
  3 the live neck does not move during the check: the live pan and tilt joints are unchanged (the check renders on a scratch copy).
  4 switch OFF: no camera is built (runtime.camera is None, SelfOrientation.depth is None), and the lidar-only procedure is as before.

    MUJOCO_GL=egl python experiments/camera_position_check_wiring_test.py    (through experiments/run_capped.sh, CAP_GB=4)

Exit 0 when every check passes.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import mujoco  # noqa: E402

import lidar_test as lt  # noqa: E402  (the scene loader)
from src import head as H  # noqa: E402
from src import robot_specs  # noqa: E402
from src.depth_camera import SimDepthCamera  # noqa: E402
from src.localizer_setup import make_localizer_runtime  # noqa: E402

FAILS = []


def check(name, ok, detail):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}: {detail}")
    if not ok:
        FAILS.append(name)


def main():
    sim = lt.load_task()
    model, data = sim.model, sim.data
    key = "camera_position_check"
    default = robot_specs.LOCALIZER_SPECS[key]
    check("switch default is ON (David 2026-12-14)", default is True, f"LOCALIZER_SPECS['{key}'] = {default}")

    # 1 and 2: switch on
    rt = make_localizer_runtime(model, data, seed=1)
    cam = rt.camera
    check("1a camera built with the switch on", isinstance(cam, SimDepthCamera), f"camera {type(cam).__name__}")
    check("1b procedure has its depth checker", rt.so.depth is not None, "SelfOrientation.depth set" if rt.so.depth is not None else "None")
    pan_adr = int(model.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(model.joint(H.TILT_JOINT).qposadr[0])
    before = (float(data.qpos[pan_adr]), float(data.qpos[tilt_adr]))
    renders0 = cam.renders
    pose = rt.reported_pose()
    res = rt.so.depth.confirm(pose)
    check("2a the camera check is reached (renders counted)", cam.renders > renders0, f"renders {renders0} -> {cam.renders}")
    check("2b the check returns its result", isinstance(res, dict) and "passed" in res and "aim_pan_deg" in res,
          f"passed {res.get('passed')}, share {res.get('share')}, aim pan {res.get('aim_pan_deg')}")
    after = (float(data.qpos[pan_adr]), float(data.qpos[tilt_adr]))
    check("3 the live neck does not move during the check", np.allclose(before, after, atol=1e-12),
          f"live pan/tilt before {np.round(before, 6).tolist()} after {np.round(after, 6).tolist()}")
    mujoco.mj_forward(model, data)

    # 4: switch off (in memory only; the spec file is not changed)
    robot_specs.LOCALIZER_SPECS[key] = False
    try:
        rt_off = make_localizer_runtime(model, data, seed=1)
    finally:
        robot_specs.LOCALIZER_SPECS[key] = default
    check("4a no camera built with the switch off", rt_off.camera is None, f"runtime camera {rt_off.camera}")
    check("4b procedure has no depth checker with the switch off", rt_off.so.depth is None, f"SelfOrientation.depth {rt_off.so.depth}")

    print("INFO (not a check) the neck command from the localizer to the live loop and through the safety filter is not wired: "
          "the loop's HeadController is local to src/control_loop.py and the filter takes arm targets only (src/safety_filter_plugin.py process).")
    print("RESULT " + ("PASS" if not FAILS else "FAIL: " + ", ".join(FAILS)))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
