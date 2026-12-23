"""Frame pose gate (row M900; the pre-drive ghost): a camera frame rendered from a place the robot does not believe it is at carries no boxes and no
empty-spot claims; a frame whose rendered and believed cameras agree (the believed pose off by centimetres) is unchanged.

Uses the real scene and the stand-in's own CameraFrames, kinematic placement as in experiments/locator_uncertainty_study.py (no episode, no physics run).
Run: MUJOCO_GL=egl python experiments/perception_frame_gate_test.py   (exit 0 on pass)
"""
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"

import numpy as np  # noqa: E402

import perception_bias_diagnosis as pbd  # noqa: E402
import locator_uncertainty_study as lus  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

FAILS = []


def check(name, ok, detail=""):
    print(("PASS  " if ok else "FAIL  ") + name + (f"  ({detail})" if detail else ""), flush=True)
    if not ok:
        FAILS.append(name)


def main():
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    pbd.BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    frames = CameraFrames(model, data, {"beaker": BEAKER_CFG["body"]})
    world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
    world.refresh(0.0)
    v = dict(name="gate", dist=0.8, bearing=0.0, pedestal=0.25, tilt_off=0.0)
    lus.place_view(model, data, cam_id, v, pbd.HANDOFF[1])
    true_base = (float(TASK_CFG["beaker_xy"][0]), float(TASK_CFG["beaker_xy"][1] + v["dist"]), -90.0 - v["bearing"])
    gate = float(PERCEPTION_CFG["frame_pose_gate_m"])
    check("gate configured and positive", gate > 0.0, f"{gate} m")

    f0 = frames.capture(pbd._BelievedWorld(world, pbd.believed_pose(true_base)), 0.0)
    check("agreeing frame is valid and sees the beaker", f0.valid and "beaker" in f0.boxes, f"valid {f0.valid}, boxes {sorted(f0.boxes)}")
    from src.perception.locator import expected_box_px, occlusion_px
    u0, v0, u1, v1, _ = f0.boxes["beaker"]
    exp = expected_box_px(np.array(data.site("beaker_base").xpos, float), f0.cam_pos, f0.cam_R, f0.fovy_deg, f0.width, f0.height, 0.10, 0.035)
    check("the expected box matches the unobstructed rendered box within 2 px", exp is not None and abs(exp[0] - (u1 - u0)) <= 2 and abs(exp[1] - (v1 - v0)) <= 2,
          f"expected {exp}, rendered {(u1 - u0, v1 - v0)}, occlusion_px {occlusion_px((u0, v0, u1, v1), exp):.2f}")
    spot = np.array(data.site("beaker_base").xpos, float) + np.array([0.0, 0.0, 0.05])
    near = frames.capture(pbd._BelievedWorld(world, pbd.believed_pose(true_base, along=0.15, lateral=0.1, dyaw_deg=2.0)), 0.2)
    check("believed pose 18 cm and 2 deg off: still valid, same boxes", near.valid and near.boxes == f0.boxes)
    far = frames.capture(pbd._BelievedWorld(world, pbd.believed_pose(true_base, along=3.0)), 0.4)
    check("believed pose 3 m off: invalid, no boxes", (not far.valid) and far.boxes == {}, f"valid {far.valid}, boxes {far.boxes}")
    check("invalid frame claims no spot seen empty", far.visible_spots_fn(np.array([0.0, 0.0, 0.0])) is False and far.visible_spots_fn(spot) is False)
    check("invalid frame still carries the oracle pose for the log", far.oracle_cam_pos is not None and np.allclose(far.oracle_cam_pos, f0.oracle_cam_pos))
    print("\nFAILED: " + ", ".join(FAILS) if FAILS else "\nALL PASS")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
