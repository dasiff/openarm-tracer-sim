"""Two real beakers in one camera frame (row M1040; David, Dec 24, 15:47). Needs the scene (the camera stand-in renders it); no robot motion.

The stand-in recognizer reports every object in view, one entry each, in the form a recognition net reports (a box and a label per detection; row M1039). This builds the
task scene with a SECOND real beaker (the same hollow beaker as the first, a second body "task_beaker_b", added through load_task's extra_hooks), stands it 10 cm
to the camera's right of the first on the bench, and runs the real chain (camera stand-in, detector, fusion) for 3 s of simulated time.

ONE check: both beakers are reported as separate entries and are not merged:
  * the frame lists two "beaker" entries, from two different bodies (CameraFrame.objects);
  * the detector gives two detections per frame, both labelled "beaker" (stats: detections = 2 x frames);
  * the fusion ends with exactly two beaker objects, both confirmed, each within 1.5 cm of one of the two true beaker positions (the tolerance of the other
    tests' position checks), one object per beaker, and each was seen together with the other (the merge rule, row M1031, has nothing to merge);
  * neither is flagged moved.

The model's anti-aliasing of the segmentation render is switched off for this scene (spec.visual.quality.offsamples = 0): with it on, the blended id colours
between two neighbouring beakers can fall outside the renderer's table and the render raises IndexError (noticed, not changed: see docs/reports/*_standin_output_build.md).

Run: python experiments/perception_two_beakers_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import base_pose_source  # noqa: E402
from src.beaker import add_hollow_beaker  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

SECOND = "task_beaker_b"
GAP_M = 0.10            # the second beaker's distance to the camera's right of the first (m): both are then wholly in view and apart
TOL_M = 0.015           # m: the position tolerance the other perception tests use ("within 1.5 cm of the truth")
SEED = 3
T_END, DT = 3.0, 0.05   # s


def add_second_beaker(spec):
    """load_task hook: switches the segmentation's anti-aliasing off and adds a second real hollow beaker (a free body) to the spec."""
    spec.visual.quality.offsamples = 0
    body = spec.worldbody.add_body(name=SECOND, pos=[0, 0, 1.0])
    body.add_freejoint(name=f"{SECOND}_free")
    body.add_site(name=f"{SECOND}_base", pos=[0, 0, 0], size=[0.004, 0, 0], rgba=[1, 0, 0, 0], group=4)
    add_hollow_beaker(spec, {**BEAKER_CFG, "body": SECOND})


def main():
    base_pose_source.set_setting("sim_truth_stand_in")           # the scene is not run with a localizer: the stand-in says so (NAV-12)
    sim = load_task(cameras=True, extra_hooks=[add_second_beaker])
    model, data = sim.model, sim.data
    first_adr = model.joint("task_beaker_free").qposadr[0]
    second_adr = model.joint(f"{SECOND}_free").qposadr[0]
    data.qpos[second_adr:second_adr + 7] = [*data.qpos[first_adr:first_adr + 3], 1, 0, 0, 0]
    mujoco.mj_forward(model, data)
    world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG)])
    world.refresh(0.0)
    frames = CameraFrames(model, data, {"beaker": ("task_beaker", SECOND), "hotplate": "task_hotplate"})
    right = np.asarray(frames.capture(world, 0.0).cam_R)[:, 0].copy()      # the camera's right, level
    right[2] = 0.0
    right /= np.linalg.norm(right)
    data.qpos[second_adr:second_adr + 3] = data.qpos[first_adr:first_adr + 3] + GAP_M * right
    mujoco.mj_forward(model, data)
    truth = [np.array(data.qpos[first_adr:first_adr + 3]), np.array(data.qpos[second_adr:second_adr + 3])]
    frames._last = None

    shot = frames.capture(world, 0.0)
    beaker_entries = [o for o in (shot.objects or []) if o.label == "beaker"]
    frames._last = None
    src = PerceptionSource(frames, StandInDetector(PERCEPTION_CFG, SEED, glass_objects=("beaker",)), PerceptionFusion(PERCEPTION_CFG), PERCEPTION_CFG, BEAKER_CFG,
                           model=model, data=data, enabled=True)
    for k in range(1, int(round(T_END / DT)) + 1):
        data.time = k * DT
        src(world, data.time)
    objs = sorted((o for o in src.fusion.objects.values() if o.label == "beaker"), key=lambda o: o.name)
    near = [min(range(2), key=lambda j: float(np.linalg.norm(o.estimate[:2] - truth[j][:2]))) for o in objs]
    err = [float(np.linalg.norm(o.estimate[:2] - truth[j][:2])) for o, j in zip(objs, near)]
    ok = (len(beaker_entries) == 2 and len({o.instance for o in beaker_entries}) == 2
          and src.stats["frames"] > 0 and src.stats["detections"] == 2 * src.stats["frames"]
          and len(objs) == 2 and all(o.status == "confirmed" for o in objs) and sorted(near) == [0, 1] and max(err) <= TOL_M
          and all(set(o.seen_together) == {p.name for p in objs} - {o.name} for o in objs)
          and all(getattr(o, "moved_flag", None) is None for o in objs))
    detail = (f"entries {[(o.label, o.instance, o.px) for o in beaker_entries]}; stats {src.stats}; fused {[(o.name, o.status, round(e * 1000, 1)) for o, e in zip(objs, err)]} "
              f"(error mm); seen_together {[sorted(o.seen_together) for o in objs]}")
    print(("PASS" if ok else "FAIL") + "  two real beakers in one frame: two entries, two detections a frame, two fused objects, not merged")
    print("      " + detail)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
