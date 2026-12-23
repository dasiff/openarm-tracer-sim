"""PERCEPTION camera waits for the robot's spawn (Step 2b, David Dec 20; row M942), and the camera ticks on its own (Step 2c-i; row M943).

Pure: no scene is loaded (the frames are a stub; the detector and the fusion are the real ones).
Checks:
  1. a source created disabled (enabled=False) captures nothing and produces no detection and no fusion update, through world refreshes and tick();
  2. after enable() the camera captures: tick() at the simulator's time gives a frame, and the detector and the fusion run;
  3. tick() does nothing while no world has called the source (the episode runner's tick has no world before the plan's first refresh);
  4. a source built without the flag is enabled (the tests and experiments that build a source directly keep working);
  5. the old truth-based checkpoint is gone: PERCEPTION_CFG has no "frame_pose_gate_m", and CameraFrame has no "valid" field (row M900 superseded by M942).

Run: python experiments/perception_spawn_wait_test.py   (exit 0 = pass).
"""

import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import world_model  # noqa: E402
from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


class Clock:
    """The simulator's clock: the source reads data.time."""
    time = 0.0


class StubFrames:
    """The camera: records each capture; the frame has no boxes (no beaker is in view)."""

    def __init__(self):
        self.calls = []

    def capture(self, world, t):
        self.calls.append(float(t))
        return CameraFrame(float(t), np.zeros(3), np.eye(3), 60.0, 640, 360, 0.0, {}, lambda p: False)


class RecDetector(StandInDetector):
    """The real stand-in detector, recording the frames it is given."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.detect_calls = 0

    def detect(self, *args, **kwargs):
        self.detect_calls += 1
        return super().detect(*args, **kwargs)


class RecFusion(PerceptionFusion):
    """The real fusion, recording the updates it is given."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.update_calls = 0

    def update(self, *args, **kwargs):
        self.update_calls += 1
        return super().update(*args, **kwargs)


def make(enabled=None):
    """A source with a stub camera, the real detector and fusion, and a clock; enabled is passed only when given."""
    frames, det, fus, clock = StubFrames(), RecDetector(PERCEPTION_CFG, 0, glass_objects=("beaker",)), RecFusion(PERCEPTION_CFG), Clock()
    kwargs = {} if enabled is None else {"enabled": enabled}
    src = source.PerceptionSource(frames, det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=clock, **kwargs)
    return src, frames, det, fus, clock


def main():
    print("1. a source created disabled captures nothing")
    src, frames, det, fus, clock = make(enabled=False)
    world = world_model.WorldModel([src])
    check("created disabled", src.enabled is False)
    for k in range(40):
        clock.time = 0.05 * k
        world.refresh(clock.time)
        src.tick()
    check("no camera capture before enable (refreshes and ticks)", frames.calls == [], f"captures {frames.calls[:3]}")
    check("no detection before enable", det.detect_calls == 0, f"detect calls {det.detect_calls}")
    check("no fusion update (no sighting) before enable", fus.update_calls == 0, f"update calls {fus.update_calls}")
    check("no beaker entry before enable", not world.entries() or "beaker" not in [e.id for e in world.entries()])

    print("2. after enable() the camera captures and runs")
    src.enable()
    check("enable() sets the flag", src.enabled is True)
    clock.time = 2.0
    src.tick()
    check("tick() after enable captures a frame at the simulator's time", frames.calls == [2.0], f"captures {frames.calls}")
    check("the detector ran on that frame", det.detect_calls >= 1, f"detect calls {det.detect_calls}")
    for k in range(1, 21):
        clock.time = 2.0 + 0.05 * k
        src.tick()
    check("the camera keeps capturing on each tick (about the detector rate)", len(frames.calls) >= 2, f"captures {len(frames.calls)}")
    check("the fusion runs once the frames are ready", fus.update_calls >= 1, f"update calls {fus.update_calls}")
    n = len(frames.calls)
    src.tick()
    check("a second tick at the same time does not capture again", len(frames.calls) == n)

    print("3. tick() with no world registered does nothing")
    src2, frames2, _, _, clock2 = make(enabled=True)
    clock2.time = 1.0
    src2.tick()
    check("no world yet: no capture", frames2.calls == [], f"captures {frames2.calls}")

    print("4. the default is enabled (direct builds keep working)")
    src3, _, _, _, _ = make()
    check("default enabled", src3.enabled is True)

    print("5. the truth-based checkpoint is gone")
    check("PERCEPTION_CFG has no frame_pose_gate_m", "frame_pose_gate_m" not in PERCEPTION_CFG)
    check("CameraFrame has no valid field", "valid" not in {f.name for f in dataclasses.fields(CameraFrame)})

    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    sys.exit(0 if not FAILS else 1)


if __name__ == "__main__":
    main()
