"""PERCEPTION switch and the perception source (design plan section 18; rows M472 to M483, M549; Job 13 step 2). Pure: no scene is loaded.

Checks:
  1. the switch: the default is "sim_truth" (the config's value), the override works, bad values are refused, clear() restores;
  2. make_sim_world_model dispatch (with the world model, the truth source and the perception factory replaced by recorders): "sim_truth" builds the
     single SimGroundTruthSource exactly as before (the same positional arguments, no objects flag); "perception" builds it with objects=False plus the
     perception source, and registers that source; an explicit source="sim_truth" overrides the switch; the stance search's trial pins truth (source text);
  3. PerceptionSource with a stub camera (a CameraFrame built here, no MuJoCo) and the real detector, locator and fusion:
     a. nothing is exported before three sightings (the beaker is tentative), and it is exported after the third;
     b. the detections are not used before their delay has passed (export time >= third capture + delay_s), and the frames come at most rate_hz;
     c. a held beaker follows the pad (the detector's wrong heights do not move it); on release it stays at the last pad position;
     d. no detections, no beaker: nothing is ever exported (no fall-back to the truth, M483).

Run: python experiments/perception_switch_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import perception_source, world_model  # noqa: E402
from src.perception import camera_frames, source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


# ---------------------------------------------------------------- 1. the switch
def check_switch():
    print("1. the switch (src/perception_source.py)")
    perception_source.clear()
    check("config source is sim_truth", PERCEPTION_CFG["source"] == "sim_truth", f"(config {PERCEPTION_CFG['source']!r})")
    check("default setting is sim_truth", perception_source.setting() == "sim_truth")
    perception_source.set_setting("perception")
    check("override to perception", perception_source.setting() == "perception")
    try:
        perception_source.set_setting("camera")
        check("bad value is refused", False)
    except ValueError:
        check("bad value is refused", True)
    check("a refused value does not change the override", perception_source.setting() == "perception")
    perception_source.clear()
    check("clear() restores the config's setting", perception_source.setting() == "sim_truth")
    perception_source.set_setting(None)
    check("set_setting(None) restores the config's setting", perception_source.setting() == "sim_truth")


# ---------------------------------------------------------------- 2. the factory dispatch
class _Recorder:
    """Records how it was built; stands in for SimGroundTruthSource, the perception source and WorldModel."""
    built = []

    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs
        _Recorder.built.append(self)

    def __call__(self, world, t):
        pass


class _FakeWorld:
    def __init__(self, sources=()):
        self.sources = list(sources)
        self.refreshed = []

    def refresh(self, t):
        self.refreshed.append(t)


class _FakeData:
    time = 0.0


def check_dispatch():
    print("2. make_sim_world_model dispatch")
    saved = (world_model.SimGroundTruthSource, world_model.WorldModel)
    saved_factory = source.make_perception_source
    truth_calls, perception_calls = [], []

    class TruthRec(_Recorder):
        def __init__(self, *args, **kwargs):
            truth_calls.append((args, kwargs))
            super().__init__(*args, **kwargs)

    sentinel = object()

    def fake_factory(model, data, beaker_cfg=BEAKER_CFG, seed=0):
        perception_calls.append((model, data, beaker_cfg))
        return sentinel

    try:
        world_model.SimGroundTruthSource = TruthRec
        world_model.WorldModel = _FakeWorld
        source.make_perception_source = fake_factory
        model, data = object(), _FakeData()

        perception_source.clear()
        w = world_model.make_sim_world_model(model, data)
        check("sim_truth: one truth source", len(w.sources) == 1 and isinstance(w.sources[0], _Recorder))
        check("sim_truth: called as before (model, data, task_cfg, beaker_cfg; no objects flag)",
              truth_calls and truth_calls[-1][0] == (model, data, TASK_CFG, BEAKER_CFG) and truth_calls[-1][1] == {}, "")
        check("sim_truth: no perception source is built", perception_calls == [])
        check("sim_truth: refreshed once at the data's time", w.refreshed == [0.0])
        check("sim_truth: nothing registered", perception_source.active() is None)

        perception_source.set_setting("perception")
        w = world_model.make_sim_world_model(model, data)
        truth_now = truth_calls[-1]
        check("perception: the truth source is built without the objects and without the hotplate (hotplate_from_camera, row M1063)", truth_now[1] == {"objects": False, "hotplate": False}, f"(kwargs {truth_now[1]})")
        check("perception: the perception source is the second source", len(w.sources) == 2 and w.sources[1] is sentinel)
        check("perception: the perception factory is called once", len(perception_calls) == 1)
        check("perception: the source is registered for the log", perception_source.active() is sentinel)

        w = world_model.make_sim_world_model(model, data, source="sim_truth")
        check("explicit source=sim_truth overrides the perception switch", len(w.sources) == 1 and truth_calls[-1][1] == {})
        check("explicit source=sim_truth builds no perception source", len(perception_calls) == 1)
        try:
            world_model.make_sim_world_model(model, data, source="lidar")
            check("explicit bad source is refused", False)
        except ValueError:
            check("explicit bad source is refused", True)
    finally:
        world_model.SimGroundTruthSource, world_model.WorldModel = saved
        source.make_perception_source = saved_factory
        perception_source.clear()

    text = (ROOT / "src" / "stance_select.py").read_text()
    check("stance trial pins truth in the source text",
          'dry_world = make_sim_world_model(fc.model, fc.scene_data, task_cfg, source="sim_truth")' in text)


# ---------------------------------------------------------------- 3. the perception source
WIDTH, H = 640, 360            # the eagle camera's image (robot_specs.EAGLE_RESOLUTION)
FOVY = 67.67                   # its vertical field of view, degrees (robot_specs.EAGLE_FOVY_DEG)
F = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
CAM = np.array([0.2, 0.1, 1.3])
R_DOWN = np.eye(3)                       # the camera looks straight down: its -z is the world's -z; x right, y up
BENCH_Z = 0.8
PLATE_POS = np.array([0.5, 0.0, 0.85])
BEAKER_POS = np.array([0.25, 0.1, BENCH_Z])


def project(p):
    """Image (u, v) of world point p for the camera above (R_DOWN, CAM), as the locator's pinhole model."""
    rel = R_DOWN.T @ (np.asarray(p, float) - CAM)
    depth = -rel[2]
    return WIDTH / 2.0 + F * rel[0] / depth, H / 2.0 - F * rel[1] / depth


class StubFrames:
    """A camera stand-in: the beaker's box at its true image position (or no boxes at all); the spot test says every spot is clear."""

    def __init__(self, show_beaker=True):
        self.show = show_beaker
        self.times = []

    def capture(self, world, t, want_depth=False, readings=None):
        # want_depth and readings: the live source passes them while the beaker is held or a look is due; the stand-in renders no depth (frame.depth stays None)
        self.times.append(float(t))
        boxes = {}
        if self.show:
            u, v = project(BEAKER_POS)
            boxes["beaker"] = (u - 30.0, v - 30.0, u + 30.0, v + 30.0, 600)
        return CameraFrame(float(t), CAM.copy(), R_DOWN.copy(), FOVY, WIDTH, H, 0.0, boxes, lambda p: True)


def make_world():
    w = WorldModel()
    w.upsert(Entry("bench", "bench", (), "fixture", np.array([0.0, 0.0, BENCH_Z]), None, {"top_z": BENCH_Z, "top_z_known": True}, "map", 0.0))
    w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
    return w


def make_source(frames, pad_fn=None, seed=3, finger_fn=None):
    det = StandInDetector(PERCEPTION_CFG, seed, glass_objects=("beaker",))
    fus = PerceptionFusion(PERCEPTION_CFG)
    data = _Clock()
    return source.PerceptionSource(frames, det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=data, pad_fn=pad_fn, finger_fn=finger_fn), data


class _Clock:
    time = 0.0


def run_ticks(src, world, data, t_from, t_to, dt=0.01, hook=None):
    """Steps the simulator clock from t_from to t_to (inclusive) and refreshes the world at each tick; hook(t) runs before each refresh."""
    n0, n1 = round(t_from / dt), round(t_to / dt)
    for k in range(n0, n1 + 1):
        data.time = round(k * dt, 6)
        if hook is not None:
            hook(data.time)
        world.refresh(data.time)


def check_source():
    print("3. PerceptionSource (stub camera, real detector, locator and fusion)")
    # a. three sightings before the export; b. delay and rate
    frames = StubFrames()
    world = make_world()
    src, data = make_source(frames)
    world.sources = [src]
    run_ticks(src, world, data, 0.0, 0.5)
    check("a. no beaker before the third sighting", not any(e.id == "beaker" for e in world.entries()), f"(sightings so far {src.stats['sightings']})")
    check("a. two sightings have been fused by t = 0.5 s", src.stats["sightings"] == 2 and src.fusion.objects, f"(sightings {src.stats['sightings']})")
    run_ticks(src, world, data, 0.51, 0.7)
    check("a. the beaker is exported after the third sighting", any(e.id == "beaker" for e in world.entries()))
    e = world.get("beaker")
    check("a. the entry is found by the detector", e.found == "detector")
    world2 = make_world()
    src2, data2 = make_source(StubFrames())
    world2.sources = [src2]
    first = None
    for k in range(0, 101):
        data2.time = round(k * 0.01, 6)
        world2.refresh(data2.time)
        if first is None and any(x.id == "beaker" for x in world2.entries()):
            first = data2.time
    check("b. exported no earlier than the third capture plus the delay", first is not None and first >= 0.4 + PERCEPTION_CFG["delay_s"] - 1e-9,
          f"(first export at {first})")
    gaps = np.diff(frames.times) if len(frames.times) > 1 else np.array([])
    check("b. frames come at most rate_hz per second of sim time", gaps.size > 0 and float(gaps.min()) >= 1.0 / PERCEPTION_CFG["rate_hz"] - 1e-6,
          f"(min gap {float(gaps.min()) if gaps.size else float('nan'):.4f} s, frames {len(frames.times)})")
    truth = BEAKER_POS
    est = world.get("beaker").position
    err = float(np.linalg.norm(est[:2] - truth[:2]))
    check("a. the stand-in estimate is near the true spot (within 2 cm for this view)", err < 0.02, f"(error {1000 * err:.2f} mm)")
    check("a. the entry stands upright and on the bench", world.get("beaker").axis is not None and abs(float(est[2]) - BENCH_Z) < 1e-9
          and world.get("beaker").properties["supported_by"] == "bench")

    # c. a held beaker follows the pad; on release it stays at the last pad position. "Held" is the FINGER evidence (David's Dec 20/21 decisions, row M947):
    # scripted fingers stop at the beaker's width, squeezing, with the pad on the beaker; the signal values are those of experiments/perception_robot_moves_test.py
    CLOSE_TARGET = 0.0                                 # m: the gripper target the pick routine sends while closing and holding (src/mpvi_modules.py:656, position 0.0)
    OPEN, GRIP, SQUEEZE = 0.044, 0.0368, 5.0           # m, m, N: finger travel open, at the grasp (the beaker's 70 mm width), and a closing squeeze
    pad = {"p": np.array([0.3, 0.1, 0.95])}
    fingers = {"travel": OPEN, "force": 0.0, "target": None}

    def pad_fn(w, side):
        return pad["p"].copy()

    def finger_fn(w, side):
        if side != "left":
            return None
        return (fingers["travel"], fingers["force"]) if fingers["target"] is None else (fingers["travel"], fingers["force"], fingers["target"])

    frames3 = StubFrames()
    world3 = make_world()
    src3, data3 = make_source(frames3, pad_fn=pad_fn, finger_fn=finger_fn)
    world3.sources = [src3]
    run_ticks(src3, world3, data3, 0.0, 0.6)
    check("c. the beaker is confirmed before the hold", any(x.id == "beaker" for x in world3.entries()))
    name3 = src3._beaker_name()
    pad["p"] = src3.fusion.objects[name3].estimate + np.array([0.0, 0.0, 0.05])      # the pad on the beaker (5 cm above its base point, as perception_robot_moves_test)
    src3.set_arm_busy(True)                            # the arm works during the grasp and the carry: no look starts meanwhile (row M964)
    world3.set_held("left", "beaker")                  # the world model's statement of the hold, as the control loop writes it; the held decision is the fingers'
    for k in range(1, 11):                             # the fingers close and stop at the width
        fingers["travel"], fingers["force"], fingers["target"] = max(GRIP, OPEN - 0.0008 * k), -SQUEEZE, CLOSE_TARGET
        data3.time = round(0.6 + 0.01 * k, 6)
        world3.refresh(data3.time)
    fingers["travel"] = GRIP
    for k in range(11, 31):                            # stopped and squeezing for the grasp confirm time
        data3.time = round(0.6 + 0.01 * k, 6)
        world3.refresh(data3.time)
    check("c. the finger evidence has set the hold (not the world model's say-so)", src3.moves.is_held(name3) and src3.fusion.objects[name3].held)
    off3 = src3.fusion.objects[name3].estimate - pad["p"]      # the grasp offset
    for k in range(1, 21):
        pad["p"] = pad["p"] + np.array([0.01, 0.0, 0.0])
        data3.time = round(0.9 + 0.01 * k, 6)
        world3.refresh(data3.time)
    held_pos = world3.get("beaker").position
    check("c. the held beaker is at the pad (plus the grasp offset; detections at the bench do not move it)", np.allclose(held_pos, pad["p"] + off3, atol=1e-9),
          f"(entry {np.round(held_pos, 4)}, pad {np.round(pad['p'], 4)}, offset {np.round(off3, 4)})")
    check("c. the held beaker is not located again: still one beaker object", sum(o.label == "beaker" for o in src3.fusion.objects.values()) == 1,
          f"(objects {[o.name for o in src3.fusion.objects.values()]})")
    check("c. the entry keeps held_by left", world3.get("beaker").properties["held_by"] == "left")
    last = pad["p"].copy()
    fingers["travel"], fingers["force"], fingers["target"] = GRIP, +1.0, OPEN   # the release: the target goes to the open value (0.044, the pick routine's release) before the fingers have moved; the opening push is positive
    data3.time = round(data3.time + 0.01, 6)
    world3.refresh(data3.time)
    world3.set_held("left", None)
    pad["p"] = np.array([0.9, 0.9, 0.9])               # the hand has moved on; the release point is the last pad position (plus the offset)
    data3.time = round(data3.time + 0.01, 6)
    world3.refresh(data3.time)
    released = world3.get("beaker").position
    check("c. on release the beaker stays at the last pad position (plus the grasp offset)", np.allclose(released, last + off3, atol=1e-9) and not src3.moves.is_held(name3),
          f"(entry {np.round(released, 4)})")
    check("c. after release nothing holds it", world3.get("beaker").properties["held_by"] is None)

    # d. no detections, no beaker: never exported
    world4 = make_world()
    src4, data4 = make_source(StubFrames(show_beaker=False))
    world4.sources = [src4]
    run_ticks(src4, world4, data4, 0.0, 3.0)
    check("d. no detections: the beaker is never exported (no fall-back to the truth, M483)", not any(x.id == "beaker" for x in world4.entries()))


def check_spot_test():
    """The "seen empty" test of a spot (camera_frames._spot_visible): pure geometry on a made-up segmentation image (no render)."""
    print("4. the spot test (the 'moved' rule's visibility, camera_frames._spot_visible)")
    seg = np.full((H, WIDTH), -1, dtype=int)            # background everywhere
    occupied = np.zeros(10, dtype=bool)
    occupied[7] = True                                  # geom 7 is an object (or the robot)
    u, v = project(BEAKER_POS)
    spot = lambda p, s=seg: camera_frames._spot_visible(p, CAM, R_DOWN, s, occupied, FOVY, WIDTH, H)  # noqa: E731
    check("background at the spot: seen empty", spot(BEAKER_POS))
    check("a point outside the image is not seen", not spot(np.array([5.0, 0.0, BENCH_Z])))
    check("a point above the camera is not seen", not spot(np.array([0.2, 0.1, 2.0])))
    seg2 = seg.copy()
    seg2[int(v), int(u)] = 7
    check("an object at the spot: not seen empty", not spot(BEAKER_POS, seg2))
    seg3 = seg.copy()
    seg3[int(v), int(u)] = 3                            # a bench geom (not occupied)
    check("the bench at the spot: seen empty", spot(BEAKER_POS, seg3))


def main():
    check_switch()
    check_dispatch()
    check_source()
    check_spot_test()
    print("PASS" if not FAILS else f"FAIL ({len(FAILS)}): " + ", ".join(FAILS))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
