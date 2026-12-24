"""PERCEPTION shared source: one perception chain per simulation (design plan section 18; row M549; Job 13 step 2). Pure: no scene is loaded.

Every world model of one simulation shares one PerceptionSource (src/perception_source.py, src/perception/source.py), so the pick and the safety
filter fuse one set of sightings and the passive log reads the same source. Checks:
  1. make_sim_world_model, perception setting: two calls with the same (model, data) build ONE source (the factory runs once), and both worlds'
     source lists hold it and it is the registered one; a different data object (or model) gets a new source;
  2. two worlds calling at the same simulator time advance the chain once: the frames captured equal a single-world run's, the second world's call
     at a time adds no frame, and both worlds get the beaker entry;
  3. the hold is the FINGER evidence (David's Dec 20/21 decisions, row M947), scripted: fingers stopped at the beaker's width, squeezing, pad on the
     beaker. Whichever world advances the chain, the grasp, the following of the pad and the release are seen by calls from the other world too;
     a hold stated on the world model alone (no finger evidence) does NOT make the beaker follow the hand.

Run: python experiments/perception_shared_source_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import perception_source, world_model  # noqa: E402
from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

PASSED, TOTAL = [], []


def check(name, cond, detail=""):
    TOTAL.append(name)
    if cond:
        PASSED.append(name)
    print(f"  {'PASS' if cond else 'FAIL'}  {name} {detail}")


# ---------------------------------------------------------------- shared helpers (as in perception_switch_test.py)
WIDTH, H = 640, 360            # the eagle camera's image (robot_specs.EAGLE_RESOLUTION)
FOVY = 67.67                   # its vertical field of view, degrees (robot_specs.EAGLE_FOVY_DEG)
F = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
CAM = np.array([0.2, 0.1, 1.3])
R_DOWN = np.eye(3)             # the camera looks straight down
BENCH_Z = 0.8
PLATE_POS = np.array([0.5, 0.0, 0.85])
BEAKER_POS = np.array([0.25, 0.1, BENCH_Z])
PAD = np.array([0.3, 0.1, 0.95])
# finger signal values: the same as experiments/perception_robot_moves_test.py (OPEN, GRIP, SQUEEZE; closing step 0.8 mm per 10 ms tick)
CLOSE_TARGET = 0.0   # m: the gripper target the pick routine sends while closing and holding (src/mpvi_modules.py:656, position 0.0)
OPEN, GRIP = 0.044, 0.0368   # m: finger travel open, and at the grasp (the beaker's 70 mm width)
SQUEEZE = 5.0                # N: a closing squeeze (the actuator force is negative while closing)


def project(p):
    """Image (u, v) of world point p for the camera above (R_DOWN, CAM), as the locator's pinhole model."""
    rel = R_DOWN.T @ (np.asarray(p, float) - CAM)
    depth = -rel[2]
    return WIDTH / 2.0 + F * rel[0] / depth, H / 2.0 - F * rel[1] / depth


class StubFrames:
    """A camera stand-in: the beaker's box at its true image position; the spot test says every spot is clear. Records the capture times."""

    def __init__(self):
        self.times = []

    def capture(self, world, t, want_depth=False, readings=None):
        # want_depth and readings: the live source passes them while the beaker is held or a look is due; the stand-in renders no depth (frame.depth stays None)
        self.times.append(float(t))
        u, v = project(BEAKER_POS)
        boxes = {"beaker": (u - 30.0, v - 30.0, u + 30.0, v + 30.0, 600)}
        return CameraFrame(float(t), CAM.copy(), R_DOWN.copy(), FOVY, WIDTH, H, 0.0, boxes, lambda p: True)


class _Clock:
    time = 0.0


class _FakeWorld:
    """Stands in for WorldModel in the factory check (records its sources; no refresh)."""

    def __init__(self, sources=()):
        self.sources = list(sources)

    def refresh(self, t):
        pass


class _Truth:
    """Stands in for SimGroundTruthSource in the factory check."""

    def __init__(self, *args, **kwargs):
        pass

    def __call__(self, world, t):
        pass


def make_world():
    w = WorldModel()
    w.upsert(Entry("bench", "bench", (), "fixture", np.array([0.0, 0.0, BENCH_Z]), None, {"top_z": BENCH_Z, "top_z_known": True}, "map", 0.0))
    w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
    return w


def make_source(frames, pad_fn=None, seed=3, model=None, data=None, finger_fn=None):
    det = StandInDetector(PERCEPTION_CFG, seed, glass_objects=("beaker",))
    fus = PerceptionFusion(PERCEPTION_CFG)
    data = data if data is not None else _Clock()
    return source.PerceptionSource(frames, det, fus, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data, pad_fn=pad_fn, finger_fn=finger_fn), data


def has_beaker(w):
    return any(e.id == "beaker" for e in w.entries())


# ---------------------------------------------------------------- 1. one source per simulation (the factory reuse)
def check_factory_reuse():
    print("1. make_sim_world_model: one perception source per simulation")
    saved = (world_model.SimGroundTruthSource, world_model.WorldModel, source.make_perception_source)
    built = []

    def fake_factory(model, data, beaker_cfg=BEAKER_CFG, seed=0):
        """Builds the real PerceptionSource (with the model and data it was made for), so the reuse rule's model/data test has something to read."""
        s, _ = make_source(StubFrames(), model=model, data=data)
        built.append(s)
        return s

    try:
        world_model.SimGroundTruthSource = _Truth
        world_model.WorldModel = _FakeWorld
        source.make_perception_source = fake_factory
        perception_source.clear()
        perception_source.set_setting("perception")
        model, data = object(), _Clock()
        w1 = world_model.make_sim_world_model(model, data)
        w2 = world_model.make_sim_world_model(model, data)
        check("two calls, same (model, data): the factory runs once", len(built) == 1, f"(factory calls {len(built)})")
        check("both worlds' source lists hold the one source", w1.sources[1] is built[0] and w2.sources[1] is built[0])
        check("the registered source is that one (the log reads it)", perception_source.active() is built[0])
        w3 = world_model.make_sim_world_model(model, _Clock())
        check("a different data object gets a new source", len(built) == 2 and w3.sources[1] is built[1] and perception_source.active() is built[1])
        w4 = world_model.make_sim_world_model(object(), _Clock())
        check("a different model gets a new source", len(built) == 3 and w4.sources[1] is built[2] and perception_source.active() is built[2])
        w5 = world_model.make_sim_world_model(object(), _Clock(), source="sim_truth")
        check("sim_truth builds no source and leaves the registered one alone", len(w5.sources) == 1 and perception_source.active() is built[2])
    finally:
        world_model.SimGroundTruthSource, world_model.WorldModel, source.make_perception_source = saved
        perception_source.clear()


# ---------------------------------------------------------------- 2. two worlds, one chain
def run_single_reference(t_end=0.7, dt=0.01):
    """The same timeline with one world: the reference for the frames captured."""
    frames = StubFrames()
    src, clock = make_source(frames)
    w = make_world()
    for k in range(0, round(t_end / dt) + 1):
        clock.time = round(k * dt, 6)
        src(w, clock.time)
    return src, frames, w


def check_one_chain():
    print("2. two worlds at one simulator time advance the chain once")
    ref_src, ref_frames, _ = run_single_reference()
    frames = StubFrames()
    src, clock = make_source(frames)
    wa, wb = make_world(), make_world()
    b_adds = []
    for k in range(0, round(0.7 / 0.01) + 1):
        clock.time = round(k * 0.01, 6)
        src(wa, clock.time)
        before = src.stats["frames"]
        src(wb, clock.time)
        b_adds.append(src.stats["frames"] - before)
    check("the chain captured the same frames as one world (frames counted once)", src.stats["frames"] == ref_src.stats["frames"] and src.stats["frames"] > 0,
          f"(two worlds {src.stats['frames']}, one world {ref_src.stats['frames']})")
    check("the captures happen at the same times as one world", frames.times == ref_frames.times)
    check("no capture time is repeated", len(set(frames.times)) == len(frames.times))
    check("the second world's call at each time adds no frame", all(x == 0 for x in b_adds), f"(added {sum(b_adds)})")
    check("the sightings are fused once (same count as one world)", src.stats["sightings"] == ref_src.stats["sightings"],
          f"(two worlds {src.stats['sightings']}, one world {ref_src.stats['sightings']})")
    check("both worlds get the beaker entry exported", has_beaker(wa) and has_beaker(wb))
    if has_beaker(wa) and has_beaker(wb):
        check("both worlds' beaker entries are the same estimate", np.allclose(wa.get("beaker").position, wb.get("beaker").position, atol=1e-12))


# ---------------------------------------------------------------- 3. the hold is the finger evidence
def check_hold_from_finger_evidence():
    print("3. the hold is the finger evidence (scripted); a world-model hold alone does not move the beaker")
    pad_calls = []
    pad = {"p": PAD.copy()}
    fingers = {"travel": OPEN, "force": 0.0, "target": None}

    def pad_fn(w, side):
        pad_calls.append((w, side))
        return pad["p"].copy()

    def finger_fn(w, side):
        if side != "left":
            return None                                                                  # the right hand gives no signal
        return (fingers["travel"], fingers["force"]) if fingers["target"] is None else (fingers["travel"], fingers["force"], fingers["target"])

    src, clock = make_source(StubFrames(), pad_fn=pad_fn, finger_fn=finger_fn)
    wa, wb = make_world(), make_world()
    k = {"i": 0}

    def tick(first_b=True):
        """One simulator time (10 ms): both worlds call; world B first when first_b (it then advances the chain), else world A."""
        k["i"] += 1
        clock.time = round(k["i"] * 0.01, 6)
        for w in ((wb, wa) if first_b else (wa, wb)):
            src(w, clock.time)

    while k["i"] < 60:                                    # both worlds call at each time; the beaker is confirmed before the hold
        tick(first_b=False)
    check("the beaker is confirmed before the hold", has_beaker(wa) and has_beaker(wb))
    name = src._beaker_name()
    est0 = src.fusion.objects[name].estimate.copy()
    pad["p"] = est0 + np.array([0.0, 0.0, 0.05])          # the pad on the beaker (as perception_robot_moves_test: 5 cm above the base point)

    set_calls = []
    orig_set = src.fusion.set_held

    def spy_set(n, pos, *args, **kwargs):
        set_calls.append((n, np.asarray(pos, float).copy()))
        return orig_set(n, pos, *args, **kwargs)

    src.fusion.set_held = spy_set

    # the new check: a hold stated on the world model alone, no finger evidence (fingers open, no squeeze), does not make the beaker follow the hand
    wb.set_held("left", "beaker")
    for step in range(30):
        pad["p"] = est0 + np.array([0.01 * (step + 1), 0.0, 0.05])        # the hand moves 30 cm away while the world model says it holds the beaker
        tick(first_b=False)
    o = src.fusion.objects[name]
    check("a hold stated on the world model alone (no finger evidence): the beaker is not held", not src.moves.is_held(name) and not o.held)
    check("a hold stated on the world model alone: fusion.set_held is never called", len(set_calls) == 0, f"(calls {len(set_calls)})")
    check("a hold stated on the world model alone: the beaker does not follow the hand", float(np.linalg.norm(o.estimate - est0)) < 0.01
          and float(np.linalg.norm(o.estimate[:2] - pad["p"][:2])) > 0.25, f"(estimate {np.round(o.estimate, 4)}, pad {np.round(pad['p'], 4)})")
    wb.set_held("left", None)
    pad["p"] = est0 + np.array([0.0, 0.0, 0.05])
    tick(first_b=False)

    src.set_arm_busy(True)                                # the arm is working (the grasp and the carry): no look starts meanwhile (row M964)
    # the scripted grasp: fingers close on the beaker, stop at its width, squeezing (>= grasp_confirm_s), the pad on the beaker; world B advances the chain
    n_before = len(pad_calls)
    for i in range(10):
        fingers["travel"], fingers["force"], fingers["target"] = max(GRIP, OPEN - 0.0008 * (i + 1)), -SQUEEZE, CLOSE_TARGET
        tick(first_b=True)
    fingers["travel"] = GRIP
    for i in range(20):
        tick(first_b=True)
    check("the finger evidence sets the hold: fusion.set_held is called (seen through a chain world B advanced)", len(set_calls) >= 1 and src.moves.is_held(name)
          and o.held, f"(calls {len(set_calls)})")
    new_calls = pad_calls[n_before:]
    check("the pad is read through world B, for the left hand only", len(new_calls) > 0 and all(w is wb and s == "left" for w, s in new_calls),
          f"({len(new_calls)} pad reads, all world B, left)")
    check("the pad is never read through world A while B advances the chain", not any(w is wa for w, _ in new_calls))
    off = o.estimate - pad["p"]                           # the grasp offset: estimate minus pad (constant while held)
    pad["p"] = pad["p"] + np.array([0.05, 0.02, 0.03])    # the hand moves; the fingers hold
    tick(first_b=True)
    check("the held beaker sits at the pad (plus the grasp offset)", np.allclose(o.estimate, pad["p"] + off, atol=1e-12),
          f"(estimate {np.round(o.estimate, 4)}, pad {np.round(pad['p'], 4)}, offset {np.round(off, 4)})")
    check("world A itself says nothing is held", wa.get("beaker").properties["held_by"] is None)

    n_before = len(set_calls)
    last = pad["p"].copy()
    fingers["travel"], fingers["force"], fingers["target"] = GRIP, +1.0, OPEN   # the release: the target goes to the open value (0.044, the pick routine's release) before the fingers have moved; the opening push is positive
    tick(first_b=True)
    check("the release (fingers open) is seen: not held, and the beaker stays at the last pad position (plus the offset)",
          not src.moves.is_held(name) and not o.held and np.allclose(o.estimate, last + off, atol=1e-12), f"(estimate {np.round(o.estimate, 4)})")
    pad["p"] = np.array([0.9, 0.9, 0.9])                  # the hand has moved on
    n_pad = len(pad_calls)
    tick(first_b=False)
    tick(first_b=False)
    check("with nothing held, no further set_held call", len(set_calls) == n_before + 0 and np.allclose(o.estimate, last + off, atol=1e-2),
          f"(calls {len(set_calls)}, before {n_before})")
    check("after the release the pad is not read (nothing presses, nothing is held)", len(pad_calls) == n_pad)


def main():
    check_factory_reuse()
    check_one_chain()
    check_hold_from_finger_evidence()
    perception_source.clear()
    print(f"total: {len(PASSED)} of {len(TOTAL)} checks passed")
    ok = len(PASSED) == len(TOTAL)
    print("PASS" if ok else f"FAIL ({len(TOTAL) - len(PASSED)} failed)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
