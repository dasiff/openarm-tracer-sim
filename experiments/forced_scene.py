"""Shared stubs for the forced-scenario tests (task 2f, David's Dec 20 rules; PROVISIONAL, sim not run). Pure numpy: no simulator, no MuJoCo.

Not a test (no check() of its own, nothing to run): the forced_*_test.py files import it.

The camera is a STUB: a flat bench at z = 0 seen straight down from CAM (1.0 m up). The test writes the beaker's TRUE base point into
Scene.obj (None = not on the bench) and adds painted regions (an arm, a hole) to Scene.paint. The stub renders the bench at depth 1.0 m, the
beaker as a rectangle at depth 1 - (z + height), then the painted regions on top. Its detector reports the beaker on every frame where the
beaker's centre is in view and not under the arm; the sighting it reports is the TRUE base point with sd SD (a scripted stand-in for the bench-plane
locator, which is not what these tests check). An unsettled object is located by the REAL depth locator (PerceptionSource._depth_sighting, row M945),
because the frame carries the painted depth.

Real code under test: src/perception/fusion.py, look_result.py, look_routine.py, robot_moves.py, the PerceptionSource chain (src/perception/source.py),
the orchestrator (src/orchestrator.py) and the end-of-run report (src/end_of_run_report.py).
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import look_routine as lr  # noqa: E402
from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.perception.locator import known_height, known_radius  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

W, H, FOVY = 640, 360, 60.0
CAM = np.array([0.0, 0.0, 1.0])          # the camera's position: 1.0 m above the bench, straight down
EYE = np.eye(3)                          # columns x, y, z: the camera looks down its -z axis
FWD = np.array([0.0, 0.0, -1.0])         # its viewing direction
BEAKER = "beaker"
H_B = float(known_height(BEAKER))        # m: the beaker's catalogue height (0.10 m)
R_B = float(known_radius(BEAKER))        # m: its catalogue radius (0.035 m)
SD = 0.01                                # m: sd of the scripted sighting
FLOOR = 0.005                            # m: the steady-offset part of that sighting
DELAY = float(PERCEPTION_CFG["delay_s"])  # s: a detection is ready this long after its frame
EST = np.array([0.30, 0.0, 0.0])         # the beaker's base point on the bench (the usual spot)


def project_point(p):
    """(u, v, in_view) of a world point on the camera's image (the pinhole model of the look routine)."""
    u, v, _along, inside = lr.project(np.asarray(p, float).reshape(1, 3), CAM, EYE, FOVY, W, H)
    return float(u[0]), float(v[0]), bool(inside[0])


def object_rect(pos):
    """The pixel rectangle (u0, u1, v0, v1) of an object whose base point is pos (its base square and its top, clipped to the image)."""
    pts = [[pos[0] + sx * R_B, pos[1] + sy * R_B, z] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for z in (pos[2], pos[2] + H_B)]
    u, v, _a, _i = lr.project(np.array(pts, float), CAM, EYE, FOVY, W, H)
    return (int(max(0, math.floor(u.min()))), int(min(W, math.ceil(u.max()))), int(max(0, math.floor(v.min()))), int(min(H, math.ceil(v.max()))))


def rect_around(u, v, half_px):
    """A small square (u0, u1, v0, v1) of pixels centred on (u, v)."""
    return (int(u - half_px), int(u + half_px), int(v - half_px), int(v + half_px))


def arm(rect):
    """A painted region of the robot's own body (depth 0.5 m: in front of the bench) over the rectangle."""
    return (*rect, 0.5, True)


def hole(rect):
    """A painted region with no depth (a hole in the depth image) over the rectangle."""
    return (*rect, None, False)


class Scene:
    """The stub world: the beaker's true base point (None = removed), the painted arm and holes, and the sighting sd."""

    def __init__(self, obj=None):
        self.obj = None if obj is None else np.asarray(obj, float).copy()
        self.paint = []            # (u0, u1, v0, v1, depth m or None for a hole, robot bool), painted in order over the object

    def robot_at(self, u, v):
        """True when the robot's own body is painted at pixel (u, v)."""
        for u0, u1, v0, v1, _d, robot in self.paint:
            if robot and u0 <= u < u1 and v0 <= v < v1:
                return True
        return False

    def spot_visible(self, p):
        """True when the spot p is in view and not under the robot's body (the stub's "visible" for the not-found rule)."""
        u, v, inside = project_point(p)
        return bool(inside and not self.robot_at(u, v))


class Camera:
    """The camera stub. capture() is the frame maker the source calls; a look frame (readings given) and a depth frame carry depth and the robot mask."""

    def __init__(self, scene):
        self.scene = scene

    def capture(self, world, t, want_depth=False, readings=None):
        sc = self.scene
        boxes = {}
        if sc.obj is not None:
            u, v, inside = project_point(sc.obj + np.array([0.0, 0.0, 0.5 * H_B]))
            if inside and not sc.robot_at(u, v):
                rect = object_rect(sc.obj)
                sight = Sighting(BEAKER, sc.obj.copy(), SD, FLOOR)
                # the detection box is (u0, v0, u1, v1), as the detector gives it (src/perception/detector.py); rect is (u0, u1, v0, v1)
                boxes[BEAKER] = SimpleNamespace(box=(rect[0], rect[2], rect[1], rect[3]), center_uv=(u, v),
                                                px=(rect[1] - rect[0]) * (rect[3] - rect[2]), sighting=sight)
        depth = mask = None
        if want_depth or readings is not None:
            depth = np.ones((H, W))
            mask = np.zeros((H, W), dtype=bool)
            if sc.obj is not None:
                u0, u1, v0, v1 = object_rect(sc.obj)
                depth[v0:v1, u0:u1] = 1.0 - (sc.obj[2] + H_B)
            for u0, u1, v0, v1, d, robot in sc.paint:
                depth[v0:v1, u0:u1] = np.nan if d is None else d
                mask[v0:v1, u0:u1] = robot
        fr = CameraFrame(float(t), CAM.copy(), EYE.copy(), FOVY, W, H, 0.0, boxes, sc.spot_visible, None, None, depth, mask)
        return fr


class Detector:
    """One detection per beaker box, due every 0.1 s and ready DELAY s after its frame (the detector's due / detect / ready interface)."""
    kinds = (BEAKER,)

    def __init__(self):
        self._last, self._q = None, []

    def due(self, t):
        return self._last is None or float(t) - self._last >= 0.1 - 1e-9

    def detect(self, boxes, cam_pos, cam_forward, speed, t, image_size=None):
        self._last = float(t)
        for label, rec in boxes.items():
            self._q.append(SimpleNamespace(label=label, t_capture=float(t), t_ready=float(t) + DELAY, box=rec.box, center_uv=rec.center_uv,
                                           px=rec.px, sigma_px=1.0, offset_sigma_px=0.5, sighting=rec.sighting))
        return []

    def ready(self, t):
        ready = [d for d in self._q if d.t_ready <= float(t) + 1e-9]
        self._q = [d for d in self._q if d.t_ready > float(t) + 1e-9]
        return ready


class StubWorld:
    """What the source reads from a world in these tests: the base pose (the aim's yaw)."""

    def base_pose(self):
        return SimpleNamespace(x=0.0, y=0.0, z=0.0, yaw=0.0)


class Source(source.PerceptionSource):
    """The real source. Its bench-plane locator is replaced by the scripted sighting; an unsettled object's detection is located by the real depth locator."""

    def _sighting(self, world, det, fr):
        if self._unsettled_label(det.label) and getattr(fr, "depth", None) is not None:
            sight = self._depth_sighting(world, det, fr)
            if sight is not None:
                return sight                    # the real rule: when the depth gives nothing, the bench-plane path decides (here: the scripted sighting)
        return det.sighting


class Hand:
    """The robot's finger and pad signals of one hand (side "left"), set by the test before each tick. pad None = not read."""

    def __init__(self, pad=None, travel=0.044, force=0.0):
        self.pad, self.travel, self.force = (None if pad is None else np.asarray(pad, float)), float(travel), float(force)

    def finger_fn(self, world, side):
        return (self.travel, self.force) if side == "left" else None

    def pad_fn(self, world, side):
        return self.pad


def make_source(obj, hand=None):
    """A scene with the beaker at obj (None = absent), the stub camera and detector, a real fusion and the real source (enabled). Returns
    (scene, source, fusion, world, hand). hand: the finger and pad signals (default: no hand)."""
    scene = Scene(obj)
    hand = hand or Hand()
    fus = PerceptionFusion(PERCEPTION_CFG)
    src = Source(Camera(scene), Detector(), fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=None, enabled=True,
                 pad_fn=hand.pad_fn, finger_fn=hand.finger_fn)
    return scene, src, fus, StubWorld(), hand


def seed_beaker(fus, pos):
    """A confirmed beaker object at pos (the fusion's own object maker, seen from the stub camera's viewpoint). Returns its name."""
    o = fus._new_object(Sighting(BEAKER, np.asarray(pos, float).copy(), SD, FLOOR), 0.0, CAM.copy(), FWD.copy())
    o.status = "confirmed"
    return o.name


def run(src, world, t0, t1, dt=0.05, hook=None):
    """Runs the chain from t0 to t1 (inclusive, every dt s). hook(t) (optional) runs before each tick: the test changes the scene or the hand there."""
    t = t0
    while t <= t1 + 1e-9:
        tt = round(t, 6)
        if hook is not None:
            hook(tt)
        src._chain(world, tt)
        t += dt
    return round(t1, 6)


class Checks:
    """Prints one PASS/FAIL line per check and keeps the failed names for the exit code."""

    def __init__(self):
        self.fails, self.n = [], 0

    def __call__(self, name, cond, detail=""):
        self.n += 1
        print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
        if not cond:
            self.fails.append(name)

    def done(self):
        print(f"\n{self.n - len(self.fails)}/{self.n} checks passed" + (f"; FAILED: {self.fails}" if self.fails else ""))
        return not self.fails
