"""PERCEPTION log, held column (Step 2d-1 regression: the closed-loop runs crashed with "'PerceptionSource' object has no attribute '_held'").
Pure: no scene is loaded, no simulation runs.

The source is built the way make_perception_source builds it (src/perception/source.py), with the stub frames and detector of the camera log test,
enabled the way the episode runner enables it after the spawn (enable()), and the robot's finger and pad signals stubbed. The passive perception
log (src/perception/log.py make_perception_log) is stepped on the same clock, before the source's tick, as run_episode does.

Checks:
  1. with no beaker in the fusion the log writes every row (no exception) and the held cell is False;
  2. the grasp evidence (fingers stopped on the beaker, squeezing) makes the held cell True, and the source's RobotMoves says held too;
  3. the held cell is True while the object is held and False again after the release (the fingers open);
  4. the held cells change once to True (the grasp) and back to False (the release), in row order;
  5. src/perception/log.py no longer reads the old world-driven attribute _held.

Run: python experiments/perception_log_held_test.py   (exit 0 = pass).
"""

import csv
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import oracle, perception_source  # noqa: E402
from src.perception import log, source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402
from src.world_model import BasePose, Entry, WorldModel  # noqa: E402

FAILS = []
BEAKER = "beaker"
DT = 0.01
W, H, FOVY = 640, 360, 45.0
CAM = np.array([0.30, -0.90, 1.70])
FWD = np.array([0.0, 1.0, -0.5]) / np.linalg.norm([0.0, 1.0, -0.5])
R_CAM = np.eye(3)
EST0 = np.array([0.30, 0.10, 0.90])                 # the beaker's base point (bench top z 0.90)
PAD_ON = EST0 + np.array([0.0, 0.0, 0.05])          # the pad on the beaker's side, inside its footprint and height
OPEN, GRIP = 0.044, 0.0368                           # m: finger travel open, and at the grasp (the beaker's 70 mm width)
SQUEEZE = 5.0                                        # N: a closing squeeze (the actuator force is negative while closing)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


class StubFrames:
    """A stand-in that gives no boxes (the chain runs; no detections). Accepts the keyword arguments the chain may pass (depth, look readings)."""

    def capture(self, world, t, want_depth=False, readings=None):
        return CameraFrame(float(t), CAM.copy(), R_CAM.copy(), FOVY, W, H, 0.0, {}, lambda p: True, CAM.copy(), R_CAM.copy())


class _Clock:
    time = 0.0


class StubRobot:
    """The robot's signals for the source: the finger travel and the gripper force per hand, and the pad position (the stub robot state)."""

    def __init__(self):
        self.travel = OPEN
        self.force = 0.0
        self.pad = PAD_ON.copy()

    def finger(self, world, side):
        return (self.travel, self.force)

    def pad_of(self, world, side):
        return self.pad.copy()


def make_runner_source(robot, clock):
    """The source as make_perception_source builds it (model and data are not needed with the injected signals), enabled as the runner does."""
    det = StandInDetector(PERCEPTION_CFG, 0, glass_objects=(BEAKER,))
    fus = PerceptionFusion(PERCEPTION_CFG)
    src = source.PerceptionSource(StubFrames(), det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=clock,
                                  pad_fn=robot.pad_of, finger_fn=robot.finger, enabled=False)
    src.enable()
    return src, fus


def add_beaker(fus):
    """A confirmed beaker in the fusion (the fusion's own object maker), as the chain would have made it."""
    o = fus._new_object(Sighting(BEAKER, EST0.copy(), 0.01, 0.0), 0.0, CAM, FWD)
    o.status = "confirmed"
    return o.name


def read_rows(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        return header, [dict(zip(header, r)) for r in reader]


def tick(src, lg, world, clock, t):
    """One tick as run_episode does: the passive log writes its row, then the source's chain runs at the same time."""
    clock.time = round(t, 6)
    lg["step"]({"time": clock.time})
    src(world, clock.time)


def main():
    robot, clock = StubRobot(), _Clock()
    src, fus = make_runner_source(robot, clock)
    perception_source.register(src)
    world = WorldModel()
    # the hotplate fixture the chain's export reads (its top centre gives the plate height); the lab map writes it in the runs
    world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.60, 0.00, 0.90]), np.array([0.0, 0.0, 1.0]), {}, "map", 0.0))
    world.set_base_pose(BasePose(0.0, 0.0, 0.1527, 0.0, (1.0, 0.0, 0.0, 0.0), 0.0, 0.0, 0.0, None))   # the base pose a source writes (the look routine aims from it)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "perception_log.csv"
        lg = log.make_perception_log(None, None, path)

        print("1. no beaker in the fusion: the log runs, held is False")
        k = 0
        for _ in range(50):                                      # 0.5 s, nothing to grasp
            k += 1
            tick(src, lg, world, clock, DT * k)
        header, rows = read_rows(path)
        check("the log wrote rows (at the log's rate, while the source ran)", len(rows) >= 1, f"({len(rows)} rows)")
        check("held is False on every row", all(r["held"] == "False" for r in rows))

        print("2. the grasp evidence makes it held")
        name = add_beaker(fus)
        for _ in range(10):                                      # the fingers close on the beaker (the travel shrinks, squeezing)
            k += 1
            robot.travel, robot.force = max(GRIP, OPEN - 0.0008 * (k - 50)), -SQUEEZE
            tick(src, lg, world, clock, DT * k)
        for _ in range(40):                                      # the fingers stop at the grip width (grasp_confirm_s is 0.1 s); 0.4 s covers two log rows (rate_hz 5)
            k += 1
            robot.travel, robot.force = GRIP, -SQUEEZE
            tick(src, lg, world, clock, DT * k)
        header, rows = read_rows(path)
        check("the source's RobotMoves says held", src.moves.is_held(name))
        check("the held cell is True on the last row", rows[-1]["held"] == "True", f"(held cell {rows[-1]['held']!r})")

        print("3. the release clears it")
        for _ in range(40):                                      # the fingers open past the grasp travel (release_open_m); 0.4 s covers two log rows
            k += 1
            robot.travel, robot.force = GRIP + 0.010, 0.0
            tick(src, lg, world, clock, DT * k)
        header, rows = read_rows(path)
        check("the source's RobotMoves says not held", not src.moves.is_held(name))
        check("the held cell is False on the last row", rows[-1]["held"] == "False", f"(held cell {rows[-1]['held']!r})")
        check("the held cell was True on some row in between", any(r["held"] == "True" for r in rows))

        print("4. the held cells change once: False, then True (the grasp), then False (the release)")
        seq = [r["held"] for r in rows]
        collapsed = [v for i, v in enumerate(seq) if i == 0 or seq[i - 1] != v]
        check("the sequence is False, True, False", collapsed == ["False", "True", "False"], f"({collapsed})")

    perception_source.clear()

    print("5. the log does not read the old world-driven attribute")
    log_text = Path(log.__file__).read_text()
    check("src/perception/log.py has no src._held", "src._held" not in log_text)


if __name__ == "__main__":
    # the true beaker position is a fixed value here (no scene): the beaker columns are not what this test checks
    _orig = oracle.beaker_position
    oracle.beaker_position = lambda model, data: np.zeros(3)
    try:
        main()
    finally:
        oracle.beaker_position = _orig
    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    sys.exit(0 if not FAILS else 1)
