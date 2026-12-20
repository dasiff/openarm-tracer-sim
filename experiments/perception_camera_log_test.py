"""PERCEPTION camera log columns (design plan section 18.8; decided Dec 14, item 1f: logging only). Pure: no scene is loaded.

The passive log (src/perception/log.py) writes the camera pose of the latest detection frame: the believed position and forward direction (the
main columns, camera_*), the capture time, and the ORACLE true pose of that frame (oracle_camera_*). Checks:
  1. the header: the first 15 columns are the old ones, in the old order; the camera columns come next; the sighting columns (row M990) come last; the names are unique (41 in all);
  2. before the first detection frame the camera cells are blank (the first row, written before any capture);
  3. after the first frame every row has the camera cells: the believed position and the oracle position are the stub's (they differ on purpose),
     the forward vector is the camera's -z axis and has unit length (to 1e-9), and camera_capture_t_s is the frame's time, never later than sim_time_s;
  4. the capture times follow the detector's rate (at least 1 / rate_hz apart);
  5. with no perception source registered every row's camera and sighting cells are blank and the rows still have 41 cells.

Run: python experiments/perception_camera_log_test.py   (exit 0 = pass).
"""

import csv
import math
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
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402
from src.world_model import WorldModel  # noqa: E402

FAILS = []
OLD_COLUMNS = ("sim_time_s", "status", "held", "detections_ready", "frames_total", "beaker_est_x_m", "beaker_est_y_m", "beaker_est_z_m", "beaker_sigma_m",
               "beaker_moved_flag", "beaker_sightings", "oracle_beaker_x_m", "oracle_beaker_y_m", "oracle_beaker_z_m", "error_m")
CAMERA_NAMES = ("camera_capture_t_s", "camera_x_m", "camera_y_m", "camera_z_m", "camera_fwd_x", "camera_fwd_y", "camera_fwd_z",
                "oracle_camera_x_m", "oracle_camera_y_m", "oracle_camera_z_m", "oracle_camera_fwd_x", "oracle_camera_fwd_y", "oracle_camera_fwd_z")
W, H, FOVY = 640, 360, 45.0
BELIEVED_POS = np.array([0.20, 0.10, 1.30])                 # the robot's belief (what the stub's camera reports)
TRUE_POS = np.array([0.23, 0.07, 1.28])                     # the ORACLE truth, a little different on purpose


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


BELIEVED_R = rot_z(0.4) @ rot_x(math.radians(-150.0))       # looks down and forward, tilted: -z is not the world's -z
TRUE_R = rot_z(0.35) @ rot_x(math.radians(-148.0))


class StubFrames:
    """A camera stand-in with no boxes: the chain runs, the detections are none; the frame carries a believed and an ORACLE camera pose."""

    def capture(self, world, t):
        return CameraFrame(float(t), BELIEVED_POS.copy(), BELIEVED_R.copy(), FOVY, W, H, 0.0, {}, lambda p: True,
                           TRUE_POS.copy(), TRUE_R.copy())


class _Clock:
    time = 0.0


def make_source(frames=None):
    det = StandInDetector(PERCEPTION_CFG, 1, glass_objects=("beaker",))
    fus = PerceptionFusion(PERCEPTION_CFG)
    clock = _Clock()
    return source.PerceptionSource(frames or StubFrames(), det, fus, PERCEPTION_CFG, BEAKER_CFG, model=None, data=clock), clock


def read_rows(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    return header, rows


def run_log(src, clock, path, t_end=1.0, dt=0.01):
    """The passive log and the source on one simulator clock: the log writes a row, then the source's chain runs at the same time."""
    world = WorldModel()
    lg = log.make_perception_log(None, None, path)
    n = round(t_end / dt)
    for k in range(n + 1):
        clock.time = round(k * dt, 6)
        lg["step"]({"time": clock.time})
        src(world, clock.time)
    return lg


def main():
    print("1. the header")
    check("the first 15 columns are the old ones, in order", tuple(log.COLUMNS[:15]) == OLD_COLUMNS)
    check("the camera columns come after the beaker columns", tuple(log.COLUMNS[15:28]) == CAMERA_NAMES, f"({len(log.COLUMNS)} columns)")
    check("the sighting columns come last (row M990)", tuple(log.COLUMNS[28:]) == log.SIGHTING_COLUMNS)
    check("the names are unique", len(set(log.COLUMNS)) == len(log.COLUMNS))
    check("41 columns in all (28 + 13 sighting columns)", len(log.COLUMNS) == 41)

    print("2. blank before the first detection frame")
    with tempfile.TemporaryDirectory() as tmp:
        src, clock = make_source()
        perception_source.register(src)
        lg = log.make_perception_log(None, None, Path(tmp) / "first.csv")
        clock.time = 0.0
        lg["step"]({"time": 0.0})                             # before any capture
        header, rows = read_rows(Path(tmp) / "first.csv")
        check("one row written", len(rows) == 1)
        cells = dict(zip(header, rows[0]))
        check("the camera cells are blank", all(cells[c] == "" for c in CAMERA_NAMES))

        print("3. the camera cells after the first frame; 4. the capture times")
        src2, clock2 = make_source()
        perception_source.register(src2)
        path = Path(tmp) / "run.csv"
        run_log(src2, clock2, path, t_end=1.0)
        header, rows = read_rows(path)
        check("every row has 41 cells", all(len(r) == len(header) == 41 for r in rows), f"({len(rows)} rows)")
        filled = [dict(zip(header, r)) for r in rows if r[header.index("camera_capture_t_s")] != ""]
        check("rows after the first frame carry the camera cells", len(filled) >= 1 and len(filled) >= len(rows) - 1,
              f"({len(filled)} of {len(rows)})")
        ok_pos = ok_truth = ok_fwd = ok_t = True
        for r in filled:
            b = np.array([float(r["camera_x_m"]), float(r["camera_y_m"]), float(r["camera_z_m"])])
            o = np.array([float(r["oracle_camera_x_m"]), float(r["oracle_camera_y_m"]), float(r["oracle_camera_z_m"])])
            f = np.array([float(r["camera_fwd_x"]), float(r["camera_fwd_y"]), float(r["camera_fwd_z"])])
            of = np.array([float(r["oracle_camera_fwd_x"]), float(r["oracle_camera_fwd_y"]), float(r["oracle_camera_fwd_z"])])
            ok_pos = ok_pos and np.allclose(b, BELIEVED_POS, atol=1e-12)
            ok_truth = ok_truth and np.allclose(o, TRUE_POS, atol=1e-12)
            ok_fwd = ok_fwd and abs(float(np.linalg.norm(f)) - 1.0) < 1e-9 and np.allclose(f, -BELIEVED_R[:, 2], atol=1e-12)
            ok_fwd = ok_fwd and abs(float(np.linalg.norm(of)) - 1.0) < 1e-9 and np.allclose(of, -TRUE_R[:, 2], atol=1e-12)
            ok_t = ok_t and float(r["camera_capture_t_s"]) <= float(r["sim_time_s"]) + 1e-9
        check("the believed position is the robot's belief (the stub's)", ok_pos)
        check("the ORACLE position is the true pose (the stub's, not the belief)", ok_truth and not np.allclose(TRUE_POS, BELIEVED_POS))
        check("the forward vectors are the -z axes and have unit length", ok_fwd)
        check("camera_capture_t_s is never later than the row's sim_time_s", ok_t)
        times = sorted({float(r["camera_capture_t_s"]) for r in filled})
        gaps = [b - a for a, b in zip(times, times[1:])]
        period = 1.0 / float(PERCEPTION_CFG["rate_hz"])
        check("the detection frames come at most rate_hz", len(times) >= 2 and all(g >= period - 1e-9 for g in gaps),
              f"({len(times)} frames, min gap {min(gaps) if gaps else float('nan'):.3f} s)")

        print("5. no perception source registered")
        perception_source.clear()
        path3 = Path(tmp) / "absent.csv"
        lg3 = log.make_perception_log(None, None, path3)
        lg3["step"]({"time": 0.0})
        header3, rows3 = read_rows(path3)
        check("the row has 41 cells", len(rows3[0]) == 41)
        check("the status is absent and the camera cells are blank",
              rows3[0][header3.index("status")] == "absent" and all(rows3[0][header3.index(c)] == "" for c in CAMERA_NAMES))
    perception_source.clear()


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
