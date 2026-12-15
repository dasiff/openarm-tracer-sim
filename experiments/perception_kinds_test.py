"""PERCEPTION known kinds check (item 2c, Dec 14 run; rows M720 to M723; PROVISIONAL values). Pure numpy, no scene, no simulation.

What it checks:
  1. config: the known kinds are the beaker and the hotplate; the hotplate has a scene body; the beaker's per-kind values equal the top-level values.
  2. the stand-in detector reports EVERY known kind in view (every frame, with the misses of that kind's pixel curve switched off by a big box);
     an unknown label (a stool, the bench top) is NOT reported.
  3. per-kind errors: the total sd of each kind's error is the one its own values give (beaker 1.5 x sqrt(3^2 + 2^2) px at a 60 px box, hotplate
     sqrt(2^2 + 1^2) px), and the sd measured over many frames (camera moved each frame, so a new steady offset) matches it.
  4. per-kind misses: a 100 px hotplate and a 100 px beaker are missed at the rates their own curves give.
  5. the beaker's draws do not change when a hotplate is in view (its own random stream; the same beaker detections with and without it).
  6. the source (src/perception/source.py) with a camera stub: the hotplate is located on the bench plane at its true base (noise off), written to
     the kinds records and NOT fused (no hotplate object in the fusion); the beaker's fused objects and the detection counts are the same with and
     without a hotplate in view (noise on); an unknown label is not recorded.

The labels and the expected values of the older tests are not touched (perception_detector_test.py uses "cup" as a known kind for that test only).
Exit 0 on pass.
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector, PER_KIND_KEYS  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG as CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

PASSED, TOTAL = [], []
POS = np.array([0.0, 0.0, 1.0])
FWD = np.array([0.0, 0.0, -1.0])


def check(name, cond, detail=""):
    TOTAL.append(name)
    if cond:
        PASSED.append(name)
    print(f"  {'PASS' if cond else 'FAIL'}  {name} {detail}")


def box_of(side, u=200.0, v=200.0, px=None):
    """A square box of side pixels centred at (u, v); px defaults to side x side."""
    half = side / 2.0
    n = int(px if px is not None else side * side)
    return (u - half, v - half, u + half, v + half, n)


def _det(cfg=None, seed=21):
    return StandInDetector(CFG if cfg is None else cfg, seed, glass_objects=("beaker",))


# ---------------------------------------------------------------- 1. config
def check_config():
    print("1. config")
    check("known kinds are the beaker and the hotplate", tuple(CFG["known_kinds"]) == ("beaker", "hotplate"), str(CFG["known_kinds"]))
    check("the hotplate has a scene body", CFG["kind_bodies"].get("hotplate") == "task_hotplate", str(CFG["kind_bodies"]))
    b = CFG["per_kind"]["beaker"]
    same = all(b[k] == CFG[k] for k in PER_KIND_KEYS)
    check("the beaker's per-kind values equal the top-level values (unchanged)", same, str({k: (b[k], CFG[k]) for k in PER_KIND_KEYS}))
    check("per_kind keys are only the four error keys", all(set(v) <= set(PER_KIND_KEYS) for v in CFG["per_kind"].values()))


# ---------------------------------------------------------------- 2. every known kind in view, unknown kinds not
def check_report_rule():
    print("2. every known kind in view is reported; unknown labels are not")
    det = _det()
    seen = {"beaker": 0, "hotplate": 0, "stool": 0, "bench_top": 0}
    n = 100
    for k in range(n):
        boxes = {"beaker": box_of(60, px=2000), "hotplate": box_of(120, u=300, px=5000),
                 "stool": box_of(60, u=100, px=2000), "bench_top": box_of(200, u=320, px=20000)}
        for d in det.detect(boxes, POS, FWD, 0.0, 0.2 * k):
            seen[d.label] += 1
    check("the beaker is reported in every frame", seen["beaker"] == n, f"{seen['beaker']} of {n}")
    check("the hotplate is reported in every frame", seen["hotplate"] == n, f"{seen['hotplate']} of {n}")
    check("an unknown label (a stool) is not reported", seen["stool"] == 0, f"{seen['stool']}")
    check("the bench top (a surface, not a known kind) is not reported", seen["bench_top"] == 0, f"{seen['bench_top']}")
    try:
        StandInDetector({**CFG, "per_kind": {"stool": {"offset_px": 1}}}, 1)
        refused = False
    except ValueError:
        refused = True
    check("a per_kind entry for a kind that is not known is refused", refused)
    try:
        StandInDetector({**CFG, "per_kind": {"hotplate": {"false_alarm_rate": 0.1}}}, 1)
        refused = False
    except ValueError:
        refused = True
    check("a per_kind entry with a key that cannot differ by kind is refused", refused)


# ---------------------------------------------------------------- 3. per-kind sd
def check_per_kind_sd():
    print("3. per-kind errors: the sd each kind's own values give, and the sd measured")
    det = _det()
    got = det.detect({"beaker": box_of(60, px=2000), "hotplate": box_of(60, u=300, px=2000)}, POS, FWD, 0.0, 0.0)
    sig = {d.label: d.sigma_px for d in got}
    off = {d.label: d.offset_sigma_px for d in got}
    want_b = 1.5 * math.sqrt(3.0 ** 2 + 2.0 ** 2)
    want_h = math.sqrt(2.0 ** 2 + 1.0 ** 2)
    check("beaker sigma_px = 1.5 x sqrt(3^2 + 2^2) at a 60 px box", math.isclose(sig["beaker"], want_b, rel_tol=1e-9), f"{sig['beaker']:.4f} vs {want_b:.4f}")
    check("hotplate sigma_px = sqrt(2^2 + 1^2) at a 60 px box", math.isclose(sig["hotplate"], want_h, rel_tol=1e-9), f"{sig['hotplate']:.4f} vs {want_h:.4f}")
    check("beaker steady-offset floor = 1.5 x 3 px", math.isclose(off["beaker"], 4.5, rel_tol=1e-9), f"{off['beaker']:.4f}")
    check("hotplate steady-offset floor = 2 px", math.isclose(off["hotplate"], 2.0, rel_tol=1e-9), f"{off['hotplate']:.4f}")
    # measured: the camera moves 0.5 m between frames (over the redraw distance), so each frame draws a new steady offset; no blur (speed 0)
    det = _det(seed=33)
    errs = {"hotplate": [], "beaker": []}
    for k in range(3000):
        pos = POS + np.array([0.5 * k, 0.0, 0.0])
        boxes = {"beaker": box_of(60, u=200.0, px=2000), "hotplate": box_of(60, u=400.0, px=2000)}
        for d in det.detect(boxes, pos, FWD, 0.0, 0.2 * k):
            b = boxes[d.label]
            errs[d.label].append(np.asarray(d.center_uv, float) - (np.array(b[:2], float) + np.array(b[2:4], float)) / 2.0)   # error of the box centre
    for lab, want in (("hotplate", want_h), ("beaker", want_b)):
        e = np.array(errs[lab])
        measured = float(np.sqrt(np.mean(e ** 2)))                # rms error per axis (the mean over both axes)
        check(f"measured {lab} error sd matches its own sigma (3000 frames, within 8 %)", abs(measured - want) / want < 0.08,
              f"measured {measured:.3f} px vs {want:.3f} px")


# ---------------------------------------------------------------- 4. per-kind misses
def check_per_kind_miss():
    print("4. per-kind misses at 100 px")
    n = 4000
    for lab, want_detect in (("hotplate", (100 - 25) / (200 - 25)), ("beaker", (100 - 50) / (400 - 50))):
        det = _det(seed=44)
        hits = 0
        for k in range(n):
            hits += len(det.detect({lab: box_of(10, px=100)}, POS, FWD, 0.0, 0.2 * k))
        rate = hits / n
        check(f"{lab} at 100 px is detected at its own rate {want_detect:.3f} (+-0.03)", abs(rate - want_detect) <= 0.03, f"got {rate:.3f} of {n} frames")


# ---------------------------------------------------------------- 5. the beaker's draws do not depend on the hotplate
def check_beaker_unchanged():
    print("5. the beaker's detections are the same with and without a hotplate in view")

    def run(with_hotplate):
        det = _det(seed=55)
        out = []
        for k in range(400):
            t = 0.2 * k
            pos = POS + np.array([0.03 * math.sin(k / 7.0), 0.02 * k / 400.0, 0.0])
            fwd = np.array([0.02 * math.sin(k / 5.0), 0.0, -1.0])
            px = int(60 + 300 * abs(math.sin(k / 50.0)))
            boxes = {"beaker": (150 + k % 40, 120.0, 210 + k % 40, 180.0, px)}
            if with_hotplate:
                boxes["hotplate"] = (100.0, 80.0, 300.0, 260.0, 2000)
            for d in det.detect(boxes, pos, fwd, 0.1 * abs(math.sin(k / 9.0)), t):
                if d.label == "beaker":
                    out.append((d.box, d.center_uv, d.px, d.sigma_px, d.offset_sigma_px, d.t_ready))
        return out
    a, b = run(False), run(True)
    check("beaker detections identical with and without a hotplate in view", a == b and len(a) > 100, f"{len(a)} detections each")


# ---------------------------------------------------------------- 6. the source: located and logged, not fused
class KindFrames:
    """A camera stand-in: the beaker's box (and optionally the hotplate's and a stool's) at their true image positions, the spot test says every spot is clear."""

    def __init__(self, hotplate=False, stool=False):
        self.hotplate, self.stool = hotplate, stool

    def capture(self, world, t):
        boxes = {"beaker": project_box(BEAKER_POS, 60.0, 600)}
        if self.hotplate:
            boxes["hotplate"] = project_box(PLATE_MID, 120.0, 5000)
        if self.stool:
            boxes["stool"] = project_box(STOOL_POS, 60.0, 2000)
        return CameraFrame(float(t), CAM.copy(), R_DOWN.copy(), FOVY, WIDTH, H, 0.0, boxes, lambda p: True)


WIDTH, H = 640, 360
FOVY = 67.67
F = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
CAM = np.array([0.2, 0.1, 1.3])
R_DOWN = np.eye(3)
BENCH_Z = 0.8
PLATE_POS = np.array([0.5, 0.0, BENCH_Z])          # the hotplate's body origin: on the bench top
PLATE_MID = np.array([0.5, 0.0, BENCH_Z + 0.03])   # its box centre: half the catalogue height (0.06 m) up
BEAKER_POS = np.array([0.25, 0.1, BENCH_Z])
STOOL_POS = np.array([0.8, -0.3, BENCH_Z])


def project(p):
    rel = R_DOWN.T @ (np.asarray(p, float) - CAM)
    depth = -rel[2]
    return WIDTH / 2.0 + F * rel[0] / depth, H / 2.0 - F * rel[1] / depth


def project_box(p, side, px):
    u, v = project(p)
    return (u - side / 2.0, v - side / 2.0, u + side / 2.0, v + side / 2.0, px)


class _Clock:
    time = 0.0


def make_world():
    w = WorldModel()
    w.upsert(Entry("bench", "bench", (), "fixture", np.array([0.0, 0.0, BENCH_Z]), None, {"top_z": BENCH_Z, "top_z_known": True}, "map", 0.0))
    w.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", PLATE_POS.copy(), None, {"height": 0.05}, "map", 0.0))
    return w


def run_source(frames, cfg, seed=3, t_end=2.0, dt=0.01):
    det = StandInDetector(cfg, seed, glass_objects=("beaker",))
    fus = PerceptionFusion(cfg)
    clock = _Clock()
    src = source.PerceptionSource(frames, det, fus, cfg, BEAKER_CFG, model=None, data=clock, pad_fn=lambda w, s: np.array([0.3, 0.1, 0.95]))
    w = make_world()
    for k in range(round(t_end / dt) + 1):
        clock.time = round(k * dt, 6)
        src(w, clock.time)
    return src


def check_source():
    print("6. the source: the hotplate is located and logged, not fused; the beaker is unchanged")
    quiet = {**CFG, "per_kind": {}, "wobble_px": 0.0, "offset_px": 0.0, "blur_px_per_mps": 0.0}   # no per-kind entries either: every error off
    src = run_source(KindFrames(hotplate=True), quiet)
    recs = [r for r in src.kind_rows if r["kind"] == "hotplate"]
    check("the hotplate is recorded (kind records exist)", len(recs) > 0, f"{len(recs)} records")
    if recs:
        loc = recs[-1]["located"]
        err = math.hypot(loc[0] - PLATE_POS[0], loc[1] - PLATE_POS[1]) if loc else float("inf")
        check("with noise off the hotplate is located at its true base (bench plane, mid-height ray)", err < 1e-6 and loc is not None and abs(loc[2] - BENCH_Z) < 1e-9,
              f"error {err:.2e} m, z {loc[2] if loc else None}")
    check("no record is kept for the beaker in the kinds records", all(r["kind"] != "beaker" for r in src.kind_rows))
    check("the hotplate is NOT fused (no hotplate object in the fusion)", all(o.label == "beaker" for o in src.fusion.objects.values()))
    check("the kinds count is kept apart from the beaker's detection count", src.stats["kind_detections"] > 0 and src.stats["detections"] > 0)
    stool = run_source(KindFrames(stool=True), quiet)
    check("an unknown label (a stool) gives no kind record", not stool.kind_rows, f"{len(stool.kind_rows)} records")
    # the beaker with noise on: the same fused beaker with or without a hotplate in view
    a = run_source(KindFrames(hotplate=False), CFG)
    b = run_source(KindFrames(hotplate=True), CFG)
    ba = sorted((o.name, tuple(np.round(o.estimate, 12)), round(o.sigma_m, 12), o.n_sightings, o.status) for o in a.fusion.objects.values())
    bb = sorted((o.name, tuple(np.round(o.estimate, 12)), round(o.sigma_m, 12), o.n_sightings, o.status) for o in b.fusion.objects.values())
    check("the beaker's fused objects are the same with and without a hotplate in view", ba == bb and len(ba) > 0, f"{len(ba)} beaker object(s)")
    check("the beaker's detection count is the same with and without a hotplate", a.stats["detections"] == b.stats["detections"],
          f"{a.stats['detections']} vs {b.stats['detections']}")


class _FakeBody:
    def __init__(self, xpos):
        self.xpos = np.asarray(xpos, float)


class _FakeData:
    """Stands in for MjData in the kinds log check: body(name).xpos only (the ORACLE read)."""

    def __init__(self, bodies):
        self.bodies = bodies

    def body(self, name):
        return _FakeBody(self.bodies[name])


def check_kinds_log():
    print("7. the kinds log writes the hotplate rows with the ORACLE columns; the beaker is not in it")
    import csv
    import tempfile
    from src import perception_source
    from src.perception import log
    quiet = {**CFG, "per_kind": {}, "wobble_px": 0.0, "offset_px": 0.0, "blur_px_per_mps": 0.0}
    src = run_source(KindFrames(hotplate=True), quiet, t_end=0.5)
    perception_source.register(src)
    try:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "kinds.csv"
            lg = log.make_kinds_log(None, _FakeData({"task_hotplate": PLATE_POS.copy()}), path)
            lg["step"]({"time": 0.5})
            with open(path, newline="") as f:
                rows = list(csv.reader(f))
        check("the kinds log header has the documented columns", tuple(rows[0]) == log.KINDS_COLUMNS, str(rows[0][:4]))
        check("one row per hotplate record", len(rows) - 1 == len([r for r in src.kind_rows if r["kind"] == "hotplate"]) and len(rows) > 1, f"{len(rows) - 1} rows")
        cells = dict(zip(rows[0], rows[1]))
        check("the row's ORACLE body position is the hotplate body", math.isclose(float(cells["oracle_x_m"]), PLATE_POS[0]) and math.isclose(float(cells["oracle_z_m"]), BENCH_Z),
              f"({cells['oracle_x_m']}, {cells['oracle_y_m']}, {cells['oracle_z_m']})")
        check("the horizontal error of the located point is below 1e-6 m (noise off)", float(cells["error_xy_m"]) < 1e-6, cells["error_xy_m"])
    finally:
        perception_source.clear()


def main():
    check_config()
    check_report_rule()
    check_per_kind_sd()
    check_per_kind_miss()
    check_beaker_unchanged()
    check_source()
    check_kinds_log()
    print(f"total: {len(PASSED)} of {len(TOTAL)} checks passed")
    ok = len(PASSED) == len(TOTAL)
    print("PASS" if ok else f"FAIL ({len(TOTAL) - len(PASSED)} failed)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
