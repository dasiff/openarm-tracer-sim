"""PERCEPTION disagreement columns (Step 3c, David, Dec 20; row M990; logging only). Pure: no scene, no rendering.

Each beaker sighting the chain makes (src/perception/source.py _sighting) is compared with a CLASSIC-CV STAND-IN of the same box: the box-centre ray to
the bench top with no height, radius or occlusion correction (locate with its defaults). There is no classic-CV locator in src/perception, so the
stand-in is labelled as such (CLASSIC_METHOD). The chain's estimate is never changed by it. The latest sighting goes into the sighting_* columns of
perception_log.csv (src/perception/log.py), and every sighting into src.sighting_rows.

Checks:
  1. the 13 sighting columns: unique names, last in the header, 41 columns in all;
  2. an unoccluded beaker (the box centred on the projection of its mid-height point, its size the model's expected box): the chain's estimate is the
     base (0, 0, bench) (the mid-height ray), the stand-in lies on the bench plane at a distance 0.05 * D / (zc - zt) from it (D: horizontal distance
     from the camera, zc, zt: camera and mid-height heights), and disagree_xy = disagree_3d = that distance (to 3 mm: the chain fits the box, M986);
  3. the chain path of that sighting is visible_features (M986: an uncut box is fitted with its four edges); with the switch OFF it is box_centre_bench, the chain
     estimate is within 3 mm and the stand-in is the same;
  4. a vertically cut box (its top 10 px lower): with the switch ON the chain path is visible_features and the chain's estimate is the fitted one; with
     the switch OFF it is box_centre_bench; the stand-in is the same in both (it is the centre of the box that was seen);
  5. end to end: a source with a camera stand-in that renders one fixed beaker box, the log on the same clock: the sighting cells of the last row
     equal src.last_sighting (to 1e-9), the disagree cells equal the distance recomputed from the logged chain and stand-in cells, and
     len(src.sighting_rows) equals src.stats["sightings"] (every sighting recorded);
  6. no behaviour change: the same run with the recording switched off (_disagreement_record replaced by a no-op) leaves the beaker's fused
     estimate, sigma and sighting count exactly as they are with it on;
  7. with no sighting yet, the sighting cells of the log are blank.

Run: python experiments/perception_disagreement_log_test.py   (exit 0 = pass).
"""

import csv
import math
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from perception_catalogue_furniture_test import look_at_pose  # noqa: E402

from src import perception_source  # noqa: E402
from src.perception import log, source  # noqa: E402
from src.perception.camera_frames import CameraFrame  # noqa: E402
from src.perception.detector import StandInDetector  # noqa: E402
from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.perception.locator import expected_box_px, locate  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.perception.visible_features import visible_fix  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

PERCEPTION_CFG = dict(PERCEPTION_CFG, known_occluders=False)      # M989: the synthetic scene is not the lab (the lab map's fixtures would sit in it)

FAILS = []
W, HH, FOVY = 640, 480, 60.0
H_BEAKER, R_BEAKER = 0.10, 0.035
BENCH_Z = 0.12
MID_Z = BENCH_Z + 0.5 * H_BEAKER
COEF = PERCEPTION_CFG["box_bias_coef"]
ZC_OFFSET = 0.9                                   # the camera is this far above the bench (m)
D_HORIZ = 0.6                                     # the camera's horizontal distance from the beaker axis (m)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def focal():
    return 0.5 * HH / math.tan(math.radians(FOVY) / 2.0)


def project(p, cam, R):
    rel = np.asarray(R, float).T @ (np.asarray(p, float) - np.asarray(cam, float))
    depth = -rel[2]
    return W / 2.0 + focal() * rel[0] / depth, HH / 2.0 - focal() * rel[1] / depth


def pose(ang=0.3):
    cam = np.array([D_HORIZ * math.cos(ang), D_HORIZ * math.sin(ang), BENCH_Z + ZC_OFFSET])
    return cam, look_at_pose(cam, np.array([0.0, 0.0, MID_Z]))


def clean_box(cam, R):
    """The unoccluded box: the model's expected box, centred on the projection of the beaker's mid-height point (the box centre is exactly there)."""
    w, h = expected_box_px(np.array([0.0, 0.0, BENCH_Z]), cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER)
    uc, vc = project([0.0, 0.0, MID_Z], cam, R)
    return (uc - w / 2.0, vc - h / 2.0, uc + w / 2.0, vc + h / 2.0)


class StubWorld:
    """Only what the chain reads: the hotplate (far from the beaker, so the beaker is on the bench) and the bench's top height."""
    def get(self, name):
        if name == "hotplate":
            return SimpleNamespace(position=np.array([3.0, 3.0, 0.2]), properties={})
        if name == "bench":
            return SimpleNamespace(position=np.zeros(3), properties={"top_z": BENCH_Z})
        raise KeyError(name)

    def plate_top_z(self):
        return 0.2


def make_source(cfg=PERCEPTION_CFG, frames=None):
    return PerceptionSource(frames, StandInDetector(cfg, 1, glass_objects=("beaker",)), PerceptionFusion(cfg), cfg=cfg, beaker_cfg=BEAKER_CFG,
                            model=None, data=None, enabled=True)


def frame(cam, R):
    return SimpleNamespace(cam_pos=cam, cam_R=R, fovy_deg=FOVY, width=W, height=HH, depth=None, t=0.0)


def detection(box):
    cu = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
    return SimpleNamespace(label="beaker", box=box, center_uv=cu, sigma_px=2.0, offset_sigma_px=1.0)


class FixedFrames:
    """A camera stand-in that renders the same beaker box every frame (the box is given; the detector adds its own noise)."""
    def __init__(self, box, cam, R):
        self.box, self.cam, self.R = box, cam, R

    def capture(self, world, t, **kw):
        u0, v0, u1, v1 = self.box
        return CameraFrame(float(t), self.cam.copy(), self.R.copy(), FOVY, W, HH, 0.0, {"beaker": (u0, v0, u1, v1, 2000)}, lambda p: True,
                           self.cam.copy(), self.R.copy())


def run_chain(src, world, log_path=None, t_end=1.0, dt=0.01):
    """The chain on its own clock (the sightings of the frames); the passive log (when given) writes a row on each tick, before the chain runs."""
    lg = log.make_perception_log(None, None, log_path) if log_path is not None else None
    for k in range(round(t_end / dt) + 1):
        t = round(k * dt, 6)
        if lg is not None:
            lg["step"]({"time": t})
        src._chain(world, t)
    return lg


def read_rows(path):
    with open(path, newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        return header, list(reader)


def main():
    print("1. the sighting columns")
    names = log.SIGHTING_COLUMNS
    check("13 sighting columns, unique", len(names) == 13 and len(set(names)) == 13, f"({len(names)})")
    check("they come last in the header", tuple(log.COLUMNS[-13:]) == names and len(log.COLUMNS) == 41, f"({len(log.COLUMNS)} columns)")

    cam, R = pose()
    box = clean_box(cam, R)
    print("2. an unoccluded beaker: the chain is the base, the stand-in is the bench-plane centre ray")
    src_on = make_source(dict(PERCEPTION_CFG, visible_features=True))
    world = StubWorld()
    f = frame(cam, R)
    sight = src_on._sighting(world, detection(box), f)
    src_on._disagreement_record(world, detection(box), f, sight)
    rec = src_on.last_sighting
    zc, zt = cam[2], MID_Z
    expected = 0.05 * D_HORIZ / (zc - zt)
    # M986: an uncut box is fitted too. This box is the model's size centred on the mid-height projection, not a true rim box (the true box centre is pulled
    # along the line of sight, row M710), so the fit sits a millimetre or two from the base: 3 mm here, not 1e-6 m.
    check("the chain estimate is the base (0, 0, bench) to 3 mm",
          np.allclose(sight.pos, [0.0, 0.0, BENCH_Z], atol=3e-3), f"(got {np.round(sight.pos, 6).tolist()})")
    check("the stand-in lies on the bench plane", abs(rec["classic"][2] - BENCH_Z) < 1e-9)
    check("disagree_xy equals 0.05 D / (zc - zt) to 3 mm (the chain is fitted, M986)", abs(rec["disagree_xy_m"] - expected) < 3e-3,
          f"(got {rec['disagree_xy_m']:.6f}, expected {expected:.6f})")
    check("disagree_3d equals disagree_xy (both on the bench plane)", abs(rec["disagree_3d_m"] - rec["disagree_xy_m"]) < 1e-9)
    check("the stand-in's sd is positive", rec["classic_sigma_m"] is not None and rec["classic_sigma_m"] > 0.0)
    check("the chain path is visible_features (an uncut box is fitted with its four edges, M986)", rec["chain_path"] == "visible_features", f"({rec['chain_path']})")
    check("the method label says it is the stand-in", rec["classic_method"] == source.CLASSIC_METHOD and "standin" in rec["classic_method"])

    src_off = make_source(dict(PERCEPTION_CFG, visible_features=False))
    sight_off = src_off._sighting(world, detection(box), f)
    src_off._disagreement_record(world, detection(box), f, sight_off)
    check("switch OFF: the box-centre estimate (within 3 mm of the fit, M986) and the same stand-in (not cut)",
          np.allclose(sight_off.pos, sight.pos, atol=3e-3) and src_off.last_sighting["classic"] == rec["classic"]
          and src_off.last_sighting["chain_path"] == "box_centre_bench")

    print("3. a vertically cut box: the path follows the switch; the stand-in is the seen box's centre")
    cut = (box[0], box[1] + 10.0, box[2], box[3])                  # the top 10 px hidden
    fix = visible_fix(cut, 2.0, 1.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, np.array([0.0, 0.0]), PERCEPTION_CFG["visible_feature_tol_px"], 0.2)
    check("the cut box is fitted (visible_fix is not None)", fix is not None)
    src_c_on = make_source(dict(PERCEPTION_CFG, visible_features=True))
    s_on = src_c_on._sighting(world, detection(cut), f)
    src_c_on._disagreement_record(world, detection(cut), f, s_on)
    r_on = src_c_on.last_sighting
    src_c_off = make_source(dict(PERCEPTION_CFG, visible_features=False))
    s_off = src_c_off._sighting(world, detection(cut), f)
    src_c_off._disagreement_record(world, detection(cut), f, s_off)
    r_off = src_c_off.last_sighting
    check("switch ON: path visible_features and the chain is the fitted position", r_on["chain_path"] == "visible_features"
          and np.allclose(s_on.pos[:2], fix.pos[:2], atol=1e-9))
    check("switch OFF: path box_centre_bench", r_off["chain_path"] == "box_centre_bench")
    check("the stand-in is the same with the switch ON and OFF", r_on["classic"] == r_off["classic"])
    cu = ((cut[0] + cut[2]) / 2.0, (cut[1] + cut[3]) / 2.0)
    direct = locate(cu, 2.0, cam, R, FOVY, W, HH, BENCH_Z)[0]
    check("the stand-in is the bench-plane ray through the cut box's centre", np.allclose(r_on["classic"], direct, atol=1e-9))

    print("5. end to end: the log's sighting cells match the record; every sighting is recorded")
    perception_source.clear()
    src_e = make_source(frames=FixedFrames(box, cam, R))
    perception_source.register(src_e)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "run.csv"
        lg = run_chain(src_e, StubWorld(), path, t_end=1.0)
        header, rows = read_rows(path)
        check("the header has 41 cells and every row too", len(header) == 41 and all(len(r) == 41 for r in rows), f"({len(rows)} rows)")
        filled = [dict(zip(header, r)) for r in rows if r[header.index("sighting_capture_t_s")] != ""]
        check("some rows carry a sighting", len(filled) > 0, f"({len(filled)} rows)")
        last = src_e.last_sighting
        if last is None or not filled:
            check("a sighting was recorded", False)
        else:
            cells = filled[-1]
            chain_log = np.array([float(cells["sighting_chain_x_m"]), float(cells["sighting_chain_y_m"]), float(cells["sighting_chain_z_m"])])
            cls_log = np.array([float(cells["sighting_classic_x_m"]), float(cells["sighting_classic_y_m"]), float(cells["sighting_classic_z_m"])])
            check("the last row's chain cells equal the latest record", np.allclose(chain_log, last["chain"], atol=1e-9))
            check("the last row's stand-in cells equal the latest record", np.allclose(cls_log, last["classic"], atol=1e-9))
            dxy = float(np.hypot(*(chain_log[:2] - cls_log[:2])))
            d3 = float(np.linalg.norm(chain_log - cls_log))
            check("the disagreement cells equal the distance from the logged cells",
                  abs(dxy - float(cells["sighting_disagree_xy_m"])) < 1e-9 and abs(d3 - float(cells["sighting_disagree_3d_m"])) < 1e-9)
            check("the capture time is no later than the row's time", float(cells["sighting_capture_t_s"]) <= float(cells["sim_time_s"]) + 1e-9)
            check("the method label is in every filled row", all(r["sighting_classic_method"] == source.CLASSIC_METHOD for r in filled))
        check("every sighting is recorded (len(sighting_rows) == stats sightings)",
              len(src_e.sighting_rows) == src_e.stats["sightings"] and src_e.stats["sightings"] > 0,
              f"({len(src_e.sighting_rows)} records, {src_e.stats['sightings']} sightings)")
        print("7. no sighting yet: blank sighting cells")
        check("the first row (before any capture) has blank sighting cells", all(rows[0][header.index(c)] == "" for c in log.SIGHTING_COLUMNS))
        del lg
    perception_source.clear()

    print("6. no behaviour change: recording off gives the same fused beaker")
    def fused(src):
        objs = [o for o in src.fusion.objects.values() if o.label == "beaker"]
        return [(np.asarray(o.estimate, float).tolist(), float(o.sigma_m), int(o.n_sightings)) for o in objs]
    src_a = make_source(frames=FixedFrames(box, cam, R))
    run_chain(src_a, StubWorld(), None, t_end=1.0)
    src_b = make_source(frames=FixedFrames(box, cam, R))
    real = PerceptionSource._disagreement_record
    PerceptionSource._disagreement_record = lambda self, *a, **k: None
    try:
        run_chain(src_b, StubWorld(), None, t_end=1.0)
    finally:
        PerceptionSource._disagreement_record = real
    check("the same fused beaker, sigma and sighting count with and without the record", fused(src_a) == fused(src_b) and len(fused(src_a)) == 1,
          f"({fused(src_a)})")
    check("the record off leaves no sighting record", src_b.last_sighting is None and src_b.sighting_rows == [])

    print("PASS" if not FAILS else f"FAILED: {len(FAILS)} check(s): {FAILS}")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    # no scene is loaded: the log's ORACLE beaker columns are not what this test checks, so the true position is a fixed value
    from src import oracle  # noqa: E402
    _orig = oracle.beaker_position
    oracle.beaker_position = lambda model, data: np.zeros(3)
    try:
        sys.exit(main())
    finally:
        oracle.beaker_position = _orig
