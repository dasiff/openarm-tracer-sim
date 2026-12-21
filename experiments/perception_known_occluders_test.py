"""Known occluders (row M989, David Dec 21; PROVISIONAL): partial occlusion of the beaker predicted from what the robot already knows. Pure, no simulation.

  1. predict(): a box in front of the beaker's left part hides the left edge (and only the sides it overlaps), whatever the overlap (a 1 px overlap too);
     a box behind the beaker, a box beside it, and a box the beaker stands on (the support) predict nothing; a sphere in front predicts like a box;
  2. cut_px is half of the covered strip (the M901 bound) and grows with the overlap;
  3. visible_fix with hidden_extra: an edge that is within the cut tolerance but flagged is left out; occ_px widens the covariance (along and across);
  4. the source: a stand-in known shape (extra_known_shapes) drops the overlapped edge although the seen box is within tolerance, widens the sd, and with the
     switch known_occluders False nothing changes; the world model's hotplate entry is a known occluder; the lab map has no micro_base fixture;
  5. no world truth: known_occluders.py imports no simulator, world-model or oracle module.

Run: python experiments/perception_known_occluders_test.py   (exit 0 = pass).
"""

import json
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import perception_visible_features_test as vt  # noqa: E402
from src.perception import known_occluders as ko  # noqa: E402
from src.perception.visible_features import visible_fix, _project  # noqa: E402
from src.task_config import PERCEPTION_CFG  # noqa: E402

FAILS = []
check = vt.check


def box_at(centre, half):
    return {"kind": "box", "centre": np.asarray(centre, float), "R": np.eye(3), "half": np.asarray(half, float)}


def scene(dist=0.9, ang=0.7, elev=0.9):
    cam, R = vt.camera(dist, ang, elev)
    mid = np.array([0.0, 0.0, vt.BENCH_Z + 0.5 * vt.H_BEAKER])
    fwd = -R[:, 2]
    right = R[:, 0]
    return cam, R, mid, fwd, right


def pred(shapes, cam, R):
    return ko.predict(shapes, vt.BASE, vt.BENCH_Z, cam, R, vt.FOVY, vt.W, vt.HH, vt.H_BEAKER, vt.R_BEAKER, vt.TOL)


def main():
    import src.perception.source as srcmod
    srcmod._lab_map_shapes()                                  # read once, then emptied: the synthetic scene is not the lab (the real fixtures would sit in it)
    real_map = srcmod._LAB_MAP_SHAPES["shapes"]
    check("the lab map's fixtures are read as shapes (a real map has boxes)", len(real_map) > 10, f"({len(real_map)})")
    srcmod._LAB_MAP_SHAPES["shapes"] = []
    cam, R, mid, fwd, right = scene()
    to_cam = cam - mid
    dist = float(np.linalg.norm(to_cam))
    front = mid + 0.35 * to_cam                      # between the camera and the beaker, on the line of sight
    h = 0.05
    print("1. predict: which edges a known occluder overlaps")
    none = pred([], cam, R)
    check("no shapes: nothing hidden", not any(none["hidden"]) and none["cut_px"] == 0.0, "")
    left = pred([box_at(front - 0.045 * right, (0.02, 0.02, 0.08))], cam, R)     # on the beaker's left (image left = -right), covering part of it
    check("a box in front of the beaker's left part hides the left edge", left["hidden"][0] and not left["hidden"][2] and left["cut_px"] > 0.0, f"({left['hidden']}, cut {left['cut_px']:.2f} px)")
    right_ = pred([box_at(front + 0.045 * right, (0.02, 0.02, 0.08))], cam, R)
    check("a box in front of the right part hides the right edge, not the left", right_["hidden"][2] and not right_["hidden"][0], f"({right_['hidden']})")
    behind = pred([box_at(mid - 0.2 * to_cam / dist - 0.0 * right, (0.05, 0.05, 0.1))], cam, R)
    check("a box behind the beaker predicts nothing", not any(behind["hidden"]) and behind["n"] == 0, f"({behind['hidden']})")
    beside = pred([box_at(front + 0.30 * right, (0.02, 0.02, 0.08))], cam, R)
    check("a box beside the beaker, not overlapping, predicts nothing", not any(beside["hidden"]) and beside["n"] == 0, "")
    support = pred([box_at([0.0, 0.0, vt.BENCH_Z - 0.02], (0.6, 0.6, 0.02))], cam, R)
    check("the support the beaker stands on (a box whose top is the beaker's base) predicts nothing", not any(support["hidden"]) and support["n"] == 0, f"({support['hidden']})")
    sph = pred([{"kind": "sphere", "centre": front - 0.04 * right + np.array([0, 0, 0.0]), "r": 0.03}], cam, R)
    check("a sphere in front of the left part hides the left edge", sph["hidden"][0], f"({sph['hidden']})")

    print("2. any overlap counts; the strip grows with it")
    outs = []
    for off in (0.040, 0.030, 0.015, 0.0):
        outs.append(pred([box_at(front - off * right - 0.02 * right, (0.001, 0.02, 0.08))], cam, R))
    sizes = [o["cut_px"] for o in outs]
    check("a thin box that only just reaches the outline still hides the left edge", any(o["hidden"][0] and o["cut_px"] < 3.0 for o in outs), f"(cut px {np.round(sizes, 2)})")
    check("a box covering more of the beaker covers a larger strip", sizes[-1] > sizes[0] and sizes[-1] > 3.0, f"(cut px {np.round(sizes, 2)})")

    print("3. visible_fix: hidden_extra and occ_px")
    tb = vt.true_box(cam, R)
    near = (tb[0] + 1.2, tb[1], tb[2], tb[3])          # the left edge 1.2 px in: inside the cut tolerance (1.84 px and 0.08 x box)
    start = vt.centre_hit(near, cam, R)[0][:2]
    k = 1.5 * 54.0 / 60.0
    args = (2.0, 1.0, cam, R, vt.FOVY, vt.W, vt.HH, vt.BENCH_Z, vt.H_BEAKER, vt.R_BEAKER, vt.COEF, start, vt.TOL, 0.2, 3, PERCEPTION_CFG)
    f0 = visible_fix(near, *args)
    f1 = visible_fix(near, *args, hidden_extra=[True, False, False, False])
    check("without a prediction the 1.2 px edge is used (four edges)", f0 is not None and len(f0.edges) == 4, f"({None if f0 is None else f0.edges})")
    check("a flagged edge is left out although it is within the tolerance", f1 is not None and f1.edges == ("top", "right", "bottom"), f"({None if f1 is None else f1.edges})")
    f2 = visible_fix(near, *args, hidden_extra=[True, False, False, False], occ_px=0.577 * 6.0)
    los = -cam[:2] / np.linalg.norm(cam[:2])
    acr = np.array([-los[1], los[0]])
    sd = lambda c, v: float(np.sqrt(v @ c @ v))
    check("occ_px widens the covariance along the line of sight and across it, floor too", sd(f2.cov, los) > sd(f1.cov, los) and sd(f2.cov, acr) > sd(f1.cov, acr) and f2.floor_m > f1.floor_m,
          f"(along {sd(f1.cov, los) * 1000:.1f} -> {sd(f2.cov, los) * 1000:.1f} mm, across {sd(f1.cov, acr) * 1000:.1f} -> {sd(f2.cov, acr) * 1000:.1f} mm)")
    check("without hidden_extra and occ_px the result is the same as before (defaults)", np.allclose(visible_fix(near, *args).cov, f0.cov), "")

    print("4. the source")
    world = vt.StubWorld()
    cfg_on = dict(PERCEPTION_CFG, known_occluders=True)
    cfg_off = dict(PERCEPTION_CFG, known_occluders=False)
    shape = box_at(front - 0.045 * right, (0.02, 0.02, 0.08))
    s_on, s_off = vt.source(cfg_on, known=True), vt.source(cfg_off)
    s_on.extra_known_shapes = lambda: [shape]
    s_off.extra_known_shapes = lambda: [shape]
    d = vt.detection(near, cam, R)
    a = s_on._sighting(world, d, vt.frame(cam, R))
    b = s_off._sighting(world, d, vt.frame(cam, R))
    check("the source predicts the occlusion (last_prediction hides the left edge)", s_on.last_prediction is not None and s_on.last_prediction["hidden"][0] and s_off.last_prediction is None, "")
    check("known_occluders True: the sd is wider than with the switch off, the sighting still positioned", a is not None and b is not None and a.sigma_m > b.sigma_m, f"({a.sigma_m * 1000:.1f} vs {b.sigma_m * 1000:.1f} mm)")
    s_none = vt.source(cfg_on, known=True)
    c = s_none._sighting(world, d, vt.frame(cam, R))
    check("with no known shape (stub world, no model) the result equals the switch-off result", np.array_equal(c.pos, b.pos) and c.sigma_m == b.sigma_m and s_none.last_prediction is not None and s_none.last_prediction["n"] == 0, f"({s_none.last_prediction})")
    plate_world = SimpleNamespace(entries=lambda: [SimpleNamespace(id="hotplate", kind="fixture", properties={"height": 0.07, "shape": {"half": (0.03, 0.03)}}, axis=np.array([0, 0, 1.0]),
                                                                   position=front - 0.04 * right + np.array([0, 0, 0.0]) + np.array([0, 0, 0.06]), outline=None, height_range=None)])
    plate_world.get = world.get
    plate_world.plate_top_z = world.plate_top_z
    s_p = vt.source(cfg_on, known=True)
    s_p._sighting(plate_world, d, vt.frame(cam, R))
    check("a world-model object (the hotplate entry) is a known occluder", s_p.last_prediction is not None and s_p.last_prediction["n"] >= 1, f"({s_p.last_prediction})")

    lm = json.loads((ROOT / "data" / "safety_filter" / "lab_map.json").read_text())
    names = [f["name"] for f in lm["fixtures"]]
    check("the microscope base (micro_base) is NOT on the lab map, so it is not predicted", "micro_base" not in names and not any("micro" in n for n in names), f"({len(names)} fixtures)")

    print("5. no world truth")
    text = (ROOT / "src" / "perception" / "known_occluders.py").read_text()
    imports = re.findall(r"^(?:from|import) ([\w.]+)", text, flags=re.M)
    forbidden = [m for m in imports if any(kk in m for kk in ("mujoco", "world", "oracle", "sim", "safety_filter", "scratch"))]
    check("known_occluders.py imports no simulator, world-model or oracle module", not forbidden, f"(imports {imports})")
    check("config: known_occluders True (PROVISIONAL)", PERCEPTION_CFG["known_occluders"] is True, "")

    print("PASS" if not vt.FAILS else f"FAIL: {vt.FAILS}")
    return 1 if vt.FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
