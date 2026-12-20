"""PERCEPTION visible-feature positioning: live occlusion correction for the beaker (Step 3b, David, Dec 20; rows M983 to M985; PROVISIONAL,
sim NOT run). Pure synthetic: a MuJoCo-style camera and the beaker's model box, no simulation, no rendering.

The rules are src/perception/visible_features.py (visible_fix) and its use in src/perception/source.py (_sighting). Partly occluded detections
are made from the true beaker's box (the same rim model) with a cut: a VERTICAL cut (the box's top or bottom moved in by d pixels, so its height
is short) or a SIDEWAYS cut (the left side moved in). The synthetic truth box is drawn with 720 rim points, the model uses 48.

Checks:
  1. the vertical cut (top or bottom, d = 10 px, six camera views): the fitted position is nearer the true base than the centre estimate, by at
     least a factor of 4, and within 3 mm of it (noise-free data);
  2. the fit's sd is the old path's sigma at the fitted point (no occlusion term), and the floor is the offset part, both positive;
  3. the sideways cut is not used: visible_fix returns None (the top and bottom edges fix the range only; the box does not say which side is cut);
  4. a box cut on both dimensions has no clear feature: None;
  5. an unoccluded box (no cut): None (the old path is the same as before);
  6. a box touching the image edge with a vertical cut: None (a clipped side says nothing);
  7. the refusal: a move larger than visible_feature_max_shift_m gives None;
  8. the source, switch ON (PERCEPTION_CFG default): a vertical cut moves the sighting to the fitted position, and its sigma is the fitted one;
  9. the source, switch OFF: the sighting is the old path exactly (the centre locate and the occlusion term, computed here from the same formulas);
     and an unoccluded detection gives the same sighting with the switch ON and OFF (no change where no cut is seen);
 10. the sideways and both-cut cases with the switch ON give the old path's sighting exactly (position and sd widened by the occlusion term);
 11. the config: PERCEPTION_CFG visible_features is True, visible_feature_tol_px 2.0, visible_feature_max_shift_m 0.2 (PROVISIONAL);
 12. src/perception/visible_features.py reads no world truth: it does not import the simulator, the world model or the oracle fields.

Run: python experiments/perception_visible_features_test.py   (exit 0 = pass).
"""

import copy
import math
import re
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from perception_catalogue_furniture_test import look_at_pose  # noqa: E402

from src.perception.fusion import PerceptionFusion  # noqa: E402
from src.perception.locator import locate, occlusion_px, expected_box_px  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.perception.visible_features import model_edges, visible_fix  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

FAILS = []
W, HH, FOVY = 640, 480, 60.0
H_BEAKER, R_BEAKER = 0.10, 0.035          # the beaker's catalogue height and radius (src/safety_filter/config.py OBJECT_CATALOG)
BENCH_Z = 0.12                            # the support surface of the synthetic beaker (m)
BASE = np.array([0.0, 0.0])               # the true base (x, y), m
COEF = 0.25                               # the box-centre bias coefficient (the test uses the default, PERCEPTION_CFG box_bias_coef)


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def camera(dist, ang, elev):
    """A camera looking at the beaker's middle from dist (m) at azimuth ang (rad) and elev (m) above the surface."""
    cam = np.array([dist * math.cos(ang), dist * math.sin(ang), BENCH_Z + elev])
    R = look_at_pose(cam, np.array([BASE[0], BASE[1], BENCH_Z + 0.5 * H_BEAKER]))
    return cam, R


def true_box(cam, R):
    """The beaker's box as the camera sees it (720 rim points: the truth; the model uses 48)."""
    return model_edges(BASE, BENCH_Z, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER, n_rim=720)


def centre_hit(box, cam, R):
    """The old path's position: the centre of the box located on the bench plane, with the bias term, no occlusion term."""
    cu = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
    return locate(cu, 2.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF)


def vfix(box, cam, R, start, tol=2.0, max_shift=0.2):
    return visible_fix(box, 2.0, 1.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, start, tol, max_shift)


class StubWorld:
    """Only what _sighting reads: the hotplate's position and top, and the bench's top height."""
    def get(self, name):
        if name == "hotplate":
            return SimpleNamespace(position=np.array([3.0, 3.0, 0.2]), properties={})
        if name == "bench":
            return SimpleNamespace(position=np.zeros(3), properties={"top_z": BENCH_Z})
        raise KeyError(name)

    def plate_top_z(self):
        return 0.2


def source(cfg):
    return PerceptionSource(None, None, PerceptionFusion(cfg), cfg=cfg, beaker_cfg=BEAKER_CFG, enabled=True)


def frame(cam, R):
    return SimpleNamespace(cam_pos=cam, cam_R=R, fovy_deg=FOVY, width=W, height=HH, depth=None)


def detection(box, cam, R):
    cu = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
    return SimpleNamespace(label="beaker", box=box, center_uv=cu, sigma_px=2.0, offset_sigma_px=1.0)


def main():
    views = [(dist, ang, elev) for dist in (0.9, 1.4) for ang in (0.0, 0.7, 1.5) for elev in (0.9,)]

    print("vertical cut: the position moves to the true base")
    worst_fit, worst_ratio, n_fit = 0.0, np.inf, 0
    for dist, ang, elev in views:
        cam, R = camera(dist, ang, elev)
        tb = true_box(cam, R)
        for side in ("top", "bottom"):
            box = list(tb)
            if side == "top":
                box[1] += 10.0
            else:
                box[3] -= 10.0
            box = tuple(box)
            hit = centre_hit(box, cam, R)
            fix = vfix(box, cam, R, hit[0][:2])
            e_c = float(np.linalg.norm(hit[0][:2] - BASE))
            if fix is None:
                check(f"vertical cut {side} d=10 at dist {dist} ang {ang}: a fit is made", False, "")
                continue
            e_f = float(np.linalg.norm(fix.pos[:2] - BASE))
            n_fit += 1
            worst_fit = max(worst_fit, e_f)
            worst_ratio = min(worst_ratio, e_c / max(e_f, 1e-12))
            check(f"vertical cut {side} at dist {dist} ang {ang}: fitted error {e_f * 1000:.2f} mm < centre error {e_c * 1000:.1f} mm / 4",
                  e_f < e_c / 4.0 and e_f < 3e-3, "")
            check(f"  fit dimension is 'width' (the left and right edges) and the sd is positive", fix.dimension == "width"
                  and fix.sigma_m > 0.0 and fix.floor_m > 0.0, f"(sigma {fix.sigma_m * 1000:.1f} mm, floor {fix.floor_m * 1000:.1f} mm)")
    check("all vertical-cut views fitted", n_fit == 2 * len(views), f"({n_fit})")

    print("the sd is the old path's sigma at the fitted point, no occlusion term")
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    box = (tb[0], tb[1] + 10.0, tb[2], tb[3])
    fix = vfix(box, cam, R, centre_hit(box, cam, R)[0][:2])
    mid = np.array([fix.pos[0], fix.pos[1], BENCH_Z + 0.5 * H_BEAKER])
    from src.perception.visible_features import _project
    uv = _project(mid, (cam, R, FOVY, W, HH))
    ref = locate(uv, 2.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF)
    check("sigma equals locate() at the fitted point with the total pixel sd (no occlusion term)", abs(fix.sigma_m - ref[1]) < 1e-12,
          f"({fix.sigma_m * 1000:.2f} vs {ref[1] * 1000:.2f} mm)")

    print("no feature: sideways cut, both cut, unoccluded, clipped, refused")
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    side_box = (tb[0] + 10.0, tb[1], tb[2], tb[3])
    check("sideways cut (left side moved in 10 px): not used, None", vfix(side_box, cam, R, centre_hit(side_box, cam, R)[0][:2]) is None, "")
    both_box = (tb[0] + 10.0, tb[1] + 10.0, tb[2], tb[3])
    check("cut on both dimensions: no clear feature, None", vfix(both_box, cam, R, centre_hit(both_box, cam, R)[0][:2]) is None, "")
    check("unoccluded box (no cut): None", vfix(tb, cam, R, centre_hit(tb, cam, R)[0][:2]) is None, "")
    clipped = (tb[0], tb[1] + 10.0, tb[2], HH)          # touches the bottom image edge: a clipped height says nothing
    check("box touching the image edge with a top cut: None (clipped)", vfix(clipped, cam, R, centre_hit(clipped, cam, R)[0][:2]) is None, "")
    vbox = (tb[0], tb[1] + 10.0, tb[2], tb[3])
    check("refusal: a move above the largest allowed shift is refused (max shift 1e-4 m)", vfix(vbox, cam, R, centre_hit(vbox, cam, R)[0][:2], 2.0, 1e-4) is None, "")

    print("source: switch ON and OFF")
    on_cfg = copy.deepcopy(PERCEPTION_CFG)
    off_cfg = copy.deepcopy(PERCEPTION_CFG)
    off_cfg["visible_features"] = False
    world = StubWorld()
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    vbox = (tb[0], tb[1] + 10.0, tb[2], tb[3])
    s_on = source(on_cfg)._sighting(world, detection(vbox, cam, R), frame(cam, R))
    s_off = source(off_cfg)._sighting(world, detection(vbox, cam, R), frame(cam, R))
    e_on = float(np.linalg.norm(s_on.pos[:2] - BASE))
    e_off = float(np.linalg.norm(s_off.pos[:2] - BASE))
    check(f"switch ON: the vertical-cut sighting is nearer the truth ({e_on * 1000:.2f} mm vs OFF {e_off * 1000:.1f} mm)", e_on < e_off / 4.0 and e_on < 3e-3, "")
    fix = vfix(vbox, cam, R, centre_hit(vbox, cam, R)[0][:2])
    check("switch ON: the sighting is the fit (position and sd)", np.allclose(s_on.pos, fix.pos) and abs(s_on.sigma_m - fix.sigma_m) < 1e-12, "")
    # the old path, from the same formulas (locate with the centre, the occlusion term from the box shortfall; row M901)
    cu = ((vbox[0] + vbox[2]) / 2.0, (vbox[1] + vbox[3]) / 2.0)
    base_c = centre_hit(vbox, cam, R)[0]                       # the source's own centre base (the box is expected at this place, as in _sighting)
    exp_box = expected_box_px(base_c, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER)
    occ = float(off_cfg["occlusion_coef"]) * occlusion_px(vbox, exp_box)
    old = locate(cu, 2.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, occ)
    check("switch OFF: the old path exactly (centre locate with the occlusion term)", np.allclose(s_off.pos, old[0]) and abs(s_off.sigma_m - old[1]) < 1e-12,
          f"(sigma {s_off.sigma_m * 1000:.2f} mm, occlusion {occ:.2f} px)")

    clean = detection(tb, cam, R)
    a = source(on_cfg)._sighting(world, clean, frame(cam, R))
    b = source(off_cfg)._sighting(world, clean, frame(cam, R))
    check("unoccluded detection: the same sighting with the switch ON and OFF", np.array_equal(a.pos, b.pos) and a.sigma_m == b.sigma_m and a.floor_m == b.floor_m, "")

    for name, box in (("sideways cut", side_box), ("cut on both dimensions", both_box)):
        d = detection(box, cam, R)
        a = source(on_cfg)._sighting(world, d, frame(cam, R))
        b = source(off_cfg)._sighting(world, d, frame(cam, R))
        check(f"{name}: the switch ON gives the old path's sighting exactly", np.array_equal(a.pos, b.pos) and a.sigma_m == b.sigma_m and a.floor_m == b.floor_m,
              f"(sigma {a.sigma_m * 1000:.2f} mm)")

    print("config and no world truth")
    check("PERCEPTION_CFG: visible_features True, tol 2.0 px, max shift 0.2 m", PERCEPTION_CFG["visible_features"] is True
          and PERCEPTION_CFG["visible_feature_tol_px"] == 2.0 and PERCEPTION_CFG["visible_feature_max_shift_m"] == 0.2, "")
    text = (ROOT / "src" / "perception" / "visible_features.py").read_text()
    imports = re.findall(r"^(?:from|import) ([\w.]+)", text, flags=re.M)
    forbidden = [m for m in imports if any(k in m for k in ("mujoco", "world", "oracle", "sim", "safety_filter"))]
    check("visible_features.py imports no simulator, world-model or oracle module", not forbidden, f"(imports {imports})")

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
