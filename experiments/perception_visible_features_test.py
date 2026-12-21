"""PERCEPTION visible-feature positioning: live occlusion correction for the beaker (Step 3b, David, Dec 20; rows M983 to M986; PROVISIONAL,
sim NOT run). Pure synthetic: a MuJoCo-style camera and the beaker's model box, no simulation, no rendering.

The rules are src/perception/visible_features.py (visible_fix) and its use in src/perception/source.py (_sighting). Partly occluded detections
are made from the true beaker's box (the same rim model, 720 points; the model uses 48) with a cut made by an object in front (an edge moved in by d
pixels) or by the image border (the true silhouette cut to the image: visible_box with 720 points).

Checks:
  1. a vertical cut by an object (top or bottom moved in by 10 px, six camera views): the fitted position is nearer the true base than the centre estimate,
     by at least a factor of 4, and within 3 mm of it (noise-free data);
  2. the fit's sd is the old path's sigma at the fitted point (no occlusion term), and the floor is the offset part, both positive;
  3. a SIDEWAYS cut by an object (left side moved in 10 px) is used now (M986): the three other edges fit, and the cut one is the one left out;
  4. a box cut on two sides by objects (two edges short): fewer than 3 agreeing edges, None;
  5. an unoccluded box: fitted with all four edges, within 1 mm of the truth;
  6. a box cut at the TOP image border (M986): the top edge counts as hidden, the other three fit, the fit is nearer than the centre estimate by a factor of 4
     and within 3 mm; the box edge at the border is not used even when a noisy detector moved it away from the border (the model's edge is beyond the image);
  7. a box cut at a SIDE image border (left): same, the left edge is not used;
  8. an uncut box whose size is within the tolerance (its bottom 1.5 px short, below visible_feature_tol_px) is not treated as cut: all four edges are used;
     the same box 5 px short is: the bottom edge is left out (a single edge off by d px is partly absorbed by the position, so d has to be about 4 px);
  9. too few edges: a box cut by the image border at two sides leaves 2 edges: visible_fix is None, and the source keeps the centre with a wider sd
     (image_cut_px, the occlusion term for the part the border cuts off);
 10. the refusal: a move larger than visible_feature_max_shift_m gives None;
 11. the source, switch ON (PERCEPTION_CFG default): a vertical cut moves the sighting to the fitted position, and its sigma is the fitted one;
 12. the source, switch OFF: the old path exactly; an unoccluded detection with the switch ON is the fit (within 1 mm of the truth);
 13. the source, a box cut on two sides by objects, switch ON: the old path's sighting exactly;
 14. the config: PERCEPTION_CFG visible_features True, visible_feature_tol_px 1.84, visible_feature_min_edges 3, visible_feature_max_shift_m 0.2 (PROVISIONAL);
 15. src/perception/visible_features.py reads no world truth: it does not import the simulator, the world model or the oracle fields.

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
from src.perception.visible_features import edge_covariance, image_cut_px, model_edges, shifted_box_covariance, visible_box, visible_fix  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG  # noqa: E402

FAILS = []
W, HH, FOVY = 640, 480, 60.0
H_BEAKER, R_BEAKER = 0.10, 0.035          # the beaker's catalogue height and radius (src/safety_filter/config.py OBJECT_CATALOG)
BENCH_Z = 0.12                            # the support surface of the synthetic beaker (m)
BASE = np.array([0.0, 0.0])               # the true base (x, y), m
COEF = 0.25                               # the box-centre bias coefficient (the test uses the default, PERCEPTION_CFG box_bias_coef)
TOL = PERCEPTION_CFG["visible_feature_tol_px"]


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def camera(dist, ang, elev, aim=(0.0, 0.0, 0.0)):
    """A camera looking from dist (m) at azimuth ang (rad) and elev (m) above the surface at the beaker's middle, plus aim (a world offset of the aim point: moves the beaker in the image)."""
    cam = np.array([dist * math.cos(ang), dist * math.sin(ang), BENCH_Z + elev])
    R = look_at_pose(cam, np.array([BASE[0], BASE[1], BENCH_Z + 0.5 * H_BEAKER]) + np.asarray(aim, float))
    return cam, R


def true_box(cam, R):
    """The beaker's box as the camera sees it, not cut (720 rim points: the truth; the model uses 48)."""
    return model_edges(BASE, BENCH_Z, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER, n_rim=720)


def border_box(cam, R):
    """What the detector draws of the beaker when the image border cuts it: the true silhouette cut to the image (720 rim points)."""
    return tuple(visible_box(BASE, BENCH_Z, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER, n_rim=720))


def centre_hit(box, cam, R):
    """The old path's position: the centre of the box located on the bench plane, with the bias term, no occlusion term."""
    cu = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
    return locate(cu, 2.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF)


def vfix(box, cam, R, start, tol=TOL, max_shift=0.2, min_edges=3, cfg=None):
    return visible_fix(box, 2.0, 1.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, start, tol, max_shift, min_edges, cfg=cfg)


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


def source(cfg, known=False):
    cfg = dict(cfg, known_occluders=known)      # M989: the synthetic scene is not the lab (the lab map's fixtures would sit in it); the known-occluder tests ask for it
    return PerceptionSource(None, None, PerceptionFusion(cfg), cfg=cfg, beaker_cfg=BEAKER_CFG, enabled=True)


def frame(cam, R):
    return SimpleNamespace(cam_pos=cam, cam_R=R, fovy_deg=FOVY, width=W, height=HH, depth=None)


def detection(box, cam, R):
    cu = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
    return SimpleNamespace(label="beaker", box=box, center_uv=cu, sigma_px=2.0, offset_sigma_px=1.0)


def err_mm(p):
    return float(np.linalg.norm(np.asarray(p)[:2] - BASE)) * 1000.0


def main():
    views = [(dist, ang, elev) for dist in (0.9, 1.4) for ang in (0.0, 0.7, 1.5) for elev in (0.9,)]

    print("vertical cut by an object: the position moves to the true base")
    n_fit = 0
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
            e_c = err_mm(hit[0])
            if fix is None:
                check(f"vertical cut {side} d=10 at dist {dist} ang {ang}: a fit is made", False, "")
                continue
            e_f = err_mm(fix.pos)
            n_fit += 1
            check(f"vertical cut {side} at dist {dist} ang {ang}: fitted error {e_f:.2f} mm < centre error {e_c:.1f} mm / 4", e_f < e_c / 4.0 and e_f < 3.0, "")
            want = ("left", "right", "bottom") if side == "top" else ("left", "top", "right")
            check("  the cut edge is the one left out; the sd and the floor are positive", fix.edges == want and fix.sigma_m > 0.0 and fix.floor_m > 0.0,
                  f"(edges {fix.edges}, sigma {fix.sigma_m * 1000:.1f} mm, floor {fix.floor_m * 1000:.1f} mm)")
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

    print("sideways cut by an object, two cuts, no cut")
    side_box = (tb[0] + 10.0, tb[1], tb[2], tb[3])
    fix = vfix(side_box, cam, R, centre_hit(side_box, cam, R)[0][:2])
    check("sideways cut (left side moved in 10 px): used, the other three edges fit", fix is not None and fix.edges == ("top", "right", "bottom")
          and err_mm(fix.pos) < 3.0, f"({None if fix is None else (fix.edges, round(err_mm(fix.pos), 2))})")
    both_box = (tb[0] + 10.0, tb[1] + 10.0, tb[2], tb[3])
    check("two edges cut by objects (left and top): fewer than 3 agree, None", vfix(both_box, cam, R, centre_hit(both_box, cam, R)[0][:2]) is None, "")
    fix = vfix(tb, cam, R, centre_hit(tb, cam, R)[0][:2])
    check("unoccluded box: fitted with all four edges, within 1 mm of the truth", fix is not None and len(fix.edges) == 4 and err_mm(fix.pos) < 1.0,
          f"({None if fix is None else round(err_mm(fix.pos), 3)} mm)")

    print("cut by the image border (M986)")
    # top border: aim the camera 1.9 m below the beaker's middle so that it sits at the top of the image, partly out of it
    cam, R = camera(0.9, 0.7, 0.9, aim=(0.0, 0.0, -1.9))
    full = model_edges(BASE, BENCH_Z, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER, n_rim=720)
    cb = border_box(cam, R)
    check("setup: the box is cut at the top border (unclipped top above the image, clipped top at 0)", full[1] < -5.0 and cb[1] <= 0.0, f"(top {full[1]:.1f}, clipped {cb[1]:.1f})")
    hit = centre_hit(cb, cam, R)
    fix = vfix(cb, cam, R, hit[0][:2])
    e_c = err_mm(hit[0])
    check("top border cut: fitted from left, right and bottom; error under 3 mm and 4 times under the centre estimate's",
          fix is not None and fix.edges == ("left", "right", "bottom") and err_mm(fix.pos) < 3.0 and err_mm(fix.pos) < e_c / 4.0,
          f"({None if fix is None else (fix.edges, round(err_mm(fix.pos), 2))}, centre {e_c:.1f} mm)")
    shifted = (cb[0] + 4.0, cb[1] + 4.0, cb[2] + 4.0, cb[3] + 4.0)       # a noisy detector moved the whole box 4 px away from the border
    hit2 = centre_hit(shifted, cam, R)
    fix2 = vfix(shifted, cam, R, hit2[0][:2])
    check("top border cut, box moved 4 px off the border by the detector's error: the top edge is still left out (the model's edge is beyond the image)",
          fix2 is not None and "top" not in fix2.edges, f"({None if fix2 is None else fix2.edges})")
    # side border: aim the camera sideways so that the beaker sits at the left border (the clip is at u = 0)
    cam, R = camera(0.9, 0.7, 0.9, aim=(-1.2 * math.sin(0.7), 1.2 * math.cos(0.7), -1.0))
    full = model_edges(BASE, BENCH_Z, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER, n_rim=720)
    cb = border_box(cam, R)
    side = "left" if cb[0] <= 0.0 else ("right" if cb[2] >= W else None)
    check("setup: the box is cut at a side border", side is not None and (full[0] < -5.0 or full[2] > W + 5.0), f"(u {full[0]:.1f} to {full[2]:.1f}, clipped {cb[0]:.1f} to {cb[2]:.1f})")
    hit = centre_hit(cb, cam, R)
    fix = vfix(cb, cam, R, hit[0][:2])
    e_c = err_mm(hit[0])
    check("side border cut: that edge is left out, the other three fit; error under 3 mm and 4 times under the centre estimate's",
          fix is not None and side not in fix.edges and len(fix.edges) == 3 and err_mm(fix.pos) < 3.0 and err_mm(fix.pos) < e_c / 4.0,
          f"({None if fix is None else (fix.edges, round(err_mm(fix.pos), 2))}, centre {e_c:.1f} mm)")

    print("an uncut box within the tolerance is not treated as cut")
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    near = (tb[0], tb[1], tb[2], tb[3] - 1.5)                           # the bottom 1.5 px short: rounding, below the tolerance
    fix = vfix(near, cam, R, centre_hit(near, cam, R)[0][:2])
    check(f"bottom 1.5 px short (tolerance {TOL} px): all four edges used", fix is not None and len(fix.edges) == 4, f"({None if fix is None else fix.edges})")
    far = (tb[0], tb[1], tb[2], tb[3] - 5.0)                            # 5 px short: a single edge off by more than the fit can absorb
    fix = vfix(far, cam, R, centre_hit(far, cam, R)[0][:2])
    check(f"bottom 5 px short (more than the fit absorbs): the bottom edge is left out", fix is not None and fix.edges == ("left", "top", "right"), f"({None if fix is None else fix.edges})")

    print("too few edges: the centre is kept and the sd widened")
    cam2, R2 = camera(0.9, 0.7, 0.9, aim=(0.0, 0.0, -1.9))             # cut at the top border, and the right side moved in 6 px by an arm
    cb2 = border_box(cam2, R2)
    corner = (cb2[0], cb2[1], cb2[2] - 12.0, cb2[3])
    check("setup: the box is cut at the top border and short on the right", cb2[1] <= 0.0, f"({np.round(corner, 1)})")
    hit = centre_hit(corner, cam2, R2)
    check("top border cut plus an arm's cut on the right: the three left edges disagree, visible_fix is None", vfix(corner, cam2, R2, hit[0][:2]) is None
          and vfix(corner, cam2, R2, hit[0][:2], cfg=PERCEPTION_CFG) is None, "")
    cut_px = image_cut_px(hit[0][:2], cam2, R2, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER)
    on_cfg = copy.deepcopy(PERCEPTION_CFG)
    off_cfg = copy.deepcopy(PERCEPTION_CFG)
    off_cfg["visible_features"] = False
    world = StubWorld()
    d = detection(corner, cam2, R2)
    s_on = source(on_cfg)._sighting(world, d, frame(cam2, R2))
    s_off = source(off_cfg)._sighting(world, d, frame(cam2, R2))
    arm_px = occlusion_px(corner, expected_box_px(centre_hit(corner, cam2, R2)[0], cam2, R2, FOVY, W, HH, H_BEAKER, R_BEAKER))
    wider = locate(d.center_uv, 2.0, cam2, R2, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, float(on_cfg["occlusion_coef"]) * max(cut_px, arm_px))
    check("the source keeps the centre position and widens the sd by occlusion_coef x the larger of the arm's cut and image_cut_px (image_cut_px > 0)",
          cut_px > 0.0 and np.allclose(s_on.pos, s_off.pos) and s_on.sigma_m >= s_off.sigma_m and abs(s_on.sigma_m - wider[1]) < 1e-12,
          f"(cut {cut_px:.2f} px, sigma {s_off.sigma_m * 1000:.1f} -> {s_on.sigma_m * 1000:.1f} mm)")

    print("refusal")
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    vbox = (tb[0], tb[1] + 10.0, tb[2], tb[3])
    check("a move above the largest allowed shift is refused (max shift 1e-4 m)", vfix(vbox, cam, R, centre_hit(vbox, cam, R)[0][:2], TOL, 1e-4) is None, "")

    print("source: switch ON and OFF")
    s_on = source(on_cfg)._sighting(world, detection(vbox, cam, R), frame(cam, R))
    s_off = source(off_cfg)._sighting(world, detection(vbox, cam, R), frame(cam, R))
    e_on, e_off = err_mm(s_on.pos), err_mm(s_off.pos)
    check(f"switch ON: the vertical-cut sighting is nearer the truth ({e_on:.2f} mm vs OFF {e_off:.1f} mm)", e_on < e_off / 4.0 and e_on < 3.0, "")
    fix = vfix(vbox, cam, R, centre_hit(vbox, cam, R)[0][:2], cfg=PERCEPTION_CFG)
    check("switch ON: the sighting is the fit (position, sd and covariance, M987)", np.allclose(s_on.pos, fix.pos) and abs(s_on.sigma_m - fix.sigma_m) < 1e-12
          and s_on.cov_xy is not None and np.allclose(s_on.cov_xy, fix.cov), "")
    cu = ((vbox[0] + vbox[2]) / 2.0, (vbox[1] + vbox[3]) / 2.0)
    base_c = centre_hit(vbox, cam, R)[0]
    exp_box = expected_box_px(base_c, cam, R, FOVY, W, HH, H_BEAKER, R_BEAKER)
    occ = float(off_cfg["occlusion_coef"]) * occlusion_px(vbox, exp_box)
    old = locate(cu, 2.0, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, occ)
    check("switch OFF: the old path exactly (centre locate with the occlusion term)", np.allclose(s_off.pos, old[0]) and abs(s_off.sigma_m - old[1]) < 1e-12,
          f"(sigma {s_off.sigma_m * 1000:.2f} mm, occlusion {occ:.2f} px)")
    clean = detection(tb, cam, R)
    a = source(on_cfg)._sighting(world, clean, frame(cam, R))
    check("unoccluded detection, switch ON: the fit, within 1 mm of the truth", err_mm(a.pos) < 1.0 and source(on_cfg)._sight_path is None, f"({err_mm(a.pos):.3f} mm)")
    both_box = (tb[0] + 10.0, tb[1] + 10.0, tb[2], tb[3])
    d = detection(both_box, cam, R)
    a = source(on_cfg)._sighting(world, d, frame(cam, R))
    b = source(off_cfg)._sighting(world, d, frame(cam, R))
    check("two edges cut by objects, switch ON: the old path's sighting exactly (position and sd)", np.array_equal(a.pos, b.pos) and a.sigma_m == b.sigma_m and a.floor_m == b.floor_m,
          f"(sigma {a.sigma_m * 1000:.2f} mm)")

    print("D2 (M987): the covariance of the edges used")
    k_px = 1.5 * 54.0 / 60.0                                            # the stand-in's scale for a 54 px box (M988 noise: whole-box shift = steady 3 k, wobble 2 k half of it; independent per edge = the other half)
    pair = np.zeros((4, 4)); pair[0, 0] = pair[0, 2] = pair[2, 0] = pair[2, 2] = pair[1, 1] = pair[1, 3] = pair[3, 1] = pair[3, 3] = 1.0
    ec = (9.0 + 2.0) * k_px ** 2 * pair + 2.0 * k_px ** 2 * np.eye(4)   # per look incl. steady, px^2
    ef = 9.0 * k_px ** 2 * pair                                         # the steady part
    sig_px, off_px = k_px * math.sqrt(11.0 + 1.0), 3.0 * k_px           # the centre's sd (independent half averages over two edges)
    for dist, ang, elev in ((0.9, 0.7, 0.9), (1.4, 0.0, 0.9)):
        cam, R = camera(dist, ang, elev)
        tb = true_box(cam, R)
        los = -cam[:2] / np.linalg.norm(cam[:2])                         # the horizontal line of sight, camera to beaker (the beaker is at the origin)
        acr = np.array([-los[1], los[0]])
        sd = lambda c, v: math.sqrt(float(v @ c @ v))
        def fitv(box):
            return visible_fix(box, sig_px, off_px, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, centre_hit(box, cam, R)[0][:2], TOL, 0.2, 3, PERCEPTION_CFG,
                               edge_cov=ec, edge_cov_floor=ef)
        f4 = fitv(tuple(tb))
        old = locate(((tb[0] + tb[2]) / 2.0, (tb[1] + tb[3]) / 2.0), sig_px, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF)
        check(f"4-edge fit at dist {dist}: sd {f4.sigma_m * 1000:.1f} mm within 25 % of the box-centre sigma {old[1] * 1000:.1f} mm",
              len(f4.edges) == 4 and abs(f4.sigma_m / old[1] - 1.0) < 0.25 and f4.n_fits == 16, f"(extra fits {f4.n_fits})")
        check("  the ellipse is longer along the line of sight than across, and sigma_m is its larger axis",
              sd(f4.cov, los) > 1.2 * sd(f4.cov, acr) and abs(f4.sigma_m - math.sqrt(float(np.linalg.eigvalsh(f4.cov)[-1]))) < 1e-12, f"(along {sd(f4.cov, los) * 1000:.1f}, across {sd(f4.cov, acr) * 1000:.1f} mm)")
        check("  the M710 term (restored, M988) is in the covariance along the line of sight", f4.bias_m > 0.0 and abs(sd(f4.cov, los) ** 2 - sd(f4.cov - f4.bias_m ** 2 * np.outer(los, los), los) ** 2 - f4.bias_m ** 2) < 1e-12,
              f"(bias {f4.bias_m * 1000:.2f} mm)")
        cam_t = (cam, R, FOVY, float(W), float(HH))
        seen = np.array(tb, float)
        lin = edge_covariance(f4.pos[:2], (0, 1, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, 1.0, ec, 0.29)
        ut, msh, nf = shifted_box_covariance(f4.pos[:2], (0, 1, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, ec, 0.29)
        print(f"    (dist {dist}: along-LOS sd linear {sd(lin, los) * 1000:.2f} mm, shifted boxes {sd(ut, los) * 1000:.2f} mm; across {sd(lin, acr) * 1000:.2f} vs {sd(ut, acr) * 1000:.2f} mm; mean shift {np.linalg.norm(msh) * 1000:.2f} mm)")
        if dist > 1.0:
            check("  at about 1.4 m the shifted-box sd along the line of sight is larger than the linear one", sd(ut, los) > sd(lin, los), f"({sd(ut, los) * 1000:.2f} vs {sd(lin, los) * 1000:.2f} mm)")
        ft = fitv((tb[0], tb[1] + 12.0, tb[2], tb[3]))
        fs = fitv((tb[0] + 12.0, tb[1], tb[2], tb[3]))
        # the per-look part alone (no steady offset), so that the independent share of the wobble is not drowned by the whole-box steady shift
        ep = 2.0 * k_px ** 2 * pair + 2.0 * k_px ** 2 * np.eye(4)
        p_all = shifted_box_covariance(f4.pos[:2], (0, 1, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, ep, 0.29)[0]
        p_nt = shifted_box_covariance(f4.pos[:2], (0, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, ep, 0.29)[0]
        p_ns = shifted_box_covariance(f4.pos[:2], (1, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, ep, 0.29)[0]
        check("  new noise, per-look part: a fit missing its top edge is wider along the line of sight than the 4-edge fit", ft.edges == ("left", "right", "bottom") and sd(p_nt, los) > sd(p_all, los),
              f"({sd(p_nt, los) * 1000:.1f} vs {sd(p_all, los) * 1000:.1f} mm)")
        check("  new noise, per-look part: a fit missing a side edge is wider across than the 4-edge fit", sd(p_ns, acr) > sd(p_all, acr),
              f"({sd(p_ns, acr) * 1000:.1f} vs {sd(p_all, acr) * 1000:.1f} mm)")
        print(f"    (with the steady offset in, as the live fit has it: top missing along {sd(ft.cov, los) * 1000:.1f} vs {sd(f4.cov, los) * 1000:.1f} mm, side missing across {sd(fs.cov, acr) * 1000:.1f} vs {sd(f4.cov, acr) * 1000:.1f} mm)")
        # the mechanism with independent edge errors (corr = identity), by the linear covariance
        c_all = edge_covariance(f4.pos[:2], (0, 1, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, sig_px, np.eye(4), 0.29)
        c_nt = edge_covariance(f4.pos[:2], (0, 2, 3), seen, BENCH_Z, cam_t, H_BEAKER, R_BEAKER, sig_px, np.eye(4), 0.29)
        check("  independent edge errors (linear): missing the top edge widens along the line of sight", sd(c_nt, los) > 1.05 * sd(c_all, los), "")

    print("D1 (M987): the tolerance scales with the box")
    cam, R = camera(0.9, 0.7, 0.9)
    tb = true_box(cam, R)
    check("the per-edge tolerance fractions are positive; a 120 px box gets more than the floor, a 40 px box gets the floor (fraction x longer side, never below visible_feature_tol_px)",
          all(f > 0.0 for f in PERCEPTION_CFG["visible_feature_edge_tol_frac"]) and 0.071 * 120 > TOL and 0.071 * 20 < TOL, "")
    clean_noisy = (tb[0] + 0.0, tb[1], tb[2], tb[3] - 0.45 * 0.071 * (tb[3] - tb[1]) * 3.0)
    fx = visible_fix(clean_noisy, sig_px, off_px, cam, R, FOVY, W, HH, BENCH_Z, H_BEAKER, R_BEAKER, COEF, centre_hit(clean_noisy, cam, R)[0][:2], TOL, 0.2, 3, PERCEPTION_CFG)
    check("an uncut box with an edge off by less than its tolerance keeps all four edges", fx is not None and len(fx.edges) == 4, f"({None if fx is None else fx.edges})")

    print("config and no world truth")
    check("PERCEPTION_CFG: the D1 and D2 entries are present (M987)", PERCEPTION_CFG["visible_feature_border_tol_px"] == 0.5 and PERCEPTION_CFG["detector_edge_independent_frac"] == 0.5 and "visible_feature_border_sigmas" not in PERCEPTION_CFG and PERCEPTION_CFG["visible_feature_raster_px"] == 0.29
          and len(PERCEPTION_CFG["visible_feature_edge_tol_frac"]) == 4 and np.asarray(PERCEPTION_CFG["visible_feature_edge_corr"]).shape == (4, 4), "")
    check("PERCEPTION_CFG: visible_features True, tol 1.84 px, min edges 3, max shift 0.2 m", PERCEPTION_CFG["visible_features"] is True
          and PERCEPTION_CFG["visible_feature_tol_px"] == 1.84 and PERCEPTION_CFG["visible_feature_min_edges"] == 3
          and PERCEPTION_CFG["visible_feature_max_shift_m"] == 0.2, "")
    text = (ROOT / "src" / "perception" / "visible_features.py").read_text()
    imports = re.findall(r"^(?:from|import) ([\w.]+)", text, flags=re.M)
    forbidden = [m for m in imports if any(k in m for k in ("mujoco", "world", "oracle", "sim", "safety_filter"))]
    check("visible_features.py imports no simulator, world-model or oracle module", not forbidden, f"(imports {imports})")

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
