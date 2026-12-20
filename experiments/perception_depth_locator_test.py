"""Depth locator for unknown objects (design plan 18.12; rows M910 to M915). Pure numpy, no simulator.

Synthetic scene: a sphere at a known position seen from 3 viewpoints (analytic depth image + the depth noise model, seeded). Checks:
  - the estimate is near the truth and its error is inside the reported sigma (coverage at the 2.45 sd line, horizontal 2-D, over many seeds);
  - sigma is never below the catalogue-equivalent sigma (by construction; checked on every trial);
  - viewpoints that are not new (same place) are not counted twice;
  - the disagreement flag fires for a catalogue estimate 20 cm off and stays quiet (rate near the 5 percent false-alarm line or below) when consistent;
  - add_depth_noise is seeded and keeps NaN pixels.
Run: python experiments/perception_depth_locator_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception.depth_locator import (Viewpoint, add_depth_noise, compare_with_catalogue, depth_sigma, estimate,  # noqa: E402
                                          new_viewpoints)
from src.task_config import DEPTH_LOCATOR_CFG  # noqa: E402

FAILS = []
W, H, FOVY = 160, 90, 67.67
F = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
TRUTH = np.array([0.0, 0.0, 0.85])
RADIUS = 0.05
N_SEEDS = 500
SIGMA_PX = 3.0


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def look_at(cam, target):
    """cam_R (columns = camera x, y, z in world) for a camera at cam looking at target, world up = +z."""
    fwd = np.asarray(target, float) - np.asarray(cam, float)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.stack([right, up, -fwd], axis=1)


def render_sphere(cam, R, center, radius):
    """Clean planar depth image (NaN where the ray misses) and the bounding box of the hit pixels."""
    uu, vv = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    d_cam = np.stack([(uu - W / 2) / F, -(vv - H / 2) / F, -np.ones_like(uu)], axis=-1)
    ray = d_cam @ R.T
    L = np.linalg.norm(ray, axis=-1, keepdims=True)
    d = ray / L
    oc = cam - center
    b = (d @ oc)
    disc = b * b - (oc @ oc - radius ** 2)
    t = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.nan)
    # planar depth = t / |d_cam| (d unit = ray/|ray|, the camera-frame point = t d, its z = t / |d_cam|)
    depth = np.where(t > 0, t / np.linalg.norm(d_cam, axis=-1), np.nan)
    hit = np.isfinite(depth)
    ys, xs = np.nonzero(hit)
    return depth, (float(xs.min()), float(ys.min()), float(xs.max() + 1), float(ys.max() + 1))


CAMS = [np.array([0.9, 0.0, 1.2]), np.array([0.0, -0.8, 1.15]), np.array([-0.6, 0.6, 1.25])]


def scene(radius=RADIUS, center=TRUTH, cams=CAMS):
    out = []
    for c in cams:
        R = look_at(c, center)
        depth, box = render_sphere(c, R, center, radius)
        out.append((c, R, depth, box))
    return out


def views(clean, rng):
    return [Viewpoint(c, R, FOVY, W, H, box, depth=add_depth_noise(d, rng), sigma_px=SIGMA_PX) for c, R, d, box in clean]


def trials(clean, offset=np.zeros(3), n=N_SEEDS):
    errs_h, errs_3, sig, sig_cat, ratio = [], [], [], [], []
    for seed in range(n):
        est = estimate(views(clean, np.random.default_rng(seed)))
        e = est.pos3 - TRUTH
        errs_h.append(float(np.linalg.norm(e[:2])))
        errs_3.append(float(np.linalg.norm(e)))
        sig.append(est.sigma_m)
        sig_cat.append(est.sigma_catalogue_m)
    return np.array(errs_h), np.array(errs_3), np.array(sig), np.array(sig_cat)


print("noise helper")
clean_img = np.full((4, 5), 1.0)
clean_img[0, 0] = np.nan
a, b = add_depth_noise(clean_img, np.random.default_rng(1)), add_depth_noise(clean_img, np.random.default_rng(1))
check("seeded: same seed, same image", np.array_equal(a, b, equal_nan=True))
check("NaN pixel stays NaN", np.isnan(a[0, 0]) and np.isfinite(a[1, 1]))
big = add_depth_noise(np.full((300, 300), 2.0), np.random.default_rng(2))
check("noise sd at 2 m is 0.01 + 0.005 x 2 = 0.02", abs(big.std() - float(depth_sigma(2.0))) < 0.0005, f"({big.std():.4f})")

print("viewpoint selection")
clean = scene()
vps = views(clean, np.random.default_rng(0))
check("3 distinct viewpoints all kept", new_viewpoints(vps) == [0, 1, 2])
dup = vps + [Viewpoint(vps[0].cam_pos + 0.05, vps[0].cam_R, FOVY, W, H, vps[0].box, depth=vps[0].depth, sigma_px=SIGMA_PX)]
check("a copy 5 cm from view 0 is dropped", new_viewpoints(dup) == [0, 1, 2])
check("estimate counts 3 of 4", estimate(dup).n_used == 3 and estimate(dup).n_input == 4)
nodepth = [Viewpoint(c, R, FOVY, W, H, (10, 10, 20, 20), depth=np.full((H, W), np.nan)) for c, R, _, _ in clean]
check("no depth in the box gives None", estimate(nodepth) is None)

print("accuracy and coverage (sphere r=5 cm at known position, 3 views)")
eh, e3, sg, sc = trials(clean)
cov_h = float(np.mean(eh <= 2.45 * sg))
cov_3 = float(np.mean(e3 <= 2.45 * sg))
print(f"  horizontal error mean {eh.mean()*1000:.1f} mm, max {eh.max()*1000:.1f} mm; 3-D mean {e3.mean()*1000:.1f} mm; sigma mean {sg.mean()*1000:.1f} mm; catalogue-equivalent mean {sc.mean()*1000:.1f} mm")
print(f"  coverage at 2.45 sigma: horizontal {cov_h*100:.1f} %, 3-D {cov_3*100:.1f} % ({N_SEEDS} seeds)")
check("horizontal coverage at 2.45 sd is at least 95 percent", cov_h >= 0.95, f"({cov_h*100:.1f} %)")
check("3-D coverage at 2.45 sd is at least 95 percent", cov_3 >= 0.95, f"({cov_3*100:.1f} %)")
check("sigma never below the catalogue-equivalent sigma", bool(np.all(sg >= sc - 1e-12)))
check("mean horizontal error under 2 cm", eh.mean() < 0.02, f"({eh.mean()*1000:.1f} mm)")

print("the spec model alone (no catalogue-equivalent floor: sigma_px not given)")
cov_n, sg_n = [], []
for seed in range(N_SEEDS):
    vs = views(clean, np.random.default_rng(seed))
    for v in vs:
        v.sigma_px = None
    est = estimate(vs)
    cov_n.append(float(np.linalg.norm((est.pos3 - TRUTH)[:2])) <= 2.45 * est.sigma_m)
    sg_n.append(est.sigma_m)
print(f"  sigma mean {np.mean(sg_n)*1000:.1f} mm; horizontal coverage at 2.45 sigma {np.mean(cov_n)*100:.1f} %")
check("model-only sigma: horizontal coverage at least 95 percent", np.mean(cov_n) >= 0.95, f"({np.mean(cov_n)*100:.1f} %)")

print("other sizes and positions")
for rad, ctr in [(0.03, np.array([0.1, 0.05, 0.80])), (0.10, np.array([-0.05, 0.1, 0.90]))]:
    cl = scene(rad, ctr)
    cov = []
    for seed in range(200):
        est = estimate(views(cl, np.random.default_rng(1000 + seed)), surface_z=0.75)
        cov.append(float(np.linalg.norm((est.pos3 - ctr)[:2])) <= 2.45 * est.sigma_m)
    check(f"radius {rad} m coverage at least 95 percent", np.mean(cov) >= 0.95, f"({np.mean(cov)*100:.1f} %)")

print("disagreement flag")
fl_far, fl_ok = [], []
rng = np.random.default_rng(99)
for seed in range(N_SEEDS):
    est = estimate(views(clean, np.random.default_rng(5000 + seed)))
    cat_sigma = 0.01
    ok_cat = TRUTH + np.append(rng.normal(0, cat_sigma, 2), 0.0)       # a consistent catalogue estimate
    far_cat = TRUTH + np.array([0.20, 0.0, 0.0])
    fl_ok.append(compare_with_catalogue(est, ok_cat, cat_sigma)[0])
    fl_far.append(compare_with_catalogue(est, far_cat, cat_sigma)[0])
print(f"  flag rate: catalogue 20 cm off {np.mean(fl_far)*100:.1f} %, consistent {np.mean(fl_ok)*100:.1f} %")
check("flag fires when the catalogue estimate is 20 cm off (every seed)", all(fl_far))
check("flag rate when consistent is at most 5 percent", np.mean(fl_ok) <= 0.05, f"({np.mean(fl_ok)*100:.1f} %)")
check("flag exact rule: just inside / just outside", (not compare_with_catalogue((np.zeros(3), 0.01), (np.array([0.0245 * math.sqrt(2) * 0.99, 0, 0]), 0.01))[0])
      and compare_with_catalogue((np.zeros(3), 0.01), (np.array([0.0245 * math.sqrt(2) * 1.01, 0, 0]), 0.01))[0])

print("config")
check("disagree_sd is 2.45", DEPTH_LOCATOR_CFG["disagree_sd"] == 2.45)

print("FAIL" if FAILS else "PASS", FAILS)
sys.exit(1 if FAILS else 0)
