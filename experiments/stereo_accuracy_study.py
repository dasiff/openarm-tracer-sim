"""Stereo accuracy versus distance on the eagle camera's simulated lens pair (item 2f, Dec 14 run; read-only study).

    MUJOCO_GL=egl python experiments/stereo_accuracy_study.py [--out DIR] [--tag NAME]

The simulator renders one lens of the eagle camera (the eagle_cam, the left lens). There is no recorded stereo pair and no depth
image in the robot model (design plan 14.4: the depth is not rendered), so this study renders its own pairs:

  * LEFT image: the eagle_cam at the working neck pose, the default stance (camera_head_pictures.py), the same pose for every view.
  * RIGHT image: the same camera moved sideways by the baseline along its own image-right axis (parallel optical axes, same
    field of view), so the pair is rectified and disparity = f * B / z with f from the vertical field of view.
  * ORACLE: the left camera's depth buffer (MuJoCo's z distance along the optical axis) and the segmentation (which body each
    pixel shows). The oracle is never used by the matchers.
  * MATCHERS: OpenCV StereoSGBM (main) and StereoBM (second), on the grey images, no post-filter beyond their own uniqueness and
    speckle checks. A pixel is filled when the matcher returns a positive disparity.

Baselines: 0.050 m (the Orbbec Gemini 335 overview text, row M158) and 0.120 m, which is what the neck's camera_left_offset_mm
(60 mm from the lens midpoint to the left lens, row M466) would imply if that offset means the midpoint. The two disagree; both are
measured, and the choice is for David.

Errors are binned by the oracle distance of each pixel and split by body: bench, beaker, hotplate, and all three together. The
textbook bound dz = z^2 * d_disp / (f * B) is printed for the same bins with d_disp = 0.25 px.

Changes nothing in src/ or the config. Writes a CSV of the table under data/stereo_accuracy/ (git-ignored) and prints it.
"""
import argparse
import csv
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import cv2  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, robot_specs  # noqa: E402
from src.stance_checks import StanceChecks  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

CANDIDATE = (1.0314, 1.1156, math.radians(-123.0), 0.0657)     # the default stance of experiments/camera_head_pictures.py
BASELINES_M = (0.050, 0.120)                                      # m: 50 mm (M158, Gemini 335 overview); 120 mm (implied by M466 offset 60 mm, if it is the midpoint)
PAN_DEG = (-60.0, -20.0, 0.0, 20.0, 60.0)                         # deg: neck pan of each view (0 = straight forward; the beaker is on the robot's left, behind the left arm from straight ahead)
TILT_BELOW_DEG = (30.0, 50.0, 70.0)                               # deg below level: neck tilt (50 = the working pose)
BINS_M = ((0.3, 0.5), (0.5, 0.8), (0.8, 1.2), (1.2, 2.0))         # m: distance bins by oracle depth
DISP_RANGE_PX = 128                                               # px: disparity search range (covers 0.3 m at 120 mm, 0.14 m at 50 mm); a multiple of 16
DISP_ERR_PX = 0.25                                                # px: the textbook disparity error (the bound's d_disp)
CATS = ("bench", "beaker", "hotplate", "all")
FLAT_STD = 2.0                                                    # grey levels (of 255): a 7 x 7 patch with less spread has no texture to match. PROVISIONAL: a rough cut, for the flat-share column only


def focal_px(height_px, fovy_deg):
    """Focal length in pixels from MuJoCo's vertical field of view and the image height (square pixels)."""
    return (height_px / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)


def cat_of_body(name):
    """Which object a body is, for the split: 'beaker', 'hotplate', 'bench', or None (everything else)."""
    if not name:
        return None
    if "beaker" in name:
        return "beaker"
    if "hotplate" in name:
        return "hotplate"
    if name == "bench":
        return "bench"
    return None


def geom_category_table(m):
    """For each geom id, the index into CATS of its object (-1 for none); the last entry is for background (geom id -1)."""
    table = np.full(m.ngeom + 1, -1, dtype=np.int16)
    for g in range(m.ngeom):
        body = m.geom_bodyid[g]
        c = cat_of_body(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body))
        if c is not None:
            table[g] = CATS.index(c)
    return table


def free_camera_for(pos, fwd, dist=0.5):
    """A MuJoCo free camera that sits at `pos` looking along `fwd` (unit vector), with the given lookat distance."""
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = pos + dist * fwd
    cam.distance = dist
    cam.azimuth = math.degrees(math.atan2(fwd[1], fwd[0]))
    cam.elevation = math.degrees(math.asin(max(-1.0, min(1.0, fwd[2]))))
    return cam


def set_shadows(renderer, on):
    """Shadows and reflections off, as the camera rig does for the eagle camera (CameraRig, shadows False)."""
    renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = int(on)
    renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = int(on)


def render_rgb(r, data, camera):
    r.update_scene(data, camera=camera)
    return r.render().copy()


def match(gl, gr):
    """Block matching on two rectified grey images. Returns (SGBM, BM) disparities in px, NaN where the matcher fills nothing.

    Disparity = x_left - x_right, so a point at depth z gives f * B / z (positive)."""
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=DISP_RANGE_PX, blockSize=5, P1=8 * 25, P2=32 * 25,
                                 disp12MaxDiff=1, preFilterCap=63, uniquenessRatio=10, speckleWindowSize=100, speckleRange=2)
    bm = cv2.StereoBM_create(numDisparities=DISP_RANGE_PX, blockSize=15)
    bm.setUniquenessRatio(10)
    bm.setSpeckleWindowSize(100)
    bm.setSpeckleRange(2)
    out = []
    for matcher in (sgbm, bm):
        disp = matcher.compute(gl, gr).astype(np.float64) / 16.0      # OpenCV returns disparity times 16
        d = np.full(disp.shape, np.nan)
        ok = disp > 0.0
        d[ok] = disp[ok]
        out.append(d)
    return out


def flat_mask(gray):
    """True where the 7 x 7 neighbourhood has a grey-level standard deviation below FLAT_STD (no texture to match)."""
    g = gray.astype(np.float64)
    k = 7
    mean = cv2.blur(g, (k, k))
    var = cv2.blur(g * g, (k, k)) - mean * mean
    return np.sqrt(np.maximum(var, 0.0)) < FLAT_STD


def analytic_bench_top_depth(pos, R, z_top, W, H, f_px):
    """Depth along the optical axis of every pixel's ray to the bench top plane z = z_top (m), NaN off the plane's front."""
    u = np.arange(W) + 0.5 - W / 2.0
    v = np.arange(H) + 0.5 - H / 2.0
    uu, vv = np.meshgrid(u, v)
    dirs = np.stack([uu / f_px, -vv / f_px, -np.ones_like(uu)], axis=-1)     # camera frame, MuJoCo convention
    wd = dirs @ R.T
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (z_top - pos[2]) / wd[..., 2]
    return np.where(s > 0, s, np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "data" / "stereo_accuracy"))
    ap.add_argument("--tag", default="default_layout")
    ap.add_argument("--beaker-alpha", type=float, default=None,
                    help="opacity of the beaker's glass for this run (the sim: 0.35, translucent). 1.0 = opaque, a sensitivity run. Default: the sim's value")
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    W, H = robot_specs.EAGLE_RESOLUTION                              # 640 x 360
    fovy = robot_specs.EAGLE_FOVY_DEG
    f_px = focal_px(H, fovy)
    print(f"eagle lens stand-in: {W} x {H}, vertical fovy {fovy:.2f} deg, focal length {f_px:.2f} px", flush=True)

    sim = load_task(TASK_CFG, cameras=True)
    m = sim.model
    rg = robot_geometry(m)
    # the stance data starts from the simulator's own state: with None it starts from the XML's qpos0, which leaves the beaker (a free body)
    # at the origin under the bench, out of the picture (found 2026-12-14; the first runs had no beaker pixels for that reason)
    chk = StanceChecks(m, sim.data, rg["base_z"], occluders="all")
    chk.place(CANDIDATE)
    mujoco.mj_forward(m, chk.d)
    print(f"beaker body at {np.round(chk.d.xpos[m.body('task_beaker').id], 3).tolist()} m, hotplate at {np.round(chk.d.xpos[m.body('task_hotplate').id], 3).tolist()} m", flush=True)
    m.vis.global_.fovy = fovy                                        # the free camera (right lens) uses the model's vis fovy
    cid = m.camera("eagle_cam").id
    geom_cat = geom_category_table(m)
    beaker_geoms = [g for g in range(m.ngeom) if cat_of_body(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])) == "beaker"]
    print(f"beaker geoms: {len(beaker_geoms)}, sim opacity {m.geom_rgba[beaker_geoms[0], 3] if beaker_geoms else float('nan'):.2f}", flush=True)
    if args.beaker_alpha is not None:
        m.geom_rgba[beaker_geoms, 3] = args.beaker_alpha            # whole run: the images, the depth and the segmentation see the same surface
    g_top = m.geom("bench_top").id
    z_top = float(chk.d.geom_xpos[g_top][2] + m.geom_size[g_top][2])  # the bench top's surface, m (for the oracle check)

    r = mujoco.Renderer(m, H, W)                                     # left lens: eagle_cam
    rr_ = mujoco.Renderer(m, H, W)                                   # right lens: free camera moved by the baseline
    set_shadows(r, False)
    set_shadows(rr_, False)                                          # same render settings as the eagle_cam (CameraRig, shadows off)
    rec = {(B, mth): {"cat": [], "z_true": [], "disp": [], "flat": []} for B in BASELINES_M for mth in ("sgbm", "bm")}
    check = {"free_vs_eagle_mean_abs": None, "bench_top_depth_err_mm": []}
    views = [(p, t) for t in TILT_BELOW_DEG for p in PAN_DEG]
    for vi, (pan, tilt) in enumerate(views):
        readings = np.array([math.radians(pan), math.radians(head.tilt_joint_from_below_level(tilt))])
        sd = head.posed_data(m, chk.d, readings)
        mujoco.mj_forward(m, sd)
        left = render_rgb(r, sd, "eagle_cam")
        r.enable_depth_rendering()
        r.update_scene(sd, camera="eagle_cam")
        z_true = r.render().astype(np.float64).copy()
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(sd, camera="eagle_cam")
        seg = r.render()
        r.disable_segmentation_rendering()
        geom = seg[..., 0].astype(np.int64)
        geom = np.where((geom < 0) | (geom >= m.ngeom), -1, geom)
        cat = geom_cat[geom]
        # the oracle: the eagle camera's pose; image right is the camera's x axis (MuJoCo camera columns are right, up, back)
        pos = np.array(sd.cam_xpos[cid], float)
        R = np.array(sd.cam_xmat[cid], float).reshape(3, 3)
        fwd = -R[:, 2]
        gl = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
        flat = flat_mask(gl)
        # oracle check: the depth buffer against the analytic bench-top plane, on the pixels whose geom is the bench top
        on_top = geom == g_top
        if on_top.any():
            za = analytic_bench_top_depth(pos, R, z_top, W, H, f_px)
            check["bench_top_depth_err_mm"].append(np.abs(z_true[on_top] - za[on_top]) * 1000.0)
        if vi == 0:
            rr_.update_scene(sd, camera=free_camera_for(pos, fwd))
            same = rr_.render().astype(int)
            check["free_vs_eagle_mean_abs"] = float(np.abs(same - left.astype(int)).mean())
        sel = cat >= 0
        for B in BASELINES_M:
            rr_.update_scene(sd, camera=free_camera_for(pos + B * R[:, 0], fwd))
            right = rr_.render().copy()
            gr = cv2.cvtColor(right, cv2.COLOR_RGB2GRAY)
            d_sgbm, d_bm = match(gl, gr)
            for mth, dd in (("sgbm", d_sgbm), ("bm", d_bm)):
                rec_ = rec[(B, mth)]
                rec_["cat"].append(cat[sel])
                rec_["z_true"].append(z_true[sel])
                rec_["disp"].append(dd[sel])
                rec_["flat"].append(flat[sel])
        per_cat = {c: int((cat == i).sum()) for i, c in enumerate(CATS[:3])}
        bp = np.array(sd.xpos[m.body("task_beaker").id], float)          # where the beaker's body sits, projected into this view
        rel = R.T @ (bp - pos)
        if rel[2] < 0:
            bu = W / 2 + f_px * rel[0] / (-rel[2])
            bv = H / 2 - f_px * rel[1] / (-rel[2])
            beaker_proj = f"beaker body at u {bu:.0f}, v {bv:.0f}, {-rel[2]:.2f} m, in frame: {0 <= bu < W and 0 <= bv < H}"
        else:
            beaker_proj = "beaker body behind the camera"
        print(f"view pan {pan:+.0f} tilt {tilt:.0f} ({beaker_proj}): object pixels {int(sel.sum())} {per_cat}, "
              f"oracle depth {np.min(z_true[sel]) if sel.any() else float('nan'):.3f} to "
              f"{np.max(z_true[sel]) if sel.any() else float('nan'):.3f} m", flush=True)
    r.close()
    rr_.close()

    rows = []
    for B in BASELINES_M:
        for mth in ("sgbm", "bm"):
            rr = rec[(B, mth)]
            cat = np.concatenate(rr["cat"])
            zt = np.concatenate(rr["z_true"])
            dh = np.concatenate(rr["disp"])
            flat = np.concatenate(rr["flat"])
            dt = f_px * B / zt                                       # the oracle disparity, px
            for ci, cname in enumerate(CATS):
                sel_c = (cat == ci) if cname != "all" else (cat >= 0)
                for lo, hi in BINS_M:
                    sel = sel_c & (zt >= lo) & (zt < hi)
                    n = int(sel.sum())
                    row = dict(baseline_mm=round(B * 1000), matcher=mth, body=cname, bin=f"{lo}-{hi}", n=n)
                    if n == 0:
                        row.update(fill=float("nan"), flat_share=float("nan"), disp_med_px=float("nan"), disp_p90_px=float("nan"),
                                   correct_share=float("nan"), depth_med_mm=float("nan"), depth_p90_mm=float("nan"),
                                   textbook_mm=float("nan"), z_median_m=float("nan"))
                        rows.append(row)
                        continue
                    filled = np.isfinite(dh[sel])
                    ed = np.abs(dh[sel] - dt[sel])[filled]          # disparity error, px
                    zh = f_px * B / dh[sel][filled]
                    ez = np.abs(zh - zt[sel][filled]) * 1000.0      # depth error, mm
                    zmed = float(np.median(zt[sel]))
                    row.update(
                        fill=float(filled.mean()),
                        flat_share=float(flat[sel].mean()),
                        disp_med_px=float(np.median(ed)) if ed.size else float("nan"),
                        disp_p90_px=float(np.percentile(ed, 90)) if ed.size else float("nan"),
                        correct_share=float((ed <= 1.0).mean()) if ed.size else float("nan"),
                        depth_med_mm=float(np.median(ez)) if ez.size else float("nan"),
                        depth_p90_mm=float(np.percentile(ez, 90)) if ez.size else float("nan"),
                        textbook_mm=zmed ** 2 * DISP_ERR_PX / (f_px * B) * 1000.0,
                        z_median_m=zmed)
                    rows.append(row)
    tmp = out_dir / f"{args.tag}_table.csv.tmp"
    with open(tmp, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    os.replace(tmp, out_dir / f"{args.tag}_table.csv")
    bt = np.concatenate(check["bench_top_depth_err_mm"]) if check["bench_top_depth_err_mm"] else np.array([np.nan])
    print(f"focal {f_px:.2f} px; free camera vs eagle_cam mean abs pixel diff (first view, same render settings): "
          f"{check['free_vs_eagle_mean_abs']:.3f} (0 = identical)")
    print(f"oracle check, bench-top pixels: n {bt.size}, depth buffer vs analytic plane: median {np.nanmedian(bt):.2f} mm, p90 {np.nanpercentile(bt, 90):.2f} mm")
    hdr = ("base mm", "matcher", "body", "bin m", "n", "fill", "flat", "disp med px", "disp p90 px", "correct", "depth med mm", "depth p90 mm", "textbook mm", "z med")
    print(" | ".join(f"{h:>10}" for h in hdr))
    for rw in rows:
        vals = [rw["baseline_mm"], rw["matcher"], rw["body"], rw["bin"], rw["n"], rw["fill"], rw["flat_share"], rw["disp_med_px"], rw["disp_p90_px"],
                rw["correct_share"], rw["depth_med_mm"], rw["depth_p90_mm"], rw["textbook_mm"], rw["z_median_m"]]
        print(" | ".join(f"{v:>10.3f}" if isinstance(v, float) else f"{str(v):>10}" for v in vals), flush=True)


if __name__ == "__main__":
    main()
