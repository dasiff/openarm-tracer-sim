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
PAN_DEG = (-20.0, 0.0, 20.0)                                      # deg: neck pan of each view (0 = straight forward)
TILT_BELOW_DEG = (30.0, 50.0, 70.0)                               # deg below level: neck tilt (50 = the working pose)
BINS_M = ((0.3, 0.5), (0.5, 0.8), (0.8, 1.2), (1.2, 2.0))         # m: distance bins by oracle depth
DISP_RANGE_PX = 128                                               # px: disparity search range (covers 0.3 m at 120 mm, 0.14 m at 50 mm); a multiple of 16
DISP_ERR_PX = 0.25                                                # px: the textbook disparity error (the bound's d_disp)
CATS = ("bench", "beaker", "hotplate", "all")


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


def match(gl, gr, f_px, baseline_m):
    """Block matching on two rectified grey images. Returns (sgbm depth, bm depth) in m; NaN where the matcher fills nothing."""
    out = []
    sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=DISP_RANGE_PX, blockSize=5, P1=8 * 25, P2=32 * 25,
                                 disp12MaxDiff=1, preFilterCap=63, uniquenessRatio=10, speckleWindowSize=100, speckleRange=2)
    bm = cv2.StereoBM_create(numDisparities=DISP_RANGE_PX, blockSize=15)
    bm.setUniquenessRatio(10)
    bm.setSpeckleWindowSize(100)
    bm.setSpeckleRange(2)
    for matcher in (sgbm, bm):
        disp = matcher.compute(gl, gr).astype(np.float32) / 16.0      # OpenCV returns disparity times 16
        z = np.full(disp.shape, np.nan, dtype=np.float64)
        ok = disp > 0.0
        z[ok] = f_px * baseline_m / disp[ok]
        out.append(z)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "data" / "stereo_accuracy"))
    ap.add_argument("--tag", default="default_layout")
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    W, H = robot_specs.EAGLE_RESOLUTION                              # 640 x 360
    fovy = robot_specs.EAGLE_FOVY_DEG
    f_px = focal_px(H, fovy)
    print(f"eagle lens stand-in: {W} x {H}, vertical fovy {fovy:.2f} deg, focal length {f_px:.2f} px")

    sim = load_task(TASK_CFG, cameras=True)
    m = sim.model
    rg = robot_geometry(m)
    chk = StanceChecks(m, None, rg["base_z"], occluders="all")
    chk.place(CANDIDATE)
    mujoco.mj_forward(m, chk.d)
    m.vis.global_.fovy = fovy                                        # the free camera (right lens) uses the model's vis fovy
    cid = m.camera("eagle_cam").id
    geom_cat = geom_category_table(m)

    r = mujoco.Renderer(m, H, W)
    rgb_r = mujoco.Renderer(m, H, W)
    rec = {(B, mth): {"cat": [], "z_true": [], "z_hat": [], "view": []} for B in BASELINES_M for mth in ("sgbm", "bm")}
    check_diffs = []
    view_summary = []
    for vi, (pan, tilt) in enumerate([(p, t) for t in TILT_BELOW_DEG for p in PAN_DEG]):
        readings = np.array([math.radians(pan), math.radians(head.tilt_joint_from_below_level(tilt))])
        sd = head.posed_data(m, chk.d, readings)
        mujoco.mj_forward(m, sd)
        set_shadows(r, False)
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
        # the oracle: the eagle camera's pose and the image-right axis (MuJoCo camera columns are right, up, back)
        pos = np.array(sd.cam_xpos[cid], float)
        R = np.array(sd.cam_xmat[cid], float).reshape(3, 3)
        fwd = -R[:, 2]
        gl = cv2.cvtColor(left, cv2.COLOR_RGB2GRAY)
        # check: the free camera at the eagle pose must reproduce the eagle_cam image (only done once)
        if vi == 0:
            rgb_r.update_scene(sd, camera=free_camera_for(pos, fwd))
            same = rgb_r.render().astype(int)
            check_diffs.append(float(np.abs(same - left.astype(int)).mean()))
        n_obj = int((cat >= 0).sum())
        for B in BASELINES_M:
            pos_r = pos + B * R[:, 0]
            rgb_r.update_scene(sd, camera=free_camera_for(pos_r, fwd))
            right = rgb_r.render().copy()
            gr = cv2.cvtColor(right, cv2.COLOR_RGB2GRAY)
            z_sgbm, z_bm = match(gl, gr, f_px, B)
            for mth, zh in (("sgbm", z_sgbm), ("bm", z_bm)):
                sel = cat >= 0
                rr = rec[(B, mth)]
                rr["cat"].append(cat[sel])
                rr["z_true"].append(z_true[sel])
                rr["z_hat"].append(zh[sel])
                rr["view"].append(np.full(int(sel.sum()), vi))
        view_summary.append((pan, tilt, n_obj))
        print(f"view pan {pan:+.0f} tilt {tilt:.0f}: object pixels {n_obj}, oracle depth of objects "
              f"{np.nanmin(z_true[cat >= 0]) if n_obj else float('nan'):.3f} to "
              f"{np.nanmax(z_true[cat >= 0]) if n_obj else float('nan'):.3f} m", flush=True)
    r.close()
    rgb_r.close()

    rows = []
    for B in BASELINES_M:
        for mth in ("sgbm", "bm"):
            rr = rec[(B, mth)]
            cat = np.concatenate(rr["cat"])
            zt = np.concatenate(rr["z_true"])
            zh = np.concatenate(rr["z_hat"])
            for ci, cname in enumerate(CATS):
                sel_c = (cat == ci) if cname != "all" else (cat >= 0)
                for lo, hi in BINS_M:
                    sel = sel_c & (zt >= lo) & (zt < hi)
                    n = int(sel.sum())
                    if n == 0:
                        rows.append(dict(baseline_mm=round(B * 1000), matcher=mth, body=cname, bin=f"{lo}-{hi}", n=0, fill=float("nan"),
                                         median_err_mm=float("nan"), p90_err_mm=float("nan"), textbook_mm=float("nan"), z_median_m=float("nan")))
                        continue
                    filled = np.isfinite(zh[sel])
                    err = np.abs(zh[sel] - zt[sel])[filled] * 1000.0
                    zmed = float(np.median(zt[sel]))
                    textbook = zmed ** 2 * DISP_ERR_PX / (f_px * B) * 1000.0
                    rows.append(dict(baseline_mm=round(B * 1000), matcher=mth, body=cname, bin=f"{lo}-{hi}", n=n,
                                     fill=float(filled.mean()),
                                     median_err_mm=float(np.median(err)) if err.size else float("nan"),
                                     p90_err_mm=float(np.percentile(err, 90)) if err.size else float("nan"),
                                     textbook_mm=textbook, z_median_m=zmed))
    tmp = out_dir / f"{args.tag}_table.csv.tmp"
    with open(tmp, "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    os.replace(tmp, out_dir / f"{args.tag}_table.csv")
    print(f"focal {f_px:.2f} px; free-camera vs eagle_cam mean abs pixel diff at the first view: {check_diffs[0]:.3f} (0 = identical)")
    print(f"{'base mm':>7} {'matcher':>7} {'body':>8} {'bin m':>8} {'n':>7} {'fill':>6} {'med mm':>8} {'p90 mm':>8} {'textbook':>9} {'z med':>6}")
    for rw in rows:
        print(f"{rw['baseline_mm']:>7} {rw['matcher']:>7} {rw['body']:>8} {rw['bin']:>8} {rw['n']:>7} {rw['fill']:>6.2f} "
              f"{rw['median_err_mm']:>8.1f} {rw['p90_err_mm']:>8.1f} {rw['textbook_mm']:>9.1f} {rw['z_median_m']:>6.2f}")


if __name__ == "__main__":
    main()
