"""Throwaway study (m7): is the claimed sigma of the hotplate locator honest, under the box-centre bias term (row M710) in four versions?

Built from turned_hotplate.py (same geometry, seeds, yaws and camera pose). NOISY: each (seed pose, yaw) gets N_LOOKS independent looks.
Noise: the stand-in detector's own code (src/perception/detector.py, StandInDetector.detect) with PERCEPTION_CFG. A fresh detector is made for
every look, so the steady offset is redrawn for every look (worst case, independent looks). The camera is parked, so the blur is 0.
Each detection is computed once and then located under the four bias variants, so all four variants see the same random draws.
The bias variants are applied only in-process by monkeypatching src.perception.locator.footprint_along (tuple footprints only).
Nothing in the repo is changed. Writes only its output file under /home/vboxuser/scratch/m7/.
"""
import contextlib
import math
import os
import sys

sys.path.insert(0, "/home/vboxuser/projects/ot-hotplate-camera")
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, robot_specs  # noqa: E402
import src.perception.locator as loc_mod  # noqa: E402
from src.perception.detector import ObjectBox, StandInDetector  # noqa: E402
from src.perception.locator import known_footprint, known_height, locate  # noqa: E402
from src.perception.visible_features import visible_fix  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import HOTPLATE_ID, PERCEPTION_CFG, TASK_CFG  # noqa: E402

OUT = "/home/vboxuser/scratch/m7/bias_check.out.txt"
RUNS = "/home/vboxuser/projects/openarm-tracer-sim/data/safety_filter/plugin_runs/"
SEEDS = {1: RUNS + "run_20261228_165758.npz", 2: RUNS + "run_20261228_172211.npz", 3: RUNS + "run_20261228_173824.npz"}
YAWS_DEG = (0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0)
N_LOOKS = 150
SCALE_M = 0.035                                   # m: a beaker's radius; scaled_r2 gives exactly today's value at this radius
VARIANTS = ("as_is", "removed", "literal_x_r", "scaled_r2")
BIAS_COEF = float(PERCEPTION_CFG["box_bias_coef"])
INSTANCE = "task_hotplate"                        # the scene body's name (the detector keys the steady offset by it)

ORIG_FOOTPRINT_ALONG = loc_mod.footprint_along    # captured before any patching
out = []


def say(s=""):
    out.append(s)
    print(s, flush=True)


def variant_r(name, fp, dir_xy):
    """The footprint value the locator uses in the bias term, for a variant. A float (a round object) always gets the original value."""
    if not isinstance(fp, (tuple, list)):
        return ORIG_FOOTPRINT_ALONG(fp, dir_xy)
    r = ORIG_FOOTPRINT_ALONG(fp, dir_xy)                  # r: the half extent along the line of sight (m), as today
    if name == "as_is":
        return r
    if name == "removed":
        return 0.0
    if name == "literal_x_r":
        return r * r
    if name == "scaled_r2":
        return r * r / SCALE_M
    raise ValueError(name)


@contextlib.contextmanager
def patched(name):
    """Replaces locator.footprint_along for the duration of the block; the original is put back afterwards."""
    def fn(fp, dir_xy):
        return variant_r(name, fp, dir_xy)
    loc_mod.footprint_along = fn
    try:
        yield
    finally:
        loc_mod.footprint_along = ORIG_FOOTPRINT_ALONG


def set_robot(model, data, base_row, pedestal_m):
    data.qpos[0:3] = base_row[0:3]
    data.qpos[3:7] = base_row[3:7]
    data.qpos[model.joint("pedestal_joint").qposadr[0]] = pedestal_m
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def geoms_of_body(model, body_id):
    return [g for g in range(model.ngeom) if model.geom_bodyid[g] == body_id]


def local_corners_of_geoms(model, gids):
    pts = []
    for g in gids:
        assert model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX, "hotplate geoms are boxes"
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, model.geom_quat[g])
        rot = rot.reshape(3, 3)
        half = model.geom_size[g]
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    pts.append(model.geom_pos[g] + rot @ (np.array([sx, sy, sz]) * half))
    return np.array(pts)


def corners_at_yaw(local, yaw_rad, origin):
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    x = c * local[:, 0] - s * local[:, 1]
    y = s * local[:, 0] + c * local[:, 1]
    return np.stack([origin[0] + x, origin[1] + y, origin[2] + local[:, 2]], axis=1)


def project(pts, cam_pos, cam_R, f, width, height):
    rel = (pts - cam_pos) @ cam_R
    depth = -rel[:, 2]
    u = width / 2.0 + f * rel[:, 0] / depth
    v = height / 2.0 - f * rel[:, 1] / depth
    return u, v, depth


def hull_area(points):
    """Area (px^2) of the convex hull of 2-D points (monotone chain). For a convex box, the hull of its projected corners is its silhouette."""
    p = sorted(set((float(a), float(b)) for a, b in points))
    if len(p) < 3:
        return 0.0

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for q in p:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    for q in reversed(p):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    hull = lower[:-1] + upper[:-1]
    xs = np.array([h[0] for h in hull])
    ys = np.array([h[1] for h in hull])
    return 0.5 * abs(float(np.sum(xs * np.roll(ys, -1) - np.roll(xs, -1) * ys)))


def pooled_stats(err_mm, sig_mm):
    """Pooled stats over located looks: mean error, mean claimed sigma, mean of 10 mm + 3 sigma, fraction error <= sigma, fraction error <= 3 sigma."""
    e = np.asarray(err_mm, float)
    s = np.asarray(sig_mm, float)
    if e.size == 0:
        return None
    return {"mean_err": float(e.mean()), "mean_sig": float(s.mean()), "mean_bound": float((10.0 + 3.0 * s).mean()),
            "f1": float(np.mean(e <= s)), "f3": float(np.mean(e <= 3.0 * s))}


def main():
    assert PERCEPTION_CFG["box_kinds_footprint"] is True and PERCEPTION_CFG["visible_features"] is True, "the source's gate for the visible-edge fit"
    assert HOTPLATE_ID == "hotplate"
    sim = load_task(TASK_CFG, cameras=True)
    model, data = sim.model, sim.data
    assert model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE and model.jnt_qposadr[0] == 0, "base free joint is the first joint"
    mujoco.mj_forward(model, data)
    assert loc_mod.footprint_along is ORIG_FOOTPRINT_ALONG

    hb = model.body("task_hotplate").id
    origin = data.xpos[hb].copy()
    assert np.allclose(data.xquat[hb], [1, 0, 0, 0], atol=1e-9), "hotplate body must be unrotated at yaw 0"
    bench_z = float(bench_top_z(model))
    gids = geoms_of_body(model, hb)
    assert len(gids) == 2, gids
    base_g = max(gids, key=lambda g: model.geom_size[g][0] * model.geom_size[g][1])     # the base box (0.18 x 0.18 m); the top plate is the other
    local_all = local_corners_of_geoms(model, gids)
    local_base = local_corners_of_geoms(model, [base_g])
    cam_id = model.camera("eagle_cam").id
    W, H = robot_specs.EAGLE_RESOLUTION
    FOVY = float(robot_specs.EAGLE_FOVY_DEG)
    f_px = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
    TOL, MAXSHIFT, MINED = PERCEPTION_CFG["visible_feature_tol_px"], PERCEPTION_CFG["visible_feature_max_shift_m"], PERCEPTION_CFG["visible_feature_min_edges"]
    h_kind = known_height(HOTPLATE_ID)
    r_kind = known_footprint(HOTPLATE_ID)
    HP = PERCEPTION_CFG["per_kind"]["hotplate"]
    pan = math.radians(robot_specs.HEAD_CFG["home_pan_deg"])
    tilt_joint = head.tilt_joint_from_below_level(robot_specs.HEAD_CFG["home_tilt_below_level_deg"])
    readings = (pan, math.radians(tilt_joint))

    def kind_locate(d, cam_pos, cam_R, coef=BIAS_COEF):
        """The source's _kind_locate for a hotplate detection (src/perception/source.py ~1157-1195): box-centre locate, then visible_fix from its
        estimate; None from visible_fix keeps the box-centre result and its sigma. Returns (xy, sigma_m, has_fix) or None when the ray misses."""
        hit = locate(d.center_uv, d.sigma_px, cam_pos, cam_R, FOVY, W, H, bench_z, h_kind, r_kind, coef)
        if hit is None:
            return None
        fix = visible_fix(d.box, d.sigma_px, d.offset_sigma_px, cam_pos, cam_R, FOVY, W, H, bench_z, h_kind, r_kind, coef, hit[0][:2],
                          TOL, MAXSHIFT, MINED, cfg=PERCEPTION_CFG, edge_cov=d.edge_cov_px, edge_cov_floor=d.edge_cov_floor_px,
                          hidden_extra=None, occ_px=0.0)
        if fix is None:
            return np.asarray(hit[0][:2], float), float(hit[1]), False
        return np.asarray(fix.pos[:2], float), float(fix.sigma_m), True

    def box_centre_bias_mm(name, center_uv, cam_pos, cam_R):
        """The bias term (mm) of the box-centre ray for a variant: coef x footprint_along_variant / range (same ray and range as locate())."""
        u, v = float(center_uv[0]), float(center_uv[1])
        d_cam = np.array([(u - W / 2.0) / f_px, -(v - H / 2.0) / f_px, -1.0])
        d = np.asarray(cam_R, float) @ d_cam
        d = d / np.linalg.norm(d)
        plane_z = bench_z + 0.5 * h_kind
        t = (plane_z - float(cam_pos[2])) / d[2]
        return 1e3 * BIAS_COEF * variant_r(name, r_kind, d[:2]) / t

    # --- self-checks of the patch (before the study)
    say("PATCH CHECKS")
    with patched("literal_x_r"):
        same_float = loc_mod.footprint_along(0.035, (1.0, 0.0)) == ORIG_FOOTPRINT_ALONG(0.035, (1.0, 0.0))
        tup = loc_mod.footprint_along(r_kind, (1.0, 0.0))
    say(f"  float footprint unchanged under a patch: {same_float}; tuple footprint under 'literal_x_r' along x = {tup:.5f} m (= r*r, r = {ORIG_FOOTPRINT_ALONG(r_kind, (1.0, 0.0)):.5f})")
    say(f"  restored after the patch: {loc_mod.footprint_along is ORIG_FOOTPRINT_ALONG}")
    say("")

    say("HOTPLATE (models/objects/hotplate.xml)")
    say(f"  true base point (body origin, world): x={origin[0]:.4f} y={origin[1]:.4f} z={origin[2]:.4f} m; bench top {bench_z:.4f} m")
    say(f"  catalogue: known_height = {h_kind} m, known_footprint = {r_kind} (square to the bench); base geom '{model.geom(base_g).name}'")
    say(f"  detector values for the hotplate (PERCEPTION_CFG per_kind['hotplate']): offset {HP['offset_px']} px, wobble {HP['wobble_px']} px, "
        f"independent share {PERCEPTION_CFG['detector_edge_independent_frac']}, ref box {PERCEPTION_CFG['ref_box_px']} px, miss_full {HP['miss_full_px']} px, miss_none {HP['miss_none_px']} px")
    say(f"  box_bias_coef {BIAS_COEF} (PERCEPTION_CFG); visible_fix tol {TOL} px, max shift {MAXSHIFT} m, min edges {MINED}")
    say("")

    # --- the four variants and the noise header
    say("NOISE MODEL (header)")
    say(f"  N = {N_LOOKS} independent looks per (seed pose, yaw). Each look: a FRESH StandInDetector (src/perception/detector.py), so the steady offset")
    say("  is redrawn for EVERY look (worst case: independent looks; not the detector's real redraw rule, which keeps it while the view is similar).")
    say(f"  Blur 0 (camera parked: speed 0). Detector seed = 100000 x seed number + 1000 x yaw index + look index (plus PERCEPTION_CFG seed_offset inside the detector).")
    say("  The noise-free box is the box of the projected hotplate corners; the detector adds its errors and cuts the box to the image (image_size).")
    say("  px passed to the detector (miss test only): the silhouette of the BASE box = convex hull of its projected corners; the thin top plate is not added.")
    say("  No occluder in this study. Misses (no detection) are counted and excluded from the error statistics.")
    say("  Variants (bias term, footprint along the line of sight r): as_is = r (today); removed = 0; literal_x_r = r*r; scaled_r2 = r*r/0.035.")
    say("")

    # --- camera poses and the study
    cam_lines = []
    series = {}          # (seed, yaw) -> {"n_det": int, "n_skip": ..., "variants": {name: {err, sig, fix, n_loc, n_fix, n_noray}}, "bias": {name: [mm...]}, "px_lo", "px_hi"}
    skipped = []
    verify_rows = []
    for seed_i, (seed, path) in enumerate(SEEDS.items()):
        rec = np.load(path, allow_pickle=True)
        base_row = np.asarray(rec["base"][-1], float)
        pedestal = float(rec["pedestal"][-1])
        set_robot(model, data, base_row, pedestal)
        cam_pos, cam_R = head.camera_state(model, data, readings=readings)
        data.qpos[model.joint(head.PAN_JOINT).qposadr[0]] = readings[0]
        data.qpos[model.joint(head.TILT_JOINT).qposadr[0]] = readings[1]
        mujoco.mj_forward(model, data)
        xchk = float(np.abs(data.cam_xpos[cam_id] - cam_pos).max())
        rchk = float(np.abs(data.cam_xmat[cam_id].reshape(3, 3) - cam_R).max())
        below = math.degrees(math.asin(cam_R[2, 2]))
        yaw_base = math.degrees(2.0 * math.atan2(base_row[6], base_row[3]))
        cam_lines.append(f"  seed {seed}: base x={base_row[0]:.4f} y={base_row[1]:.4f} z={base_row[2]:.4f} m, heading {yaw_base:+.1f} deg, pedestal {pedestal:.4f} m; "
                         f"camera pos=({cam_pos[0]:.4f}, {cam_pos[1]:.4f}, {cam_pos[2]:.4f}) m, pitch {below:.2f} deg below level, cross-check |pos diff| {xchk:.1e} m, |R diff| {rchk:.1e}")
        fwd = -np.asarray(cam_R, float)[:, 2]
        for yi, yaw_deg in enumerate(YAWS_DEG):
            yaw = math.radians(yaw_deg)
            pts = corners_at_yaw(local_all, yaw, origin)
            u, v, depth = project(pts, cam_pos, cam_R, f_px, W, H)
            label = f"seed {seed} yaw {yaw_deg:4.0f}"
            if np.any(depth <= 0.0) or u.min() < 0 or v.min() < 0 or u.max() > W or v.max() > H:
                skipped.append(f"{label}: SKIPPED (a corner behind the camera or the box leaves the image)")
                continue
            base_pts = corners_at_yaw(local_base, yaw, origin)
            bu, bv, _ = project(base_pts, cam_pos, cam_R, f_px, W, H)
            px_lo = int(round(hull_area(np.stack([bu, bv], axis=1))))
            box_nf = (float(u.min()), float(v.min()), float(u.max()), float(v.max()))
            objects = [ObjectBox(HOTPLATE_ID, INSTANCE, box_nf, px_lo)]
            base_seed = 100000 * seed + 1000 * yi
            res = {"n_det": 0, "n_miss": 0, "px_lo": px_lo, "variants": {n: {"err": [], "sig": [], "fix": [], "n_noray": 0} for n in VARIANTS},
                   "bias": {n: [] for n in ("as_is", "literal_x_r", "scaled_r2")}, "box_w": box_nf[2] - box_nf[0], "box_h": box_nf[3] - box_nf[1]}
            for look in range(N_LOOKS):
                det = StandInDetector(PERCEPTION_CFG, seed=base_seed + look)
                dets = det.detect(objects, cam_pos, fwd, 0.0, 0.0, image_size=(W, H))
                if not dets:
                    res["n_miss"] += 1
                    continue
                d = dets[0]
                res["n_det"] += 1
                for name in VARIANTS:
                    with patched(name):
                        got = kind_locate(d, cam_pos, cam_R)
                    if got is None:
                        res["variants"][name]["n_noray"] += 1
                        continue
                    xy, sig_m, has_fix = got
                    err_mm = 1e3 * float(np.linalg.norm(xy - origin[:2]))
                    V = res["variants"][name]
                    V["err"].append(err_mm)
                    V["sig"].append(1e3 * sig_m)
                    V["fix"].append(has_fix)
                # the bias term of this look's box-centre ray, per variant (only when the ray hits)
                if locate(d.center_uv, d.sigma_px, cam_pos, cam_R, FOVY, W, H, bench_z, h_kind, r_kind, BIAS_COEF) is not None:
                    for name in res["bias"]:
                        res["bias"][name].append(box_centre_bias_mm(name, d.center_uv, cam_pos, cam_R))
            series[(seed, yaw_deg)] = res
            say(f"  done {label}: detections {res['n_det']} of {N_LOOKS}, px (base silhouette) {px_lo}, box {res['box_w']:.1f} x {res['box_h']:.1f} px")

            # --- self-check on the first series of seeds 1 and 3 (a few looks): removed == coef 0; as_is == unpatched
            if (seed, yaw_deg) in ((1, 0.0), (3, 45.0)):
                for look in range(3):
                    det = StandInDetector(PERCEPTION_CFG, seed=base_seed + look)
                    dets = det.detect(objects, cam_pos, fwd, 0.0, 0.0, image_size=(W, H))
                    if not dets:
                        continue
                    dd = dets[0]
                    with patched("removed"):
                        a = kind_locate(dd, cam_pos, cam_R, BIAS_COEF)
                    b = kind_locate(dd, cam_pos, cam_R, 0.0)
                    with patched("as_is"):
                        c = kind_locate(dd, cam_pos, cam_R, BIAS_COEF)
                    e = kind_locate(dd, cam_pos, cam_R, BIAS_COEF)
                    if a is None or b is None:
                        verify_rows.append(f"  {label} look {look}: a ray missed")
                        continue
                    verify_rows.append(f"  {label} look {look}: removed(coef .25) vs coef 0: |xy diff| {1e3 * np.linalg.norm(a[0] - b[0]):.2e} mm, "
                                       f"sigma {1e3 * a[1]:.4f} vs {1e3 * b[1]:.4f} mm, fix {a[2]} vs {b[2]} | as_is patched vs unpatched: "
                                       f"|xy diff| {1e3 * np.linalg.norm(c[0] - e[0]):.2e} mm, sigma diff {1e3 * abs(c[1] - e[1]):.2e} mm")
    say("")
    say("CAMERA POSES (base at the final parking pose of each whole-task run; eagle camera at pan 0, tilt 50 deg below level)")
    for line in cam_lines:
        say(line)
    for s in skipped:
        say("  " + s)
    say("")
    say("SELF-CHECK of the patch (removed with coef 0.25 must equal coef 0; as_is patched must equal unpatched)")
    for row in verify_rows:
        say(row)
    say("")
    # --- (a) per (seed, yaw, variant)
    say("(a) PER (SEED, YAW, VARIANT). Errors: horizontal |estimate - true base point|, mm. sigma: the claimed sigma_m of the estimate (the fix's, or the")
    say("    box-centre sigma when visible_fix gives none), mm. 'bound' = mean of (10 mm + 3 sigma). f1 = fraction with error <= sigma; f3 = fraction with error <= 3 sigma.")
    say("    Stats over the located looks (fix or fallback). 'fix' = looks where visible_fix gave a fix (of the located looks). 'noray' = looks where the ray missed the plane.")
    hdr = f"{'seed':>4} {'yaw':>4} {'variant':<12} {'det':>4} {'loc':>4} {'fix':>4} {'noray':>5} {'mean err':>9} {'mean sig':>9} {'bound':>8} {'f1':>6} {'f3':>6}"
    say(hdr)
    for (seed, yaw_deg), res in series.items():
        for name in VARIANTS:
            V = res["variants"][name]
            st = pooled_stats(V["err"], V["sig"])
            nfix = int(sum(V["fix"]))
            if st is None:
                say(f"{seed:>4d} {yaw_deg:>4.0f} {name:<12} {res['n_det']:>4d} {0:>4d} {nfix:>4d} {V['n_noray']:>5d}   (no located look)")
                continue
            say(f"{seed:>4d} {yaw_deg:>4.0f} {name:<12} {res['n_det']:>4d} {len(V['err']):>4d} {nfix:>4d} {V['n_noray']:>5d} "
                f"{st['mean_err']:>9.2f} {st['mean_sig']:>9.2f} {st['mean_bound']:>8.2f} {st['f1']:>6.3f} {st['f3']:>6.3f}")
    say("")
    # --- (b) roll-ups
    say("(b) ROLL-UPS PER VARIANT (pooled over the looks: every located look counts once)")
    say(f"{'group':<26} {'variant':<12} {'loc':>5} {'fix':>5} {'mean err':>9} {'mean sig':>9} {'bound':>8} {'f1':>6} {'f3':>6}")
    groups = []
    for seed in SEEDS:
        groups.append((f"seed {seed}, yaw 0", [series[(seed, 0.0)]]))
    groups.append(("all yaws, all seeds", [series[k] for k in series]))
    for gname, members in groups:
        for name in VARIANTS:
            err = sum((m["variants"][name]["err"] for m in members), [])
            sig = sum((m["variants"][name]["sig"] for m in members), [])
            fixes = sum(int(sum(m["variants"][name]["fix"])) for m in members)
            st = pooled_stats(err, sig)
            if st is None:
                say(f"{gname:<26} {name:<12} {0:>5d} {fixes:>5d}   (no located look)")
                continue
            say(f"{gname:<26} {name:<12} {len(err):>5d} {fixes:>5d} {st['mean_err']:>9.2f} {st['mean_sig']:>9.2f} {st['mean_bound']:>8.2f} {st['f1']:>6.3f} {st['f3']:>6.3f}")
    say("")
    # --- (c) the bias term and the pixel-only sigma
    say("(c) THE BIAS TERM (mm, mean over the looks whose box-centre ray hits; per seed pose and yaw, since r depends on the yaw) and the pixel-only sigma")
    say(f"{'seed':>4} {'yaw':>4} {'bias as_is':>11} {'bias lit r*r':>13} {'bias r2/.035':>13} {'pixel-only sig (removed)':>26} {'as_is sig':>10}")
    for (seed, yaw_deg), res in series.items():
        b = res["bias"]
        pix = res["variants"]["removed"]["sig"]
        asis = res["variants"]["as_is"]["sig"]
        say(f"{seed:>4d} {yaw_deg:>4.0f} {np.mean(b['as_is']):>11.2f} {np.mean(b['literal_x_r']):>13.3f} {np.mean(b['scaled_r2']):>13.2f} "
            f"{(np.mean(pix) if len(pix) else float('nan')):>26.2f} {(np.mean(asis) if len(asis) else float('nan')):>10.2f}")
    say("")
    say("DETECTIONS: " + ", ".join(f"seed {s} yaw {int(y)}: {series[(s, y)]['n_det']}/{N_LOOKS}" for (s, y) in series))
    misses = {k: series[k]["n_miss"] for k in series}
    say("MISSES (no detection, not in the statistics): " + ", ".join(f"seed {s} yaw {int(y)}: {m}" for (s, y), m in misses.items()))
    say("")
    say("Notes: 'as_is' is today's code; 'removed' is pixel-only; the other two are the study's alternatives. No conclusion is drawn here.")
    text = "\n".join(out) + "\n"
    tmp = OUT + ".tmp"
    with open(tmp, "w") as fh:
        fh.write(text)
    os.replace(tmp, OUT)
    say(f"written: {OUT}")


if __name__ == "__main__":
    main()
