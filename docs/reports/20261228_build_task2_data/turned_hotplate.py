"""Throwaway study (m7): locator error for a TURNED hotplate, old box-centre estimate vs new visible-edge fit (square-to-the-bench footprint).

Noise-free geometry: the box is the bounding box of the projected corners of the hotplate's real geoms (models/objects/hotplate.xml).
No simulation step and no rendering: the model is loaded and mj_forward is used only. Outside the repo; writes only its output file.
"""
import math
import os
import sys

sys.path.insert(0, "/home/vboxuser/projects/ot-hotplate-camera")
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, robot_specs  # noqa: E402
from src.perception.locator import known_footprint, known_height, locate  # noqa: E402
from src.perception.visible_features import visible_fix  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import PERCEPTION_CFG, TASK_CFG  # noqa: E402

OUT = "/home/vboxuser/scratch/m7/turned_hotplate.out.txt"
RUNS = "/home/vboxuser/projects/openarm-tracer-sim/data/safety_filter/plugin_runs/"
SEEDS = {1: RUNS + "run_20261228_165758.npz", 2: RUNS + "run_20261228_172211.npz", 3: RUNS + "run_20261228_173824.npz"}
YAWS_DEG = (0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0)
BIAS_COEF = 0.25                                  # the box_bias_coef of the perception config (PERCEPTION_CFG["box_bias_coef"])
REF_BOX_PX = float(PERCEPTION_CFG["ref_box_px"])  # px: detector scale reference (detector.py: scale = longer side / ref_box_px)
HP = PERCEPTION_CFG["per_kind"]["hotplate"]
OFF_PX = float(HP["offset_px"])                   # px: steady offset sd for the hotplate (stand-in detector, per_kind)
WOB_PX = float(HP["wobble_px"])                   # px: per-look wobble sd for the hotplate
FRAC = float(PERCEPTION_CFG["detector_edge_independent_frac"])
PAIR = np.array([[1, 0, 1, 0], [0, 1, 0, 1], [1, 0, 1, 0], [0, 1, 0, 1]], float)   # edge order (u0, v0, u1, v1): u0,u1 share a shift; v0,v1 share a shift

out = []


def say(s=""):
    out.append(s)
    print(s)


def set_robot(model, data, base_row, pedestal_m):
    """Writes the base free-joint pose (x, y, z, qw, qx, qy, qz) and the pedestal height into the state, then mj_forward (no step)."""
    data.qpos[0:3] = base_row[0:3]
    data.qpos[3:7] = base_row[3:7]
    data.qpos[model.joint("pedestal_joint").qposadr[0]] = pedestal_m
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def local_corners(model, body_id):
    """All 8 corners of every box geom of the body, in the body frame (the body's own orientation is identity: checked by the caller)."""
    pts = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != body_id:
            continue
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
    """Rotates the body-frame corners about the vertical axis through the body origin (counter-clockwise, positive yaw), then places them in the world."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    x = c * local[:, 0] - s * local[:, 1]
    y = s * local[:, 0] + c * local[:, 1]
    return np.stack([origin[0] + x, origin[1] + y, origin[2] + local[:, 2]], axis=1)


def project(pts, cam_pos, cam_R, f, width, height):
    """Pinhole projection, the locator's convention: camera x right, y up, looks along -z; pixel (u, v) with the principal point at the centre."""
    rel = (pts - cam_pos) @ cam_R                  # rows: the points in camera coordinates
    depth = -rel[:, 2]
    u = width / 2.0 + f * rel[:, 0] / depth
    v = height / 2.0 - f * rel[:, 1] / depth
    return u, v, depth


def cov_from_los(sig_along, sin_a, los):
    """2-D covariance (m^2) of a locate() estimate: along the line of sight sig_along; across it sig_along x sin(angle) (the locator's own convention)."""
    acr = np.array([-los[1], los[0]])
    return sig_along ** 2 * np.outer(los, los) + (sig_along * sin_a) ** 2 * np.outer(acr, acr)


def mahal(e, cov):
    return float(math.sqrt(max(float(e @ np.linalg.inv(cov) @ e), 0.0)))


def main():
    sim = load_task(TASK_CFG, cameras=True)
    model, data = sim.model, sim.data
    assert model.jnt_type[0] == mujoco.mjtJoint.mjJNT_FREE and model.jnt_qposadr[0] == 0, "base free joint is the first joint"
    mujoco.mj_forward(model, data)

    # --- the hotplate: body origin (bottom centre of the base), its height against the bench top
    hb = model.body("task_hotplate").id
    origin = data.xpos[hb].copy()
    assert np.allclose(data.xquat[hb], [1, 0, 0, 0], atol=1e-9), "hotplate body must be unrotated at yaw 0"
    bench_z = float(bench_top_z(model))
    bg = model.geom("bench_top").id
    bench_top_geom = float(data.geom_xpos[bg][2] + model.geom_size[bg][2])
    local = local_corners(model, hb)
    assert local.shape[0] == 16, local.shape            # two boxes, 8 corners each
    say("HOTPLATE (models/objects/hotplate.xml, real geoms: task_hotplate_base 0.18x0.18x0.06 m, task_hotplate_top_plate 0.15x0.15x0.008 m at z 0.064)")
    say(f"  true base point (body origin, world): x={origin[0]:.4f} y={origin[1]:.4f} z={origin[2]:.4f} m")
    say(f"  bench top from bench_top_z(model) = {bench_z:.4f} m; bench geom top from the model = {bench_top_geom:.4f} m; body z - bench_z = {origin[2] - bench_z:+.2e} m")
    say(f"  catalogue: known_height('hotplate') = {known_height('hotplate')} m, known_footprint('hotplate') = {known_footprint('hotplate')} m (square to the bench)")
    say(f"  detector values for the hotplate: offset {OFF_PX} px, wobble {WOB_PX} px, independent share {FRAC}, ref box {REF_BOX_PX} px, blur 0 (camera parked)")
    say("")

    # --- camera: eagle camera at the working pose (pan 0, tilt 50 deg below level)
    cam_id = model.camera("eagle_cam").id
    W, H = robot_specs.EAGLE_RESOLUTION
    fovy = float(robot_specs.EAGLE_FOVY_DEG)
    say(f"camera fovy: spec {fovy} deg, model cam_fovy {float(model.cam_fovy[cam_id]):.4f} deg; image {W} x {H}; f = {0.5 * H / math.tan(math.radians(fovy) / 2):.2f} px")
    pan = math.radians(robot_specs.HEAD_CFG["home_pan_deg"])
    tilt_joint = head.tilt_joint_from_below_level(robot_specs.HEAD_CFG["home_tilt_below_level_deg"])
    readings = (pan, math.radians(tilt_joint))
    say(f"working pose: pan {robot_specs.HEAD_CFG['home_pan_deg']} deg, tilt joint {tilt_joint} deg (= {robot_specs.HEAD_CFG['home_tilt_below_level_deg']} deg below level)")
    say("")

    lines = []
    lines_fixed = []
    stats = {}
    cam_lines = []
    for seed, path in SEEDS.items():
        rec = np.load(path, allow_pickle=True)
        base_row = np.asarray(rec["base"][-1], float)
        pedestal = float(rec["pedestal"][-1])
        set_robot(model, data, base_row, pedestal)
        cam_pos, cam_R = head.camera_state(model, data, readings=readings)
        # cross-check: put the head joints in the state and read the camera's own pose
        data.qpos[model.joint(head.PAN_JOINT).qposadr[0]] = readings[0]
        data.qpos[model.joint(head.TILT_JOINT).qposadr[0]] = readings[1]
        mujoco.mj_forward(model, data)
        xchk = float(np.abs(data.cam_xpos[cam_id] - cam_pos).max())
        rchk = float(np.abs(data.cam_xmat[cam_id].reshape(3, 3) - cam_R).max())
        below = math.degrees(math.asin(cam_R[2, 2]))                         # optical axis below level (forward = -z column)
        yaw_base = math.degrees(2.0 * math.atan2(base_row[6], base_row[3]))
        cam_lines.append(f"  seed {seed}: base x={base_row[0]:.4f} y={base_row[1]:.4f} z={base_row[2]:.4f} m, heading {yaw_base:+.1f} deg, pedestal {pedestal:.4f} m; "
                         f"camera pos=({cam_pos[0]:.4f}, {cam_pos[1]:.4f}, {cam_pos[2]:.4f}) m, pitch {below:.2f} deg below level, "
                         f"cross-check |pos diff| {xchk:.1e} m, |R diff| {rchk:.1e}")
        # restore the head to the readings (the cross-check left it at the same values, so nothing else changes)
        los_cam = np.array(cam_pos[:2])
        for yaw_deg in YAWS_DEG:
            yaw = math.radians(yaw_deg)
            pts = corners_at_yaw(local, yaw, origin)
            f = 0.5 * H / math.tan(math.radians(fovy) / 2.0)
            u, v, depth = project(pts, cam_pos, cam_R, f, W, H)
            label = f"seed {seed} yaw {yaw_deg:4.0f}"
            if np.any(depth <= 0.0):
                lines.append(f"{label}: SKIPPED, a corner is behind the camera")
                continue
            box = (float(u.min()), float(v.min()), float(u.max()), float(v.max()))
            if box[0] < 0 or box[1] < 0 or box[2] > W or box[3] > H:
                lines.append(f"{label}: SKIPPED, the box leaves the image (u {box[0]:.1f} to {box[2]:.1f}, v {box[1]:.1f} to {box[3]:.1f} px)")
                continue
            w_px, h_px = box[2] - box[0], box[3] - box[1]
            cu, cv = (box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0
            true_xy = origin[:2]
            los = true_xy - los_cam
            los = los / np.linalg.norm(los)                               # horizontal, camera -> hotplate

            # detector's own sigma for this box (stand-in detector formula, detector.py), blur 0 (camera parked)
            k = max(w_px, h_px) / REF_BOX_PX
            sig_det = k * math.sqrt(OFF_PX ** 2 + WOB_PX ** 2 * (1.0 - FRAC / 2.0))
            off_det = k * OFF_PX
            rigid = (OFF_PX ** 2 + WOB_PX ** 2 * (1.0 - FRAC)) * k * k
            indep = WOB_PX ** 2 * FRAC * k * k
            edge_cov = rigid * PAIR + indep * np.eye(4)
            edge_cov_floor = (OFF_PX * k) ** 2 * PAIR

            # the study rows: (label, sigma_px, offset sigma, edge covariances)
            variants = [(lines, sig_det, off_det, edge_cov, edge_cov_floor), (lines_fixed, 3.0, 2.0, None, None)]
            for sink, sig_px, off_px, ec, ecf in variants:
                old = locate((cu, cv), sig_px, cam_pos, cam_R, fovy, W, H, bench_z, known_height("hotplate"), 0.0, BIAS_COEF)
                if old is None:
                    sink.append(f"{label}: no old estimate (ray misses the surface)")
                    continue
                old_xy = np.asarray(old[0][:2], float)
                old_sig = float(old[1])
                old_cov = cov_from_los(old_sig, math.sin(float(old[2])), los)
                fix = visible_fix(box, sig_px, off_px, cam_pos, cam_R, fovy, W, H, bench_z, known_height("hotplate"), known_footprint("hotplate"),
                                  BIAS_COEF, old_xy, PERCEPTION_CFG["visible_feature_tol_px"], PERCEPTION_CFG["visible_feature_max_shift_m"],
                                  PERCEPTION_CFG["visible_feature_min_edges"], cfg=PERCEPTION_CFG, edge_cov=ec, edge_cov_floor=ecf)
                # diagnostic only (no change to the estimate): the same fit with the box-centre bias term switched off (coef 0)
                fix0 = visible_fix(box, sig_px, off_px, cam_pos, cam_R, fovy, W, H, bench_z, known_height("hotplate"), known_footprint("hotplate"),
                                   0.0, old_xy, PERCEPTION_CFG["visible_feature_tol_px"], PERCEPTION_CFG["visible_feature_max_shift_m"],
                                   PERCEPTION_CFG["visible_feature_min_edges"], cfg=PERCEPTION_CFG, edge_cov=ec, edge_cov_floor=ecf)
                sig_nobias = float("nan") if fix0 is None else float(fix0.sigma_m)
                if fix is None:
                    new_xy, new_cov, new_sig, edges, shift, nofix, bias = old_xy, old_cov, old_sig, "-", 0.0, True, 0.0
                else:
                    new_xy = np.asarray(fix.pos[:2], float)
                    new_cov = np.asarray(fix.cov, float)
                    new_sig = float(fix.sigma_m)
                    edges = "".join(e[0] for e in fix.edges) if False else ",".join(fix.edges)
                    shift, nofix, bias = float(fix.shift_m), False, float(fix.bias_m)
                e_old = old_xy - true_xy
                e_new = new_xy - true_xy
                d_old, d_new = mahal(e_old, old_cov), mahal(e_new, new_cov)
                stats.setdefault(id(sink), []).append((np.linalg.norm(e_old), np.linalg.norm(e_new), float(e_old @ los), float(e_new @ los)))
                sink.append(
                    f"seed {seed:d}  yaw {yaw_deg:4.0f}  box {w_px:5.1f}x{h_px:5.1f}px  k {k:4.2f}  "
                    f"| old tot {1e3 * np.linalg.norm(e_old):6.1f} along {1e3 * float(e_old @ los):+7.1f} sig {1e3 * old_sig:5.1f} d {d_old:5.2f} "
                    f"in1 {'Y' if d_old <= 1 else 'n'} in3 {'Y' if d_old <= 3 else 'n'}  "
                    f"| new tot {1e3 * np.linalg.norm(e_new):6.1f} along {1e3 * float(e_new @ los):+7.1f} sig {1e3 * new_sig:5.1f} d {d_new:5.2f} "
                    f"in1 {'Y' if d_new <= 1 else 'n'} in3 {'Y' if d_new <= 3 else 'n'}  "
                    f"edges {edges}{' (NO FIX: old estimate kept)' if nofix else ''} shift {1e3 * shift:4.1f} bias {1e3 * bias:4.1f} sig-no-bias {1e3 * sig_nobias:5.1f}"
                )
    say("CAMERA POSES (base at the final parking pose of each whole-task run; eagle camera at pan 0, tilt 50 deg below level)")
    for line in cam_lines:
        say(line)
    say("")
    say("ERRORS in mm: tot = |estimate - true base point| (horizontal); along = component along the horizontal line of sight camera->hotplate (+ = farther from the robot).")
    say("sig = 1-sd size of the estimate's covariance (largest axis); d = Mahalanobis distance of the error with that covariance; in1/in3 = d <= 1 / d <= 3.")
    say("OLD = locate(box centre, sigma_px, ..., known height, footprint 0, bias 0.25): the box-centre estimate (radius 0 as before M1075).")
    say("NEW = visible_fix(box, ..., known_footprint square to the bench, bias 0.25, start = old estimate): the visible-edge fit (fallback: old kept).")
    say("")
    say("TABLE A: sigma from the stand-in detector's own formula (per-kind offset 3 px, wobble 2 px, blur 0), with the detector's per-edge covariances")
    for ln in lines:
        say(ln)
    say("")
    for name, sink in (("A", lines), ("B", lines_fixed)):
        rows = stats.get(id(sink), [])
        if rows:
            ro = np.array(rows)
            say(f"SUMMARY table {name} ({len(rows)} located cases): mean |error| old {1e3 * ro[:, 0].mean():.1f} mm, new {1e3 * ro[:, 1].mean():.1f} mm; "
                f"max |error| old {1e3 * ro[:, 0].max():.1f} mm, new {1e3 * ro[:, 1].max():.1f} mm; "
                f"mean along-LOS error old {1e3 * ro[:, 2].mean():+.1f} mm, new {1e3 * ro[:, 3].mean():+.1f} mm")
    say("")
    say("TABLE B (sensitivity only): the instructed fixed sigma_px 3.0, offset 2.0, default edge covariance (same errors; only sigma and d change)")
    for ln in lines_fixed:
        say(ln)
    say("")
    with open(OUT, "w") as fh:
        fh.write("\n".join(out) + "\n")
    say(f"written: {OUT}")


if __name__ == "__main__":
    main()
