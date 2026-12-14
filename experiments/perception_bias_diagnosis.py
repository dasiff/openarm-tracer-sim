"""Perception bias diagnosis: where does the stand-in's beaker error come from? (read-only study; no src/ or config value is changed).

Background (docs/reports/20261211_2038_perception_standin_episode.md, addendum): with perception on, the beaker estimate is a steady
median 2.4 cm off the oracle (beaker_base site) and the reported 1-sigma is smaller than that error.

What this script does (kinematic placement only: the robot and the beaker are set in place with mj_forward; no physics is stepped):
  Views:
    handoff_seed1..3   the base pose, pedestal and arms of the Shabbat reference runs at their handoff row
                       (data/logs/job2_out/pipeline_main_seed{1,2,3}/episode_log.csv; the same stances as the perception runs).
    grid_d*_b*         a 3 x 3 grid: base 0.35, 0.45 and 0.60 m in front of the beaker, the beaker at bearing -30, 0 and +30 deg
                       from the robot's heading (seed-1 pedestal and arms).
    The neck is at its HOME pose in every view (no neck pose is logged; see the report). Arms are at the logged handoff pose.
  For each view it runs the stand-in's own code (no copies):
    CameraFrames.capture        the segmentation boxes and the BELIEVED camera pose (encoders rounded, base from the world)
    PerceptionSource._sighting  the 3-D locator (hotplate or bench plane, box centre), with the fusion's sigma
    StandInDetector             the error model (noise on: PERCEPTION_CFG as it is; noise off: a zeroed COPY of it)
  and the noise-free geometry pieces the brief asks for (box centre, bottom edge, top edge; the ray's first hit on the beaker;
  the camera's true pose; the bench height; the visible fraction from a render with the other objects hidden).

Outputs (git-ignored): data/perception_bias_diagnosis/views.csv, draws.csv, sensitivity.csv, summary.json; the tables are printed.
Run (heavy-ish; through the capped runner, in tmux):
    CAP_GB=4 bash experiments/run_capped.sh data/logs/perception_bias_diagnosis_<stamp>.log python experiments/perception_bias_diagnosis.py
"""

import csv
import json
import math
import os
import sys
from pathlib import Path
from types import SimpleNamespace

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"          # headless shell

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, robot_specs  # noqa: E402
from src.perception.camera_frames import CameraFrames  # noqa: E402
from src.perception.detector import Detection, StandInDetector, boxes_from_segmentation, miss_chance  # noqa: E402
from src.perception.locator import locate  # noqa: E402
from src.perception.source import PerceptionSource, _forward  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import BEAKER_CFG, PERCEPTION_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402
from src import base_pose_source as _base_pose_source  # noqa: E402
# No localizer runs in a kinematic view, so the world's own base pose is pinned to the simulator's truth (the stand-in), as the other
# kinematic experiments do. The views' BELIEVED base pose is set explicitly by _BelievedWorld (zero error, or the logged localizer error).
_base_pose_source.set_setting("sim_truth_stand_in")

OUT_DIR = PROJECT_ROOT / "data" / "perception_bias_diagnosis"
K_DRAWS = 20                                   # detector draws per view (each draw = a new steady offset, wobble, blur, misses)
BASE_Z = 0.1527                                # m: the settled base height (src/robot_specs.py; the same value arm_collision uses)
PEDESTAL_JOINT = "pedestal_joint"
FINGER_OPEN_M = 0.043927                       # m: finger travel at the handoff rows (open)
HEAD_PAN_DEG = 0.0                             # deg: neck pan at home (HEAD_CFG home_pan_deg)
HEAD_TILT_BELOW_LEVEL_DEG = robot_specs.HEAD_CFG["home_tilt_below_level_deg"]   # 50 deg below level (HEAD_CFG); the tilt joint reads 33 deg
ENCODER_STEP_DEG = math.degrees(2.0 * math.pi / robot_specs.HEAD_CFG["encoder_counts_per_turn"])

# the Shabbat reference runs (main code, pipeline seeds 1-3): base pose and pedestal from the handoff row of episode_log.csv (truth), arms at the
# handoff row (4 decimals), the localizer's base error at handoff from episode_summary.json navigation.base_pose_error_at_handoff
# (along / lateral components as the summary reports them; their sign convention is NOT confirmed: applied as believed minus true, in the base frame)
HANDOFF = {
    1: dict(base=(1.130599045, 1.039310765, -133.539762168), pedestal=0.147290852,
            left=[0.3995, -0.2564, 0.2713, 2.2011, -0.0654, 0.4763, 0.2273],
            right=[-0.3998, 0.2568, -0.2712, 2.2009, 0.0656, -0.4771, -0.2287],
            loc_along=3.847616789614311e-3, loc_lateral=3.9369780396909255e-3, loc_yaw_deg=0.15131318494349588, loc_pos_mm=5.504902455514588),
    2: dict(base=(0.894427021, 1.128418635, -105.939739864), pedestal=0.101284994,
            left=[0.4, -0.2564, 0.2724, 2.2011, -0.0653, 0.4748, 0.2277],
            right=[-0.4004, 0.2566, -0.2708, 2.2011, 0.0653, -0.479, -0.2277],
            loc_along=2.190835848915483e-3, loc_lateral=-3.9705987026598204e-3, loc_yaw_deg=-0.0545070620594347, loc_pos_mm=4.534910779106584),
    3: dict(base=(1.136311304, 0.997025585, -159.458033212), pedestal=0.218710772,
            left=[0.4004, -0.2572, 0.2705, 2.2011, -0.0655, 0.4798, 0.228],
            right=[-0.3999, 0.2559, -0.2732, 2.2012, 0.0647, -0.4738, -0.2273],
            loc_along=4.153229385448014e-3, loc_lateral=-6.7807891912797205e-3, loc_yaw_deg=-0.06576879775652605, loc_pos_mm=7.951629794244998),
}
GRID_DIST_M = (0.35, 0.45, 0.60)
GRID_BEARING_DEG = (-30.0, 0.0, 30.0)
NOISE_OFF_CFG = dict(PERCEPTION_CFG, offset_px=0, wobble_px=0, blur_px_per_mps=0.0, glass_factor=1.0)   # a COPY: the config dict is not changed
LENS_OFFSET_M = robot_specs.HEAD_CFG["camera_left_offset_mm"] / 1000.0
SETTLED_SINK_M = 0.95981 - 0.96                # m: the beaker base sinks this much when physically settled (the logs read 0.95981; placement puts it on 0.96)


# ---------------------------------------------------------------- scene placement (kinematic) ------------------------------------------------------

def place(model, data, base, pedestal, left, right):
    """Sets the robot (base, pedestal, arms at the given joints, neck at home) and the beaker (on the bench) in place, then mj_forward. No stepping."""
    mujoco.mj_resetData(model, data)
    x, y, yaw_deg = base
    yaw = math.radians(yaw_deg)
    adr = model.joint("base_float").qposadr[0]
    data.qpos[adr:adr + 7] = [x, y, BASE_Z, math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)]
    data.qpos[model.joint(PEDESTAL_JOINT).qposadr[0]] = pedestal
    for side, q in (("left", left), ("right", right)):
        for i, v in enumerate(q, 1):
            data.qpos[model.joint(f"openarm_{side}_joint{i}").qposadr[0]] = v
        for j in (1, 2):
            data.qpos[model.joint(f"openarm_{side}_finger_joint{j}").qposadr[0]] = FINGER_OPEN_M
    pan, tilt, _, _ = head.head_ids(model)
    data.qpos[model.jnt_qposadr[pan]] = math.radians(HEAD_PAN_DEG)
    data.qpos[model.jnt_qposadr[tilt]] = math.radians(head.tilt_joint_from_below_level(HEAD_TILT_BELOW_LEVEL_DEG))
    bx, by = TASK_CFG["beaker_xy"]
    badr = model.joint("task_beaker_free").qposadr[0]
    data.qpos[badr:badr + 7] = [bx, by, 0.9, 1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)
    dz = data.site("beaker_base").xpos[2] - data.body(BEAKER_CFG["body"]).xpos[2]
    data.qpos[badr + 2] = BENCH_TOP - dz            # the base site on the bench top (kinematic: no settling)
    mujoco.mj_forward(model, data)


class _BelievedWorld:
    """The world as the stand-in reads it, with the robot's BELIEVED base pose replacing the world's (everything else is the world's)."""

    def __init__(self, world, pose):
        self._w = world
        self._pose = pose

    def base_pose(self):
        return self._pose

    def __getattr__(self, name):
        return getattr(self._w, name)


def believed_pose(base_xy_yaw, along=0.0, lateral=0.0, dyaw_deg=0.0):
    """A base pose (x, y, z, yaw, quat) = the truth moved by (along, lateral) in the base frame and turned by dyaw."""
    x, y, yaw_deg = base_xy_yaw
    yaw = math.radians(yaw_deg)
    dx = along * math.cos(yaw) - lateral * math.sin(yaw)
    dy = along * math.sin(yaw) + lateral * math.cos(yaw)
    byaw = yaw + math.radians(dyaw_deg)
    return SimpleNamespace(x=x + dx, y=y + dy, z=BASE_Z, yaw=byaw, quat=np.array([math.cos(byaw / 2), 0.0, 0.0, math.sin(byaw / 2)]))


# ---------------------------------------------------------------- geometry helpers -----------------------------------------------------------------

def rot(axis, th):
    """Rodrigues rotation matrix about axis by th radians."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def yaw_about(pos, R, base_xy, dyaw):
    """Turns a camera pose about the vertical axis through the base origin by dyaw (rad)."""
    Rz = rot([0, 0, 1], dyaw)
    b = np.array([base_xy[0], base_xy[1], 0.0])
    p = Rz @ (np.asarray(pos, float) - b) + b
    return p, Rz @ R


def ray_dir(cam_R, uv, fovy, W, H):
    f = 0.5 * H / math.tan(math.radians(fovy) / 2.0)
    d_cam = np.array([(uv[0] - W / 2.0) / f, -(uv[1] - H / 2.0) / f, -1.0])
    d = np.asarray(cam_R, float) @ d_cam
    return d / np.linalg.norm(d)


def hit_bench(uv, cam_pos, cam_R, surface_z, fovy, W, H):
    hit = locate(uv, 0.0, cam_pos, cam_R, fovy, W, H, surface_z)
    return None if hit is None else hit[0]


def along_side(e, cam_xy, truth_xy):
    """Splits a horizontal error e (2,) into the part along the camera's line of sight to the beaker (+ = away from the camera) and sideways."""
    v = np.asarray(truth_xy[:2], float) - np.asarray(cam_xy[:2], float)
    u = v / np.linalg.norm(v)
    perp = np.array([-u[1], u[0]])
    e = np.asarray(e, float)
    return float(e @ u), float(e @ perp)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- the study ------------------------------------------------------------------------

def main():
    global BENCH_TOP
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    BENCH_TOP = bench_top_z(model)
    cam_id = model.camera("eagle_cam").id
    beaker_body = model.body(BEAKER_CFG["body"]).id
    beaker_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) == beaker_body]

    frames = CameraFrames(model, data, {"beaker": BEAKER_CFG["body"]})
    psrc = PerceptionSource(frames, None, None, PERCEPTION_CFG, BEAKER_CFG, model=model, data=data)
    W, H, FOVY = frames.width, frames.height, frames.fovy_deg
    base_world = None

    def full_segmentation():
        """The scene's segmentation with every object except the beaker hidden (the beaker's full silhouette, before occlusion)."""
        saved = model.geom_group.copy()
        try:
            model.geom_group[:] = 5
            for g in beaker_geoms:
                model.geom_group[g] = 0
            opt = mujoco.MjvOption()
            opt.geomgroup[:] = 0
            opt.geomgroup[0] = 1
            frames._renderer.update_scene(head.posed_data(model, data), camera=frames.camera, scene_option=opt)
            seg = frames._renderer.render()
        finally:
            model.geom_group[:] = saved
        ids, kinds = seg[:, :, 0], seg[:, :, 1]
        seg_ids = np.where(kinds == int(mujoco.mjtObj.mjOBJ_GEOM), ids, -1)
        stray = np.isin(seg_ids, beaker_geoms) == False          # noqa: E712 (pixels that are not beaker)
        n_stray = int((stray & (seg_ids >= 0)).sum())
        return seg_ids, n_stray

    beaker_geom_set = set(beaker_geoms)

    def first_beaker_hit(cam_t, d):
        """Where the ray from the true camera first meets the BEAKER (its front surface): the ray steps past every other geom it meets
        (the camera's own housing, the neck, the arms). Returns (geom name, point) or (None, None) if it never meets the beaker."""
        pnt = np.asarray(cam_t, float).copy()
        dd = np.asarray(d, float)
        for _ in range(16):
            geomid = np.zeros(1, dtype=np.int32)
            dist = mujoco.mj_ray(model, data, pnt, dd, None, 1, -1, geomid)
            if dist < 0:
                return None, None
            g = int(geomid[0])
            hit = pnt + dist * dd
            if g in beaker_geom_set:
                return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g), hit
            pnt = hit + 1e-4 * dd
        return None, None

    def project(p, cam_p, cam_R):
        """Pixel (u, v) of a world point with the same pinhole convention as the locator (the model's vertical fovy, 640 x 360)."""
        f = 0.5 * H / math.tan(math.radians(FOVY) / 2.0)
        q = np.asarray(cam_R, float).T @ (np.asarray(p, float) - np.asarray(cam_p, float))
        return W / 2.0 + f * q[0] / (-q[2]), H / 2.0 - f * q[1] / (-q[2])

    BEAKER_H = float(BEAKER_CFG["height"])
    BEAKER_R = float(BEAKER_CFG["outer_diameter"]) / 2.0

    def sighting_xy(world, det, fr):
        s = psrc._sighting(world, det, fr)
        return None if s is None else (np.asarray(s.pos, float), float(s.sigma_m))

    views = []
    for s, h in HANDOFF.items():
        views.append(dict(name=f"handoff_seed{s}", kind="handoff", seed=s, base=h["base"], pedestal=h["pedestal"], left=h["left"], right=h["right"], h=h))
    ref = HANDOFF[1]
    B = np.array(TASK_CFG["beaker_xy"], float)
    for dist in GRID_DIST_M:
        for bearing in GRID_BEARING_DEG:
            base_xy = (B[0], B[1] + dist)                       # in front of the beaker, on the robot's side of the bench
            heading = -90.0 - bearing                            # beaker at relative bearing +bearing (left = +) from the heading
            views.append(dict(name=f"grid_d{dist:.2f}_b{bearing:+.0f}", kind="grid", seed=None,
                              base=(base_xy[0], base_xy[1], heading), pedestal=ref["pedestal"], left=ref["left"], right=ref["right"], h=None))

    rows, draws_rows, sens_rows = [], [], []
    base_world_built = False
    for v in views:
        place(model, data, v["base"], v["pedestal"], v["left"], v["right"])
        if not base_world_built:
            base_world = WorldModel([SimGroundTruthSource(model, data, TASK_CFG, BEAKER_CFG, objects=False)])
            base_world.refresh(float(data.time))
            base_world_built = True
        truth = np.array(data.site("beaker_base").xpos, float)
        assert abs(truth[2] - BENCH_TOP) < 1e-9, truth
        cam_t = np.array(data.cam_xpos[cam_id], float)
        R_t = np.array(data.cam_xmat[cam_id], float).reshape(3, 3)

        # the stand-in's own capture with the base as the world has it (zero base error: the base is the truth)
        frames._last = None
        fr = frames.capture(_BelievedWorld(base_world, believed_pose(v["base"])), 0.0)
        u0, v0, u1, v1, px = fr.boxes["beaker"]
        cu, cv = (u0 + u1) / 2.0, (v0 + v1) / 2.0
        seg_full, n_stray = full_segmentation()
        fb = boxes_from_segmentation(seg_full, frames.geom_to_object)["beaker"]
        px_full = fb[4]
        assert n_stray == 0, n_stray
        trunc = bool(u0 <= 0 or v0 <= 0 or u1 >= W or v1 >= H)

        # the pipeline's own noise-off estimate (exact box, zero error), with the believed camera
        det0 = Detection(label="beaker", box=(u0, v0, u1, v1), center_uv=(cu, cv), px=int(px), t_capture=0.0, t_ready=0.0, sigma_px=0.0, offset_sigma_px=0.0)
        est_pipe, sig0 = sighting_xy(base_world, det0, fr)
        # the zero-noise detector gives the same box and the same sighting (a check of the copy's wiring)
        zdet = StandInDetector(NOISE_OFF_CFG, 0).detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), 0.0, 0.0)
        zcheck = None
        if zdet:
            zs, _ = sighting_xy(base_world, zdet[0], fr)
            zcheck = float(np.max(np.abs(zs - est_pipe)))

        # geometry with the TRUE camera and the true bench height (the box centre / bottom / top edges)
        ctr_full = ((fb[0] + fb[2]) / 2.0, (fb[1] + fb[3]) / 2.0)
        geo = {}
        for key, uv in (("centre", (cu, cv)), ("bottom", (cu, v1)), ("top", (cu, v0)), ("centre_full", ctr_full)):
            p = hit_bench(uv, cam_t, R_t, BENCH_TOP, FOVY, W, H)
            geo[key] = p
        geo_bel = hit_bench((cu, cv), fr.cam_pos, fr.cam_R, BENCH_TOP, FOVY, W, H)
        d_ctr = ray_dir(R_t, (cu, cv), FOVY, W, H)
        alpha_deg = math.degrees(math.asin(min(1.0, -d_ctr[2])))
        hit_name, P = first_beaker_hit(cam_t, d_ctr)
        z_hit = float(P[2] - truth[2]) if P is not None else float("nan")
        u_h = (truth[:2] - cam_t[:2]) / np.linalg.norm(truth[:2] - cam_t[:2])
        drop_h = z_hit / math.tan(math.radians(alpha_deg)) if P is not None else float("nan")
        front_along = float((P[:2] - truth[:2]) @ u_h) if P is not None else float("nan")
        # the axis height whose projection is the box centre's row (the centre pixel's height on the beaker's axis, 0 = base)
        zs_axis = np.linspace(0.0, BEAKER_H + 0.03, 601)
        v_axis = np.array([project(truth + np.array([0.0, 0.0, z]), cam_t, R_t)[1] for z in zs_axis])
        z_eq = float(zs_axis[int(np.argmin(np.abs(v_axis - cv)))])
        # the base centre's own pixel, and the ray through it (zero by construction: the check that the locator's plane is right)
        ub_px, vb_px = project(truth, cam_t, R_t)

        def ea(p):
            e = p[:2] - truth[:2]
            return along_side(e, cam_t, truth)

        E = {k: ea(p) for k, p in geo.items()}
        E_basepix = ea(hit_bench((ub_px, vb_px), cam_t, R_t, BENCH_TOP, FOVY, W, H))           # zero by construction (the plane and the camera are right)
        # candidate (b): the box centre, with the ray moved back toward the camera by half the catalog height along the ray (horizontal shift)
        E_mid_corr_along = E["centre"][0] - (BEAKER_H / 2.0) / math.tan(math.radians(alpha_deg))
        resid = E["centre"][0] - (front_along + drop_h) if P is not None else float("nan")   # check: front offset + height drop = centre error
        E_pipe = ea(est_pipe)
        E_bel_geom = ea(geo_bel)
        cam_err = np.asarray(fr.cam_pos, float) - cam_t
        cam_err_cam = R_t.T @ cam_err                       # the position error in the TRUE camera's axes (x right, y up, z back)
        ang_err = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R_t.T @ fr.cam_R) - 1.0) / 2.0))))

        # noise on: K detector draws (the real PERCEPTION_CFG), each a new object offset, wobble, blur and miss draw
        errs, sigmas, n_det = [], [], 0
        for k in range(K_DRAWS):
            det = StandInDetector(PERCEPTION_CFG, k)
            for d in det.detect(fr.boxes, fr.cam_pos, _forward(fr.cam_R), 0.0, 0.0):
                if d.label != "beaker":
                    continue
                n_det += 1
                sg = sighting_xy(base_world, d, fr)
                if sg is None:
                    continue
                e = sg[0][:2] - truth[:2]
                a, sd = along_side(e, cam_t, truth)
                errs.append((float(np.linalg.norm(e)), a, sd, sg[1]))
                draws_rows.append(dict(view=v["name"], draw=k, err_cm=100 * float(np.linalg.norm(e)), along_cm=100 * a, side_cm=100 * sd, sigma_cm=100 * sg[1], px=int(px)))
        errs_arr = np.array(errs) if errs else np.zeros((0, 4))
        med_err = 100 * float(np.median(errs_arr[:, 0])) if len(errs_arr) else float("nan")
        sd_xy = 100 * float(np.sqrt(np.var(errs_arr[:, 1]) + np.var(errs_arr[:, 2]))) if len(errs_arr) > 1 else float("nan")
        med_sigma = 100 * float(np.median(errs_arr[:, 3])) if len(errs_arr) else float("nan")
        frac_over_sigma = float(np.mean(errs_arr[:, 0] > errs_arr[:, 3])) if len(errs_arr) else float("nan")

        # the localizer's base error at handoff (handoff views only): the same view, the believed base moved by the logged error
        if v["h"] is not None:
            h = v["h"]
            frames._last = None
            fr_loc = frames.capture(_BelievedWorld(base_world, believed_pose(v["base"], h["loc_along"], h["loc_lateral"], h["loc_yaw_deg"])), 0.0)
            det_loc = Detection(label="beaker", box=fr_loc.boxes["beaker"][:4], center_uv=(((fr_loc.boxes["beaker"][0] + fr_loc.boxes["beaker"][2]) / 2.0), ((fr_loc.boxes["beaker"][1] + fr_loc.boxes["beaker"][3]) / 2.0)),
                                px=int(fr_loc.boxes["beaker"][4]), t_capture=0.0, t_ready=0.0, sigma_px=0.0, offset_sigma_px=0.0)
            est_loc, _ = sighting_xy(base_world, det_loc, fr_loc)
            E_loc = ea(est_loc)
        else:
            est_loc, E_loc = None, (float("nan"), float("nan"))

        cam_dist_h = float(np.linalg.norm(truth[:2] - cam_t[:2]))
        base_bearing = wrap_deg(math.degrees(math.atan2(truth[1] - v["base"][1], truth[0] - v["base"][0])) - v["base"][2])
        row = dict(
            view=v["name"], kind=v["kind"], seed=v["seed"] if v["seed"] is not None else "", base_x=round(v["base"][0], 6), base_y=round(v["base"][1], 6),
            base_yaw_deg=round(v["base"][2], 4), bearing_deg=round(base_bearing, 2), cam_x=round(cam_t[0], 4), cam_y=round(cam_t[1], 4), cam_z=round(cam_t[2], 4),
            dist_h_m=round(cam_dist_h, 4), dist_3d_m=round(float(np.linalg.norm(truth - cam_t)), 4), alpha_deg=round(alpha_deg, 2),
            px=int(px), px_full=int(px_full), visible_frac=round(px / px_full, 4), edge_truncated=trunc, detect_prob=round(1.0 - miss_chance(px, PERCEPTION_CFG), 3),
            hit_geom=hit_name or "", z_hit_mm=round(1000 * z_hit, 2), front_along_cm=round(100 * front_along, 3), drop_pred_cm=round(100 * drop_h, 3),
            resid_cm=round(100 * resid, 4), z_eq_axis_mm=round(1000 * z_eq, 2), box_centre_px=f"{cu:.1f} {cv:.1f}", box_bottom_px=f"{cu:.1f} {v1:.1f}",
            base_centre_px=f"{ub_px:.1f} {vb_px:.1f}", E_basepix_along_cm=round(100 * E_basepix[0], 4), E_basepix_side_cm=round(100 * E_basepix[1], 4),
            E_mid_corr_along_cm=round(100 * E_mid_corr_along, 3), E_mid_corr_side_cm=round(100 * E["centre"][1], 3),
            pred_axis_along_cm=round(100 * z_eq / math.tan(math.radians(alpha_deg)), 3),          # the bias if the ray passed the beaker's axis at the box centre's height
            pred_mid_along_cm=round(100 * (BEAKER_H / 2.0) / math.tan(math.radians(alpha_deg)), 3),   # the same with the height exactly mid-height (h/2)
            cam_pos_err_mm=round(1000 * float(np.linalg.norm(cam_err)), 3), cam_err_xyz_mm=" ".join(f"{1000 * c:+.3f}" for c in cam_err_cam),
            cam_ang_err_deg=round(ang_err, 4),
            E_pipe_off_norm_cm=round(100 * float(np.linalg.norm(est_pipe[:2] - truth[:2])), 3), E_pipe_off_along_cm=round(100 * E_pipe[0], 3), E_pipe_off_side_cm=round(100 * E_pipe[1], 3),
            E_geom_along_cm=round(100 * E["centre"][0], 3), E_geom_side_cm=round(100 * E["centre"][1], 3), E_geom_norm_cm=round(100 * float(np.hypot(*E["centre"])), 3),
            E_geom_fullbox_along_cm=round(100 * E["centre_full"][0], 3), E_geom_fullbox_side_cm=round(100 * E["centre_full"][1], 3),
            E_bottom_along_cm=round(100 * E["bottom"][0], 3), E_bottom_side_cm=round(100 * E["bottom"][1], 3),
            E_top_along_cm=round(100 * E["top"][0], 3), E_top_side_cm=round(100 * E["top"][1], 3),
            E_belief_along_cm=round(100 * (E_pipe[0] - E_bel_geom[0]), 3), E_belief_side_cm=round(100 * (E_pipe[1] - E_bel_geom[1]), 3),
            sigma_noiseoff_cm=round(100 * sig0, 3), zero_detector_check_m=zcheck if zcheck is None else float(f"{zcheck:.3e}"),
            E_locerr_norm_cm=round(100 * float(np.hypot(*E_loc)), 3) if v["h"] is not None else "",
            E_locerr_along_cm=round(100 * E_loc[0], 3) if v["h"] is not None else "", E_locerr_side_cm=round(100 * E_loc[1], 3) if v["h"] is not None else "",
            noise_on_detect_frac=round(n_det / K_DRAWS, 3), noise_on_median_err_cm=round(med_err, 3), noise_on_sd_cm=round(sd_xy, 3),
            noise_on_median_sigma_cm=round(med_sigma, 3), noise_on_frac_err_over_sigma=round(frac_over_sigma, 3) if frac_over_sigma == frac_over_sigma else "",
            noise_on_median_along_cm=round(100 * float(np.median(errs_arr[:, 1])), 3) if len(errs_arr) else "",
            noise_on_median_side_cm=round(100 * float(np.median(errs_arr[:, 2])), 3) if len(errs_arr) else "",
        )
        rows.append(row)
        print(f"{v['name']:>18s}: px {px:4d}/{px_full:4d} ({100 * px / px_full:5.1f}%)  noise-off err {row['E_pipe_off_norm_cm']:6.3f} cm "
              f"(along {row['E_pipe_off_along_cm']:+6.3f}, side {row['E_pipe_off_side_cm']:+6.3f})  geom(centre) along {row['E_geom_along_cm']:+6.3f} "
              f"side {row['E_geom_side_cm']:+6.3f}  drop {row['drop_pred_cm']:6.3f}  noise-on median {med_err:6.3f} sd {sd_xy:6.3f} sigma {med_sigma:6.3f}  "
              f"det {n_det}/{K_DRAWS}  zero-det check {zcheck}", flush=True)

    # ---------------- sensitivity on the seed-1 handoff view (noise-free centre ray; one input moved at a time) ----------------
    v1 = views[0]
    place(model, data, v1["base"], v1["pedestal"], v1["left"], v1["right"])
    truth = np.array(data.site("beaker_base").xpos, float)
    cam_t = np.array(data.cam_xpos[cam_id], float)
    R_t = np.array(data.cam_xmat[cam_id], float).reshape(3, 3)
    frames._last = None
    fr = frames.capture(_BelievedWorld(base_world, believed_pose(v1["base"])), 0.0)
    u0, v0, u1, v1b, px = fr.boxes["beaker"]
    uv = ((u0 + u1) / 2.0, (v0 + v1b) / 2.0)
    base_xy = (v1["base"][0], v1["base"][1])
    ref_p = hit_bench(uv, cam_t, R_t, BENCH_TOP, FOVY, W, H)
    ref = along_side(ref_p[:2] - truth[:2], cam_t, truth)
    dstep = math.radians(ENCODER_STEP_DEG)
    yaw1 = math.radians(v1["base"][2])
    cases = [
        ("tilt +1 encoder count (camera x axis)", cam_t, rot(R_t[:, 0], dstep) @ R_t),
        ("tilt -1 encoder count (camera x axis)", cam_t, rot(R_t[:, 0], -dstep) @ R_t),
        ("pan +1 encoder count (vertical axis)", cam_t, rot([0, 0, 1], dstep) @ R_t),
        ("pan -1 encoder count (vertical axis)", cam_t, rot([0, 0, 1], -dstep) @ R_t),
        ("base +4 mm forward", cam_t + 0.004 * np.array([math.cos(yaw1), math.sin(yaw1), 0.0]), R_t),
        ("base -4 mm forward", cam_t - 0.004 * np.array([math.cos(yaw1), math.sin(yaw1), 0.0]), R_t),
        ("base +4 mm left", cam_t + 0.004 * np.array([-math.sin(yaw1), math.cos(yaw1), 0.0]), R_t),
        ("base -4 mm left", cam_t - 0.004 * np.array([-math.sin(yaw1), math.cos(yaw1), 0.0]), R_t),
        ("base yaw +0.15 deg (about base origin)", *yaw_about(cam_t, R_t, base_xy, math.radians(0.15))),
        ("base yaw -0.15 deg (about base origin)", *yaw_about(cam_t, R_t, base_xy, math.radians(-0.15))),
        ("lens: camera 60 mm to the robot's right (lens midpoint)", cam_t + LENS_OFFSET_M * R_t[:, 0], R_t),
        ("lens: camera 60 mm to the robot's left", cam_t - LENS_OFFSET_M * R_t[:, 0], R_t),
    ]
    for name, p, R in cases:
        q = hit_bench(uv, p, R, BENCH_TOP, FOVY, W, H)
        d = along_side(q[:2] - ref_p[:2], cam_t, truth)
        sens_rows.append(dict(input=name, d_along_cm=round(100 * d[0], 3), d_side_cm=round(100 * d[1], 3), d_norm_cm=round(100 * math.hypot(*d), 3)))
    q = hit_bench(uv, cam_t, R_t, BENCH_TOP + SETTLED_SINK_M, FOVY, W, H)
    d = along_side(q[:2] - ref_p[:2], cam_t, truth)
    sens_rows.append(dict(input="bench surface 0.19 mm lower (settled beaker sink, 0.95981)", d_along_cm=round(100 * d[0], 3), d_side_cm=round(100 * d[1], 3), d_norm_cm=round(100 * math.hypot(*d), 3)))
    print("\nsensitivity on handoff_seed1 (centre ray, true camera; reference geometry error along %+.3f side %+.3f cm):" % (100 * ref[0], 100 * ref[1]))
    for r in sens_rows:
        print(f"  {r['input']:62s} along {r['d_along_cm']:+7.3f}  side {r['d_side_cm']:+7.3f}  norm {r['d_norm_cm']:6.3f} cm")

    # ---------------- write the outputs ----------------
    with open(OUT_DIR / "views.csv", "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    with open(OUT_DIR / "draws.csv", "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(draws_rows[0].keys()))
        wr.writeheader()
        wr.writerows(draws_rows)
    with open(OUT_DIR / "sensitivity.csv", "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=list(sens_rows[0].keys()))
        wr.writeheader()
        wr.writerows(sens_rows)
    json.dump(dict(views=rows, sensitivity=sens_rows, k_draws=K_DRAWS, bench_top_z=BENCH_TOP, encoder_step_deg=ENCODER_STEP_DEG,
                   lens_offset_m=LENS_OFFSET_M, settled_sink_m=SETTLED_SINK_M), open(OUT_DIR / "summary.json", "w"), indent=2)
    print(f"\nwrote {OUT_DIR.relative_to(PROJECT_ROOT)}/views.csv, draws.csv, sensitivity.csv, summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
