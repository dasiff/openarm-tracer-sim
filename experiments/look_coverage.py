"""Look-phase coverage: what the torso camera on the pan-tilt neck can see of the bench, from the stance candidates (calculation only).

Read-only study: no change to src/, config or models. Kinematic only (mj_kinematics / mj_forward, no stepping).

Question (David, 2026-12-13): from the 30 layouts' spawn point and stance approach points (the candidate base spots of the Shabbat
stance search, data in ~/runs/layouts30_shabbat/layout_XX/search/candidates_list.json), with the neck swept over pan and tilt, how much of the
bench top does the camera see, how often are the beaker and the hotplate both visible at the first look, how much of the sight line from the
camera to the two objects is clear at the first look, and where are the blind areas and why.

Placement (per base pose): the base at (x, y, heading) with the settled base height 0.1527 m; pedestal at the candidate's pedestal_m (spawn:
STAGING_CFG pedestal_q); arms at the zombie (home) pose TASK_CFG home_q_left / right with fingers open (STAGING_CFG finger_open); the beaker
and the hotplate at the layout's beaker_xy and hotplate_xy on the bench top. The spawn is TASK_CFG spawn_xy / spawn_yaw (the same pose for every
layout; the layout file has no spawn of its own).

Camera: the eagle camera (its body, the optical centre) on the neck, lens 100 x 67.67 degrees (EAGLE_FOVY_DEG, EAGLE_RESOLUTION), both
PROVISIONAL. Rays are a coarse grid of NU x NV pixel centres inside the lens; each ray's first geom is classed (bench top, beaker, hotplate,
robot arm left/right, torso and pedestal, neck, base, other furniture). A bench-top hit marks the bench cells within half a ray spacing of the
hit (distance x angular step / 2), so the 2 cm cells are not left with gaps between rays. The camera's own body is excluded.

Neck sweep: pan -90..+90 every 15 deg; tilt (below level, the optical axis) from -40 to +100 every 10 deg plus 65 and 82, so both the brief's
range (-10 to 65 deg below level, the "10 deg up .. 65 deg down" of the brief) and the config's range (0 to 82, HEAD_CFG
tilt_below_level_range_deg) can be scored from the same poses. Poses outside the pan range (|pan| > 90) and outside the tilt range are not
ray-cast; they are tested geometrically (camera frustum only, no occlusion) to tell pan-limit and tilt-limit blind areas from geometry.

First look: the working pose (pan 0, tilt 50 deg below level, HEAD_CFG home values).

Outputs (git-ignored, data/look_coverage/): candidates.csv (one row per base pose: spawn and every candidate), layouts.json (per layout union
coverage, reasons on a 10 cm map), summary.json (pooled numbers). The tables are printed; the report is written from them.

Run (one MuJoCo process, capped, in tmux):
    tmux new-session -d -s look_cov "cd <worktree> && source .venv/bin/activate && SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/look_coverage_<stamp>.log python experiments/look_coverage.py"
Quick check (one layout, few candidates): python experiments/look_coverage.py --layouts 0 --max-cands 5 --out data/look_coverage/quick
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
    os.environ["MUJOCO_GL"] = "egl"          # headless shell

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import head, robot_specs  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, load_task  # noqa: E402
from src.task_config import STAGING_CFG, TASK_CFG  # noqa: E402

LAYOUTS_FILE = PROJECT_ROOT / "data" / "layouts30" / "layouts30_seed20261203.json"
SHABBAT_DIR = Path.home() / "runs" / "layouts30_shabbat"
DEFAULT_OUT = PROJECT_ROOT / "data" / "look_coverage"

BASE_Z = 0.1527                                # m: settled base height (robot_specs.py; arm_collision uses the same value)
CELL = 0.02                                    # m: bench-top cell (fine)
COARSE = 0.10                                  # m: coarse cell for the blind-area map and the reason flags
NU, NV = 33, 19                                # ray grid inside the lens (pixel centres), PROVISIONAL (coarse for speed)
PAN_CAP = 90.0                                 # deg: neck pan limit (HEAD_CFG pan_range_deg)
PAN_SWEEP = np.arange(-90.0, 90.0 + 1e-9, 15.0)                  # deg: swept pan, PROVISIONAL step 15
PAN_EXT = np.arange(-180.0, 180.0 + 1e-9, 15.0)                  # deg: pan for the geometric (no occlusion) limit test only
TILT_SWEEP = sorted(set(np.arange(-40.0, 100.0 + 1e-9, 10.0).tolist()) | {65.0, 82.0})   # deg below level, PROVISIONAL step 10
BRIEF_TILT = (-10.0, 65.0)                     # deg below level: the brief's "10 deg up .. 65 deg down" (PROVISIONAL reading)
CONFIG_TILT = tuple(float(v) for v in robot_specs.HEAD_CFG["tilt_below_level_range_deg"])   # deg below level: HEAD_CFG (0 = level, 82)
FIRST_LOOK_PAN = float(robot_specs.HEAD_CFG["home_pan_deg"])
FIRST_LOOK_TILT = float(robot_specs.HEAD_CFG["home_tilt_below_level_deg"])
SAMPLES_PER_SIGHT = 18                         # points along each camera-to-object sight line (t from 0.05 to 0.90)
NO_CUTOFF = 1.0e6                              # m: mj_multiRay cutoff (no cutoff in practice)
OBJECT_CENTRE_UP_BEAKER = 0.05                 # m: beaker centre above the bench top (beaker height 0.1 m)

# geom classes (ray hits)
C_NONE, C_BENCH, C_BEAKER, C_HOT = 0, 1, 2, 3
C_ARM_L, C_ARM_R, C_TORSO, C_NECK, C_BASE, C_CAM, C_OTHER = 10, 11, 12, 13, 14, 15, 20
BLOCK_NAMES = {C_ARM_L: "arm_left", C_ARM_R: "arm_right", C_TORSO: "torso_pedestal", C_NECK: "neck", C_BASE: "base", C_OTHER: "other"}
BLOCK_CLASSES = sorted(BLOCK_NAMES)           # tally columns
REASON_TEXT = {
    "seen": "seen",
    "occluded_arm_left": "blocked by left arm", "occluded_arm_right": "blocked by right arm",
    "occluded_torso_pedestal": "blocked by torso or pedestal", "occluded_neck": "blocked by the neck",
    "occluded_base": "blocked by the base", "occluded_other": "blocked by other furniture",
    "gap_ray_grid": "in lens, not blocked, not marked (ray grid gap)",
    "pan_limit": "in lens only beyond the pan limit (|pan| > 90)",
    "tilt_limit": "in lens only beyond the brief's tilt range",
    "pan_and_tilt_limit": "in lens only beyond both pan and tilt limits",
    "geometry": "no neck pose (pan and tilt, any value tested) puts it in the lens",
}
REASON_CODE = {"seen": ".", "occluded_arm_left": "L", "occluded_arm_right": "R", "occluded_torso_pedestal": "T",
               "occluded_neck": "N", "occluded_base": "B", "occluded_other": "O", "gap_ray_grid": "g",
               "pan_limit": "p", "tilt_limit": "t", "pan_and_tilt_limit": "x", "geometry": "#"}


# ------------------------------------------------------------------ model set-up (once per process) -----------------------------------------------

class Scene:
    """The task model, its geom classes, the bench-top grid and the ray grid. Built once."""

    def __init__(self):
        self.sim = load_task(cameras=True)                   # the eagle camera must exist (no rendering is done)
        self.model, self.data = self.sim.model, self.sim.data
        m = self.model
        self.bench_top = bench_top_z(m)
        self.cam_id = m.camera("eagle_cam").id
        self.cam_body = int(m.cam_bodyid[self.cam_id])
        self.adr_base = int(m.joint("base_float").qposadr[0])
        self.adr_ped = int(m.joint("pedestal_joint").qposadr[0])
        self.adr_pan = int(m.jnt_qposadr[m.joint(head.PAN_JOINT).id])
        self.adr_tilt = int(m.jnt_qposadr[m.joint(head.TILT_JOINT).id])
        self.arm_adr = {side: [int(m.joint(f"openarm_{side}_joint{i}").qposadr[0]) for i in range(1, 8)] for side in ("left", "right")}
        self.finger_adr = {side: [int(m.joint(f"openarm_{side}_finger_joint{j}").qposadr[0]) for j in (1, 2)] for side in ("left", "right")}
        self.beaker_adr = int(m.joint("task_beaker_free").qposadr[0])
        self.hot_body = m.body("task_hotplate").id
        self.hot_adr = int(m.joint("task_hotplate_free").qposadr[0])      # the hotplate is a free joint: its place is qpos (was a body_pos edit)
        self.bench_gid = m.geom("bench_top").id
        self._classify_geoms()
        # the bench top rectangle from the model (bench_top geom: centre and half sizes)
        mujoco.mj_forward(m, self.data)
        c = np.array(self.data.geom_xpos[self.bench_gid], float)
        h = np.array(m.geom_size[self.bench_gid], float)
        self.x0, self.x1 = c[0] - h[0], c[0] + h[0]
        self.y0, self.y1 = c[1] - h[1], c[1] + h[1]
        self.NX = int(round((self.x1 - self.x0) / CELL))
        self.NY = int(round((self.y1 - self.y0) / CELL))
        self.KX = int(round((self.x1 - self.x0) / COARSE))
        self.KY = int(round((self.y1 - self.y0) / COARSE))
        self.coarse_centres = np.array([[self.x0 + (i + 0.5) * COARSE, self.y0 + (j + 0.5) * COARSE, self.bench_top]
                                        for i in range(self.KX) for j in range(self.KY)])
        # the beaker's bottom site sits dz above its body origin (rigid, so one value); the beaker stands on the bench top
        self.beaker_dz = self._beaker_dz()
        # the camera's optics
        W, H = robot_specs.EAGLE_RESOLUTION
        fovy = math.radians(robot_specs.EAGLE_FOVY_DEG)
        self.tan_h = (W / 2.0) / (0.5 * H / math.tan(fovy / 2.0))
        self.tan_v = math.tan(fovy / 2.0)
        self.hfov_deg = math.degrees(2.0 * math.atan(self.tan_h))
        f = 0.5 * H / math.tan(fovy / 2.0)
        us = (np.arange(NU) + 0.5) * W / NU
        vs = (np.arange(NV) + 0.5) * H / NV
        U, V = np.meshgrid(us, vs, indexing="ij")
        d = np.stack([(U - W / 2.0) / f, -(V - H / 2.0) / f, -np.ones_like(U)], axis=-1).reshape(-1, 3)
        self.ray_cam = d / np.linalg.norm(d, axis=1, keepdims=True)
        self.ang_step = max(2.0 * math.atan(self.tan_h) / NU, fovy / NV)     # rad, the larger of the two steps
        self.n_rays = self.ray_cam.shape[0]

    def _classify_geoms(self):
        m = self.model
        base_link = m.body("base_link").id

        def top(b):
            while m.body_parentid[b] != 0:
                b = m.body_parentid[b]
            return b

        def name(b):
            return m.body(b).name or ""

        cls = np.full(m.ngeom, C_OTHER, dtype=np.int32)
        for g in range(m.ngeom):
            b = int(m.geom_bodyid[g])
            t = top(b)
            n = name(b)
            if t == base_link:
                if n.startswith("openarm_left"):
                    cls[g] = C_ARM_L
                elif n.startswith("openarm_right"):
                    cls[g] = C_ARM_R
                elif n.startswith("openarm_body") or n.startswith("pedestal"):
                    cls[g] = C_TORSO
                elif n.startswith("head_"):
                    cls[g] = C_NECK
                elif n.startswith("eagle_cam"):
                    cls[g] = C_CAM
                else:
                    cls[g] = C_BASE
            elif name(t) == "task_beaker":
                cls[g] = C_BEAKER
            elif name(t) == "task_hotplate":
                cls[g] = C_HOT
            else:
                cls[g] = C_OTHER
        cls[m.geom("bench_top").id] = C_BENCH
        self.geom_class = cls
        self.n_robot = int(np.isin(cls, [C_ARM_L, C_ARM_R, C_TORSO, C_NECK, C_BASE]).sum())

    def _beaker_dz(self):
        m, d = self.model, self.data
        self.place_robot_free()
        d.qpos[self.beaker_adr:self.beaker_adr + 7] = [0.0, 0.0, 0.9, 1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        return float(d.site("beaker_base").xpos[2] - d.body("task_beaker").xpos[2])

    def place_robot_free(self):
        mujoco.mj_resetData(self.model, self.data)

    # ---------------------------------------------------------------- placement ---------------------------------------------------------------

    def place(self, base_xy_yaw_deg, pedestal, beaker_xy, hotplate_xy):
        """Robot at a base pose, pedestal, zombie arms, fingers open, neck at its first-look pose; objects on the bench. mj_forward, no stepping."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        x, y, yaw_deg = base_xy_yaw_deg
        h = math.radians(yaw_deg)
        d.qpos[self.adr_base:self.adr_base + 7] = [x, y, BASE_Z, math.cos(h / 2.0), 0.0, 0.0, math.sin(h / 2.0)]
        d.qpos[self.adr_ped] = pedestal
        for side, key in (("left", "home_q_left"), ("right", "home_q_right")):
            for adr, v in zip(self.arm_adr[side], TASK_CFG[key]):
                d.qpos[adr] = float(v)
            for adr in self.finger_adr[side]:
                d.qpos[adr] = float(STAGING_CFG["finger_open"])
        d.qpos[self.hot_adr:self.hot_adr + 7] = [hotplate_xy[0], hotplate_xy[1], self.bench_top, 1, 0, 0, 0]
        d.qpos[self.beaker_adr:self.beaker_adr + 7] = [beaker_xy[0], beaker_xy[1], self.bench_top - self.beaker_dz, 1, 0, 0, 0]
        d.qpos[self.adr_pan] = math.radians(FIRST_LOOK_PAN)
        d.qpos[self.adr_tilt] = math.radians(head.tilt_joint_from_below_level(FIRST_LOOK_TILT))
        mujoco.mj_forward(m, d)

    def set_neck(self, pan_deg, tilt_below_deg):
        """Sets the neck (pan, tilt below level) and updates the kinematics only (geom poses for the rays). No collision, no step."""
        d = self.data
        d.qpos[self.adr_pan] = math.radians(pan_deg)
        d.qpos[self.adr_tilt] = math.radians(head.tilt_joint_from_below_level(tilt_below_deg))
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_camlight(self.model, d)          # camera poses are NOT updated by mj_kinematics (fix 2026-12-13: the sweep used the first-look camera)
        C = np.array(d.cam_xpos[self.cam_id], float)
        R = np.array(d.cam_xmat[self.cam_id], float).reshape(3, 3)
        return C, R

    def in_lens(self, P, C, R):
        D = P - C
        xc = D @ R[:, 0]
        yc = D @ R[:, 1]
        zc = -(D @ R[:, 2])
        return (zc > 0) & (np.abs(xc) <= zc * self.tan_h) & (np.abs(yc) <= zc * self.tan_v)

    def cast(self, C, R, dirs_world=None):
        """Ray cast from C along the lens rays (or dirs_world); returns the geom id and distance per ray (camera body excluded)."""
        if dirs_world is None:
            dirs_world = self.ray_cam @ R.T
        geomid = np.zeros(dirs_world.shape[0], dtype=np.int32)
        dist = np.zeros(dirs_world.shape[0], dtype=np.float64)
        mujoco.mj_multiRay(self.model, self.data, np.asarray(C, float), np.ascontiguousarray(dirs_world, dtype=np.float64).ravel(), None, True,
                           self.cam_body, geomid, dist, None, dirs_world.shape[0], NO_CUTOFF)
        return geomid, dist, dirs_world


# ------------------------------------------------------------------ masks and tallies -----------------------------------------------------------------

def footprint_mark(scene, mask, px, py, half):
    """Marks the fine cells whose centres lie within the square of half-size `half` (per hit) around each hit (px, py)."""
    if px.size == 0:
        return
    K = int(math.ceil(float(half.max()) / CELL)) + 1
    offs = np.arange(-K, K + 1)
    i0 = np.floor((px - scene.x0) / CELL).astype(int)
    j0 = np.floor((py - scene.y0) / CELL).astype(int)
    I = i0[:, None, None] + offs[None, :, None]
    J = j0[:, None, None] + offs[None, None, :]
    I, J = np.broadcast_arrays(I, J)
    cx = scene.x0 + (I + 0.5) * CELL
    cy = scene.y0 + (J + 0.5) * CELL
    h = half[:, None, None]
    ok = ((np.abs(cx - px[:, None, None]) <= h) & (np.abs(cy - py[:, None, None]) <= h))
    ok |= ((I == i0[:, None, None]) & (J == j0[:, None, None]))
    ok &= (I >= 0) & (I < scene.NX) & (J >= 0) & (J < scene.NY)
    mask[I[ok], J[ok]] = True


def coarse_index(scene, px, py):
    i = np.floor((px - scene.x0) / COARSE).astype(int)
    j = np.floor((py - scene.y0) / COARSE).astype(int)
    ok = (i >= 0) & (i < scene.KX) & (j >= 0) & (j < scene.KY)
    return i, j, ok


class PoseOut:
    """Everything one base pose gives: fine coverage masks for the brief and the config tilt range, first-look numbers, reasons."""

    def __init__(self, scene):
        self.cov_brief = np.zeros((scene.NX, scene.NY), bool)
        self.cov_cfg = np.zeros((scene.NX, scene.NY), bool)
        self.tally = np.zeros((scene.KX, scene.KY, len(BLOCK_CLASSES)), np.int64)
        self.lens_brief = np.zeros(scene.KX * scene.KY, bool)
        self.lens_pan = np.zeros(scene.KX * scene.KY, bool)
        self.lens_tilt = np.zeros(scene.KX * scene.KY, bool)
        self.both_any_brief = False
        self.both_any_cfg = False
        self.first = {}


def in_range(v, rng):
    return rng[0] - 1e-9 <= v <= rng[1] + 1e-9


def sweep_base_pose(scene, out):
    """The neck sweep at the current base pose (already placed). Fills `out`."""
    cc = scene.coarse_centres
    for tilt in TILT_SWEEP:
        for pan in PAN_EXT:
            C, R = scene.set_neck(float(pan), float(tilt))
            inl = scene.in_lens(cc, C, R)
            brief_t = in_range(tilt, BRIEF_TILT)
            cfg_t = in_range(tilt, CONFIG_TILT)
            if abs(pan) > PAN_CAP + 1e-9:
                if brief_t:
                    out.lens_pan |= inl
                continue
            if brief_t:
                out.lens_brief |= inl
            else:
                out.lens_tilt |= inl
            if not (brief_t or cfg_t):
                continue                                   # no ray cast outside both tilt ranges (geometry flags only)
            geomid, dist, dirs = scene.cast(C, R)
            hit_cls = np.where(geomid >= 0, scene.geom_class[np.maximum(geomid, 0)], C_NONE)
            if pan == FIRST_LOOK_PAN and abs(tilt - FIRST_LOOK_TILT) < 1e-9:
                n_b = int((hit_cls == C_BEAKER).sum())
                n_h = int((hit_cls == C_HOT).sum())
                out.first = dict(n_beaker=n_b, n_hot=n_h, C=C, R=R)
            both = bool(((hit_cls == C_BEAKER).any()) and ((hit_cls == C_HOT).any()))
            if both:
                if brief_t:
                    out.both_any_brief = True
                if cfg_t:
                    out.both_any_cfg = True
            # bench-top hits: mark the footprint
            sel = hit_cls == C_BENCH
            if sel.any():
                P = C + dist[sel, None] * dirs[sel]
                half = dist[sel] * scene.ang_step / 2.0
                if brief_t:
                    footprint_mark(scene, out.cov_brief, P[:, 0], P[:, 1], half)
                if cfg_t:
                    footprint_mark(scene, out.cov_cfg, P[:, 0], P[:, 1], half)
            # blockers: where the ray would have met the bench top (plane z = bench top), by the blocker's class
            blk = np.isin(hit_cls, BLOCK_CLASSES)
            if blk.any() and brief_t:
                dz = dirs[blk, 2]
                ok = dz < -1e-9
                t = (scene.bench_top - C[2]) / np.where(ok, dz, -1.0)
                Pb = C + t[:, None] * dirs[blk]
                i, j, inside = coarse_index(scene, Pb[:, 0], Pb[:, 1])
                good = ok & inside & (t > 0)
                cls_b = hit_cls[blk]
                for c_idx, cls in enumerate(BLOCK_CLASSES):
                    sel_c = good & (cls_b == cls)
                    if sel_c.any():
                        np.add.at(out.tally[:, :, c_idx], (i[sel_c], j[sel_c]), 1)


def sight_lines(scene, C, R, objects):
    """For each object, the points along the camera-to-object line seen at this pose (in lens and no geom in front of the point).
    Returns (seen, total)."""
    pts = []
    for O in objects:
        t = np.linspace(0.05, 0.90, SAMPLES_PER_SIGHT)
        pts.append(C[None, :] + t[:, None] * (O[None, :] - C[None, :]))
    P = np.vstack(pts)
    D = P - C[None, :]
    L = np.linalg.norm(D, axis=1)
    dirs = D / L[:, None]
    inl = scene.in_lens(P, C, R)
    geomid = np.zeros(P.shape[0], dtype=np.int32)
    dist = np.zeros(P.shape[0], dtype=np.float64)
    mujoco.mj_multiRay(scene.model, scene.data, np.asarray(C, float), np.ascontiguousarray(dirs, dtype=np.float64).ravel(), None, True,
                       scene.cam_body, geomid, dist, None, P.shape[0], NO_CUTOFF)
    blocked = (geomid >= 0) & (dist < L - 2e-3)
    seen = inl & ~blocked
    return int(seen.sum()), int(seen.size)


def object_centres(scene, beaker_xy, hotplate_xy, hot_top):
    bc = np.array([beaker_xy[0], beaker_xy[1], scene.bench_top + OBJECT_CENTRE_UP_BEAKER])
    hc = np.array([hotplate_xy[0], hotplate_xy[1], 0.5 * (scene.bench_top + hot_top)])
    return bc, hc


def run_pose(scene, base, pedestal, beaker_xy, hotplate_xy, hot_top):
    """One base pose: placement, neck sweep, first-look numbers. Returns (PoseOut, first-look dict)."""
    scene.place(base, pedestal, beaker_xy, hotplate_xy)
    out = PoseOut(scene)
    sweep_base_pose(scene, out)
    # first look: the working pose (its camera), sight lines to the two objects
    C, R = scene.set_neck(FIRST_LOOK_PAN, FIRST_LOOK_TILT)
    bc, hc = object_centres(scene, beaker_xy, hotplate_xy, hot_top)
    seen, total = sight_lines(scene, C, R, [bc, hc])
    first = dict(out.first)
    first["sight_seen"] = seen
    first["sight_total"] = total
    first["both_first"] = bool(first.get("n_beaker", 0) > 0 and first.get("n_hot", 0) > 0)
    first.pop("C", None)
    first.pop("R", None)
    return out, first


# ------------------------------------------------------------------ the study ----------------------------------------------------------------------

def load_layouts():
    d = json.loads(LAYOUTS_FILE.read_text(encoding="utf-8"))
    return d["layouts"], d["geometry"]


def load_candidates(i):
    p = SHABBAT_DIR / f"layout_{i:02d}" / "search" / "candidates_list.json"
    d = json.loads(p.read_text(encoding="utf-8"))
    return d["candidates"]


def layout_check(i, layout):
    p = SHABBAT_DIR / f"layout_{i:02d}" / "result.json"
    if not p.exists():
        return None
    r = json.loads(p.read_text(encoding="utf-8"))
    lxy = r.get("layout_xy", {})
    ok = np.allclose(lxy.get("beaker", [0, 0]), layout["beaker_xy"], atol=1e-6) and np.allclose(lxy.get("hotplate", [0, 0]), layout["hotplate_xy"], atol=1e-6)
    return bool(ok)


def reasons_for(scene, union_brief, out_flags, tally):
    """Reason per coarse cell for the cells the union does not see (a coarse cell counts as seen when half its fine cells are seen)."""
    KX, KY = scene.KX, scene.KY
    k = int(round(COARSE / CELL))
    seen_frac = union_brief.reshape(KX, k, KY, k).mean(axis=(1, 3))
    seen = seen_frac >= 0.5
    lens_b, lens_p, lens_t = out_flags
    lens_b = lens_b.reshape(KX, KY)
    lens_p = lens_p.reshape(KX, KY)
    lens_t = lens_t.reshape(KX, KY)
    tot = tally.sum(axis=2)
    reasons = np.empty((KX, KY), dtype=object)
    for i in range(KX):
        for j in range(KY):
            if seen[i, j]:
                reasons[i, j] = "seen"
            elif lens_b[i, j]:
                if tot[i, j] > 0:
                    c = int(np.argmax(tally[i, j]))
                    reasons[i, j] = f"occluded_{BLOCK_NAMES[BLOCK_CLASSES[c]]}"
                else:
                    reasons[i, j] = "gap_ray_grid"
            elif lens_p[i, j] and lens_t[i, j]:
                reasons[i, j] = "pan_and_tilt_limit"
            elif lens_p[i, j]:
                reasons[i, j] = "pan_limit"
            elif lens_t[i, j]:
                reasons[i, j] = "tilt_limit"
            else:
                reasons[i, j] = "geometry"
    return seen_frac, reasons


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--layouts", type=str, default="all", help="'all' or comma list of layout indices")
    ap.add_argument("--max-cands", type=int, default=0, help="at most this many candidates per layout (0 = all); for timing only")
    ap.add_argument("--out", type=str, default=str(DEFAULT_OUT))
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    layouts, geometry = load_layouts()
    hot_top = float(geometry["hotplate_top_z_m"])
    idx = list(range(len(layouts))) if args.layouts == "all" else [int(x) for x in args.layouts.split(",")]

    t0 = time.time()
    scene = Scene()
    print(f"scene ready: ngeom {scene.model.ngeom}, robot geoms {scene.n_robot}, bench cells {scene.NX}x{scene.NY} (2 cm), "
          f"coarse {scene.KX}x{scene.KY} (10 cm), rays {scene.n_rays}, lens {scene.hfov_deg:.1f} x {2*math.degrees(math.atan(scene.tan_v)):.2f} deg, "
          f"beaker dz {scene.beaker_dz:.4f} m, bench top {scene.bench_top:.3f} m, load {time.time()-t0:.1f} s", flush=True)

    spawn_xy = (float(TASK_CFG["spawn_xy"][0]), float(TASK_CFG["spawn_xy"][1]), math.degrees(float(TASK_CFG["spawn_yaw"])))
    spawn_ped = float(TASK_CFG["pedestal_q"])
    rows = []
    layout_out = {}
    pooled_reason = {}
    pooled_seen = {"approach_union": 0, "cells": 0}
    all_t = time.time()
    for i in idx:
        L = layouts[i]
        b_xy, h_xy = L["beaker_xy"], L["hotplate_xy"]
        t_l = time.time()
        check = layout_check(i, L)
        cands = load_candidates(i)
        if args.max_cands:
            cands = cands[: args.max_cands]
        # spawn
        spawn_out, spawn_first = run_pose(scene, spawn_xy, spawn_ped, b_xy, h_xy, hot_top)
        spawn_cov_b = float(spawn_out.cov_brief.mean())
        spawn_cov_c = float(spawn_out.cov_cfg.mean())
        rows.append(dict(layout=i, kind="spawn", cand=-1, x=spawn_xy[0], y=spawn_xy[1], heading_deg=spawn_xy[2], pedestal_m=spawn_ped,
                         cov_brief=spawn_cov_b, cov_cfg=spawn_cov_c, both_first=int(spawn_first["both_first"]),
                         n_beaker_first=spawn_first.get("n_beaker", 0), n_hot_first=spawn_first.get("n_hot", 0),
                         sight_seen=spawn_first["sight_seen"], sight_total=spawn_first["sight_total"],
                         both_any_brief=int(spawn_out.both_any_brief)))
        # approach points
        union_b = np.zeros((scene.NX, scene.NY), bool)
        union_c = np.zeros((scene.NX, scene.NY), bool)
        tally = np.zeros((scene.KX, scene.KY, len(BLOCK_CLASSES)), np.int64)
        flags = [np.zeros(scene.KX * scene.KY, bool) for _ in range(3)]
        cov_b_list, cov_c_list = [], []
        n_both_first = 0
        for c in cands:
            base = (float(c["base_x"]), float(c["base_y"]), float(c["heading_deg"]))
            out, first = run_pose(scene, base, float(c["pedestal_m"]), b_xy, h_xy, hot_top)
            union_b |= out.cov_brief
            union_c |= out.cov_cfg
            tally += out.tally
            flags[0] |= out.lens_brief
            flags[1] |= out.lens_pan
            flags[2] |= out.lens_tilt
            cb, cc_ = float(out.cov_brief.mean()), float(out.cov_cfg.mean())
            cov_b_list.append(cb)
            cov_c_list.append(cc_)
            n_both_first += int(first["both_first"])
            rows.append(dict(layout=i, kind="approach", cand=int(c["number"]), x=base[0], y=base[1], heading_deg=base[2],
                             pedestal_m=float(c["pedestal_m"]), cov_brief=cb, cov_cfg=cc_, both_first=int(first["both_first"]),
                             n_beaker_first=first.get("n_beaker", 0), n_hot_first=first.get("n_hot", 0),
                             sight_seen=first["sight_seen"], sight_total=first["sight_total"], both_any_brief=int(out.both_any_brief)))
        seen_frac, reasons = reasons_for(scene, union_b, flags, tally)
        # reasons for the spawn (its own union) as well
        sp_seen, sp_reasons = reasons_for(scene, spawn_out.cov_brief, [spawn_out.lens_brief, spawn_out.lens_pan, spawn_out.lens_tilt], spawn_out.tally)
        counts = {}
        for r in reasons.ravel():
            counts[r] = counts.get(r, 0) + 1
            pooled_reason[r] = pooled_reason.get(r, 0) + 1
        pooled_seen["approach_union"] += int(union_b.sum())
        pooled_seen["cells"] += int(union_b.size)
        cov_b_arr = np.array(cov_b_list) if cov_b_list else np.array([0.0])
        cov_c_arr = np.array(cov_c_list) if cov_c_list else np.array([0.0])
        n_c = len(cands)
        sight = [r for r in rows if r["layout"] == i and r["kind"] == "approach"]
        s_seen = sum(r["sight_seen"] for r in sight)
        s_tot = sum(r["sight_total"] for r in sight)
        layout_out[str(i)] = dict(
            layout=i, layout_check_ok=check, beaker_xy=b_xy, hotplate_xy=h_xy, range=L.get("range"), n_candidates=n_c,
            spawn=dict(cov_brief=spawn_cov_b, cov_cfg=spawn_cov_c, both_first=bool(spawn_first["both_first"]),
                       sight_seen_frac=spawn_first["sight_seen"] / max(1, spawn_first["sight_total"]),
                       reason_counts=_count(sp_reasons)),
            approach=dict(cov_brief_mean=float(cov_b_arr.mean()), cov_brief_median=float(np.median(cov_b_arr)),
                          cov_brief_min=float(cov_b_arr.min()), cov_brief_max=float(cov_b_arr.max()),
                          cov_brief_union=float(union_b.mean()), cov_cfg_mean=float(cov_c_arr.mean()),
                          cov_cfg_union=float(union_c.mean()),
                          both_first_count=n_both_first, both_first_frac=n_both_first / max(1, n_c),
                          sight_seen_frac=s_seen / max(1, s_tot),
                          both_any_brief_frac=float(np.mean([r["both_any_brief"] for r in sight])) if sight else 0.0),
            coarse_seen_frac=float((seen_frac >= 0.5).mean()),
            reason_counts=counts,
            reason_map=[" ".join(REASON_CODE[reasons[a, b]] for a in range(scene.KX)) for b in range(scene.KY - 1, -1, -1)],
            seconds=round(time.time() - t_l, 1),
        )
        print(f"layout {i:2d}: spawn cov {spawn_cov_b*100:5.2f}% both_first {int(spawn_first['both_first'])} | approach n={n_c:3d} "
              f"cov mean {cov_b_arr.mean()*100:5.2f}% union {union_b.mean()*100:5.2f}% both_first {n_both_first:3d} "
              f"sight {s_seen/max(1,s_tot)*100:5.1f}% | {time.time()-t_l:6.1f} s (layout check {check})", flush=True)

    # ---- write (temp file, then rename)
    elapsed = time.time() - all_t
    summary = dict(
        lens=dict(hfov_deg=scene.hfov_deg, vfov_deg=float(robot_specs.EAGLE_FOVY_DEG), resolution=list(robot_specs.EAGLE_RESOLUTION), status="PROVISIONAL"),
        grids=dict(ray_grid=[NU, NV], fine_cell_m=CELL, coarse_cell_m=COARSE, pan_step_deg=15, tilt_step_deg=10,
                   pan_sweep=[float(v) for v in PAN_SWEEP], tilt_sweep_below_level=TILT_SWEEP, brief_tilt_below_level=BRIEF_TILT,
                   config_tilt_below_level=CONFIG_TILT, first_look=dict(pan=FIRST_LOOK_PAN, tilt_below_level=FIRST_LOOK_TILT),
                   samples_per_sight=SAMPLES_PER_SIGHT),
        seconds=round(elapsed, 1), layouts_run=idx, reason_pooled=pooled_reason,
        reason_text=REASON_TEXT,
    )
    _write_json(out_dir / "layouts.json", layout_out)
    _write_json(out_dir / "summary.json", summary)
    tmp = out_dir / "candidates.csv.tmp"
    with open(tmp, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, out_dir / "candidates.csv")
    print(f"done in {elapsed:.0f} s; wrote {out_dir}", flush=True)


def _count(reasons):
    out = {}
    for r in reasons.ravel():
        out[r] = out.get(r, 0) + 1
    return out


def _write_json(path, obj):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1, default=float), encoding="utf-8")
    os.replace(tmp, path)


if __name__ == "__main__":
    main()
