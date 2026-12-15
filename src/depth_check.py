"""Depth check for the lost state (navigation item 3g; decision rows NAV-70 to NAV-79; every number PROVISIONAL).

Two uses, both on the neck camera (the eagle camera on the pan-tilt neck, src/head.py):

1. UPPER-BODY CHECK before a move while lost. The lidar sees one slice near the floor (the scan plane, about 0.22 m up), so it does not see
   a bench top or anything else above it. The camera's depth image does: every pixel that is not the robot's own body gives a point, and the
   points in the band above the scan plane that lie within the clear circle (or in the forward strip or the retry corridor) block the move.
   The neck can pan -90 to +90 degrees and tilt only downwards (src/robot_specs.py HEAD_CFG), so the check sees the sectors the neck reaches
   and the band below the camera's own height. Not seen: the sector behind the neck's reach, and anything above the camera. Those are
   recorded as a limit (see the report), and the lidar still blocks the moves into bench legs.

2. CAMERA CONFIRMATION before the robot declares itself confident (NAV-71 to NAV-73). The depth image the camera should see from the
   BELIEVED pose is drawn from the lab map's fixtures only (FixtureMap.exact: the boxes as the scene defines them; loose furniture is not in
   the map). It is compared with the MEASURED depth image pixel by pixel. Most pixels must agree (share and tolerance PROVISIONAL). The neck
   is aimed at the candidate pan whose expected image has the most depth structure in view (the most depth jumps).

Doors (what this module may read):
  * the ROBOT MODEL: the camera pose through the robot kinematics (head.camera_state style, on a scratch copy of the model with the base at the
    pose given); the base's rest height;
  * the MAP: FixtureMap.exact (the 23 fixture boxes);
  * the MEASURED depth: passed in by the caller. In the simulator the caller renders the robot's camera (a stand-in, labelled in the study);
    nothing here reads the simulator's object state.
Planar depth convention: the depth is the distance along the camera's optical axis (MuJoCo's depth buffer), so a pixel's ray is
(x, y, -1) in camera coordinates scaled by the depth.
"""

import math

import mujoco
import numpy as np

from src import head, robot_specs
from src.fixture_map import fixtures
from src.task_config import TASK_CFG

DC = robot_specs.DEPTH_CHECK_SPECS


def pixel_rays(width, height, fovy_deg, stride):
    """The camera-frame ray of each sampled pixel centre (x right, y up, z = -1 for the optical axis), shape (rows, cols, 3), and the sampled
    row and column indices. The pinhole model of src/perception/locator.py and src/perception/camera_frames.py (focal length from fovy)."""
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    rows = np.arange(0, int(height), int(stride))
    cols = np.arange(0, int(width), int(stride))
    u = cols[None, :] + 0.5
    v = rows[:, None] + 0.5
    x = np.broadcast_to((u - width / 2.0) / f, (rows.size, cols.size))
    y = np.broadcast_to(-(v - height / 2.0) / f, (rows.size, cols.size))
    dirs = np.stack([x, y, -np.ones_like(x)], axis=-1)
    return dirs, rows, cols


def camera_pose(model, base_pose, readings, base_z):
    """The eagle camera's position (m) and axes (3x3) for a base at base_pose (x, y, heading) and the head at readings (pan, tilt, rad), through
    the robot model: a scratch copy of the kinematics with the base set, the pedestal at its task height and the head at the encoder readings.
    The arms do not move the camera. Only the model is read, never a running state."""
    d = mujoco.MjData(model)
    x, y, h = (float(v) for v in base_pose)
    adr = model.joint("base_float").qposadr[0]
    d.qpos[adr:adr + 3] = [x, y, float(base_z)]
    d.qpos[adr + 3:adr + 7] = [math.cos(h / 2.0), 0.0, 0.0, math.sin(h / 2.0)]
    d.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])
    pan, tilt, _, _ = head.head_ids(model)
    d.qpos[int(model.jnt_qposadr[pan])] = float(readings[0])
    d.qpos[int(model.jnt_qposadr[tilt])] = float(readings[1])
    mujoco.mj_forward(model, d)
    c = model.camera("eagle_cam").id
    return d.cam_xpos[c].copy(), d.cam_xmat[c].reshape(3, 3).copy()


def expected_depth(names, cam_pos, cam_R, dirs):
    """The planar depth image the camera should see from this camera pose, drawn from the named fixtures only (FixtureMap.exact: boxes as the scene
    defines them). inf where no fixture is hit. Map data only."""
    fm = fixtures()
    o = np.asarray(cam_pos, float)
    dw = dirs @ np.asarray(cam_R, float).T                      # world ray directions (rows, cols, 3), unnormalised: depth = ray parameter
    flat = dw.reshape(-1, 3)
    best = np.full(flat.shape[0], np.inf)
    for name in names:
        e = fm.exact(name)
        if e["type"] != "box":
            continue
        rb, half = e["rot"], e["size"]
        ob = rb.T @ (o - e["pos"])
        db = flat @ rb
        db = np.where(np.abs(db) < 1e-12, np.where(db < 0, -1e-12, 1e-12), db)
        t1 = (-half - ob) / db
        t2 = (half - ob) / db
        tmin = np.max(np.minimum(t1, t2), axis=1)
        tmax = np.min(np.maximum(t1, t2), axis=1)
        hit = (tmax >= tmin) & (tmin > 0.0)
        best = np.where(hit & (tmin < best), tmin, best)
    return best.reshape(dw.shape[:2])


def depth_jumps(depth, jump_m):
    """The number of neighbouring sample pairs (across and down the image) whose finite depths differ by more than jump_m. A simple measure of how
    much depth structure (edges between fixtures and between fixtures and the background) a view holds."""
    d = np.asarray(depth, float)
    count = 0
    for a, b in ((d[:, 1:], d[:, :-1]), (d[1:, :], d[:-1, :])):
        both = np.isfinite(a) & np.isfinite(b)
        count += int(np.count_nonzero(both & (np.abs(a - b) > jump_m)))
    return count


def agreement(expected, measured, self_mask, tol_m, occlusion_m):
    """The share of the comparable samples whose measured and expected depths agree within tol_m. Comparable: the expected depth is a fixture hit,
    the measured depth is finite, the sample is not the robot's own body, and the measured depth is not nearer than the map predicts by more than
    occlusion_m (a nearer surface is an object in front of the fixture, such as loose furniture; the map does not hold it, so it is not compared).
    Returns (share or None, comparable count, expected-hit count)."""
    e = np.asarray(expected, float)
    m = np.asarray(measured, float)
    hits = np.isfinite(e)
    comparable = hits & np.isfinite(m) & ~np.asarray(self_mask, bool) & (m >= e - float(occlusion_m))
    n = int(np.count_nonzero(comparable))
    if n == 0:
        return None, 0, int(np.count_nonzero(hits))
    agree = np.count_nonzero(comparable & (np.abs(e - m) <= float(tol_m)))
    return float(agree) / n, n, int(np.count_nonzero(hits))


def upper_points(depth, self_mask, dirs, cam_pos, cam_R, base_z):
    """The points of the measured depth that are not the robot's own body, in the frame of cam_pos/cam_R (camera_pose places the base at
    base_z above the floor, so with base pose (0, 0, 0) this is the base frame in x, y and the world in z: z is already the height above
    the floor). Returns (points (N, 3), heights above the floor (N,)). base_z is kept for the call signature and not added again: adding it
    counted the base height twice and started the band at about 0.10 m instead of upper_band_low_m (found by the 3g follow-up study, report 20261214_2337_3g_followup_study.md)."""
    keep = np.isfinite(depth) & ~np.asarray(self_mask, bool)
    pts_cam = dirs[keep] * depth[keep][:, None]
    pts = pts_cam @ np.asarray(cam_R, float).T + np.asarray(cam_pos, float)
    return pts, pts[:, 2].copy()


def band_points(pts, heights, low_m):
    """The points at least low_m above the floor (the lidar's scan plane is the band below). The camera sees nothing above its own height, so no
    top limit is needed."""
    return pts[heights >= float(low_m)]


def blocked_in_circle(pts, radius_m):
    """True when a band point lies within radius_m of the base origin (xy). Returns (blocked, nearest xy distance m or None)."""
    if pts.shape[0] == 0:
        return False, None
    r = np.hypot(pts[:, 0], pts[:, 1])
    nearest = float(np.min(r))
    return bool(nearest <= float(radius_m)), nearest


def blocked_in_corridor(pts, x_lo, x_hi, half_width):
    """True when a band point lies in the strip x_lo < x <= x_hi (forward of the base origin) and |y| <= half_width. Returns (blocked, count)."""
    sel = (pts[:, 0] > float(x_lo)) & (pts[:, 0] <= float(x_hi)) & (np.abs(pts[:, 1]) <= float(half_width))
    return bool(np.any(sel)), int(np.count_nonzero(sel))


def sample_grid(full, stride):
    """The sampled pixels of a full-resolution image: rows and columns every stride, as pixel_rays samples them."""
    return np.asarray(full)[::int(stride), ::int(stride)]


class DepthChecker:
    """The depth check on the neck camera. Built once per robot (the model, the camera stand-in and the base's rest height).

    The camera stand-in is any object with measure(pan_rad, tilt_rad) -> (depth, self_mask), both already on the sampled grid (see sample_grid):
    the depth of
    the robot's camera at the commanded neck angles (planar, m; NaN or inf where nothing is seen) and the boolean mask of the robot's own body.
    The camera's pixel rays and the pinhole model come from the lens spec (robot_specs.CAMERA_SPECS "eagle_cam").
    """

    def __init__(self, model, camera, base_z, specs=None):
        self.model, self.camera, self.base_z = model, camera, float(base_z)
        self.s = dict(DC if specs is None else specs)
        lens = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == "eagle_cam")
        width, height = (int(v) for v in lens["resolution"])
        self.dirs, self.rows, self.cols = pixel_rays(width, height, float(lens["fovy"]), int(self.s["stride_px"]))
        self.names = fixtures().exact_names()
        self.level_rad = math.radians(float(head.tilt_joint_from_below_level(0.0)))
        self.reads = 0                      # the measurements taken (renders), for the report

    def _view(self, pan_rad, tilt_rad=None):
        """The camera's measurement at the neck angles (the stand-in's render), counted."""
        self.reads += 1
        tilt = self.level_rad if tilt_rad is None else float(tilt_rad)
        depth, self_mask = self.camera.measure(float(pan_rad), tilt)
        depth = np.where(np.asarray(depth, float) >= float(self.s["max_depth_m"]), np.nan, depth)    # no return beyond the range (the background)
        return depth, self_mask

    def band_points(self, pan_rad):
        """The measured points of the upper band (at least upper_band_low_m above the floor), in the BASE frame, at one neck pan (level tilt),
        with the robot's own body removed. The camera pose is the robot model's, at the base origin (the base frame)."""
        depth, self_mask = self._view(pan_rad)
        pos, R = camera_pose(self.model, (0.0, 0.0, 0.0), (float(pan_rad), self.level_rad), self.base_z)
        pts, heights = upper_points(depth, self_mask, self.dirs, pos, R, self.base_z)
        return band_points(pts, heights, float(self.s["upper_band_low_m"]))

    def sweep_points(self, pans_deg):
        """The band points of every pan in pans_deg, stacked (base frame)."""
        out = [self.band_points(math.radians(p)) for p in pans_deg]
        return np.vstack(out) if out else np.zeros((0, 3))

    def circle_blocked(self, radius_m, pans_deg=None):
        """The upper-body check over a circle: True when a band point lies within radius_m of the base origin in any sweep pan. Returns
        (blocked, nearest xy distance m or None)."""
        pts = self.sweep_points(self.s["upper_check_pans_deg"] if pans_deg is None else pans_deg)
        return blocked_in_circle(pts, radius_m)

    def forward_blocked(self, x_lo, x_hi, half_width):
        """The upper-body check over the forward strip (neck at pan 0): True when a band point lies in it. Returns (blocked, count)."""
        return blocked_in_corridor(self.band_points(0.0), x_lo, x_hi, half_width)

    def confirm(self, believed_pose):
        """The camera confirmation at the BELIEVED pose (x, y, heading): the neck is aimed at the candidate pan with the most depth structure in
        the map's view, the measured depth is compared with the expected depth drawn from the fixtures. Returns a dict: passed, share, comparable
        samples, expected hits, aim pan (deg), the depth jumps of each candidate pan, and the tolerance and share used."""
        pans = [float(p) for p in self.s["aim_pans_deg"]]
        scores = []
        for p in pans:
            pos, R = camera_pose(self.model, believed_pose, (math.radians(p), self.level_rad), self.base_z)
            scores.append(depth_jumps(expected_depth(self.names, pos, R, self.dirs), float(self.s["aim_jump_m"])))
        aim = pans[int(np.argmax(scores))]
        pos, R = camera_pose(self.model, believed_pose, (math.radians(aim), self.level_rad), self.base_z)
        expected = expected_depth(self.names, pos, R, self.dirs)
        depth, self_mask = self._view(math.radians(aim))
        share, n, hits = agreement(expected, depth, self_mask, float(self.s["confirm_tol_m"]), float(self.s["confirm_occlusion_m"]))
        passed = share is not None and n >= int(self.s["confirm_min_samples"]) and share >= float(self.s["confirm_share"])
        return {"passed": bool(passed), "share": None if share is None else round(share, 4), "comparable": n, "expected_hits": hits,
                "aim_pan_deg": aim, "aim_jumps": scores, "tol_m": float(self.s["confirm_tol_m"]),
                "occlusion_m": float(self.s["confirm_occlusion_m"]), "share_needed": float(self.s["confirm_share"])}
