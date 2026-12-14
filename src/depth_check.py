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
    """The points of the measured depth that are not the robot's own body, in the BASE frame (base origin at the floor-level base height,
    x forward, y left, z up from the base origin), with their height above the floor (m). Returns (points (N, 3), heights (N,))."""
    keep = np.isfinite(depth) & ~np.asarray(self_mask, bool)
    pts_cam = dirs[keep] * depth[keep][:, None]
    pts = pts_cam @ np.asarray(cam_R, float).T + np.asarray(cam_pos, float)
    return pts, pts[:, 2] + float(base_z)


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
        self.width, self.height, self.fovy = width, height, float(lens["fovy"])
        self.dirs, self.rows, self.cols = pixel_rays(width, height, float(lens["fovy"]), int(self.s["stride_px"]))
        self.names = fixtures().exact_names()
        self.level_rad = math.radians(float(head.tilt_joint_from_below_level(0.0)))
        self.reads = 0                      # the measurements taken (renders), for the report
        self._cache = {}                    # the camera pose per pan (base frame), computed once
        self.last_checked = None            # NAV-76: (points in the checked volume, points the camera did not see) of the last upper-body check
        self.last_reason = None             # NAV-76: why the last upper-body check was not clear: "band point", "unseen" or None

    def _view(self, pan_rad, tilt_rad=None):
        """The camera's measurement at the neck angles (the stand-in's render), counted."""
        self.reads += 1
        tilt = self.level_rad if tilt_rad is None else float(tilt_rad)
        depth, self_mask = self.camera.measure(float(pan_rad), tilt)
        depth = np.where(np.asarray(depth, float) >= float(self.s["max_depth_m"]), np.nan, depth)    # no return beyond the range (the background)
        return depth, self_mask

    def _pose_for_pan(self, pan_rad):
        """The camera's position and axes (base frame, the base origin at the base's rest height) for a neck pan at level tilt. Cached per pan."""
        key = round(float(pan_rad), 9)
        if key not in self._cache:
            self._cache[key] = camera_pose(self.model, (0.0, 0.0, 0.0), (float(pan_rad), self.level_rad), self.base_z)
        return self._cache[key]

    def views(self, pans_deg):
        """The camera's measurement at each pan (level tilt), counted: a list of dicts with the pan (rad), the depth on the sampled grid (no
        return at or beyond the range is NaN) and the robot's own-body mask."""
        out = []
        for p in pans_deg:
            pan = math.radians(float(p))
            depth, mask = self._view(pan)
            out.append({"pan": pan, "depth": depth, "mask": mask})
        return out

    def _band_of(self, view):
        """The points of one view in the upper band (at least upper_band_low_m above the floor), in the BASE frame, own body removed."""
        pos, R = self._pose_for_pan(view["pan"])
        pts, heights = upper_points(view["depth"], view["mask"], self.dirs, pos, R, self.base_z)
        return band_points(pts, heights, float(self.s["upper_band_low_m"]))

    def band_points(self, pan_rad):
        """The measured points of the upper band at one neck pan (level tilt), in the BASE frame. The camera pose is the robot model's, at the base origin."""
        depth, mask = self._view(float(pan_rad))
        return self._band_of({"pan": float(pan_rad), "depth": depth, "mask": mask})

    def sweep_points(self, pans_deg):
        """The band points of every pan in pans_deg, stacked (base frame)."""
        out = [self._band_of(v) for v in self.views(pans_deg)]
        return np.vstack(out) if out else np.zeros((0, 3))

    def checked_grid(self, kind, radius_m=None, inner_m=0.0, x_lo=None, x_hi=None, half_width=None, footprint=None):
        """NAV-76 / NAV-77: the points of the checked volume (base frame): a grid every area_step_m in x and y over the area, at every
        z_step_m from the band's floor (upper_band_low_m) up to the camera's height (the top of the robot; the camera sees nothing above it).
        kind "circle": the disc of radius_m, minus the robot's own sweep (radius below inner_m). kind "strip": x_lo < x <= x_hi, |y| <= half_width,
        minus the robot's own footprint (|x| < footprint[0] and |y| < footprint[1]) when given. Returns an (N, 3) array."""
        step = float(self.s["area_step_m"])
        if kind == "circle":
            g = np.arange(-float(radius_m) + step / 2, float(radius_m), step)
            X, Y = np.meshgrid(g, g)
            X, Y = X.ravel(), Y.ravel()
            rr = np.hypot(X, Y)
            keep = (rr <= float(radius_m)) & (rr >= float(inner_m))
        else:
            xs = np.arange(float(x_lo) + step / 2, float(x_hi), step)
            ys = np.arange(-float(half_width) + step / 2, float(half_width), step)
            X, Y = np.meshgrid(xs, ys)
            X, Y = X.ravel(), Y.ravel()
            keep = (X > float(x_lo)) & (X <= float(x_hi)) & (np.abs(Y) <= float(half_width))
            if footprint is not None:
                keep &= ~((np.abs(X) < float(footprint[0])) & (np.abs(Y) < float(footprint[1])))
        xy = np.stack([X[keep], Y[keep]], axis=1)
        pos, _ = self._pose_for_pan(0.0)
        zs = np.arange(float(self.s["upper_band_low_m"]) - self.base_z, float(pos[2]) + 1e-9, float(self.s["area_z_step_m"]))
        if xy.shape[0] == 0 or zs.size == 0:
            return np.zeros((0, 3))
        return np.hstack([np.repeat(xy, zs.size, axis=0), np.tile(zs, xy.shape[0])[:, None]])

    def _seen_empty(self, pts, view):
        """NAV-78: which points the view sees as EMPTY space: the point's pixel is in the image, not the robot's own body, the ray reaches the point
        (no return nearer than the point less seen_tol_m) and the point is within the range. A pixel with no return within the range is empty
        space (the ray passes the point). Returns a boolean array."""
        pos, R = self._pose_for_pan(view["pan"])
        c = (np.asarray(pts, float) - pos) @ R                       # the points in the camera's axes (x right, y up, z = -depth)
        r = -c[:, 2]
        f = 0.5 * float(self.height) / math.tan(math.radians(self.fovy) / 2.0)
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.width / 2.0 + f * c[:, 0] / r
            v = self.height / 2.0 - f * c[:, 1] / r
        maxd = float(self.s["max_depth_m"])
        inside = (r > 0.0) & (r <= maxd) & (u >= 0.0) & (u < self.width) & (v >= 0.0) & (v < self.height)
        stride = int(self.s["stride_px"])
        rows_n, cols_n = view["depth"].shape
        row = np.clip(np.round((np.where(inside, v, 0.5) - 0.5) / stride).astype(int), 0, rows_n - 1)
        col = np.clip(np.round((np.where(inside, u, 0.5) - 0.5) / stride).astype(int), 0, cols_n - 1)
        dm = np.asarray(view["depth"], float)
        dm = np.where(np.isfinite(dm), dm, np.inf)
        return inside & ~np.asarray(view["mask"], bool)[row, col] & (dm[row, col] >= r - float(self.s["seen_tol_m"]))

    def unseen_count(self, pts, views):
        """NAV-76: how many of the points no view sees as empty space (outside the views' fields, behind the neck's reach, hidden by a nearer
        return or by the robot's own body, or beyond the range)."""
        seen = np.zeros(pts.shape[0], bool)
        for v in views:
            seen |= self._seen_empty(pts, v)
        return int(np.count_nonzero(~seen))

    def circle_blocked(self, radius_m, pans_deg=None, inner_m=0.0):
        """The upper-body check over a circle: True when a band point lies within radius_m of the base origin in any sweep pan, or (NAV-76,
        unseen_counts_as_blocked) when any point of the checked circle volume is not seen by the sweep. Returns (blocked, nearest band point
        xy distance m or None). inner_m: the robot's own sweep radius, not checked."""
        views = self.views(self.s["upper_check_pans_deg"] if pans_deg is None else pans_deg)
        pts = np.vstack([self._band_of(v) for v in views]) if views else np.zeros((0, 3))
        blocked, nearest = blocked_in_circle(pts, radius_m)
        self.last_checked, self.last_reason = None, ("band point" if blocked else None)
        if bool(self.s["unseen_counts_as_blocked"]):
            grid = self.checked_grid("circle", radius_m=radius_m, inner_m=inner_m)
            unseen = self.unseen_count(grid, views)
            self.last_checked = (int(grid.shape[0]), unseen)
            if unseen > 0 and not blocked:
                self.last_reason = "unseen"
            blocked = blocked or unseen > 0
        return bool(blocked), nearest

    def forward_blocked(self, x_lo, x_hi, half_width, footprint=None):
        """The upper-body check over the forward strip (neck at pan 0): True when a band point lies in it, or (NAV-76) when any point of the checked
        strip is not seen. Returns (blocked, band point count in the strip). footprint: the robot's own (half length, half width), not checked."""
        views = self.views([0.0])
        pts = self._band_of(views[0])
        blocked, count = blocked_in_corridor(pts, x_lo, x_hi, half_width)
        self.last_checked, self.last_reason = None, ("band point" if blocked else None)
        if bool(self.s["unseen_counts_as_blocked"]):
            grid = self.checked_grid("strip", x_lo=x_lo, x_hi=x_hi, half_width=half_width, footprint=footprint)
            unseen = self.unseen_count(grid, views)
            self.last_checked = (int(grid.shape[0]), unseen)
            if unseen > 0 and not blocked:
                self.last_reason = "unseen"
            blocked = blocked or unseen > 0
        return bool(blocked), count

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
