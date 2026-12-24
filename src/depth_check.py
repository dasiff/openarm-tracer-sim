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
from src.localization_map import robot_body_ids
from src.robot_helpers import arm_ids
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


GEOM_PLANE, GEOM_MESH, GEOM_BOX = 0, 7, 6
ARM_SIDES = ("left", "right")
EMPTY, UNSEEN, HIDDEN, OUTSIDE = 0, 1, 2, 3     # NAV-117: a point's class in one view (the lowest class over the views is kept)


def upper_body_points(model, base_z, sample_m):
    """NAV-115/116: the points of the upper body that turn and move with the base: every robot geom below each arm's first joint body (both arms
    and the grippers), at the HOME pose, in the base frame (the base origin is the turning centre; z is the height above the floor). Boxes are
    sampled every sample_m, meshes by their vertices, other shapes by their centre; then one point per sample_m cube (its centre). Built from a
    private copy of the model (no running simulation)."""
    d = mujoco.MjData(model)
    adr = model.joint("base_float").qposadr[0]
    d.qpos[adr:adr + 7] = [0.0, 0.0, float(base_z), 1.0, 0.0, 0.0, 0.0]
    d.qpos[model.joint("pedestal_joint").qposadr[0]] = float(TASK_CFG["pedestal_q"])
    for side, home in (("left", TASK_CFG["home_q_left"]), ("right", TASK_CFG["home_q_right"])):
        ids = arm_ids(model, side)
        for i, q in enumerate(home):
            d.qpos[ids["qadr"][i]] = q
    mujoco.mj_forward(model, d)
    roots = {int(model.jnt_bodyid[arm_ids(model, side)["jnt"][0]]) for side in ARM_SIDES}

    def under_arm(b):
        while b > 0:
            if b in roots:
                return True
            b = int(model.body_parentid[b])
        return False

    robot = set(robot_body_ids(model))
    out = []
    for g in range(model.ngeom):
        b = int(model.geom_bodyid[g])
        if b not in robot or not under_arm(b):
            continue
        gt = int(model.geom_type[g])
        if gt == GEOM_PLANE:
            continue
        rot = d.geom_xmat[g].reshape(3, 3)
        if gt == GEOM_MESH:
            mid = int(model.geom_dataid[g])
            va, vn = int(model.mesh_vertadr[mid]), int(model.mesh_vertnum[mid])
            out.append(d.geom_xpos[g] + model.mesh_vert[va:va + vn] @ rot.T)
        elif gt == GEOM_BOX:
            half = np.asarray(model.geom_size[g], float)
            axes = [np.arange(-h, h + 1e-9, float(sample_m)) for h in half]
            local = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
            out.append(d.geom_xpos[g] + local @ rot.T)
        else:
            out.append(d.geom_xpos[g][None, :])
    pts = np.vstack(out)
    # one point per sample_m cube: the arm's meshes are dense, and the sweep is checked per point (the cubes keep the count small)
    cells = np.unique(np.floor(pts / float(sample_m)).astype(np.int64), axis=0)
    return (cells + 0.5) * float(sample_m)


def turned(pts, angle_rad):
    """The points turned about the base origin (z unchanged), by angle_rad (positive = counter-clockwise, as the turn command)."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    x, y = pts[:, 0], pts[:, 1]
    return np.stack([c * x - s * y, s * x + c * y, pts[:, 2]], axis=1)


def swept_by_turn(pts, angle_rad):
    """The points the arms cover when the base turns in place from its current heading by angle_rad (signed): the points turned through the
    angle in steps of 2 degrees, the start excluded (the arms' current place is their own body, not a move)."""
    n = max(1, int(math.ceil(abs(float(angle_rad)) / math.radians(2.0))))
    return np.vstack([turned(pts, float(angle_rad) * k / n) for k in range(1, n + 1)])


def swept_by_drive(pts, length_m, sample_m):
    """The points the arms cover when the base drives straight ahead by length_m: the points moved forward in steps of sample_m, start excluded."""
    n = max(1, int(math.ceil(float(length_m) / float(sample_m))))
    return np.vstack([pts + np.array([float(length_m) * k / n, 0.0, 0.0]) for k in range(1, n + 1)])


class DepthChecker:
    """The depth check on the neck camera. Built once per robot (the model, the camera stand-in and the base's rest height).

    The camera stand-in is any object with measure(pan_rad, tilt_rad) -> (depth, self_mask), both already on the sampled grid (see sample_grid):
    the depth of the robot's camera at the commanded neck angles (planar, m; NaN or inf where nothing is seen) and the boolean mask of the robot's
    own body. The camera's pixel rays and the pinhole model come from the lens spec (robot_specs.CAMERA_SPECS "eagle_cam").

    NAV-115 to NAV-117 (item 3g follow-up): the checks are made only at a stop (the robot calls begin_look() at each stop, and the views of that look
    are rendered once). The band check (NAV-70) looks at the points above the scan plane in the clear circle or the strip. The unseen check looks
    only at the points the arms cover in the planned move (turn_sweep, drive_sweep): such a point blocks when no view sees it as empty space.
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
        self.upper = upper_body_points(model, self.base_z, float(self.s["sweep_sample_m"]))
        self.upper = self.upper[self.upper[:, 2] >= float(self.s["upper_band_low_m"])]    # the lidar covers the floor-level slice below the band
        self._poses = {}
        self._views = {}
        self.last_sweep = None              # (checked, unseen, hidden) of the last sweep check

    def begin_look(self):
        """A stop: the views of this look are rendered once (a view is reused by the band check and the sweep check of the same stop)."""
        self._views = {}

    def _pose(self, pan_rad, tilt_rad):
        """The camera's position and axes (base frame, base origin at the rest height) for a pan and a tilt (joint angles, rad). Cached."""
        key = (round(float(pan_rad), 9), round(float(tilt_rad), 9))
        if key not in self._poses:
            self._poses[key] = camera_pose(self.model, (0.0, 0.0, 0.0), (float(pan_rad), float(tilt_rad)), self.base_z)
        return self._poses[key]

    def views(self, pans_deg, tilt_below_level_deg=0.0):
        """The camera's measurement at each pan, at one tilt (degrees below level), at this stop. Each is a dict with the pan and tilt (rad, joint
        angles), the depth on the sampled grid (no return at or beyond the range is NaN) and the robot's own-body mask. Counted once per look."""
        return self.views_at([(p, tilt_below_level_deg) for p in pans_deg])

    def views_at(self, poses_deg):
        """The same for (pan, tilt below level) pairs in degrees. Each pose is rendered once per look."""
        out = []
        for p, below in poses_deg:
            key = (round(float(p), 6), round(float(below), 6))
            if key not in self._views:
                pan = math.radians(float(p))
                tilt = math.radians(float(head.tilt_joint_from_below_level(float(below))))
                self.reads += 1
                depth, mask = self.camera.measure(pan, tilt)
                depth = np.where(np.asarray(depth, float) >= float(self.s["max_depth_m"]), np.nan, depth)
                self._views[key] = {"pan": pan, "tilt": tilt, "depth": depth, "mask": np.asarray(mask, bool)}
            out.append(self._views[key])
        return out

    def _band_of(self, view):
        """The points of one view in the upper band (at least upper_band_low_m above the floor), in the BASE frame, own body removed."""
        pos, R = self._pose(view["pan"], view["tilt"])
        pts, heights = upper_points(view["depth"], view["mask"], self.dirs, pos, R, self.base_z)
        return band_points(pts, heights, float(self.s["upper_band_low_m"]))

    def circle_blocked(self, radius_m):
        """The NAV-70 band check over the clear circle (neck pans upper_check_pans_deg, level tilt): True when a band point lies within radius_m of
        the base origin. Returns (blocked, nearest xy distance m or None)."""
        views = self.views(self.s["upper_check_pans_deg"], 0.0)
        pts = np.vstack([self._band_of(v) for v in views])
        return blocked_in_circle(pts, radius_m)

    def forward_blocked(self, x_lo, x_hi, half_width):
        """The NAV-70 band check over the forward strip (neck at pan 0, level): True when a band point lies in it. Returns (blocked, count)."""
        views = self.views([0.0], 0.0)
        return blocked_in_corridor(self._band_of(views[0]), x_lo, x_hi, half_width)

    def _classify(self, pts, view):
        """NAV-117: the class of each point in one view at this stop: EMPTY (the point's pixel is in the image and in range, and the nearest return
        is at or beyond the point less seen_tol_m: the ray reaches the point, so the point is seen as empty space), HIDDEN (a nearer return of the
        robot's own body: the point is behind the robot's own arm, so this view cannot check it), UNSEEN (a nearer return that is not the robot's
        own body: something else is in front) or OUTSIDE (not in this view's image or range: this view does not reach the point)."""
        pos, R = self._pose(view["pan"], view["tilt"])
        c = (np.asarray(pts, float) - pos) @ R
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
        nearest = dm[row, col]
        tol = float(self.s["seen_tol_m"])
        # the robot's own body counts within own_neighbour_px pixels: the depth and own-body samples can differ at the robot's edge
        k = int(self.s["own_neighbour_px"])
        own_near = np.zeros(r.shape, dtype=bool)
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                own_near |= view["mask"][np.clip(row + dr, 0, rows_n - 1), np.clip(col + dc, 0, cols_n - 1)]
        code = np.full(r.shape, OUTSIDE, dtype=int)
        code[inside & (nearest < r - tol)] = UNSEEN
        code[inside & (nearest < r - tol) & own_near] = HIDDEN
        code[inside & (nearest >= r - tol)] = EMPTY
        return code

    def sweep_check(self, pts):
        """NAV-115: the unseen check of the points the arms cover in the planned move. Each point gets the lowest class over the sweep views (the
        (pan, tilt) poses of sweep_views_deg, all inside the neck clamp table). The lowest class wins: a point seen as empty in any view is checked;
        a point occluded by something other than the robot's own body in a view that reaches it is unseen; a point that no view reaches is unseen;
        a point only hidden by the robot's own body is the arm's own place and is not checked. Blocked when any point is unseen. Returns a dict:
        blocked, checked, unseen (includes outside), hidden, outside."""
        views = self.views_at(self.s["sweep_views_deg"])
        code = np.full(pts.shape[0], OUTSIDE, dtype=int)
        for v in views:
            code = np.minimum(code, self._classify(pts, v))
        outside = int(np.count_nonzero(code == OUTSIDE))     # in no view's image: not seen by any view, so unseen
        unseen = int(np.count_nonzero(code == UNSEEN)) + outside
        hidden = int(np.count_nonzero(code == HIDDEN))
        self.last_sweep = (int(pts.shape[0]) - hidden, unseen, hidden)
        blocked = bool(self.s["sweep_unseen_counts_as_blocked"]) and unseen > 0
        return {"blocked": blocked, "checked": int(pts.shape[0]) - hidden, "unseen": unseen, "hidden": hidden, "outside": outside}

    def turn_sweep(self, angle_rad):
        """NAV-115: the unseen check of the arms' sweep over a planned turn in place (signed angle, rad) from this stop."""
        return self.sweep_check(swept_by_turn(self.upper, float(angle_rad)))

    def drive_sweep(self, length_m):
        """NAV-115: the unseen check of the arms' sweep over a planned straight drive of length_m from this stop."""
        return self.sweep_check(swept_by_drive(self.upper, float(length_m), float(self.s["sweep_sample_m"])))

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
        view = self.views([aim], 0.0)[0]
        share, n, hits = agreement(expected, view["depth"], view["mask"], float(self.s["confirm_tol_m"]), float(self.s["confirm_occlusion_m"]))
        passed = share is not None and n >= int(self.s["confirm_min_samples"]) and share >= float(self.s["confirm_share"])
        return {"passed": bool(passed), "share": None if share is None else round(share, 4), "comparable": n, "expected_hits": hits,
                "aim_pan_deg": aim, "aim_jumps": scores, "tol_m": float(self.s["confirm_tol_m"]),
                "occlusion_m": float(self.s["confirm_occlusion_m"]), "share_needed": float(self.s["confirm_share"])}
