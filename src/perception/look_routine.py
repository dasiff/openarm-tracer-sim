"""The look routine at run time (Step 2e-2, David, Dec 20; rows M960 to M969; PROVISIONAL, sim not run). Pure numpy: no simulator.

A look is one camera frame aimed (pan and tilt, the neck) at the uncertainty zone of one object, with depth on. What it sees decides the look
(src/perception/look_result.py judge_look / apply_look, rows M948 to M953). Everything here reads SENSOR data only: the depth image, the robot's
own-body mask of that image (the sensor stand-in, labelled in src/perception/camera_frames.py), the detector's sightings and the world model's
own estimate of the object. Nothing reads the simulator's object state (the no-peek rule, experiments/perception_no_peek_test.py).

The zone (row M960): the estimate plus or minus zone_sd_mult standard deviations, horizontally, plus the object's base footprint (a square
covering both; its four corners are added exactly). It is checked on a grid of points (zone_step_m, row M961) on the surface at the estimate's height.

A zone point is WITH DEPTH when its pixel is in the image, the depth there is a finite positive number, and the surface seen there is not further
away than the point (something in front of it may hide it; a farther reading is a hole). It is BARE when the seen surface is the bench plane at that
point, within depth_tol_m (row M962); otherwise it is SHADOWED (something stands in front of it). A shadowed point is ROBOT when the robot's own
body is at its pixel: the arm blocks the view.

A look is CLEAR (row M950 rule, with look_is_clear of row M951) when: every zone point is with depth, no zone point is robot, the viewing angle
above the surface is at least min_view_angle_deg, and either the detector found the object on the spot (its body may shadow its own footprint)
or every zone point is bare. A look that is not clear changes nothing; a look blocked by the arm asks for the arm to go to its safe pose (row M965).

The aim (row M963): the neck's pan and tilt come from the camera's believed position (the pivot is approximated by the camera, not the neck's
real pan axis) and the believed base yaw. The aim is checked against the neck's limits through the existing HeadController. A poor aim gives a
partial look, which changes nothing: the zone check is the judge, not the aim.

Public:
  zone_points(est, sigma_m, half_m) -> (N, 3)
  project(points, cam_pos, cam_R, fovy_deg, width, height) -> (u, v, along, inside)
  read_zone(points, cam_pos, cam_R, fovy_deg, width, height, depth, robot_mask) -> dict of (N,) bool arrays
  view_angle_deg(cam_pos, target) -> deg above the surface
  make_look(read, view_angle_deg, object_present, nearby) -> (look dict for judge_look, info dict)
  aim_angles(cam_pos, base_yaw_rad, target) -> (pan deg, tilt deg below level)
  aim_readings(pan_deg, tilt_below_deg) -> (2,) rad on the encoder grid, or None outside the neck's limits
  LookState: the routine's bookkeeping (one look per trigger, one retry after an arm move, the final looks at plan end).
"""

import math

import numpy as np

from src import head as _head
from src.perception.look_result import look_is_clear
from src.task_config import LOOK_CFG, LOOK_ROUTINE_CFG


def zone_points(est, sigma_m, half_m, cfg=LOOK_ROUTINE_CFG):
    """The points of an object's uncertainty zone on the surface (row M960): the square est +/- (zone_sd_mult x sigma + half_m) on a grid of
    zone_step_m, plus the four corners of the base footprint (half_m is the footprint's half width, 0 for a point). The z of every point is est[2]."""
    est = np.asarray(est, dtype=float)
    half = float(half_m)
    r = float(cfg["zone_sd_mult"]) * float(sigma_m) + half
    n = int(math.ceil(2.0 * r / float(cfg["zone_step_m"]))) + 1
    g = np.linspace(-r, r, n)
    gx, gy = np.meshgrid(g, g)
    grid = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1)
    corners = np.array([[sx * half, sy * half, 0.0] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)])
    return np.vstack([grid, corners]) + np.array([est[0], est[1], est[2]])


def project(points, cam_pos, cam_R, fovy_deg, width, height):
    """The pixel (u, v) of each point, its planar depth (m, along the camera's -z axis, as the depth image gives it) and whether it lies in the image
    in front of the camera. The pinhole model of src/perception/locator.py and camera_frames.py (cam_R's columns are the camera's x, y, z)."""
    P = np.asarray(points, dtype=float).reshape(-1, 3)
    rel = (P - np.asarray(cam_pos, dtype=float)) @ np.asarray(cam_R, dtype=float)      # row form of R^T (p - c)
    along = -rel[:, 2]
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    front = along > 1e-9
    safe = np.where(front, along, 1.0)
    u = float(width) / 2.0 + f * rel[:, 0] / safe
    v = float(height) / 2.0 - f * rel[:, 1] / safe
    inside = front & (u >= 0.0) & (u < float(width)) & (v >= 0.0) & (v < float(height))
    return u, v, along, inside


def read_zone(points, cam_pos, cam_R, fovy_deg, width, height, depth, robot_mask=None, cfg=LOOK_ROUTINE_CFG):
    """What the frame shows of the zone (see the module docstring). Returns a dict of (N,) bool arrays: "in_view", "with_depth", "bare",
    "shadow" and "robot". depth is the planar depth image (H, W) in m, or None (then nothing is with depth). robot_mask is (H, W) bool, or None."""
    u, v, along, inside = project(points, cam_pos, cam_R, fovy_deg, width, height)
    n = len(along)
    out = {"in_view": inside, "with_depth": np.zeros(n, bool), "bare": np.zeros(n, bool), "shadow": np.zeros(n, bool), "robot": np.zeros(n, bool)}
    if depth is None or not np.any(inside):
        return out
    depth = np.asarray(depth, dtype=float)
    H, W = depth.shape
    px = np.clip(np.floor(np.where(inside, u, 0.0)).astype(int), 0, W - 1)
    py = np.clip(np.floor(np.where(inside, v, 0.0)).astype(int), 0, H - 1)
    seen = depth[py, px]
    tol = float(cfg["depth_tol_m"])
    ok = inside & np.isfinite(seen) & (seen > 0.0)
    with_depth = ok & (seen <= along + tol)                    # nothing is seen beyond the point (a hole or a far wall is not a look)
    bare = with_depth & (seen >= along - tol)                  # the surface seen is the point's own: nothing stands in front of it
    shadow = with_depth & ~bare
    out.update(with_depth=with_depth, bare=bare, shadow=shadow)
    if robot_mask is not None:
        rm = np.asarray(robot_mask, dtype=bool)
        out["robot"] = shadow & rm[py, px]
    return out


def view_angle_deg(cam_pos, target):
    """The angle (deg) of the line of sight from the camera to target above the surface (the target's plane): 90 is straight down, 0 is grazing."""
    d = np.asarray(target, dtype=float) - np.asarray(cam_pos, dtype=float)
    norm = float(np.linalg.norm(d))
    if norm <= 0.0:
        return 0.0
    return math.degrees(math.asin(min(1.0, max(-1.0, -float(d[2]) / norm))))


def make_look(read, view_angle, object_present, nearby=None, cfg=LOOK_CFG):
    """The look dict that judge_look reads, and an info dict, from what read_zone gave (see the module docstring for the clear rule).

    Args:
        read (dict): read_zone's result.
        view_angle (float): view_angle_deg of the object.
        object_present (bool): the detector found the object on its spot (a claimed sighting).
        nearby (dict or None): the nearest unknown same-kind sighting within near_m: {"estimate", "sigma_m", "name"}.

    Returns:
        tuple: (look dict: clear, surface_bare, object_present, nearby_unknown_sighting; info dict: zone_with_depth, blocked_by_arm, view_angle_deg).
    """
    seen = bool(np.all(read["with_depth"]))
    arm = bool(np.any(read["robot"]))
    bare = bool(np.all(read["bare"]))
    present = bool(object_present)
    zone_ok = seen and not arm and (present or bare)
    clear = bool(look_is_clear(zone_ok, view_angle, cfg))
    look = {"clear": clear, "surface_bare": bare, "object_present": present, "nearby_unknown_sighting": nearby if clear else None}
    info = {"zone_with_depth": seen, "blocked_by_arm": arm, "view_angle_deg": float(view_angle)}
    return look, info


def aim_angles(cam_pos, base_yaw_rad, target):
    """The neck pan (deg, from the robot's forward direction, positive as the base yaw turns) and tilt (deg below level) that point the camera
    at target. First-order: the pivot is the camera's believed position (row M963)."""
    c = np.asarray(cam_pos, dtype=float)
    t = np.asarray(target, dtype=float)
    dx, dy = float(t[0] - c[0]), float(t[1] - c[1])
    pan = math.degrees(math.atan2(dy, dx) - float(base_yaw_rad))
    pan = (pan + 180.0) % 360.0 - 180.0
    tilt_below = math.degrees(math.atan2(float(c[2] - t[2]), math.hypot(dx, dy)))
    return pan, tilt_below


def aim_readings(pan_deg, tilt_below_deg):
    """The (pan, tilt joint) readings (rad, on the encoder grid) of an aim, or None when the neck cannot reach it (HeadController.command's limits)."""
    try:
        _head.HeadController().command(float(pan_deg), float(tilt_below_deg))
    except ValueError:
        return None
    target = np.radians([float(pan_deg), _head.tilt_joint_from_below_level(float(tilt_below_deg))])
    return np.round(target / _head.ENCODER_STEP) * _head.ENCODER_STEP


class LookState:
    """The routine's bookkeeping (row M964, M967, M970). One look per trigger for a decided or refused look: an object is looked at again only when its
    look reason changes, or once more after the arm has been sent to its safe pose because the arm blocked the view (blocked_retry_max, PROVISIONAL).
    A PARTIAL look (not clear, not blocked by the arm) is repeated after partial_retry_cooldown_s, up to partial_retry_max times, until a clear
    look settles it (row M970: David, Dec 20, "any clear look counts, partial looks count for nothing").

    Attributes:
        attempted (dict): object name -> the look reason of the last look started for it.
        retry_pending (dict): object name -> True when a look is to be tried again (a blocked retry or a partial repeat).
        retries (dict): object name -> blocked retries used so far.
        partial_tries (dict): object name -> partial repeats used so far for the current trigger (cleared by a decided look).
        not_before (dict): object name -> the sim time before which a partial repeat is not made.
        final_pending (set): object names whose final look (plan end) is still wanted.
        final_deadline (float or None): the sim time after which the episode stops waiting for the final looks.
        results (list of dict): one record per look judged or refused (object, sim time, verdict, the look's info).
    """

    def __init__(self, cfg=LOOK_ROUTINE_CFG):
        self.cfg = cfg
        self.attempted, self.retry_pending, self.retries = {}, {}, {}
        self.partial_tries, self.not_before = {}, {}
        self.final_pending, self.final_deadline = set(), None
        self.results = []

    def _waiting_cooldown(self, name, t):
        """True when a partial repeat of name is still inside its cooldown at sim time t (t None: no cooldown check)."""
        return t is not None and name in self.not_before and float(t) < self.not_before[name]

    def next_name(self, fusion, busy, t=None):
        """The object to look at now (None: none, or the arm is busy). The final looks come first (sorted by name), then the triggered ones.
        t (optional): the sim time; a partial repeat waits out its cooldown until then."""
        if busy:
            return None
        for name in sorted(self.final_pending):
            o = fusion.objects.get(name)
            if o is not None and not o.held and not self._waiting_cooldown(name, t):
                return name
        for name in sorted(fusion.objects):
            o = fusion.objects[name]
            if not o.look_needed or o.held or self._waiting_cooldown(name, t):
                continue
            if name in self.attempted and self.attempted[name] == o.look_reason and not self.retry_pending.get(name):
                continue
            return name
        return None

    def started(self, name, reason):
        """A look at name has started for this reason (a retry clears its pending flag)."""
        self.attempted[name] = reason
        self.retry_pending.pop(name, None)
        self.not_before.pop(name, None)

    def judged(self, name, verdict_kind, blocked, t, info):
        """A look at name was judged (verdict_kind as look_result). A blocked, unchanged look may be retried once more (returns True when it is);
        a partial look (unchanged, not clear, not blocked) is repeated after the cooldown, up to partial_retry_max (row M970); a decided look
        resets the partial count. A final look ends when its verdict is decided or no retry is left."""
        retry = False
        if verdict_kind == "unchanged" and blocked and self.retries.get(name, 0) < int(self.cfg["blocked_retry_max"]):
            self.retries[name] = self.retries.get(name, 0) + 1
            self.retry_pending[name] = True
            retry = True
        elif verdict_kind == "unchanged" and not blocked and not info.get("clear") and self.partial_tries.get(name, 0) < int(self.cfg["partial_retry_max"]):
            self.partial_tries[name] = self.partial_tries.get(name, 0) + 1
            self.retry_pending[name] = True
            self.not_before[name] = float(t) + float(self.cfg["partial_retry_cooldown_s"])
            retry = True
        if verdict_kind != "unchanged":
            self.partial_tries.pop(name, None)
        if not retry:
            self.final_pending.discard(name)
        self.results.append({"name": name, "t": float(t), "verdict": verdict_kind, "retry": retry, **info})
        return retry

    def forget(self, name):
        """Drops every bookkeeping entry of object name (the object was merged into another and removed, row M971)."""
        for d in (self.attempted, self.retry_pending, self.retries, self.partial_tries, self.not_before):
            d.pop(name, None)
        self.final_pending.discard(name)

    def refused(self, name, reason, t):
        """A look at name could not be made (for example the neck cannot reach the aim): no retry, and a final look ends."""
        self.attempted[name] = reason
        self.final_pending.discard(name)
        self.results.append({"name": name, "t": float(t), "verdict": "refused", "retry": False, "reason": reason})

    def waiting(self, t):
        """True while the episode should wait for the final looks: some are still wanted and the time limit has not run out."""
        return bool(self.final_pending) and self.final_deadline is not None and float(t) < self.final_deadline
