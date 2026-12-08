"""Self-orientation (navigation stage 5): finds the robot's pose when the start pose is NOT known.

Design plan section 13.1; decision rows NAV-7 (this stage's build choices), on top of NAV-3 and NAV-4 (the particle filter), NAV-5 (the field
rule) and NAV-6 (scan timing). It replaces the stage 4 known-start stand-in. The estimate is handed over; writing it into the world model
and driving on it is stage 6, not this module.

What the robot code may read (the no-peeking rule, checked by experiments/four_doors_guard_test.py):
  * SENSORS: the lidar scan's measured ranges and beam states, the lidar's fixed mount and beam angles, and the odometry's reported motion;
  * the MAP: the localization map (distance field, solid occupancy, start mask);
  * the ROBOT MODEL: the arms' home pose and the base's footprint, read from the model file (a private model data object at the home pose;
    the running simulation is never read).
The clear-circle check uses the raw lidar scan only: no map, no pose.

Procedure (approved by David, 2026-11-25):
  1. Global start: up to 5000 guesses spread uniformly over the start mask (solid occupancy), each with a uniform random heading.
  2. Adaptive guess count: AMCL's KLD sampling at each resampling (the bound and the bins below).
  3. Clear circle: before any turn, no raw lidar return may lie inside the circle the robot sweeps when it turns in place (the home sweep
     radius from the model plus a margin). Not clear: stop, "no clear circle to turn in". Clear: turn 360 degrees in place at 15 degrees per
     second, arms at home. The filter updates every 3 degrees of turn, as in stage 4.
  4. Confidence: both hold for 10 scans in a row (about 1 s): the cluster test (95 percent of the guess weight within 5 cm and 2 degrees of the
     best guess) and the good-fit test (the scan predicted from the best guess, traced through the solid map, matches at least 80 percent of
     the usable beams to within 10 cm). Then the state is "confident" and the estimate is handed over; the turn may stop early.
  5. Retry: not confident after a full turn: drive 0.5 m towards the most open direction of the raw scan, then turn again. Three tries in all;
     the guesses are kept between tries. After the third: stop, "could not find position", and the guesses are kept for replay.
  6. Lost again (tracking): good fit (best guess) below 80 percent for 10 scans in a row: stop, and start again from step 1.
"""

import math
from statistics import NormalDist
from types import SimpleNamespace

import mujoco
import numpy as np

from src import robot_specs
from src.localization_map import CHASSIS_GEOM, base_rest_height, predict_ranges, robot_body_ids
from src.localizer import ParticleLocalizer
from src.lidar import RANGE
from src.odometry import wrap_angle
from src.robot_helpers import arm_ids
from src.task_config import NAV_CFG, TASK_CFG

SO = robot_specs.SELF_ORIENTATION_SPECS
TWO_PI = 2.0 * math.pi
GEOM_PLANE, GEOM_BOX = 0, 6
GEOM_MESH = 7


def kld_guess_count(occupied_bins, specs=None):
    """AMCL's KLD bound (Fox 2003, as nav2_amcl): the number of guesses for k occupied histogram bins, clamped to [min, max].

    n = (k - 1) / (2 * err) * (1 - 2 / (9 (k - 1)) + sqrt(2 / (9 (k - 1))) * z)^3, with err = pf_err and z = the standard normal quantile of pf_z.
    With k of 1 or less the bound is the minimum.

    Args:
        occupied_bins (int): k, the number of non-empty histogram bins among the guesses drawn so far.
        specs (dict or None): SELF_ORIENTATION_SPECS. Defaults to the config.

    Returns:
        int: the guess count bound.
    """
    s = SO if specs is None else specs
    lo, hi = int(s["kld_min_guesses"]), int(s["kld_max_guesses"])
    k = int(occupied_bins)
    if k <= 1:
        return lo
    z = NormalDist().inv_cdf(float(s["kld_pf_z"]))
    a = 2.0 / (9.0 * (k - 1))
    n = (k - 1) / (2.0 * float(s["kld_pf_err"])) * (1.0 - a + math.sqrt(a) * z) ** 3
    return int(min(max(math.ceil(n), lo), hi))


def histogram_bins(particles, specs=None):
    """The KLD histogram bin of each particle: x and y in the configured bin sizes, heading in the configured bin size (wrapped to 0 to 2 pi)."""
    s = SO if specs is None else specs
    bx = np.floor(particles[:, 0] / float(s["kld_bin_x_m"])).astype(np.int64)
    by = np.floor(particles[:, 1] / float(s["kld_bin_y_m"])).astype(np.int64)
    bh = np.floor(np.mod(particles[:, 2], TWO_PI) / math.radians(float(s["kld_bin_heading_deg"]))).astype(np.int64)
    return np.stack([bx, by, bh], axis=1)


class SelfOrientationLocalizer(ParticleLocalizer):
    """The stage 4 filter with a global start over the start mask and KLD resampling (the guess count changes at each resampling)."""

    def __init__(self, lidar, maps, seed=None, specs=None, alphas=None, so_specs=None):
        """Spreads the start guesses over the start mask. The filter's own settings are the stage 4 ones (LOCALIZER_SPECS, unchanged)."""
        super().__init__(lidar, maps, (0.0, 0.0, 0.0), seed=seed, specs=specs, alphas=alphas)
        self.so = dict(SO if so_specs is None else so_specs)
        self.start_mask = np.asarray(maps["start_mask"], bool)
        self.kld_resamples_counts = []   # the guess count after each KLD resampling (for the report)
        self.spread_global(int(self.so["start_guess_count"]))

    def spread_global(self, count):
        """Replaces the guesses with `count` guesses spread uniformly over the start mask (each cell equally likely; a random point in it), with uniform random headings."""
        mask_idx = np.flatnonzero(self.start_mask)
        pick = self.rng.integers(0, mask_idx.size, count)
        iy, ix = np.unravel_index(mask_idx[pick], self.start_mask.shape)
        jitter = self.rng.random((count, 2)) - 0.5
        x = self.grid_x0 + (ix + 0.5 + jitter[:, 0]) * self.cell_m
        y = self.grid_y0 + (iy + 0.5 + jitter[:, 1]) * self.cell_m
        h = self.rng.uniform(-math.pi, math.pi, count)
        self.particles = np.stack([x, y, h], axis=1)
        self.weights = np.full(count, 1.0 / count)
        self.count = count

    def _resample(self):
        """AMCL's KLD sampling: draw guesses from the weighted set one at a time; stop once the count reaches the bound for the number of bins
        occupied so far (never below the minimum, never above the maximum)."""
        cumulative = np.cumsum(self.weights)
        cumulative[-1] = 1.0
        lo, hi = int(self.so["kld_min_guesses"]), int(self.so["kld_max_guesses"])
        seen = set()
        chosen = []
        while True:
            j = int(np.searchsorted(cumulative, self.rng.random()))
            j = min(j, self.count - 1)
            chosen.append(j)
            key = tuple(histogram_bins(self.particles[j:j + 1], self.so)[0])
            seen.add(key)
            n = len(chosen)
            if n < lo:
                continue
            if n >= hi or n >= kld_guess_count(len(seen), self.so):
                break
        self.particles = self.particles[np.asarray(chosen)].copy()
        self.weights = np.full(len(chosen), 1.0 / len(chosen))
        self.count = len(chosen)
        self.resamples += 1
        self.kld_resamples_counts.append((len(seen), len(chosen)))


def home_sweep_radius_m(model):
    """The radius of the circle the robot sweeps when it turns in place, from the robot model at the home pose (arms at home, the pedestal at
    its task height, the base's origin as the turning centre). Every robot geom except the floor is included: meshes by their vertices, boxes by
    their corners, other shapes by their bounding sphere. Computed from the model file alone (a private data object; no running simulation).

    Returns:
        tuple: (radius_m, details dict: the geom that sets the radius, the geom counts by shape, the base origin used).
    """
    d = mujoco.MjData(model)
    base = model.body("base_link").id
    z = base_rest_height(model)
    d.qpos[model.joint("base_float").qposadr[0]:model.joint("base_float").qposadr[0] + 7] = [0.0, 0.0, z, 1.0, 0.0, 0.0, 0.0]
    d.qpos[model.joint("pedestal_joint").qposadr[0]] = TASK_CFG["pedestal_q"]
    for side, home in (("left", TASK_CFG["home_q_left"]), ("right", TASK_CFG["home_q_right"])):
        ids = arm_ids(model, side)
        for i, q in enumerate(home):
            d.qpos[ids["qadr"][i]] = q
    mujoco.mj_forward(model, d)
    axis = d.xpos[base][:2].copy()
    bodies = set(robot_body_ids(model))
    best = (0.0, "none")
    counts = {"mesh": 0, "box": 0, "other": 0}
    for g in range(model.ngeom):
        if int(model.geom_bodyid[g]) not in bodies:
            continue
        gt = int(model.geom_type[g])
        if gt == GEOM_PLANE:
            continue
        rot = d.geom_xmat[g].reshape(3, 3)
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom {g}"
        if gt == GEOM_MESH:
            counts["mesh"] += 1
            mid = int(model.geom_dataid[g])
            va, vn = int(model.mesh_vertadr[mid]), int(model.mesh_vertnum[mid])
            pts = d.geom_xpos[g] + model.mesh_vert[va:va + vn] @ rot.T
        elif gt == GEOM_BOX:
            counts["box"] += 1
            half = model.geom_size[g]
            corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * half
            pts = d.geom_xpos[g] + corners @ rot.T
        else:
            counts["other"] += 1
            c = d.geom_xpos[g][:2]
            reach = float(np.hypot(*(c - axis))) + float(model.geom_rbound[g])
            if reach > best[0]:
                best = (reach, name)
            continue
        reach = float(np.max(np.hypot(pts[:, 0] - axis[0], pts[:, 1] - axis[1])))
        if reach > best[0]:
            best = (reach, name)
    return best[0], {"limit_geom": best[1], "geoms_by_shape": counts, "turning_centre_m": [float(axis[0]), float(axis[1])]}


def base_half_length_m(model):
    """Half the base's longer horizontal side, metres, from the chassis mesh's bounding box in the base frame (read from the model, as the
    half-width is in src/localization_map.py)."""
    g = model.geom(CHASSIS_GEOM).id
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.geom_quat[g])
    rot = rot.reshape(3, 3)
    signs = np.array([[a, b, c] for a in (-1.0, 1.0) for b in (-1.0, 1.0) for c in (-1.0, 1.0)])
    corners = model.geom_pos[g] + (model.geom_aabb[g, :3] + signs * model.geom_aabb[g, 3:]) @ rot.T
    extent = corners.max(axis=0) - corners.min(axis=0)
    return float(max(extent[0], extent[1]) / 2.0)


def raw_return_points(lidar, scan):
    """The raw lidar returns in the base frame (metres), from the mount and the beam angles. Only RANGE beams. No map, no pose."""
    ok = np.asarray(scan.states) == RANGE
    r = np.asarray(scan.ranges, float)[ok]
    a = np.asarray(lidar.beam_angles, float)[ok]
    return np.stack([lidar.mount[0] + r * np.cos(a), lidar.mount[1] + r * np.sin(a)], axis=1)


def clear_circle(lidar, scan, radius_m):
    """True when no raw return lies inside the circle of radius_m about the turning centre (the base origin)."""
    pts = raw_return_points(lidar, scan)
    if pts.size == 0:
        return True, float("inf")
    nearest = float(np.min(np.hypot(pts[:, 0], pts[:, 1])))
    return nearest > radius_m, nearest


def open_direction(lidar, scan, half_width_m, half_length_m, drive_m, margin_m, max_range_m):
    """The most open direction of the raw scan for the retry drive: among the beam directions whose corridor (the footprint's half-width plus
    the margin, from the base origin forward to the footprint's front plus the drive) holds no return, the one with the longest return.

    Returns:
        tuple: (beam index, angle in the base frame (radians, -pi to pi), range (m)), or (None, None, None) when no direction is clear.
    """
    states = np.asarray(scan.states)
    ranges = np.asarray(scan.ranges, float)
    angles = np.asarray(lidar.beam_angles, float)
    pts = raw_return_points(lidar, scan)
    width = half_width_m + margin_m
    length = half_length_m + drive_m + margin_m
    cos_a, sin_a = np.cos(angles), np.sin(angles)
    if pts.size:
        s = np.outer(cos_a, pts[:, 0]) + np.outer(sin_a, pts[:, 1])      # along each direction, for each return
        t = -np.outer(sin_a, pts[:, 0]) + np.outer(cos_a, pts[:, 1])     # across each direction
        blocked = np.any((s >= 0.0) & (s <= length) & (np.abs(t) <= width), axis=1)
    else:
        blocked = np.zeros(angles.size, bool)
    reach = np.where(states == RANGE, ranges, max_range_m)
    candidates = np.flatnonzero(~blocked)
    if candidates.size == 0:
        return None, None, None
    best = int(candidates[np.argmax(reach[candidates])])
    return best, float(wrap_angle(angles[best])), float(reach[best])


def good_fit_share(maps, lidar, pose, scan, range_tolerance_m=0.10):
    """The share of usable beams whose predicted range (the scan traced through the solid map from this one pose) matches the real range to
    within range_tolerance_m. A beam with no predicted hit counts as a miss. Returns (share, usable beam count)."""
    x, y, h = pose
    origin = np.array([x + math.cos(h) * lidar.mount[0] - math.sin(h) * lidar.mount[1],
                       y + math.sin(h) * lidar.mount[0] + math.cos(h) * lidar.mount[1]])
    dirs = np.stack([np.cos(h + lidar.beam_angles), np.sin(h + lidar.beam_angles)], axis=1)
    usable = np.asarray(scan.states) == RANGE
    n = int(usable.sum())
    if n == 0:
        return 0.0, 0
    predicted = predict_ranges(maps, origin, dirs[usable], float(lidar.specs["max_range_m"]))
    measured = np.asarray(scan.ranges, float)[usable]
    match = np.isfinite(predicted) & (np.abs(predicted - measured) <= range_tolerance_m)
    return float(match.sum()) / n, n


def cluster_share(particles, weights, pose, cluster_m=0.05, cluster_deg=2.0):
    """The share of the guess weight within cluster_m metres and cluster_deg degrees of the given pose."""
    total = float(weights.sum())
    if total <= 0.0:
        return 0.0
    dx = particles[:, 0] - pose[0]
    dy = particles[:, 1] - pose[1]
    dh = np.abs(np.mod(particles[:, 2] - pose[2] + math.pi, TWO_PI) - math.pi)
    near = (np.hypot(dx, dy) <= cluster_m) & (dh <= math.radians(cluster_deg))
    return float(weights[near].sum()) / total


def clusters(particles, weights, bin_m=0.3, min_share=0.05):
    """The separate clusters of the guesses, by position: occupied 0.3 m bins joined when neighbours; each cluster with at least 5 percent of
    the weight. Returns a list of (share, x, y), largest first (heading is not used)."""
    total = float(weights.sum())
    if total <= 0.0:
        return []
    keys = np.floor(particles[:, :2] / bin_m).astype(np.int64)
    mass = {}
    for (kx, ky), w in zip(map(tuple, keys), weights):
        mass[(kx, ky)] = mass.get((kx, ky), 0.0) + float(w)
    parent = {k: k for k in mass}

    def find(k):
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return k

    for (kx, ky) in mass:
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nb = (kx + dx, ky + dy)
                if nb in mass:
                    parent[find((kx, ky))] = find(nb)
    groups = {}
    for k, w in mass.items():
        groups.setdefault(find(k), []).append((k, w))
    out = []
    for members in groups.values():
        share = sum(w for _, w in members) / total
        if share < min_share:
            continue
        cx = sum((k[0] + 0.5) * bin_m * w for k, w in members) / sum(w for _, w in members)
        cy = sum((k[1] + 0.5) * bin_m * w for k, w in members) / sum(w for _, w in members)
        out.append((share, cx, cy))
    return sorted(out, reverse=True)


class SelfOrientation:
    """The procedure: feed it each tick's odometry (on_tick) and each scan (on_scan), call after_tick every tick, and follow command().

    States: idle (no scan yet), turn, face (turn to the open direction), drive (the 0.5 m retry drive), confident (stop, handed over),
    stopped (with a reason), tracking (after the handover, watching for lost again) and lost (the tracking rule fired: start again).
    """

    def __init__(self, lidar, maps, model, seed=None, specs=None, alphas=None, so_specs=None):
        self.lidar = lidar
        self.maps = maps
        self.so = dict(SO if so_specs is None else so_specs)
        self.loc = SelfOrientationLocalizer(lidar, maps, seed=seed, specs=specs, alphas=alphas, so_specs=self.so)
        self.radius_m, self.radius_detail = home_sweep_radius_m(model)
        self.clear_radius_m = self.radius_m + float(self.so["clear_circle_margin_m"])
        self.half_width_m = float(maps["meta"]["base_half_width_m"])
        self.half_length_m = base_half_length_m(model)
        self.state = "idle"
        self.status = None
        self.reason = None
        self.tries = 0
        self.turn_done_rad = 0.0        # reported turn this try (radians)
        self.total_turn_rad = 0.0       # reported turn over the whole procedure
        self.face_target_rad = 0.0
        self.face_done_rad = 0.0
        self.driven_m = 0.0
        self.confirm_run = 0
        self.lost_run = 0
        self.time_s = 0.0
        self.scan_count = 0
        self.first_scan_time_s = None
        self.confident_time_s = None
        self.confident_estimate = None
        self.open_choices = []          # (try, beam angle rad, range m) at each retry
        self.cluster_log = []           # (time s, state, number of clusters, their (share, x, y)) at every update
        self.tries_log = []             # (try, time s, turn at its end, confident?)
        self.guess_snapshot = None      # (particles, weights) kept when the procedure gives up
        self.fit_log = []               # (time s, cluster share, good-fit share) at each scan once evaluated
        self.clear_nearest_m = None

    # ---- the commands the test (or the robot) follows
    def command(self):
        """The motion asked for now: ("turn", rad/s), ("drive", m/s), ("follow", 0) while tracking, or ("stop", 0)."""
        rate = math.radians(float(self.so["turn_rate_deg_s"]))
        if self.state == "turn":
            return ("turn", rate)
        if self.state == "face":
            return ("turn", rate if self.face_target_rad >= 0.0 else -rate)
        if self.state == "drive":
            return ("drive", float(NAV_CFG["desired_linear_vel"]))
        if self.state == "tracking":
            return ("follow", 0.0)
        return ("stop", 0.0)

    # ---- sensor inputs
    def on_tick(self, tick):
        """One control tick of odometry. The reported turn and distance count against the current motion."""
        self.loc.add_odometry(tick)
        self.time_s = float(tick.time)
        turn = abs(float(tick.reported_turn_rad))
        forward = abs(float(tick.reported_forward_m))
        self.total_turn_rad += turn
        if self.state in ("turn", "face"):
            self.turn_done_rad += turn
            if self.state == "face":
                self.face_done_rad += turn
        elif self.state == "drive":
            self.driven_m += forward

    def on_scan(self, scan):
        """A new lidar scan (taken at the tick of the last on_tick)."""
        self.loc.add_scan(scan)
        self.scan_count += 1
        if self.first_scan_time_s is None:
            self.first_scan_time_s = self.time_s

    def after_tick(self, scan_now):
        """Runs the filter's update if it is due, then the scan-level tests and the state changes. scan_now: a scan arrived this tick."""
        if self.state in ("confident", "stopped"):
            return
        record = self.loc.maybe_update()
        if record is not None:
            found = clusters(self.loc.particles, self.loc.weights, float(self.so["look_alike_bin_m"]), float(self.so["look_alike_min_share"]))
            self.cluster_log.append((round(self.time_s, 3), self.state, len(found),
                                     [(round(s, 3), round(x, 3), round(y, 3)) for s, x, y in found]))
        if self.state == "idle":
            if not scan_now:
                return
            clear, nearest = clear_circle(self.lidar, self._latest_scan(), self.clear_radius_m)
            self.clear_nearest_m = nearest
            if not clear:
                self._stop("no clear circle to turn in")
                return
            self.tries = 1
            self.turn_done_rad = 0.0
            self.state = "turn"
            return
        if scan_now and self.state in ("idle", "turn", "face", "drive", "tracking"):
            self._scan_tests()
        if self.state == "tracking" or self.state == "lost":
            return
        if self.state == "turn" and self.turn_done_rad >= TWO_PI:
            self._end_try()
        elif self.state == "face" and self.face_done_rad >= abs(self.face_target_rad):
            self.driven_m = 0.0
            self.state = "drive"
        elif self.state == "drive" and self.driven_m >= float(self.so["open_check_drive_m"]):
            self.tries += 1
            self.turn_done_rad = 0.0
            self.state = "turn"

    # ---- tests
    def _latest_scan(self):
        """The newest scan the filter holds (its ranges and states)."""
        return SimpleNamespace(ranges=self.loc.scan_ranges, states=self.loc.scan_states)

    def _scan_tests(self):
        """Cluster share and good fit at the best guess (the estimate) for this scan."""
        est = self.loc.estimate()
        pose = (est["x_m"], est["y_m"], est["heading_rad"])
        cshare = cluster_share(self.loc.particles, self.loc.weights, pose,
                               float(self.so["cluster_position_m"]), float(self.so["cluster_heading_deg"]))
        fshare, _ = good_fit_share(self.maps, self.lidar, pose, self._latest_scan(), float(self.so["good_fit_range_m"]))
        self.fit_log.append((round(self.time_s, 3), round(cshare, 4), round(fshare, 4)))
        cluster_ok = cshare >= float(self.so["cluster_share"])
        fit_ok = fshare >= float(self.so["good_fit_share"])
        if self.state == "tracking":
            self.lost_run = self.lost_run + 1 if not fit_ok else 0
            if self.lost_run >= int(self.so["lost_scans"]):
                self.state = "lost"
                self.status = "lost again"
            return
        self.confirm_run = self.confirm_run + 1 if (cluster_ok and fit_ok) else 0
        if self.confirm_run >= int(self.so["confirm_scans"]):
            self.state = "confident"
            self.status = "confident"
            self.confident_time_s = self.time_s
            self.confident_estimate = pose

    def start_tracking(self):
        """After the handover: keep watching the good fit (the lost-again rule). The filter keeps updating on the motion."""
        self.state = "tracking"
        self.lost_run = 0

    def _end_try(self):
        """A full turn without confidence: give up after the third try, else drive towards the most open direction and turn again."""
        self.tries_log.append((self.tries, round(self.time_s, 3), round(self.turn_done_rad, 4), False))
        if self.tries >= int(self.so["max_tries"]):
            self._stop("could not find position")
            self.guess_snapshot = (self.loc.particles.copy(), self.loc.weights.copy())
            return
        index, angle, reach = open_direction(self.lidar, self._latest_scan(), self.half_width_m, self.half_length_m,
                                              float(self.so["open_check_drive_m"]), float(self.so["open_check_margin_m"]),
                                              float(self.lidar.specs["max_range_m"]))
        if index is None:
            self._stop("could not find position: no open direction to drive")
            self.guess_snapshot = (self.loc.particles.copy(), self.loc.weights.copy())
            return
        self.open_choices.append((self.tries, angle, reach))
        self.face_target_rad = angle
        self.face_done_rad = 0.0
        self.driven_m = 0.0
        self.state = "face" if abs(angle) >= math.radians(0.5) else "drive"

    def _stop(self, reason):
        self.state = "stopped"
        self.status = "stopped"
        self.reason = reason
