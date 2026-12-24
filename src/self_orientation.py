"""Self-orientation (navigation stage 5): finds the robot's pose when the start pose is NOT known.

Design plan section 13.1; decision rows NAV-7 (this stage's build choices), on top of NAV-3 and NAV-4 (the particle filter), NAV-5 (the field
rule) and NAV-6 (scan timing). It replaces the stage 4 known-start stand-in. The estimate is handed over; writing it into the world model
and driving on it is stage 6, not this module.

What the robot code may read (the no-peeking rule, checked by experiments/no_peeking_guard_test.py):
  * SENSORS: the lidar scan's measured ranges and beam states, the lidar's fixed mount and beam angles, and the odometry's reported motion;
  * the MAP: the localization map (distance field, solid occupancy, start mask);
  * the ROBOT MODEL: the arms' home pose and the base's footprint, read from the model file (a private model data object at the home pose;
    the running simulation is never read).
The clear-circle check uses the raw lidar scan only: no map, no pose.

Procedure (approved by David, 2026-11-25; the global start and the full turn as decided by David, 2026-12-09, rows NAV-8 and NAV-9):
  1. Global start: one scan with the robot standing still, the whole-map search over the start mask (NAV-8), then 250 guesses around each of the
     20 best candidates (5000 in all).
  2. Adaptive guess count: AMCL's KLD sampling, once located (the bound and the bins below). While lost the count stays at 5000.
  3. Clear circle: before any turn, no raw lidar return may lie inside the circle the robot sweeps when it turns in place (the home sweep
     radius from the model plus a margin). Not clear: stop, "no clear circle to turn in". Clear: turn 360 degrees in place at 15 degrees per
     second, arms at home. The filter updates every 3 degrees of turn, as in stage 4.
  4. Confidence: both hold for 10 scans in a row (about 1 s): the cluster test (95 percent of the guess weight within 5 cm and 2 degrees of the
     best guess) and the good-fit test (the scan predicted from the best guess, traced through the solid map, matches at least 80 percent of
     the usable beams to within 10 cm). Confidence is declared at that scan. The turn then CONTINUES to 360 degrees (the filter keeps updating),
     and only then is the pose handed over (state "confident"). Confidence outside a turn (after a retry drive) hands over at once.
  5. Retry: not confident after a full turn: drive 0.5 m towards the most open direction of the raw scan, then turn again. Three tries in all;
     the guesses are kept between tries. After the third: stop, "could not find position", and the guesses are kept for replay.
     N7 (David, 2026-12-11; row NAV-15), split by NAV-40 (David, 2026-12-12): this retry drive is a forward move before confidence. With
     SELF_ORIENTATION_SPECS allow_forward_before_confident False (the build) it is not made: the procedure stops without confidence and says why
     ("full turn failed: N7 forbids the retry drive"). True allows it (for comparison). The creep (step 3) is governed by allow_creep_while_lost.
  6. Lost again (tracking): good fit (best guess) below 80 percent for 10 scans in a row: stop, and start again from step 1.

Navigation stage 5 (NAV-8, NAV-9):
  * GLOBAL START = the whole-map search only. Before any guesses, one scan with the robot standing still scores every candidate pose on a grid
    (0.10 m, 5 degrees) over the start mask at the 0.20 m tolerance; the 20 best candidates (at least 0.30 m or 15 degrees apart) each get 250
    guesses. (The forgiving spread over the mask was deleted in NAV-9.)
  * LOST and LOCATED. While lost the hit tolerance is 0.20 m (AMCL's sigma_hit) and the guess count is kept at 5000 (no KLD shrinking). Located
    when 95 percent of the guess weight is within 25 cm and 10 degrees of the best guess; then the hit tolerance is 0.04 m, KLD shrinking is on,
    and the confidence test of step 4 decides. Back to lost when that share falls below 95 percent (the guess count is restored to 5000).
  * CREEP to clear space (NAV-40, David 2026-12-12: made before confidence while allow_creep_while_lost is True, the build; False stops the start with
    "start not clear: N7 forbids the creep"): when the clear circle fails, the robot creeps straight forward (no turning) at 0.15 m/s while the raw scan shows the
    footprint grown by 10 cm clear of every return through the next 0.10 m of travel (plus the 10 cm). Each scan re-checks the circle; the turn
    starts as soon as it is clear. Forward blocked, or 1.0 m without a clear circle: stop, "no clear space to turn". The creep distance (1.0 m) and
    the margin (0.10 m) are PROVISIONAL. The creep uses the lidar alone; its distance counter is odometry, and the pose estimate is not read.
  * Every drive while lost (the creep and the retry drive) runs at lost_drive_speed_mps (0.15 m/s).
  * Raw returns: a TOO_CLOSE beam (an object nearer than the lidar's minimum range, 0.15 m, from the mount) counts as points along its beam
    within that range of the mount. Such an object blocks the circle and the creep forward.
  * Item 3g (David, 2026-12-14; rows NAV-70 to NAV-76), only with a camera given (camera=None keeps the lidar-only procedure above):
    - UPPER BODY before a move while lost: the clear circle also needs the neck camera's depth to show no point above the lidar's scan plane
      inside the circle (the neck pans -90, 0, 90 at level tilt); the creep's forward strip and the retry corridor are checked the same way at
      pan 0. The lidar blocks moves into bench legs as before. Limits (not seen): the sector behind the neck's reach, and anything above the camera.
    - A turn after the first (the next try) and the face turn start only when the circle is clear; the retry drive starts only when its corridor is clear.
    - CAMERA CONFIRMATION before confidence (src/depth_check.py): when the lidar tests confirm, the depth the camera should see from the believed
      pose (the lab map's fixtures only) is compared with the measured depth at the aimed pan. A refusal keeps the robot lost (confirm_run is reset
      and the search goes on); it is counted in confirm_rejects and logged in camera_log.
    - allow_checked_moves_while_lost (True in the build) lets the retry drive run when a camera is given; without one the N7 rule stands.
    - NAV-115 to NAV-117 (David 2026-12-14, decision 2): with a camera, a point the ARMS would cover in the planned move that no view sees as
      empty space blocks the move (robot_specs DEPTH_CHECK_SPECS sweep_unseen_counts_as_blocked). The lidar covers the floor-level slice all round;
      the arms' sweep is the arm points turned through the step (a turn) or moved forward by the move (creep, retry drive). A point hidden by the
      robot's own arm in every view is not checked.
    - NAV-116 (David 2026-12-14, decision 2; limited to the LOST robot by David 2026-12-24, row M1048): lost = remembered_pose is None (the whole-map
      search, a failed full turn of a remembered start, or lost again). A remembered start keeps main's moving camera checks, no stops.
      With a camera the camera checks of a lost robot run only while it is STOPPED. The turn is made in steps of
      look_turn_step_deg (PROVISIONAL): each step, the creep step and the retry drive are preceded by a stop (look_dwell_s, PROVISIONAL) at which the
      checks of that move run, and the camera confirmation waits for the next stop. Without a camera nothing changes (no stops are added).
  * Reported pose (NAV-9): the pose handed over is the filter's reported pose, the last update's estimate carried forward by the odometry.
    A stop forces one filter update on the next scan (base_stop_dwell_s after moving), as in robot_specs LOCALIZER_SPECS.
"""

import math
import time
import tracemalloc
from statistics import NormalDist
from types import SimpleNamespace

import mujoco
import numpy as np

from src import robot_specs
from src.localization_map import CHASSIS_GEOM, base_rest_height, predict_ranges, robot_body_ids
from src.depth_check import DepthChecker
from src.localizer import ParticleLocalizer
from src.lidar import RANGE, TOO_CLOSE
from src.odometry import wrap_angle
from src.robot_helpers import arm_ids
from src.task_config import TASK_CFG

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
    """The stage 4 filter with a global start over the start mask. While LOST (the default): the wide hit tolerance, and the guess count kept
    at start_guess_count (no KLD shrinking). While LOCATED: the stage 4 tolerance and KLD resampling (the guess count changes at each
    resampling). The switch between them follows the spread of the guesses (navigation stage 5 fix, NAV-8)."""

    def __init__(self, lidar, maps, seed=None, specs=None, alphas=None, so_specs=None, remembered_pose=None):
        """Spreads the start guesses over the start mask, or around the remembered pose (navigation stage 6). The filter's own settings are the stage 4
        ones (LOCALIZER_SPECS, unchanged)."""
        super().__init__(lidar, maps, (0.0, 0.0, 0.0), seed=seed, specs=specs, alphas=alphas)
        self.so = dict(SO if so_specs is None else so_specs)
        self.start_mask = np.asarray(maps["start_mask"], bool)
        self.kld_resamples_counts = []   # the guess count after each KLD resampling (for the report)
        self.phase = "lost"              # "lost" or "located" (navigation stage 5 fix, NAV-8)
        self.phase_log = []              # (update number, new phase, share within the located limits) at each switch
        if remembered_pose is None:
            self.spread_global(int(self.so["start_guess_count"]))
        else:
            self.spread_around(remembered_pose, float(self.so["remembered_guess_sd_m"]), float(self.so["remembered_guess_sd_deg"]),
                               int(self.so["start_guess_count"]))

    def spread_around(self, pose, sd_m, sd_deg, count):
        """Replaces the guesses with `count` guesses around one pose: a normal spread in x and y (sd_m) and in heading (sd_deg), uniform weights.
        The remembered start (navigation stage 6): the robot's stored last parked pose, not a global search."""
        x = float(pose[0]) + self.rng.normal(0.0, sd_m, count)
        y = float(pose[1]) + self.rng.normal(0.0, sd_m, count)
        h = np.mod(float(pose[2]) + self.rng.normal(0.0, math.radians(sd_deg), count) + math.pi, TWO_PI) - math.pi
        self.particles = np.stack([x, y, h], axis=1)
        self.weights = np.full(count, 1.0 / count)
        self.count = count

    def _correct(self):
        """The correction with the hit tolerance of the phase: lost_hit_sd_m while lost, the stage 4 hit_sd_m when located."""
        sigma = float(self.so["lost_hit_sd_m"]) if self.phase == "lost" else float(self.specs["hit_sd_m"])
        return self._correct_with_sigma(sigma)

    def maybe_update(self):
        """The stage 4 update, then the lost and located test on the new guesses (the switch takes effect at the next update)."""
        record = super().maybe_update()
        if record is not None:
            self._update_phase()
        return record

    def _update_phase(self):
        """LOST -> LOCATED when 95 percent of the weight is within the located limits of the best guess; LOCATED -> LOST when it is not."""
        est = self.estimate()
        share = cluster_share(self.particles, self.weights, (est["x_m"], est["y_m"], est["heading_rad"]),
                              float(self.so["located_position_m"]), float(self.so["located_heading_deg"]))
        need = float(self.so["located_share"])
        if self.phase == "lost" and share >= need:
            self.phase = "located"
            self.phase_log.append((self.updates, "located", round(share, 4)))
        elif self.phase == "located" and share < need:
            self.phase = "lost"
            self._draw_systematic(int(self.so["start_guess_count"]))   # back to the full guess count while lost
            self.phase_log.append((self.updates, "lost", round(share, 4)))

    def _draw_systematic(self, n):
        """Systematic (low-variance) resampling to n guesses from the weighted set (the same guesses may be drawn more than once)."""
        positions = (self.rng.random() + np.arange(n)) / n
        cumulative = np.cumsum(self.weights)
        cumulative[-1] = 1.0
        chosen = np.searchsorted(cumulative, positions)
        self.particles = self.particles[chosen].copy()
        self.weights = np.full(n, 1.0 / n)
        self.count = n
        self.resamples += 1

    def _resample(self):
        """LOST: systematic resampling to start_guess_count guesses. LOCATED: AMCL's KLD sampling."""
        if self.phase == "lost":
            self._draw_systematic(int(self.so["start_guess_count"]))
        else:
            self._resample_kld()

    def whole_map_candidates(self, ranges, states):
        """Scores every candidate pose over the start mask at one standing scan (the whole-map search, NAV-8): positions on a grid
        of candidate_grid_m inside the mask, headings every candidate_heading_step_deg, the hit tolerance of the lost phase, the same sum-of-cubes
        score. Returns the picks (the best candidates, at least the separation apart), the number of poses scored, and the time and the peak
        traced memory (bytes) of the search. The chunks keep the memory small."""
        t0 = time.perf_counter()
        was_tracing = tracemalloc.is_tracing()
        if not was_tracing:
            tracemalloc.start()
        tracemalloc.reset_peak()
        step = float(self.so["candidate_grid_m"])
        cell = self.cell_m
        x_origin, y_origin = self.grid_x0, self.grid_y0
        xs = np.arange(math.ceil(x_origin / step), math.floor((x_origin + self.grid_nx * cell) / step) + 1) * step
        ys = np.arange(math.ceil(y_origin / step), math.floor((y_origin + self.grid_ny * cell) / step) + 1) * step
        gx, gy = np.meshgrid(xs, ys)
        ix = np.floor((gx - x_origin) / cell).astype(int)
        iy = np.floor((gy - y_origin) / cell).astype(int)
        inside = (ix >= 0) & (ix < self.grid_nx) & (iy >= 0) & (iy < self.grid_ny)
        keep = np.zeros(gx.shape, bool)
        keep[inside] = self.start_mask[iy[inside], ix[inside]]
        px, py = gx[keep], gy[keep]
        headings = np.arange(-math.pi, math.pi, math.radians(float(self.so["candidate_heading_step_deg"])))
        idx = self.beam_index
        ok = np.asarray(states)[idx] == RANGE
        r = np.asarray(ranges, float)[idx][ok]
        a = self.beam_angles[idx][ok]
        sigma = float(self.so["lost_hit_sd_m"])
        per_chunk = max(1, int(self.so["candidate_chunk_poses"]) // headings.size)
        scores, xs_out, ys_out, hs_out = [], [], [], []
        for start in range(0, px.size, per_chunk):
            cx, cy = px[start:start + per_chunk], py[start:start + per_chunk]
            x = np.repeat(cx, headings.size)
            y = np.repeat(cy, headings.size)
            h = np.tile(headings, cx.size)
            scores.append(self.pose_scores(x, y, h, r, a, sigma))
            xs_out.append(x)
            ys_out.append(y)
            hs_out.append(h)
        scores = np.concatenate(scores) if scores else np.zeros(0)
        all_x = np.concatenate(xs_out) if xs_out else np.zeros(0)
        all_y = np.concatenate(ys_out) if ys_out else np.zeros(0)
        all_h = np.concatenate(hs_out) if hs_out else np.zeros(0)
        picks = pick_separated(all_x, all_y, all_h, scores, int(self.so["candidate_count"]),
                               float(self.so["candidate_min_separation_m"]), float(self.so["candidate_min_separation_deg"]))
        elapsed = time.perf_counter() - t0
        _, peak = tracemalloc.get_traced_memory()
        if not was_tracing:
            tracemalloc.stop()
        return picks, {"poses_scored": int(scores.size), "positions": int(px.size), "headings": int(headings.size),
                       "time_s": elapsed, "peak_bytes": int(peak)}

    def spread_candidates(self, picks):
        """Seeds candidate_guesses_each guesses around each pick (normal spread in position and heading), uniform weights."""
        each = int(self.so["candidate_guesses_each"])
        base = np.repeat(np.arange(len(picks)), each)
        cx = np.array([p[0] for p in picks])[base]
        cy = np.array([p[1] for p in picks])[base]
        ch = np.array([p[2] for p in picks])[base]
        n = base.size
        x = cx + self.rng.normal(0.0, float(self.so["candidate_spread_m"]), n)
        y = cy + self.rng.normal(0.0, float(self.so["candidate_spread_m"]), n)
        h = np.mod(ch + self.rng.normal(0.0, math.radians(float(self.so["candidate_spread_deg"])), n) + math.pi, TWO_PI) - math.pi
        self.particles = np.stack([x, y, h], axis=1)
        self.weights = np.full(n, 1.0 / n)
        self.count = n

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

    def _resample_kld(self):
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
    """The raw lidar points in the base frame (metres), from the mount and the beam angles, with no map and no pose. Each RANGE beam gives its
    return. Each TOO_CLOSE beam (an object nearer than the lidar's minimum range) gives three points along its beam from the mount, at 0, half
    and all of the minimum range: the object lies somewhere in that stretch, and these points catch it in the circle and in the creep strip
    (navigation stage 5 fix, NAV-8)."""
    states = np.asarray(scan.states)
    ok = states == RANGE
    r = np.asarray(scan.ranges, float)[ok]
    a = np.asarray(lidar.beam_angles, float)[ok]
    mount_x, mount_y = float(lidar.mount[0]), float(lidar.mount[1])
    pts = np.stack([mount_x + r * np.cos(a), mount_y + r * np.sin(a)], axis=1)
    near_a = np.asarray(lidar.beam_angles, float)[states == TOO_CLOSE]
    if near_a.size:
        min_range = float(lidar.specs["min_range_m"])
        samples = np.array([0.0, 0.5, 1.0]) * min_range          # the object lies within min_range of the mount along its beam
        sx = mount_x + np.outer(samples, np.cos(near_a))
        sy = mount_y + np.outer(samples, np.sin(near_a))
        pts = np.vstack([pts, np.stack([sx.ravel(), sy.ravel()], axis=1)])
    return pts


def clear_circle(lidar, scan, radius_m):
    """True when no raw return lies inside the circle of radius_m about the turning centre (the base origin)."""
    pts = raw_return_points(lidar, scan)
    if pts.size == 0:
        return True, float("inf")
    nearest = float(np.min(np.hypot(pts[:, 0], pts[:, 1])))
    return nearest > radius_m, nearest


def forward_clear(lidar, scan, half_width_m, half_length_m, step_m, clearance_m):
    """True when no raw return lies in the strip the footprint grown by clearance_m sweeps through the next step_m of forward travel: forward of
    the footprint's front by at most step_m plus clearance_m, and sideways within the half-width plus clearance_m. Raw scan only."""
    pts = raw_return_points(lidar, scan)
    if pts.size == 0:
        return True
    width = half_width_m + clearance_m
    reach = half_length_m + step_m + clearance_m
    return not bool(np.any((pts[:, 0] > half_length_m) & (pts[:, 0] <= reach) & (np.abs(pts[:, 1]) <= width)))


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
    min_range = float(lidar.specs["min_range_m"])
    reach = np.where(states == RANGE, ranges, np.where(states == TOO_CLOSE, min_range, max_range_m))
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


def pick_separated(x, y, h, scores, count, min_sep_m, min_sep_deg):
    """The `count` best poses by score, each at least min_sep_m apart in position OR min_sep_deg apart in heading from every pose already kept
    (a pose closer than both is skipped). Returns a list of (x, y, h, score), best first."""
    order = np.argsort(-scores, kind="stable")
    picks = []
    for k in order:
        if len(picks) >= count:
            break
        xk, yk, hk = float(x[k]), float(y[k]), float(h[k])
        clash = False
        for px_, py_, ph_, _ in picks:
            if math.hypot(xk - px_, yk - py_) < min_sep_m and abs(wrap_angle(hk - ph_)) < math.radians(min_sep_deg):
                clash = True
                break
        if not clash:
            picks.append((xk, yk, hk, float(scores[k])))
    return picks


class SelfOrientation:
    """The procedure: feed it each tick's odometry (on_tick) and each scan (on_scan), call after_tick every tick, and follow command().

    States: idle (no scan yet), creep (forward to clear space when the circle is not clear; navigation stage 5 fix), turn, face (turn to the
    open direction), drive (the 0.5 m retry drive), confident (stop, handed over), stopped (with a reason), tracking (after the handover,
    watching for lost again) and lost (the tracking rule fired: start again).
    """

    def __init__(self, lidar, maps, model, seed=None, specs=None, alphas=None, so_specs=None, remembered_pose=None, camera=None):
        """remembered_pose (navigation stage 6): (x, y, heading) of the robot's stored last parked pose. None: the full self-orientation (the whole-map
        start). Given: the guesses start around it, the turn stops at confidence (no 360 degrees), and a full turn without confidence falls back to the
        full self-orientation (see _fall_back_to_full).
        camera (item 3g, NAV-70 to NAV-73): the neck camera stand-in (see src/depth_check.py). None: no depth check and no camera confirmation (the
        lidar-only procedure as before). Given: the upper-body check before each move, and the camera confirmation before confidence."""
        self.lidar = lidar
        self.maps = maps
        self.so = dict(SO if so_specs is None else so_specs)
        self.remembered_pose = None if remembered_pose is None else tuple(float(v) for v in remembered_pose)
        self.fallback_time_s = None     # the time the remembered start fell back to the full procedure (None: it did not)
        self.loc = SelfOrientationLocalizer(lidar, maps, seed=seed, specs=specs, alphas=alphas, so_specs=self.so,
                                            remembered_pose=self.remembered_pose)
        self.depth = None if camera is None else DepthChecker(model, camera, base_rest_height(model))   # item 3g (NAV-70 to NAV-73)
        self.camera_log = []            # (time s, state, the confirmation's result) at each camera confirmation (item 3g)
        self.upper_blocks = []          # (time s, where, nearest band point m or None, reason, (checked, unseen, hidden) or None) at each upper-body refusal (item 3g, NAV-115)
        self.confirm_rejects = 0        # confidence declared by the lidar tests but refused by the camera (item 3g)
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
        self.creep_done_m = 0.0         # reported forward distance of the creep (m)
        self.creep_first_nearest_m = None   # the nearest return when the creep began (m); None when no creep
        self.search = None              # the whole-map search's numbers: picks, time, peak memory
        self.confirmed_turn_rad = None  # the reported turn when confidence was declared (NAV-9; None until then)
        self.handover_time_s = None     # the time of the handover (end of the turn, or at once outside a turn) (NAV-9)
        self.handover_estimate = None   # the reported pose handed over (NAV-9)
        self.handover_turn_rad = None   # the reported turn of this try at the handover (NAV-9; at least 2 pi when the turn ran to the end)
        self.look_next = None           # NAV-116: the move the procedure makes after the stop it is at ("turn", "face", "creep", "drive", or "end")
        self.look_until = 0.0           # NAV-116: the time (s) the current stop's checks run (after the dwell)
        self.look_first = False         # NAV-116: the stop starts a try (its circle checks run)
        self.seg_turn_rad = 0.0         # NAV-116: turned in place since the last stop (the step)
        self.seg_forward_m = 0.0        # NAV-116: driven or crept since the last stop (the step)
        self.confirm_pending = False    # NAV-116: the lidar tests asked for the camera confirmation; it runs at the next stop

    # ---- the commands the test (or the robot) follows
    def command(self):
        """The motion asked for now: ("turn", rad/s), ("drive", m/s), ("follow", 0) while tracking, or ("stop", 0)."""
        rate = math.radians(float(self.so["turn_rate_deg_s"]))
        if self.state == "turn":
            return ("turn", rate)
        if self.state == "face":
            return ("turn", rate if self.face_target_rad >= 0.0 else -rate)
        if self.state in ("drive", "creep"):
            return ("drive", float(self.so["lost_drive_speed_mps"]))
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
            self.seg_turn_rad += turn
            if self.state == "face":
                self.face_done_rad += turn
        elif self.state == "drive":
            self.driven_m += forward
            self.seg_forward_m += forward
        elif self.state == "creep":
            self.creep_done_m += forward
            self.seg_forward_m += forward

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
            if self.search is None and self.remembered_pose is None:
                self._whole_map_start()
            if self.depth is not None:
                self.depth.begin_look()     # NAV-116: the robot is standing still here, so the camera checks may run
            clear, nearest = self._circle_clear()
            self.clear_nearest_m = nearest
            if clear:
                self._begin_turn()
                return
            self.creep_first_nearest_m = nearest
            if not self.so["allow_creep_while_lost"]:
                self._stop("start not clear: N7 forbids the creep")      # NAV-40: the creep is governed by its own switch (True in the build)
                return
            if self._stepped():             # NAV-116: lost: the first creep step starts at a stop (the checks of the step)
                self.look_first = False
                self._want("creep")
                return
            self.state = "creep"            # not lost (a remembered start): as on main, the camera checks run on each creep scan
            self._creep_tests()
            return
        if self.state == "creep":
            if scan_now:
                self._creep_tests()
            return
        if self.state == "look":            # NAV-116: a stop; the checks of the next move run when the dwell is over
            if scan_now:
                self._scan_tests()
            if self.time_s >= self.look_until:
                self._finish_look()
            return
        if scan_now and self.state in ("idle", "turn", "face", "drive", "tracking"):
            self._scan_tests()
        if self.state == "tracking" or self.state == "lost":
            return
        if self._stepped() and self._step_done():
            self._want(self.state)          # NAV-116: the next step of the turn, after a stop and its checks
            return
        if self.state == "turn" and self.turn_done_rad >= TWO_PI:
            if self._stepped():
                self._want("end")           # NAV-116: the turn is complete: a stop for a pending camera confirmation, then hand over or the next try
            elif self.confident_time_s is not None:
                self._hand_over()           # confident during this turn: the turn is complete, hand over (NAV-9)
            else:
                self._end_try()
        elif self.state == "face" and self.face_done_rad >= abs(self.face_target_rad):
            self.driven_m = 0.0
            self._enter_drive()
        elif self.state == "drive" and self.driven_m >= float(self.so["open_check_drive_m"]):
            self.tries += 1
            self.turn_done_rad = 0.0
            if self._stepped():
                self._start_turn()
            elif self._turn_clear_or_stop():    # not lost: the circle check before the next try's turn, as on main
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
        fshare, _ = good_fit_share(self.maps, self.lidar, self.loc.scan_pose(), self._latest_scan(), float(self.so["good_fit_range_m"]))   # the scan's own pose (NAV-10)
        self.fit_log.append((round(self.time_s, 3), round(cshare, 4), round(fshare, 4)))
        cluster_ok = cshare >= float(self.so["cluster_share"])
        fit_ok = fshare >= float(self.so["good_fit_share"])
        if self.state == "tracking":
            self.lost_run = self.lost_run + 1 if not fit_ok else 0
            if self.lost_run >= int(self.so["lost_scans"]):
                self.state = "lost"
                self.status = "lost again"
            return
        located = self.loc.phase == "located"    # the confidence test counts only once located (navigation stage 5 fix, NAV-8)
        self.confirm_run = self.confirm_run + 1 if (cluster_ok and fit_ok and located) else 0
        if self.confirm_run >= int(self.so["confirm_scans"]) and self.confident_time_s is None:
            if self._stepped():             # NAV-116: lost: the camera confirmation (item 3g, NAV-71 to NAV-73) runs at the next stop, not while moving
                self.confirm_pending = True
                return
            if self.depth is not None:      # not lost (a remembered start): the camera must agree with the map's fixtures before confidence is declared (as on main)
                self.depth.begin_look()     # a fresh render for this check (the stepped path's cache is cleared only at stops)
                result = self.depth.confirm(self.reported_pose())
                self.camera_log.append((round(self.time_s, 3), self.state, result, self.reported_pose()))
                if not result["passed"]:
                    self.confirm_run = 0    # refused: the robot stays lost and goes on searching (the next confirmation needs confirm_scans again)
                    self.confirm_rejects += 1
                    return
            # Confidence is declared now (NAV-9). In a turn the turn goes on to 360 degrees first; outside one the pose is handed over now.
            self.confident_time_s = self.time_s
            self.confident_estimate = self.reported_pose()
            self.confirmed_turn_rad = self.turn_done_rad
            if self.state == "turn" and self.remembered_pose is not None:
                self.status = "remembered start: confident, handing over"   # navigation stage 6: the turn stops at confidence
                self._hand_over()
            elif self.state == "turn":
                self.status = "confirmed, turning on"    # the handover comes at 360 degrees (NAV-9)
            else:
                self._hand_over()

    def reported_pose(self):
        """The pose the robot reports now (NAV-9): the filter's reported pose (see the module docstring)."""
        return self.loc.reported_pose()

    def _hand_over(self):
        """The handover: the state becomes confident and the reported pose is given away (NAV-9)."""
        self.state = "confident"
        self.status = "confident"
        self.handover_time_s = self.time_s
        self.handover_estimate = self.reported_pose()
        self.handover_turn_rad = self.turn_done_rad

    def _begin_turn(self):
        """The clear circle holds: the first try's full turn starts now."""
        self.tries = 1
        self.turn_done_rad = 0.0
        self._start_turn()

    def _stepped(self):
        """David 2026-12-24 (row M1048): the stepped turn with its stops runs ONLY WHEN THE ROBOT IS LOST and has a camera. Lost is what main already
        uses to start a whole-map search: remembered_pose is None (a start with no remembered pose, a failed full turn of a remembered start
        (_fall_back_to_full sets it to None), or lost again (localizer_runtime starts a new procedure with no remembered pose)). A remembered start
        keeps main's moving camera checks."""
        return self.depth is not None and self.remembered_pose is None

    def _start_turn(self):
        """A turn in place starts (a try's turn). Lost with a camera: it starts at a stop, the checks of the try run there (NAV-116). Otherwise at once."""
        if not self._stepped():
            self.state = "turn"
            return
        self.look_first = True
        self._want("turn")

    # ---- NAV-116: stops. With a camera every move while lost is preceded by a stop at which the camera checks run (the camera only runs
    # while the robot stands still). Without a camera _want is a plain state change, so the lidar-only procedure is unchanged.
    def _want(self, nxt):
        """The next move is nxt. With a camera the robot stops first (look_dwell_s), and the checks of that move run at the stop."""
        if not self._stepped():
            self.state = nxt
            return
        self.depth.begin_look()
        self.look_next = nxt
        self.look_until = self.time_s + float(self.so["look_dwell_s"])
        self.state = "look"

    def _step_done(self):
        """With a camera: the turn in place (or the face turn) has made its step (look_turn_step_deg) and is not complete."""
        step = math.radians(float(self.so["look_turn_step_deg"]))
        if self.state == "turn":
            return self.turn_done_rad < TWO_PI and self.seg_turn_rad >= step
        if self.state == "face":
            return self.face_done_rad < abs(self.face_target_rad) and self.seg_turn_rad >= step
        return False

    def _finish_look(self):
        """NAV-116: the stop is over. A pending camera confirmation runs first; then the checks of the next move. The move starts when they pass;
        otherwise the procedure stops with the reason (the checks record what they saw in upper_blocks)."""
        nxt = self.look_next
        if self.confirm_pending:
            self._camera_confirm(nxt)
            if self.state == "confident":
                return
        if nxt == "end":
            if self.confident_time_s is not None:
                self._hand_over()
            else:
                self._end_try()
            return
        if not self._look_checks(nxt):
            return
        self.look_first = False
        self.seg_turn_rad = 0.0
        self.seg_forward_m = 0.0
        self.state = nxt

    def _camera_confirm(self, nxt):
        """The camera confirmation (item 3g, NAV-71 to NAV-73), at a stop. Refused: the robot stays lost and the search goes on. Passed: confidence
        is declared (NAV-9): in a turn the turn goes on to 360 degrees first, otherwise the pose is handed over now."""
        result = self.depth.confirm(self.reported_pose())
        self.camera_log.append((round(self.time_s, 3), nxt, result, self.reported_pose()))
        self.confirm_pending = False
        if not result["passed"]:
            self.confirm_run = 0    # refused: the robot stays lost and goes on searching (the next confirmation needs confirm_scans again)
            self.confirm_rejects += 1
            return
        self.confident_time_s = self.time_s
        self.confident_estimate = self.reported_pose()
        self.confirmed_turn_rad = self.turn_done_rad
        if nxt in ("turn", "end") and self.remembered_pose is not None:
            self.status = "remembered start: confident, handing over"   # navigation stage 6: the turn stops at confidence
            self._hand_over()
        elif nxt in ("turn", "end"):
            self.status = "confirmed, turning on"    # the handover comes at 360 degrees (NAV-9)
        else:
            self._hand_over()

    def _look_checks(self, nxt):
        """The checks of the move about to be made, at a stop (NAV-115, NAV-116). True: the move may start. Otherwise the procedure is stopped with
        the reason and the block is recorded in upper_blocks."""
        if nxt in ("turn", "face"):
            if self.look_first:
                clear, nearest = self._circle_clear()     # the lidar circle and the band check of the circle (NAV-70)
                if not clear:
                    self._stop(f"no clear circle to turn in (try {self.tries}, item 3g)")
                    return False
            sign = -1.0 if (nxt == "face" and self.face_target_rad < 0.0) else 1.0
            res = self.depth.turn_sweep(sign * math.radians(float(self.so["look_turn_step_deg"])))
            if res["blocked"]:
                self.upper_blocks.append((round(self.time_s, 3), "turn sweep", None, "unseen", (res["checked"], res["unseen"], res["hidden"])))
                self._stop("no clear space to turn: the arms' sweep is not seen (item 3g, NAV-115)")
                return False
            return True
        if nxt == "creep":
            step, clearance = float(self.so["creep_step_m"]), float(self.so["creep_clearance_m"])
            blocked, _ = self.depth.forward_blocked(self.half_length_m, self.half_length_m + step + clearance, self.half_width_m + clearance)
            if blocked:
                self.upper_blocks.append((round(self.time_s, 3), "creep strip", None, "band point", None))
                self._stop("no clear space to turn: upper body in the strip (item 3g)")
                return False
            res = self.depth.drive_sweep(step)
            if res["blocked"]:
                self.upper_blocks.append((round(self.time_s, 3), "creep sweep", None, "unseen", (res["checked"], res["unseen"], res["hidden"])))
                self._stop("no clear space to turn: the arms' sweep is not seen (item 3g, NAV-115)")
                return False
            return True
        if nxt == "drive":
            length = float(self.so["open_check_drive_m"]) + float(self.so["open_check_margin_m"]) + self.half_length_m
            blocked, _ = self.depth.forward_blocked(0.0, length, self.half_width_m + float(self.so["open_check_margin_m"]))
            if blocked:
                self.upper_blocks.append((round(self.time_s, 3), "retry corridor", None, "band point", None))
                self._stop("retry drive blocked: upper body in the corridor (item 3g)")
                return False
            res = self.depth.drive_sweep(float(self.so["open_check_drive_m"]) + float(self.so["open_check_margin_m"]))
            if res["blocked"]:
                self.upper_blocks.append((round(self.time_s, 3), "retry sweep", None, "unseen", (res["checked"], res["unseen"], res["hidden"])))
                self._stop("retry drive blocked: the arms' sweep is not seen (item 3g, NAV-115)")
                return False
            return True
        return True

    def _whole_map_start(self):
        """The global start (NAV-8, the only one): one scan with the robot standing still, the candidate search over the start mask, then the seeded guesses."""
        picks, info = self.loc.whole_map_candidates(self.loc.scan_ranges, self.loc.scan_states)
        if len(picks) < int(self.so["candidate_count"]):
            info["candidates_found"] = len(picks)
        self.loc.spread_candidates(picks)
        info["picks"] = [(round(x, 3), round(y, 3), round(math.degrees(h), 1), round(s, 1)) for x, y, h, s in picks]
        self.search = info

    def _creep_tests(self):
        """Each scan while creeping: the clear circle holds -> the turn starts; forward blocked, or the creep limit reached -> stop;
        otherwise creep on (the drive command is unchanged). Lost with a camera: the lidar only, the camera checks wait for the next stop (NAV-116).
        Not lost (a remembered start): the camera checks run on each scan, as on main."""
        if self._stepped():
            clear, nearest = clear_circle(self.lidar, self._latest_scan(), self.clear_radius_m)
        else:
            if self.depth is not None:
                self.depth.begin_look()
            clear, nearest = self._circle_clear()
        self.clear_nearest_m = nearest
        if clear:
            self._begin_turn()
            return
        if self.creep_done_m >= float(self.so["creep_max_m"]):
            self._stop("no clear space to turn")
            return
        if not forward_clear(self.lidar, self._latest_scan(), self.half_width_m, self.half_length_m,
                             float(self.so["creep_step_m"]), float(self.so["creep_clearance_m"])):
            self._stop("no clear space to turn")
            return
        if self._stepped():             # NAV-116: lost: the next creep step (creep_step_m) starts at a stop, where the upper-body checks run
            if self.seg_forward_m >= float(self.so["creep_step_m"]):
                self._want("creep")
        elif self.depth is not None:    # not lost: item 3g as on main: the upper body in the forward strip (the same strip as the lidar's, at the neck's pan 0)
            step, clearance = float(self.so["creep_step_m"]), float(self.so["creep_clearance_m"])
            self.depth.begin_look()
            blocked, _ = self.depth.forward_blocked(self.half_length_m, self.half_length_m + step + clearance, self.half_width_m + clearance)
            if blocked:
                self.upper_blocks.append((round(self.time_s, 3), "creep strip", None, "band point", None))
                self._stop("no clear space to turn: upper body in the strip (item 3g)")

    # ---- item 3g: the depth check before a move while lost (src/depth_check.py); with no camera these return the lidar-only answer
    def _circle_clear(self):
        """The clear circle: the lidar's raw-scan circle, and (with a camera) no band point of the depth check inside the same circle. Returns
        (clear, nearest lidar return m). Lost with a camera it is called only where the robot stands still (idle, or a stop); a remembered start calls it as main does."""
        clear, nearest = clear_circle(self.lidar, self._latest_scan(), self.clear_radius_m)
        if not clear or self.depth is None:
            return clear, nearest
        blocked, band_nearest = self.depth.circle_blocked(self.clear_radius_m)
        if blocked:
            self.upper_blocks.append((round(self.time_s, 3), "circle", band_nearest, "band point", None))
            return False, nearest
        return True, nearest

    def _turn_clear_or_stop(self):
        """Not lost (a remembered start), before a turn in place after the first (the next try), as on main: the clear circle must hold; otherwise stop.
        True when the turn may start. With no camera this is True (the lidar-only procedure as before)."""
        if self.depth is None:
            return True
        self.depth.begin_look()
        clear, _ = self._circle_clear()
        if not clear:
            self._stop(f"no clear circle to turn in (try {self.tries}, item 3g)")
        return clear

    def _enter_drive(self):
        """The retry drive starts. Lost with a camera: the corridor check (band points and the arms' sweep) runs at a stop first (NAV-116, item 3g).
        Not lost with a camera: the corridor check of main, at once. Without a camera the drive starts at once (the N7 rule has stopped it before)."""
        if self._stepped():
            self._want("drive")
            return
        if self.depth is not None:
            self.depth.begin_look()
            length = float(self.so["open_check_drive_m"]) + float(self.so["open_check_margin_m"]) + self.half_length_m
            blocked, _ = self.depth.forward_blocked(0.0, length, self.half_width_m + float(self.so["open_check_margin_m"]))
            if blocked:
                self.upper_blocks.append((round(self.time_s, 3), "retry corridor", None, "band point", None))
                self._stop("retry drive blocked: upper body in the corridor (item 3g)")
                return
        self.state = "drive"

    def start_tracking(self):
        """After the handover: keep watching the good fit (the lost-again rule). The filter keeps updating on the motion."""
        self.state = "tracking"
        self.lost_run = 0

    def _fall_back_to_full(self):
        """Remembered start (navigation stage 6): a full turn without confidence. The full self-orientation takes over as built: the whole-map start
        from a standing scan (idle), then the normal tries. The remembered turn does not count as a try."""
        self.fallback_time_s = round(self.time_s, 3)
        self.remembered_pose = None
        self.loc.phase = "lost"
        self.loc.phase_log.append((self.loc.updates, "fallback to whole-map start", None))
        self.search = None
        self.tries = 0
        self.turn_done_rad = 0.0
        self.confirm_run = 0
        self.state = "idle"
        self.status = "remembered start failed: full self-orientation"

    def _end_try(self):
        """A full turn without confidence: give up after the third try, else drive towards the most open direction and turn again."""
        self.tries_log.append((self.tries, round(self.time_s, 3), round(self.turn_done_rad, 4), False))
        if self.remembered_pose is not None:
            self._fall_back_to_full()
            return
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
        # NAV-70 (item 3g): with a camera the retry drive is allowed when the checks show it clear; without one the N7 rule applies (NAV-15)
        retry_allowed = bool(self.so["allow_forward_before_confident"]) or (bool(self.so["allow_checked_moves_while_lost"]) and self.depth is not None)
        if not retry_allowed:
            self._stop("full turn failed: N7 forbids the retry drive")   # N7 (NAV-15): the retry drive is a forward move before confidence
            self.guess_snapshot = (self.loc.particles.copy(), self.loc.weights.copy())
            return
        if not self._stepped() and not self._turn_clear_or_stop():    # not lost: the face turn is in place, the circle must be clear first (item 3g, as on main)
            self.guess_snapshot = (self.loc.particles.copy(), self.loc.weights.copy())
            return
        self.open_choices.append((self.tries, angle, reach))
        self.face_target_rad = angle
        self.face_done_rad = 0.0
        self.driven_m = 0.0
        self.look_first = True          # NAV-116: the face turn (if any) is a new try's turn: its circle checks run at the stop
        if abs(angle) >= math.radians(0.5):
            self._want("face")
        else:
            self._enter_drive()

    def _stop(self, reason):
        self.state = "stopped"
        self.status = "stopped"
        self.reason = reason
