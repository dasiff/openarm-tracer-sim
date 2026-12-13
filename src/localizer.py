"""The particle filter (navigation stage 4): where the robot is, from the lidar scans and the odometry, against the localization map.

Design plan section 13.1; decision rows NAV-3 (the baseline floor, David 2026-12-08) and NAV-4 (the build choices and values).

What the filter may read (the no-peeking rule, checked by experiments/four_doors_guard_test.py):
  * SENSORS: the lidar scan's measured ranges and beam states (LidarScan.ranges, LidarScan.states), the lidar's mount and beam angles (fixed
    numbers of the sensor), and the odometry's reported motion: the reported forward distance, the reported turn, and the odometry pose they
    add up to (OdometryTick.reported_*, odometry_x_m, odometry_y_m, odometry_heading_rad);
  * the MAP: the localization map's distance grid and its grid geometry (src/localization_map.py).
It never reads the simulator, the scan's truth fields (origin, yaw, hit_geom, hit_dist) or the odometry's true_* fields.

STAGE 4 TEST STAND-IN: the start pose is given by the test harness, through the oracle. Stage 5 (self-orientation) replaces it.
The estimate is LOGGED ONLY: it is not written into the world model and nothing drives on it (stage 6).

Method, as AMCL (ROS 2 nav2_amcl) does it:
  * Motion: the odometry motion model. The odometry motion since the last update is split into a first rotation, a translation and a second
    rotation; each particle receives each part with its own Gaussian noise. The four alphas are derived in code (believed_alphas): the believed
    random error is the believed_error_factor (1 since NAV-50; was 2) times the injected realistic random error at the update spacing, and the cross terms are the
    small PROVISIONAL values of LOCALIZER_SPECS. The believed model is separate from the injected odometry error, on purpose.
  * Correction: the likelihood-field model. Each usable beam's endpoint is placed in the room as seen from each particle, and the distance grid
    is read there (outside the map: the maximum distance). Per beam: pz = hit_weight * exp(-d^2 / (2 hit_sd^2)) + baseline_floor_weight / max_range
    (AMCL's z_hit and z_rand). A particle's score is the SUM OF CUBES of pz over its beams (AMCL's heuristic), and its weight is multiplied by it.
  * Resampling: systematic (low-variance), only when the effective particle count falls below a set share of the particle count.
  * Updates: only when the robot has travelled or turned enough since the last update AND a new scan has arrived. No update while standing still.
  * Scan timing (NAV-6, as AMCL): a scan is scored at the odometry pose it was taken at, not at the pose when the update runs. The motion from
    the last update to the scan is applied before scoring; the motion from the scan to now is applied after it. The scan's age is logged.
"""

import math
from collections import namedtuple

import numpy as np

from src import robot_specs
from src.lidar import RANGE
from src.odometry import random_error_sizes, wrap_angle

# One logged update. The estimate and the spreads are the filter's own (logged only; nothing uses them yet).
UpdateRecord = namedtuple("UpdateRecord", "time travelled_m turned_rad rot1_rad trans_m rot2_rad scan_age_s usable_beams effective_particles resampled "
                                          "estimate_x_m estimate_y_m estimate_heading_rad position_spread_m heading_spread_rad cov_xx_m2 cov_xy_m2 cov_yy_m2")

ALPHA_MOTION_THRESHOLD_M = 0.01  # AMCL's rule: below 1 cm of translation the first rotation is taken as zero


def _update_motions(poses):
    """AMCL's split of each update between consecutive odometry poses (motion_split): a list of (rot1, trans, rot2, yaw_at_start)."""
    return [motion_split(a, b) + (a[2],) for a, b in zip(poses[:-1], poses[1:])]


def _straight_drive_motions(length_m, spacing_m):
    """The updates of a straight drive of length_m metres, made of updates of spacing_m metres (heading 0)."""
    n = int(round(length_m / spacing_m))
    return _update_motions([(i * spacing_m, 0.0, 0.0) for i in range(n + 1)])


def _turn_in_place_motions(angle_rad, spacing_rad):
    """The updates of a turn in place of angle_rad radians, made of updates of spacing_rad radians (no translation)."""
    n = int(round(angle_rad / spacing_rad))
    return _update_motions([(0.0, 0.0, i * spacing_rad) for i in range(n + 1)])


def _position_coefficient(motions, share):
    """The believed position covariance per unit alpha, summed over the updates: share(rot1, trans, rot2) times the outer product of the update's
    translation direction (yaw at the start + rot1). Returns a 2 x 2 array (metres squared)."""
    m = np.zeros((2, 2))
    for rot1, trans, rot2, yaw in motions:
        u = np.array([math.cos(yaw + rot1), math.sin(yaw + rot1)])
        m += share(rot1, trans, rot2) * np.outer(u, u)
    return m


def _heading_coefficient(motions, share):
    """The believed heading variance per unit alpha, summed over the updates (radians squared)."""
    return float(sum(share(rot1, trans, rot2) for rot1, trans, rot2, _ in motions))


def believed_alphas(odometry_specs=None, localizer_specs=None):
    """The four AMCL odometry-model alphas the filter believes in (NAV-4, cross-term fix of 2026-12-08).

    One rule for all four. The filter believes the realistic odometry error TIMES believed_error_factor (1 since NAV-50; was 2, which covered the biases
    the filter does not know). For each reference motion, the believed spread is the target, and the alpha is the target squared over the coefficient
    that AMCL's model gives for the REAL update sequence of that motion. The update sequence is made with AMCL's split of each update (motion_split:
    first rotation, translation, second rotation), at the update spacing (0.05 m, 3 degrees).

    AMCL's model, per update (alphas a1 to a4): the heading noise has variance a1 (rot1^2 + rot2^2) + 2 a2 trans^2; the translation noise has
    variance a3 trans^2 + a4 (rot1^2 + rot2^2) and points along yaw + rot1. The four targets and their coefficients:
      * alpha3 (translation from translation): a straight drive of 3 m (odometry reference) has believed sd factor x sigma_d x sqrt(3) = 0.06 m.
        Coefficient: sum of trans^2 over the updates (60 updates of 0.05 m), summed along the drive. alpha3 = target^2 / coefficient.
      * alpha1 (rotation from rotation): a turn in place of 90 degrees has believed heading sd factor x sigma_t x sqrt(pi/2) = 3.6 degrees.
        Coefficient: sum of (rot1^2 + rot2^2) over the updates (30 updates of 3 degrees). alpha1 = target^2 / coefficient.
      * alpha4 (translation from rotation, the cross term): the same 90 degree turn in place adds 1 cm of believed position spread (sqrt of the larger
        eigenvalue of the position covariance). Coefficient: the largest eigenvalue of the sum over the updates of (rot1^2 + rot2^2) times the outer
        product of each update's translation direction. alpha4 = target^2 / that eigenvalue.
      * alpha2 (rotation from translation, the cross term): a 1 m drive in 5 cm updates adds 0.5 degrees of believed heading spread.
        Coefficient: sum of 2 trans^2 over the updates (20 updates). alpha2 = target^2 / coefficient.
    The sigmas are the realistic targets of ODOMETRY_SPECS (random_error_sizes); the 1 cm and 0.5 degree cross-term targets are in LOCALIZER_SPECS.

    Args:
        odometry_specs (dict or None): Defaults to robot_specs.ODOMETRY_SPECS.
        localizer_specs (dict or None): Defaults to robot_specs.LOCALIZER_SPECS.

    Returns:
        dict: "alpha1" to "alpha4", and the targets and coefficients used (see the keys returned).
    """
    od = robot_specs.ODOMETRY_SPECS if odometry_specs is None else odometry_specs
    ls = robot_specs.LOCALIZER_SPECS if localizer_specs is None else localizer_specs
    sigma_distance, sigma_turn = random_error_sizes(od)
    factor = float(ls["believed_error_factor"])
    d_u = float(ls["update_after_moved_m"])
    t_u = math.radians(float(ls["update_after_turned_deg"]))
    reference_drive_m = float(od["straight_distance_m"])
    reference_turn_rad = math.radians(float(od["turn_angle_deg"]))
    cross_drive_m = float(ls["cross_term_drive_m"])
    cross_turn_rad = math.radians(float(ls["cross_term_turn_deg"]))

    drive = _straight_drive_motions(reference_drive_m, d_u)
    turn = _turn_in_place_motions(reference_turn_rad, t_u)
    cross_drive = _straight_drive_motions(cross_drive_m, d_u)
    cross_turn = _turn_in_place_motions(cross_turn_rad, t_u)

    target_drive_sd = factor * sigma_distance * math.sqrt(reference_drive_m)                 # metres
    target_turn_sd = factor * sigma_turn * math.sqrt(reference_turn_rad)                    # radians
    target_turn_position = float(ls["believed_cross_turn_position_m"])                      # metres
    target_drive_heading = math.radians(float(ls["believed_cross_drive_heading_deg"]))      # radians

    translation_share = lambda r1, t, r2: t * t
    rotation_share = lambda r1, t, r2: r1 * r1 + r2 * r2
    two_translation_share = lambda r1, t, r2: 2.0 * t * t

    coef_alpha3 = float(np.linalg.eigvalsh(_position_coefficient(drive, translation_share)).max())
    coef_alpha1 = _heading_coefficient(turn, rotation_share)
    coef_alpha4 = float(np.linalg.eigvalsh(_position_coefficient(cross_turn, rotation_share)).max())
    coef_alpha2 = _heading_coefficient(cross_drive, two_translation_share)
    return {
        "alpha1": target_turn_sd ** 2 / coef_alpha1,
        "alpha2": target_drive_heading ** 2 / coef_alpha2,
        "alpha3": target_drive_sd ** 2 / coef_alpha3,
        "alpha4": target_turn_position ** 2 / coef_alpha4,
        "target_drive_sd_m": target_drive_sd, "target_drive_m": reference_drive_m,
        "target_turn_sd_rad": target_turn_sd, "target_turn_rad": reference_turn_rad,
        "target_turn_position_m": target_turn_position, "cross_turn_rad": cross_turn_rad,
        "target_drive_heading_rad": target_drive_heading, "cross_drive_m": cross_drive_m,
        "sigma_distance": sigma_distance, "sigma_turn": sigma_turn,
        "update_distance_m": d_u, "update_turn_rad": t_u,
        "updates_in_reference_drive": len(drive), "updates_in_reference_turn": len(turn),
        "updates_in_cross_drive": len(cross_drive), "updates_in_cross_turn": len(cross_turn),
    }


def motion_split(old_odometry, new_odometry):
    """Splits an odometry motion into AMCL's three parts: the first rotation, the translation and the second rotation.

    Args:
        old_odometry (tuple): (x, y, heading) of the odometry at the last update, in the odometry frame (metres, radians).
        new_odometry (tuple): (x, y, heading) of the odometry now, same frame.

    Returns:
        tuple: (rot1, trans, rot2) in radians, radians, radians. Below 1 cm of translation the first rotation is zero (AMCL).
    """
    dx = new_odometry[0] - old_odometry[0]
    dy = new_odometry[1] - old_odometry[1]
    trans = math.hypot(dx, dy)
    dyaw = wrap_angle(new_odometry[2] - old_odometry[2])
    rot1 = wrap_angle(math.atan2(dy, dx) - old_odometry[2]) if trans > ALPHA_MOTION_THRESHOLD_M else 0.0
    rot2 = wrap_angle(dyaw - rot1)
    return rot1, trans, rot2


class ParticleLocalizer:
    """The particle filter. Feed it the odometry every tick (add_odometry), each new lidar scan (add_scan), and call maybe_update every tick."""

    def __init__(self, lidar, maps, start_pose, seed=None, specs=None, alphas=None):
        """Draws the start guesses around the given start pose and sets up the seeded random numbers.

        Args:
            lidar (Lidar): The lidar of the robot. The filter takes its mount, beam angles and maximum range (sensor settings), never its scans' truth.
            maps (dict): The localization map (src/localization_map.py): "distance" and "meta" (x0, y0, cell_m, shape).
            start_pose (tuple): (x, y, heading) in metres and radians. STAGE 4 TEST STAND-IN: given by the test harness through the oracle;
                stage 5 (self-orientation) replaces it.
            seed (int or None): The filter's random seed. None draws one now; it is kept in self.seed and saved with the log and the run's meta.json.
            specs (dict or None): LOCALIZER_SPECS. Defaults to robot_specs.LOCALIZER_SPECS.
            alphas (dict or None): The believed alphas (believed_alphas()). Defaults to the derivation from the config.
        """
        self.specs = dict(robot_specs.LOCALIZER_SPECS if specs is None else specs)
        self.alphas = believed_alphas(localizer_specs=self.specs) if alphas is None else alphas
        self.lidar_mount_x, self.lidar_mount_y = float(lidar.mount[0]), float(lidar.mount[1])
        self.beam_angles = np.asarray(lidar.beam_angles, float)
        self.beam_count = int(lidar.specs["beam_count"])
        self.max_range_m = float(lidar.specs["max_range_m"])
        self.grid = np.asarray(maps["distance"], float)
        meta = maps["meta"]
        self.grid_x0, self.grid_y0, self.cell_m = float(meta["x0"]), float(meta["y0"]), float(meta["cell_m"])
        self.grid_ny, self.grid_nx = int(meta["shape"][0]), int(meta["shape"][1])
        if seed is None:
            seed = int(np.random.SeedSequence().generate_state(1)[0])
        self.seed = int(seed)
        self.rng = np.random.default_rng(self.seed)
        n = int(self.specs["particle_count"])
        self.count = n
        x0, y0, h0 = (float(v) for v in start_pose)
        self.particles = np.empty((n, 3))
        self.particles[:, 0] = x0 + self.rng.normal(0.0, self.specs["start_spread_xy_m"], n)
        self.particles[:, 1] = y0 + self.rng.normal(0.0, self.specs["start_spread_xy_m"], n)
        self.particles[:, 2] = [wrap_angle(h0 + d) for d in self.rng.normal(0.0, math.radians(self.specs["start_spread_heading_deg"]), n)]
        self.weights = np.full(n, 1.0 / n)
        self.beam_index = np.arange(0, self.beam_count, int(self.specs["beam_stride"]))
        self.odometry_now = None
        self.odometry_at_last_update = None
        self.odometry_time = 0.0
        self.travelled_m = 0.0
        self.turned_rad = 0.0
        self.scan_ranges = None
        self.scan_states = None
        self.scan_odometry = None   # the odometry (x, y, heading) at the tick the newest scan was taken (NAV-6)
        self.scan_time = 0.0        # s: the time of that tick
        self.scan_is_new = False
        self.updates = 0
        self.resamples = 0
        # NAV-9: the reported pose is the last update's estimate carried forward by the odometry motion since that update (AMCL's map-to-odom
        # transform applied to the current odometry pose). The anchor is the estimate and the odometry pose it belongs to.
        self.anchor_pose = None         # (x, y, heading): the estimate at the anchor
        self.anchor_odometry = None     # (x, y, heading): the odometry pose the anchor estimate belongs to
        self.is_moving = False          # the reported speed of the last tick is at or above the base stop limits (NAV-9)
        self.still_s = 0.0              # s: how long the base has been stopped (reported speed below the limits)
        self.moved_since_update = False  # a moving tick since the last update (the stop update needs one)
        self.forced_updates = 0         # updates forced at a stop (NAV-9)

    def add_odometry(self, tick):
        """Takes one control tick of the odometry: its reported motion and its odometry pose. Sensor outputs only.

        Args:
            tick (TickMotion): From src/odometry.py. Only the reported fields and the odometry pose are used.
        """
        pose = (float(tick.odometry_x_m), float(tick.odometry_y_m), float(tick.odometry_heading_rad))
        if self.odometry_at_last_update is None:
            self.odometry_at_last_update = pose  # the first tick sets the reference; no motion yet
        if self.anchor_odometry is None:
            est = self.estimate()
            self.anchor_pose = (est["x_m"], est["y_m"], est["heading_rad"])
            self.anchor_odometry = pose          # the initial guesses belong to the first odometry pose
        dt = float(tick.time) - self.odometry_time if self.odometry_now is not None else 0.0
        if dt > 0.0:
            speed = abs(float(tick.reported_forward_m)) / dt
            turn_rate = abs(float(tick.reported_turn_rad)) / dt
            self.is_moving = speed >= float(self.specs["base_stop_linear_m_s"]) or turn_rate >= float(self.specs["base_stop_angular_rad_s"])
            if self.is_moving:
                self.still_s = 0.0
                self.moved_since_update = True
            else:
                self.still_s += dt
        self.odometry_now = pose
        self.odometry_time = float(tick.time)
        self.travelled_m += abs(float(tick.reported_forward_m))
        self.turned_rad += abs(float(tick.reported_turn_rad))

    def reported_pose(self):
        """The pose the robot reports now (NAV-9): the last update's estimate carried forward by the odometry motion since that update, in the
        robot's own frame (as AMCL's map-to-odom transform applied to the current odometry pose). Its uncertainty is the last update's.
        Before any odometry it is the estimate of the start guesses.

        Returns:
            tuple: (x, y, heading) in metres and radians.
        """
        if self.anchor_pose is None or self.odometry_now is None:
            est = self.estimate()
            return est["x_m"], est["y_m"], est["heading_rad"]
        return self._carried_to(self.odometry_now)

    def scan_pose(self):
        """The pose at the tick of the newest scan (navigation stage 6 fix, NAV-10): the last update's estimate carried forward by the
        odometry motion from the anchor to the scan's own odometry pose. The particles are only valid at the last update, so a scan taken
        after it must be scored at this pose, not at the particle mean (a 1.4 deg heading lag in a 15 deg/s turn fails the good-fit test).

        Returns:
            tuple: (x, y, heading) in metres and radians.
        """
        if self.anchor_pose is None or self.scan_odometry is None:
            est = self.estimate()
            return est["x_m"], est["y_m"], est["heading_rad"]
        return self._carried_to(self.scan_odometry)

    def _carried_to(self, odometry_pose):
        """The anchor estimate carried to an odometry pose (the motion since the anchor, in the anchor's robot frame)."""
        ax, ay, ah = self.anchor_pose
        ox, oy, oh = self.anchor_odometry
        nx, ny, nh = odometry_pose
        dx, dy = nx - ox, ny - oy
        c, s = math.cos(oh), math.sin(oh)
        rx = c * dx + s * dy                     # the motion since the anchor, in the anchor's robot frame
        ry = -s * dx + c * dy
        return (ax + math.cos(ah) * rx - math.sin(ah) * ry, ay + math.sin(ah) * rx + math.cos(ah) * ry,
                wrap_angle(ah + (nh - oh)))

    def add_scan(self, scan):
        """Takes a new lidar scan. Only its measured ranges and beam states are kept (the scan's truth fields are not read).

        The scan is taken at the tick of the last add_odometry call, so the caller adds the odometry of a tick before the scan of that tick (NAV-6):
        that tick's odometry pose and time are kept with the scan.

        Args:
            scan (LidarScan): From src/lidar.py.
        """
        self.scan_ranges = np.asarray(scan.ranges, float)
        self.scan_states = np.asarray(scan.states)
        self.scan_odometry = self.odometry_now
        self.scan_time = self.odometry_time
        self.scan_is_new = True

    def maybe_update(self):
        """Runs one filter update if the robot has moved or turned enough and a new scan has arrived; otherwise does nothing.

        Returns:
            UpdateRecord or None: the record of the update, or None when no update was made.
        """
        if not self.scan_is_new or self.odometry_now is None or self.odometry_at_last_update is None or self.scan_odometry is None:
            return None
        moved = self.travelled_m >= float(self.specs["update_after_moved_m"])
        turned = self.turned_rad >= math.radians(float(self.specs["update_after_turned_deg"]))
        # NAV-9: one update when the base comes to a stop (stopped for base_stop_dwell_s after moving since the last update), on the next scan
        stop_due = (not self.is_moving) and self.still_s >= float(self.specs["base_stop_dwell_s"]) and self.moved_since_update
        if not (moved or turned or stop_due):
            return None
        # NAV-6: the scan is scored at the pose it was taken at. Motion up to the scan, then scoring, then the motion from the scan to now.
        rot1, trans, rot2 = motion_split(self.odometry_at_last_update, self.scan_odometry)
        self._predict(rot1, trans, rot2)
        usable_beams = self._correct()
        later_rot1, later_trans, later_rot2 = motion_split(self.scan_odometry, self.odometry_now)
        self._predict(later_rot1, later_trans, later_rot2)
        scan_age = self.odometry_time - self.scan_time
        effective = self._effective_count()
        estimate = self.estimate()
        resampled = False
        if effective < float(self.specs["resample_below_fraction"]) * self.count:
            self._resample()
            resampled = True
        record = UpdateRecord(time=self.odometry_time, travelled_m=self.travelled_m, turned_rad=self.turned_rad, rot1_rad=rot1, trans_m=trans,
                              rot2_rad=rot2, scan_age_s=scan_age, usable_beams=usable_beams, effective_particles=effective, resampled=resampled,
                              estimate_x_m=estimate["x_m"], estimate_y_m=estimate["y_m"], estimate_heading_rad=estimate["heading_rad"],
                              position_spread_m=estimate["position_spread_m"], heading_spread_rad=estimate["heading_spread_rad"],
                              cov_xx_m2=float(estimate["covariance"][0, 0]), cov_xy_m2=float(estimate["covariance"][0, 1]),
                              cov_yy_m2=float(estimate["covariance"][1, 1]))
        self.odometry_at_last_update = self.odometry_now
        self.anchor_pose = (estimate["x_m"], estimate["y_m"], estimate["heading_rad"])   # the estimate belongs to the odometry pose now (NAV-9)
        self.anchor_odometry = self.odometry_now
        if stop_due and not (moved or turned):
            self.forced_updates += 1
        self.moved_since_update = False
        self.travelled_m = 0.0
        self.turned_rad = 0.0
        self.scan_is_new = False
        self.updates += 1
        return record

    def _predict(self, rot1, trans, rot2):
        """AMCL's odometry motion model: each particle gets the split motion, each part with its own noise (the alphas)."""
        a1, a2, a3, a4 = self.alphas["alpha1"], self.alphas["alpha2"], self.alphas["alpha3"], self.alphas["alpha4"]
        n = self.count
        sd_rot1 = math.sqrt(a1 * rot1 * rot1 + a2 * trans * trans)
        sd_trans = math.sqrt(a3 * trans * trans + a4 * (rot1 * rot1 + rot2 * rot2))
        sd_rot2 = math.sqrt(a1 * rot2 * rot2 + a2 * trans * trans)
        r1 = rot1 - self.rng.normal(0.0, sd_rot1, n)
        t = trans - self.rng.normal(0.0, sd_trans, n)
        r2 = rot2 - self.rng.normal(0.0, sd_rot2, n)
        yaw = self.particles[:, 2]
        self.particles[:, 0] += t * np.cos(yaw + r1)
        self.particles[:, 1] += t * np.sin(yaw + r1)
        self.particles[:, 2] = np.mod(yaw + r1 + r2 + math.pi, 2.0 * math.pi) - math.pi

    def _correct(self):
        """AMCL's likelihood-field correction with the usable beams of the newest scan. Returns the number of beams used."""
        return self._correct_with_sigma(float(self.specs["hit_sd_m"]))

    def _correct_with_sigma(self, sigma):
        """The correction with the given hit standard deviation (metres). Returns the number of beams used."""
        idx = self.beam_index
        ok = self.scan_states[idx] == RANGE
        ranges = self.scan_ranges[idx][ok]
        angles = self.beam_angles[idx][ok]
        if ranges.size == 0:
            return 0
        score = self.pose_scores(self.particles[:, 0], self.particles[:, 1], self.particles[:, 2], ranges, angles, sigma)
        weights = self.weights * score
        total = weights.sum()
        self.weights = weights / total if total > 0 else np.full(self.count, 1.0 / self.count)
        return int(ranges.size)

    def pose_scores(self, x, y, h, ranges, angles, sigma):
        """AMCL's sum-of-cubes score of each pose for the given beams: the likelihood field (hit Gaussian with standard deviation sigma, plus
        the floor) at each beam's end, summed over the beams, cubed per beam.

        Args:
            x, y, h (numpy arrays, equal length): the poses (metres, metres, radians), the robot's base frame.
            ranges, angles (numpy arrays): the usable beams' measured ranges (metres) and beam angles (radians, base frame).
            sigma (float): the hit standard deviation (metres).

        Returns:
            numpy array: one score per pose (not normalised).
        """
        cos_h, sin_h = np.cos(h), np.sin(h)
        origin_x = x + cos_h * self.lidar_mount_x - sin_h * self.lidar_mount_y   # the lidar's position for each pose
        origin_y = y + sin_h * self.lidar_mount_x + cos_h * self.lidar_mount_y
        beam_heading = h[:, None] + angles[None, :]
        end_x = origin_x[:, None] + ranges[None, :] * np.cos(beam_heading)
        end_y = origin_y[:, None] + ranges[None, :] * np.sin(beam_heading)
        ix = np.floor((end_x - self.grid_x0) / self.cell_m).astype(int)
        iy = np.floor((end_y - self.grid_y0) / self.cell_m).astype(int)
        on_map = (ix >= 0) & (ix < self.grid_nx) & (iy >= 0) & (iy < self.grid_ny)
        distance = np.full(end_x.shape, float(self.specs["max_distance_m"]))
        distance[on_map] = self.grid[iy[on_map], ix[on_map]]
        pz = (float(self.specs["hit_weight"]) * np.exp(-distance * distance / (2.0 * sigma * sigma))
              + float(self.specs["baseline_floor_weight"]) / self.max_range_m)
        return np.sum(pz ** 3, axis=1)                                           # AMCL's sum-of-cubes heuristic

    def _effective_count(self):
        """The effective number of particles: 1 / sum of squared normalised weights."""
        return float(1.0 / np.sum(self.weights * self.weights))

    def _resample(self):
        """Systematic (low-variance) resampling: one random offset, then equal steps through the cumulative weights."""
        n = self.count
        positions = (self.rng.random() + np.arange(n)) / n
        cumulative = np.cumsum(self.weights)
        cumulative[-1] = 1.0
        chosen = np.searchsorted(cumulative, positions)
        self.particles = self.particles[chosen].copy()
        self.weights = np.full(n, 1.0 / n)
        self.resamples += 1

    def estimate(self):
        """The weighted mean pose, the weighted covariance and the spreads. Heading is a circular mean; its spread is the weighted sd of the
        wrapped deviations from that mean.

        Returns:
            dict: "x_m", "y_m", "heading_rad", "position_spread_m" (square root of the larger eigenvalue of the x-y covariance),
            "heading_spread_rad" (sqrt of the heading variance), "covariance" (3 x 3: x, y, heading).
        """
        w = self.weights
        x = self.particles[:, 0]
        y = self.particles[:, 1]
        h = self.particles[:, 2]
        mean_x = float(np.sum(w * x))
        mean_y = float(np.sum(w * y))
        mean_h = math.atan2(float(np.sum(w * np.sin(h))), float(np.sum(w * np.cos(h))))
        dev = np.stack([x - mean_x, y - mean_y, np.mod(h - mean_h + math.pi, 2.0 * math.pi) - math.pi], axis=1)
        cov = (dev * w[:, None]).T @ dev
        eig = float(np.max(np.linalg.eigvalsh(cov[:2, :2])))
        return {"x_m": mean_x, "y_m": mean_y, "heading_rad": mean_h, "position_spread_m": math.sqrt(max(eig, 0.0)),
                "heading_spread_rad": math.sqrt(max(float(cov[2, 2]), 0.0)), "covariance": cov}
