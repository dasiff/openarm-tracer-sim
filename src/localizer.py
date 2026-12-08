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
    random error is the believed_error_factor (2) times the injected realistic random error at the update spacing, and the cross terms are the
    small PROVISIONAL values of LOCALIZER_SPECS. The believed model is separate from the injected odometry error, on purpose.
  * Correction: the likelihood-field model. Each usable beam's endpoint is placed in the room as seen from each particle, and the distance grid
    is read there (outside the map: the maximum distance). Per beam: pz = hit_weight * exp(-d^2 / (2 hit_sd^2)) + baseline_floor_weight / max_range
    (AMCL's z_hit and z_rand). A particle's score is the SUM OF CUBES of pz over its beams (AMCL's heuristic), and its weight is multiplied by it.
  * Resampling: systematic (low-variance), only when the effective particle count falls below a set share of the particle count.
  * Updates: only when the robot has travelled or turned enough since the last update AND a new scan has arrived. No update while standing still.
"""

import math
from collections import namedtuple

import numpy as np

from src import robot_specs
from src.lidar import RANGE
from src.odometry import random_error_sizes, wrap_angle

# One logged update. The estimate and the spreads are the filter's own (logged only; nothing uses them yet).
UpdateRecord = namedtuple("UpdateRecord", "time travelled_m turned_rad rot1_rad trans_m rot2_rad usable_beams effective_particles resampled "
                                          "estimate_x_m estimate_y_m estimate_heading_rad position_spread_m heading_spread_rad cov_xx_m2 cov_xy_m2 cov_yy_m2")

ALPHA_MOTION_THRESHOLD_M = 0.01  # AMCL's rule: below 1 cm of translation the first rotation is taken as zero


def believed_alphas(odometry_specs=None, localizer_specs=None):
    """The four AMCL odometry-model alphas the filter believes in, derived from the injected error targets (NAV-4).

    The rule: at the update spacing (d_u metres, t_u radians), the believed random error is believed_error_factor times the injected realistic
    random error (the targets of ODOMETRY_SPECS, random_error_sizes()):
      * distance: the injected sd of one update is sigma_d * sqrt(d_u); the believed sd is factor * that. AMCL's translation noise has sd sqrt(alpha3) * trans,
        so alpha3 = (believed_sd / d_u)^2. (Summed over a straight drive this gives factor * sigma_d * sqrt(D), the injected law at twice the size.)
      * turn: the injected sd of one update is sigma_t * sqrt(t_u); the believed sd is factor * that. AMCL's rotation noise for a pure turn has sd
        sqrt(alpha1) * rot, so alpha1 = (believed_sd / t_u)^2.
      * cross term, turning adds position spread: a 90 degree turn in place (rot2 = pi/2, trans = 0) gives translation sd sqrt(alpha4) * pi/2, and that
        must equal cross_turn_position_m, so alpha4 = (cross_turn_position_m / (pi/2))^2.
      * cross term, driving adds heading spread: a 1 m drive gives rot1 and rot2 noise, each with sd sqrt(alpha2) * 1 m, so the heading sd is
        sqrt(2 alpha2) * 1 m, which must equal cross_drive_heading_deg, so alpha2 = (that in radians)^2 / 2.

    Args:
        odometry_specs (dict or None): Defaults to robot_specs.ODOMETRY_SPECS.
        localizer_specs (dict or None): Defaults to robot_specs.LOCALIZER_SPECS.

    Returns:
        dict: "alpha1" (rotation from rotation), "alpha2" (rotation from translation), "alpha3" (translation from translation), "alpha4"
        (translation from rotation), and the inputs used: "believed_distance_sd_per_update_m", "believed_turn_sd_per_update_rad",
        "sigma_distance", "sigma_turn", "update_distance_m", "update_turn_rad".
    """
    od = robot_specs.ODOMETRY_SPECS if odometry_specs is None else odometry_specs
    ls = robot_specs.LOCALIZER_SPECS if localizer_specs is None else localizer_specs
    sigma_distance, sigma_turn = random_error_sizes(od)  # the realistic targets (the level's scale is 1.0 for "realistic")
    factor = float(ls["believed_error_factor"])
    d_u = float(ls["update_after_moved_m"])
    t_u = math.radians(float(ls["update_after_turned_deg"]))
    believed_distance_sd = factor * sigma_distance * math.sqrt(d_u)
    believed_turn_sd = factor * sigma_turn * math.sqrt(t_u)
    return {
        "alpha1": (believed_turn_sd / t_u) ** 2,
        "alpha2": math.radians(float(ls["believed_cross_drive_heading_deg"])) ** 2 / 2.0,
        "alpha3": (believed_distance_sd / d_u) ** 2,
        "alpha4": (float(ls["believed_cross_turn_position_m"]) / (math.pi / 2.0)) ** 2,
        "believed_distance_sd_per_update_m": believed_distance_sd,
        "believed_turn_sd_per_update_rad": believed_turn_sd,
        "sigma_distance": sigma_distance,
        "sigma_turn": sigma_turn,
        "update_distance_m": d_u,
        "update_turn_rad": t_u,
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
        self.scan_is_new = False
        self.updates = 0
        self.resamples = 0

    def add_odometry(self, tick):
        """Takes one control tick of the odometry: its reported motion and its odometry pose. Sensor outputs only.

        Args:
            tick (TickMotion): From src/odometry.py. Only the reported fields and the odometry pose are used.
        """
        pose = (float(tick.odometry_x_m), float(tick.odometry_y_m), float(tick.odometry_heading_rad))
        if self.odometry_at_last_update is None:
            self.odometry_at_last_update = pose  # the first tick sets the reference; no motion yet
        self.odometry_now = pose
        self.odometry_time = float(tick.time)
        self.travelled_m += abs(float(tick.reported_forward_m))
        self.turned_rad += abs(float(tick.reported_turn_rad))

    def add_scan(self, scan):
        """Takes a new lidar scan. Only its measured ranges and beam states are kept (the scan's truth fields are not read).

        Args:
            scan (LidarScan): From src/lidar.py.
        """
        self.scan_ranges = np.asarray(scan.ranges, float)
        self.scan_states = np.asarray(scan.states)
        self.scan_is_new = True

    def maybe_update(self):
        """Runs one filter update if the robot has moved or turned enough and a new scan has arrived; otherwise does nothing.

        Returns:
            UpdateRecord or None: the record of the update, or None when no update was made.
        """
        if not self.scan_is_new or self.odometry_now is None or self.odometry_at_last_update is None:
            return None
        moved = self.travelled_m >= float(self.specs["update_after_moved_m"])
        turned = self.turned_rad >= math.radians(float(self.specs["update_after_turned_deg"]))
        if not (moved or turned):
            return None
        rot1, trans, rot2 = motion_split(self.odometry_at_last_update, self.odometry_now)
        self._predict(rot1, trans, rot2)
        usable_beams = self._correct()
        effective = self._effective_count()
        estimate = self.estimate()
        resampled = False
        if effective < float(self.specs["resample_below_fraction"]) * self.count:
            self._resample()
            resampled = True
        record = UpdateRecord(time=self.odometry_time, travelled_m=self.travelled_m, turned_rad=self.turned_rad, rot1_rad=rot1, trans_m=trans,
                              rot2_rad=rot2, usable_beams=usable_beams, effective_particles=effective, resampled=resampled,
                              estimate_x_m=estimate["x_m"], estimate_y_m=estimate["y_m"], estimate_heading_rad=estimate["heading_rad"],
                              position_spread_m=estimate["position_spread_m"], heading_spread_rad=estimate["heading_spread_rad"],
                              cov_xx_m2=float(estimate["covariance"][0, 0]), cov_xy_m2=float(estimate["covariance"][0, 1]),
                              cov_yy_m2=float(estimate["covariance"][1, 1]))
        self.odometry_at_last_update = self.odometry_now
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
        idx = self.beam_index
        ok = self.scan_states[idx] == RANGE
        ranges = self.scan_ranges[idx][ok]
        angles = self.beam_angles[idx][ok]
        if ranges.size == 0:
            return 0
        x = self.particles[:, 0]
        y = self.particles[:, 1]
        h = self.particles[:, 2]
        cos_h, sin_h = np.cos(h), np.sin(h)
        origin_x = x + cos_h * self.lidar_mount_x - sin_h * self.lidar_mount_y   # the lidar's position for each particle
        origin_y = y + sin_h * self.lidar_mount_x + cos_h * self.lidar_mount_y
        beam_heading = h[:, None] + angles[None, :]
        end_x = origin_x[:, None] + ranges[None, :] * np.cos(beam_heading)
        end_y = origin_y[:, None] + ranges[None, :] * np.sin(beam_heading)
        ix = np.floor((end_x - self.grid_x0) / self.cell_m).astype(int)
        iy = np.floor((end_y - self.grid_y0) / self.cell_m).astype(int)
        on_map = (ix >= 0) & (ix < self.grid_nx) & (iy >= 0) & (iy < self.grid_ny)
        distance = np.full(end_x.shape, float(self.specs["max_distance_m"]))
        distance[on_map] = self.grid[iy[on_map], ix[on_map]]
        sigma = float(self.specs["hit_sd_m"])
        pz = (float(self.specs["hit_weight"]) * np.exp(-distance * distance / (2.0 * sigma * sigma))
              + float(self.specs["baseline_floor_weight"]) / self.max_range_m)
        score = np.sum(pz ** 3, axis=1)                                          # AMCL's sum-of-cubes heuristic
        weights = self.weights * score
        total = weights.sum()
        self.weights = weights / total if total > 0 else np.full(self.count, 1.0 / self.count)
        return int(ranges.size)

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
