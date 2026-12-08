"""The simulated wheel odometry (navigation stage 3): the base's motion as a differential-drive base would report it, with error added on purpose.

Design plan section 13.1; row M329 (2025-11-25) gives the error levels; rows NAV-1 (the values and approved targets) and NAV-2 (how the error is built) are on the
navigation branch. The simulator has no wheel turns to count (the base is driven by its velocity and the wheels have no traction), so every control tick the base's
true motion is taken and distorted:
    reported forward distance = true forward distance x distance bias + random error
    reported turn angle       = true turn angle x turn bias + random error
Only forward distance and turn angle are reported, as a differential-drive base measures them. True sideways motion is not reported: it shows up as odometry error,
and the sensor also hands it out (for logging only) so we can see whether it is ever large.

The random error is a random walk sized by the distance moved, not a fixed percentage of each tick (NAV-2). Each tick:
    distance error ~ Normal(0, sigma_distance x sqrt(|true forward distance this tick|))
    turn error     ~ Normal(0, sigma_turn x sqrt(|true turn this tick|))
so the error after a whole move does not depend on how often the base is sampled. sigma_distance and sigma_turn are derived in code from the targets in
robot_specs.ODOMETRY_SPECS (a 3 m straight drive ends with a standard deviation of 0.03 m; a 90 degree turn with 1.8 degrees).

Odometry pose: starts at a given pose (reset) and adds each tick's reported motion: first forward along the heading at the start of the tick, then the turn (Euler).
For straight ticks and turns in place (no sideways motion) this gives exactly the true pose when there is no error. A curved tick leaves out its small sideways part,
as the real base would.

Seeds: each sensor has its own seed (given, or drawn when it is made) and saves it with its log (src/odometry_log.py) and the run's meta.json, so any run replays
exactly. Two random numbers are drawn on every tick whatever the level, so the sequence stays aligned.

Sensor door: OdometrySensor.update(data, time) reads the base body's live pose. It is a SENSOR SIMULATOR for the four-doors guard (experiments/four_doors_guard_test.py),
registered as src/lidar.py is. Comparing the odometry with the true pose is ORACLE and lives in src/odometry_log.py, never here.

Navigation only: the odometry is not used by the control loop yet. Nothing in the robot's decisions may read it until the particle filter (stage 4) is built.
"""

import math
from collections import namedtuple

import numpy as np

from src import robot_specs
from src.lidar import BASE_BODY

ERROR_LEVEL_CODES = {"none": 0, "realistic": 1, "harsh": 2}  # the code of each level in the log (the names are in the log's meta)

# One control tick's output. The first four fields and the odometry pose are the filter's inputs (the reported motion and the running odometry pose).
# The last three are the true motion, for logging and tests only: a robot decision must not read them.
TickMotion = namedtuple("TickMotion", "time reported_forward_m reported_turn_rad odometry_x_m odometry_y_m odometry_heading_rad "
                                       "true_forward_m true_sideways_m true_turn_rad")


def wrap_angle(angle):
    """Wraps an angle into [-pi, pi).

    Args:
        angle (float): Radians.

    Returns:
        float: The same angle, radians, in [-pi, pi).
    """
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def random_error_sizes(specs=None):
    """Derives the random error sizes from the targets (NAV-2): the standard deviation per square root of metre and per square root of radian.

    A straight drive of distance D with per-tick sizes sigma_d x sqrt(step) ends with a variance of sigma_d^2 x D, so
    sigma_d = target_sd / sqrt(reference_distance). The same holds for turns, with radians: sigma_t = target_sd_rad / sqrt(reference_angle_rad).

    Args:
        specs (dict or None): The odometry specs. Defaults to robot_specs.ODOMETRY_SPECS.

    Returns:
        tuple: (sigma_distance, sigma_turn). sigma_distance is metres per square root of metre; sigma_turn is radians per square root of radian.
    """
    s = robot_specs.ODOMETRY_SPECS if specs is None else specs
    sigma_distance = float(s["straight_error_sd_m"]) / math.sqrt(float(s["straight_distance_m"]))
    sigma_turn = math.radians(float(s["turn_error_sd_deg"])) / math.sqrt(math.radians(float(s["turn_angle_deg"])))
    return sigma_distance, sigma_turn


class OdometrySensor:
    """The simulated wheel odometry. Start it with reset(), then call update(data, time) every control tick (or step_true() with a true pose)."""

    def __init__(self, model=None, seed=None, specs=None):
        """Reads the error level and sizes, and sets up the seeded random numbers.

        Args:
            model (mujoco.MjModel or None): The compiled model; needed for update(data, time) (it finds the base body). None is enough for step_true().
            seed (int or None): The random seed. None draws one from the operating system now; it is kept in self.seed and saved with the logs.
            specs (dict or None): The odometry specs. Defaults to robot_specs.ODOMETRY_SPECS (level "realistic" unless it is changed there).
        """
        self.specs = dict(robot_specs.ODOMETRY_SPECS if specs is None else specs)
        self.level_name = str(self.specs["odometry_error_level"])
        if self.level_name not in self.specs["levels"]:
            raise ValueError(f"unknown odometry error level {self.level_name!r}; the levels are {sorted(self.specs['levels'])}")
        self.level = dict(self.specs["levels"][self.level_name])
        self.sigma_distance, self.sigma_turn = random_error_sizes(self.specs)
        self.base = model.body(BASE_BODY).id if model is not None else None
        if seed is None:
            seed = int(np.random.SeedSequence().generate_state(1)[0])
        self.seed = int(seed)
        self.rng = np.random.default_rng(self.seed)
        self.odometry_x = 0.0
        self.odometry_y = 0.0
        self.odometry_heading = 0.0
        self.reference = None  # the true (x, y, heading) at the last tick; None until the first tick after a reset

    def reset(self, x, y, heading):
        """Starts the odometry pose at a given pose. The true motion is measured from the next tick on, so the first tick after a reset reports no motion.

        Args:
            x (float): The start x, metres.
            y (float): The start y, metres.
            heading (float): The start heading, radians about +z.
        """
        self.odometry_x = float(x)
        self.odometry_y = float(y)
        self.odometry_heading = wrap_angle(float(heading))
        self.reference = None

    def step_true(self, time, true_x, true_y, true_heading):
        """One control tick from the true base pose (metres, radians). Pure arithmetic: no simulator.

        Args:
            time (float): Simulation time, seconds (kept in the output).
            true_x (float): The true base x, metres (world).
            true_y (float): The true base y, metres (world).
            true_heading (float): The true base heading, radians about +z.

        Returns:
            TickMotion: the reported motion of this tick, the odometry pose after it, and the true motion (logging and tests only).
        """
        normal_distance, normal_turn = self.rng.standard_normal(2)  # drawn every tick, whatever the level, so the sequence stays aligned
        if self.reference is None:
            self.reference = (float(true_x), float(true_y), float(true_heading))
            return TickMotion(float(time), 0.0, 0.0, self.odometry_x, self.odometry_y, self.odometry_heading, 0.0, 0.0, 0.0)
        ref_x, ref_y, ref_heading = self.reference
        dx = float(true_x) - ref_x
        dy = float(true_y) - ref_y
        cos_h, sin_h = math.cos(ref_heading), math.sin(ref_heading)
        true_forward = cos_h * dx + sin_h * dy       # along the heading at the start of the tick
        true_sideways = -sin_h * dx + cos_h * dy     # across it (+ is to the left); not reported
        true_turn = wrap_angle(float(true_heading) - ref_heading)
        scale = float(self.level["random_error_scale"])
        reported_forward = (float(self.level["distance_bias_ratio"]) * true_forward
                            + scale * self.sigma_distance * math.sqrt(abs(true_forward)) * normal_distance)
        reported_turn = (float(self.level["turn_bias_ratio"]) * true_turn
                         + scale * self.sigma_turn * math.sqrt(abs(true_turn)) * normal_turn)
        odometry_cos, odometry_sin = math.cos(self.odometry_heading), math.sin(self.odometry_heading)  # the odometry's own heading at the tick's start
        self.odometry_x += reported_forward * odometry_cos
        self.odometry_y += reported_forward * odometry_sin
        self.odometry_heading = wrap_angle(self.odometry_heading + reported_turn)
        self.reference = (float(true_x), float(true_y), float(true_heading))
        return TickMotion(float(time), reported_forward, reported_turn, self.odometry_x, self.odometry_y, self.odometry_heading,
                          true_forward, true_sideways, true_turn)

    def update(self, data, time):
        """One control tick from the live simulation: reads the base body's pose (the sensor door), then calls step_true().

        Args:
            data (mujoco.MjData): The simulation data, with the kinematics up to date.
            time (float): Simulation time, seconds.

        Returns:
            TickMotion: as step_true().

        Raises:
            ValueError: If the sensor was made without a model.
        """
        if self.base is None:
            raise ValueError("the odometry sensor reads the base body from the live data: make it with OdometrySensor(model, ...)")
        rot = np.asarray(data.xmat[self.base], float).reshape(3, 3)
        return self.step_true(time, float(data.xpos[self.base][0]), float(data.xpos[self.base][1]), float(np.arctan2(rot[1, 0], rot[0, 0])))
