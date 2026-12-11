"""The simulated tilt sensor (IMU) for the base lean check (navigation no-peeking step 5, N3; decision NAV-16).

SENSOR SIMULATOR (four-doors rule, the sensor stand-in): it reports how far the base is tilted, as a real IMU would, with a small random error and an
optional steady bias added on purpose. It reads the robot's own link pose through the robot sensors door (src/robot_sensors.link_pose on base_link);
it reads no simulator state itself.

    sensor = TiltSensor(model, seed=S5)
    lean_deg = sensor.read(data)        # once per control tick

Reading = true lean + bias_deg + Normal(0, sd_deg), one normal draw per read, from the sensor's own seeded generator (so a run replays exactly).
The true lean is the angle between the base's up axis and the world vertical, in degrees (0 on a level base).

Used by the staging's lean check in localizer mode only (src/staging_source.py): the world-model quaternion is level there (it is the estimate), so the
check needs this sensor to see a tilt. Pinned sim-truth runs keep the world-model read. Values: robot_specs.TILT_SPECS (PROVISIONAL, NAV-16).
"""

import math

import numpy as np

from src import robot_sensors as rs
from src import robot_specs
from src.lidar import BASE_BODY


def lean_trips(lean_deg, limit_deg):
    """The lean check's decision (pure): True when the lean is above the limit (the stage then fails).

    Args:
        lean_deg (float): A lean reading, degrees from the vertical.
        limit_deg (float): The limit, degrees (task_config drive_max_lean_deg).

    Returns:
        bool: True if lean_deg > limit_deg.
    """
    return float(lean_deg) > float(limit_deg)


class TiltSensor:
    """The simulated IMU's tilt reading. Build it once per run; call read(data) on every control tick."""

    def __init__(self, model, seed=None, specs=None):
        """Args:
            model (mujoco.MjModel): The compiled model (the base body is found from it).
            seed (int or None): The random seed. None draws one from the operating system now; it is kept in self.seed and saved with the run.
            specs (dict or None): The tilt specs (sd_deg, bias_deg). Defaults to robot_specs.TILT_SPECS.
        """
        specs = robot_specs.TILT_SPECS if specs is None else specs
        self.sd_deg = float(specs["sd_deg"])
        self.bias_deg = float(specs["bias_deg"])
        self.base = model.body(BASE_BODY).id
        if seed is None:
            seed = int(np.random.SeedSequence().generate_state(1)[0])
        self.seed = int(seed)
        self.rng = np.random.default_rng(self.seed)

    def true_lean_deg(self, data):
        """The true tilt of base_link from the vertical, degrees, through the robot sensors door (no noise, no bias).

        Args:
            data (mujoco.MjData): The live state (read through robot_sensors.link_pose only).

        Returns:
            float: The lean, degrees (0 when level).
        """
        _, rot = rs.link_pose(data, self.base)
        return math.degrees(math.acos(max(-1.0, min(1.0, float(rot[2, 2])))))

    def read(self, data):
        """One reading of the tilt: the true lean plus the bias plus a seeded random error (one draw per read).

        Args:
            data (mujoco.MjData): The live state.

        Returns:
            float: The reported lean, degrees from the vertical. It can be slightly negative on a level base (the noise).
        """
        return self.true_lean_deg(data) + self.bias_deg + float(self.rng.normal(0.0, self.sd_deg))
