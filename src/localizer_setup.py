"""Builds the robot's localizer for a run (navigation NAV-12: the localizer is wired into normal runs).

One place for the construction that the stage 6 harness (experiments/localizer_remembered_staging.py) used to do by hand:
  seeds_for(seed)            the run's seeds: lidar S+1, odometry S+2, filter S+3, stored pose S+4 (the harness's convention), tilt sensor S+5 (NAV-16).
  remembered_start(seed)     the stored "last parked pose" the robot starts from: the designed spawn (TASK_CFG) plus a seeded error. The error is a
                             TEST stand-in (NAV_CFG remembered_test_error_*): a real robot stores its own last parked pose.
  make_localizer_runtime()   the LocalizerRuntime with its lidar, odometry sensor and localization map (src/localization_map.py).
  RememberedBelief          the robot's belief before its turn: the remembered start, no procedure running. The stance search uses it (NAV-12),
                             because the stance is chosen before the staging turn.

The seed of a normal run: the caller's seed (make_pipeline_task's stance_seed, or the episode's task["localizer_seed"]); None means 0, so a run is
reproducible without a seed. The odometry level: robot_specs.ODOMETRY_SPECS["odometry_error_level"] (the "realistic" default) unless given.
"""

import math

import numpy as np

from src import robot_specs
from src.depth_camera import SimDepthCamera
from src.lidar import Lidar
from src.localization_map import base_rest_height, load_or_build_localization_map
from src.localizer_runtime import LocalizerRuntime
from src.odometry import OdometrySensor, wrap_angle
from src.task_config import NAV_CFG, TASK_CFG
from src.tilt_sensor import TiltSensor
from src.world_model import BasePose

DEFAULT_SEED = 0       # the seed of a run that was given none (NAV-12)


def seeds_for(seed):
    """The run's seeds from its base seed: lidar S+1, odometry S+2, filter S+3, stored pose S+4, tilt sensor S+5 (NAV-16).

    Args:
        seed (int or None): The base seed; None means DEFAULT_SEED.

    Returns:
        dict: "lidar", "odometry", "filter", "remembered", "tilt" (ints).
    """
    s = DEFAULT_SEED if seed is None else int(seed)
    return {"lidar": s + 1, "odometry": s + 2, "filter": s + 3, "remembered": s + 4, "tilt": s + 5}


def remembered_start(remembered_seed):
    """The stored parked pose the robot starts from: TASK_CFG's designed spawn plus a seeded error (TESTS ONLY stand-in, NAV_CFG).

    Args:
        remembered_seed (int): The stored-pose seed (S+4).

    Returns:
        tuple: (x, y, heading) in metres and radians.
    """
    rng = np.random.default_rng(remembered_seed)
    x0, y0 = TASK_CFG["spawn_xy"]
    h0 = TASK_CFG["spawn_yaw"]
    xy_err, deg_err = NAV_CFG["remembered_test_error_xy_m"], NAV_CFG["remembered_test_error_deg"]
    return (x0 + rng.normal(0.0, xy_err), y0 + rng.normal(0.0, xy_err), wrap_angle(h0 + math.radians(rng.normal(0.0, deg_err))))


class RememberedBelief:
    """The robot's belief before its turn: the remembered start as the base pose, with no spread known. Used while the stance is searched (NAV-12).

    It has base_pose() like a LocalizerRuntime, so the world model reads it the same way; nothing steps it.
    """

    def __init__(self, model, remembered_pose):
        """Args:
            model (mujoco.MjModel): The compiled model (the base's rest height comes from it).
            remembered_pose (tuple): (x, y, heading) of the stored parked pose.
        """
        self.base_z = base_rest_height(model)
        self.remembered_pose = tuple(float(v) for v in remembered_pose)

    def base_pose(self):
        """The belief as a world-model BasePose: the remembered pose on a level base, no velocity, no covariance (None)."""
        x, y, h = self.remembered_pose
        return BasePose(float(x), float(y), float(self.base_z), float(h), (math.cos(h / 2), 0.0, 0.0, math.sin(h / 2)), 0.0, 0.0, 0.0, None)


def make_localizer_runtime(model, data, seed=None, level=None, maps=None, truth=None):
    """The robot's localizer for one run, ready to register (src/base_pose_source.register) and to begin (the staging source's START phase).

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live state (read only through the sensors and the map build).
        seed (int or None): The run's base seed (seeds_for). None means DEFAULT_SEED.
        level (str or None): The odometry error level ("none", "realistic", "harsh"). None: robot_specs.ODOMETRY_SPECS's level.
        maps (dict or None): A localization map already loaded (the harness loads it for its report). None: load_or_build_localization_map.
        truth (callable or None): ORACLE, log only: returns the true (x, y, heading). Tests and the harness pass it; normal runs do not.

    Returns:
        LocalizerRuntime: The runtime, with its remembered start as the robot's belief (the odometry is reset to it).
    """
    seeds = seeds_for(seed)
    if maps is None:
        maps, _, _ = load_or_build_localization_map(model, data)
    lidar = Lidar(model, seed=seeds["lidar"], noise=True)
    specs = dict(robot_specs.ODOMETRY_SPECS)
    if level is not None:
        specs["odometry_error_level"] = level
    odometry = OdometrySensor(model, seed=seeds["odometry"], specs=specs)
    tilt = TiltSensor(model, seed=seeds["tilt"])     # the simulated IMU for the lean check (NAV-16; robot_specs.TILT_SPECS)
    camera = None
    if robot_specs.LOCALIZER_SPECS["camera_position_check"]:     # NAV-75 (switch, on by default): the neck camera's depth for the position check
        camera = SimDepthCamera(model, data, robot_specs.DEPTH_CHECK_SPECS["stride_px"])
    return LocalizerRuntime(model, data, maps, odometry, lidar, remembered_start(seeds["remembered"]), seed=seeds["filter"], truth=truth, tilt=tilt,
                            camera=camera)
