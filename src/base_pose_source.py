"""Where the world model's robot base pose comes from (navigation stage 6, decision NAV-10).

Two sources, chosen by NAV_CFG["base_pose_source"]:
  "sim_truth_stand_in" (the default: today's pipeline, unchanged): the simulator's free joint (src/world_model.robot_base_pose).
  "localizer": the robot's own estimate (src/localizer_runtime.py): the pose the procedure reports, with its spread as the covariance, on a level base.
    Nothing in the robot's software reads the simulator's base pose then; only the oracle (scoring, logs, tests) and the sensor simulators do.

The config's default is "localizer" (David, 2026-12-09, decision NAV-11). Only the stage 6 harness builds a localizer so far, so in every other run
the default falls back to the stand-in (the same sim truth as before) and prints one warning. A run that asks for "localizer" by name (set_setting)
and has no localizer registered fails instead: an explicit request is never quietly replaced. Pose-sensitive tests and the manual baseline set
"sim_truth_stand_in" explicitly.
A test may change the setting for its own run with set_setting() and must clear() afterwards.
The active localizer is registered with register(runtime) by the test harness before the episode is built. The world model's sources ask
estimated_base_pose(); the staging source asks localizer_runtime() when it is built.
"""

import sys

from src.task_config import NAV_CFG

SIM_TRUTH = "sim_truth_stand_in"
LOCALIZER = "localizer"
SETTINGS = (SIM_TRUTH, LOCALIZER)

_STATE = {"setting": None, "runtime": None, "warned": False}


def setting():
    """The base pose source in use: the test override when one is set, else NAV_CFG["base_pose_source"].

    Returns:
        str: "sim_truth_stand_in" or "localizer".

    Raises:
        ValueError: If the configured or overridden value is not one of SETTINGS.
    """
    value = _STATE["setting"] if _STATE["setting"] is not None else NAV_CFG["base_pose_source"]
    if value not in SETTINGS:
        raise ValueError(f"NAV_CFG base_pose_source must be one of {SETTINGS}, got {value!r}")
    return value


def set_setting(value):
    """Overrides the setting for a test run (None restores the config). Tests only; the config is not changed.

    Args:
        value (str or None): "sim_truth_stand_in", "localizer", or None.

    Raises:
        ValueError: If the value is not one of SETTINGS.
    """
    if value is not None and value not in SETTINGS:
        raise ValueError(f"base pose source must be one of {SETTINGS}, got {value!r}")
    _STATE["setting"] = value


def register(runtime):
    """Makes the localizer the source of the base pose (with setting "localizer"). The runtime gives base_pose() and command().

    Args:
        runtime (LocalizerRuntime): The robot's own localizer for this episode.
    """
    _STATE["runtime"] = runtime


def clear():
    """Forgets the registered localizer and the test override (the config's setting applies again)."""
    _STATE["runtime"] = None
    _STATE["setting"] = None


def localizer_runtime():
    """The registered localizer when the setting is "localizer", else None (the stand-in: nothing is registered for it).

    With the config's default ("localizer", no set_setting) and no localizer registered, the stand-in is used and one warning is printed.
    With an explicit set_setting("localizer") and no localizer registered, this raises.

    Raises:
        RuntimeError: If the setting was requested explicitly as "localizer" and no localizer was registered.
    """
    if setting() != LOCALIZER:
        return None
    if _STATE["runtime"] is None:
        if _STATE["setting"] is None:
            if not _STATE["warned"]:
                _STATE["warned"] = True
                print("base_pose_source: NAV_CFG base_pose_source is 'localizer' but no localizer is built in this run; "
                      "the base pose is the STAND-IN (sim truth). Pin the run with base_pose_source.set_setting('sim_truth_stand_in') to silence this.",
                      file=sys.stderr, flush=True)
            return None
        raise RuntimeError("base_pose_source is 'localizer' but no localizer runtime is registered")
    return _STATE["runtime"]


def estimated_base_pose():
    """The robot's estimate as a world-model BasePose when the setting is "localizer"; None for the stand-in (the source then reads the simulator)."""
    runtime = localizer_runtime()
    return None if runtime is None else runtime.base_pose()
