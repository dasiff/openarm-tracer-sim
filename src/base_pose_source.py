"""Where the world model's robot base pose comes from (navigation stage 6, decisions NAV-10, NAV-11, NAV-12).

Two sources, chosen by NAV_CFG["base_pose_source"]:
  "localizer" (the default since NAV-11): the robot's own estimate (src/localizer_runtime.py): the pose the procedure reports, with its spread as the
    covariance, on a level base. Nothing in the robot's software reads the simulator's base pose then; only the oracle (scoring, logs, tests) and the
    sensor simulators do.
  "sim_truth_stand_in": the simulator's free joint (src/world_model.robot_base_pose). A script that needs the true pose sets it explicitly with
    set_setting("sim_truth_stand_in") and says so in its own header.

NAV-12: a run with the setting "localizer" and no localizer registered is an ERROR (RuntimeError), not a quiet fallback to the stand-in. The
episode runner builds and registers the localizer for every staging run (src/episode_runner.run_episode, src/localizer_setup.py); the stance search
registers the remembered-start belief while it works (apply_stance_selection, via swap()). Any other run that reads the base pose must pin the
stand-in itself.

A test or script may change the setting for its own run with set_setting() and must clear() afterwards.
The active localizer is registered with register(runtime) (or swap(runtime) for a scoped belief). The world model's sources ask
estimated_base_pose(); the control loop asks it every tick.
"""

from src.task_config import NAV_CFG

SIM_TRUTH = "sim_truth_stand_in"
LOCALIZER = "localizer"
SETTINGS = (SIM_TRUTH, LOCALIZER)

_STATE = {"setting": None, "runtime": None}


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
    """Overrides the setting for a run (None restores the config). The config itself is not changed.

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
        runtime (LocalizerRuntime or RememberedBelief): The robot's own localizer for this episode, or a scoped belief.
    """
    _STATE["runtime"] = runtime


def registered():
    """The localizer (or belief) registered now, or None."""
    return _STATE["runtime"]


def swap(runtime):
    """Registers runtime (None unregisters) and returns the one that was registered before, so the caller can restore it.

    Args:
        runtime (object or None): The localizer or belief to register.

    Returns:
        object or None: The previously registered runtime.
    """
    previous = _STATE["runtime"]
    _STATE["runtime"] = runtime
    return previous


def clear():
    """Forgets the registered localizer and the setting override (the config's setting applies again)."""
    _STATE["runtime"] = None
    _STATE["setting"] = None


def localizer_runtime():
    """The registered localizer when the setting is "localizer", else None (the stand-in is then in use: setting "sim_truth_stand_in").

    Raises:
        RuntimeError: If the setting is "localizer" and no localizer is registered. This is never a fallback (NAV-12): the run must build one
            (src/localizer_setup.make_localizer_runtime) or pin the stand-in with set_setting("sim_truth_stand_in").
    """
    if setting() != LOCALIZER:
        return None
    if _STATE["runtime"] is None:
        raise RuntimeError(
            "base_pose_source is 'localizer' but no localizer is registered in this run (NAV-12: there is no fallback). "
            "Staging runs build one in run_episode; any other run that reads the base pose must pin the stand-in with "
            "base_pose_source.set_setting('sim_truth_stand_in') and say so in the script.")
    return _STATE["runtime"]


def estimated_base_pose():
    """The robot's estimate as a world-model BasePose when the setting is "localizer"; None for the stand-in (the source then reads the simulator)."""
    runtime = localizer_runtime()
    return None if runtime is None else runtime.base_pose()
