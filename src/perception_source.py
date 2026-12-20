"""Where the world model's objects come from: the simulator's truth or the perception chain (design plan section 18; row M549, Job 13 step 2).

Two settings, chosen by PERCEPTION_CFG["source"] (src/task_config.py):
  "sim_truth" (the default): the beaker and the scene objects are written from the simulator's true poses (SimGroundTruthSource), exactly as before.
  "perception": the beaker comes from the perception chain (src/perception/source.py: the stand-in detector, the locator and the fusion). Fixtures
    (the hotplate, the bench), the base pose and the loose furniture are written as before.

The stance search reads its objects from STANCE_SEARCH_CFG["source"] (row M931): "oracle" (truth whatever this setting, as before; the trial passes source="sim_truth")
or "world_model" (this setting decides, as for the other world models).
A test or script may change the setting for its own run with set_setting() and must clear() afterwards, as src/base_pose_source.py does.
One perception source per simulation (one (model, data) pair): make_sim_world_model reuses the registered source when it belongs to the same model
and data, so every world model of that simulation shares one chain (one set of detections, one fusion, one beaker entry per world), and the passive
log reads that same source through active(). A new model or data gets a new source, which register() records.
"""

from src.task_config import PERCEPTION_CFG

SIM_TRUTH = "sim_truth"
PERCEPTION = "perception"
SETTINGS = (SIM_TRUTH, PERCEPTION)

_STATE = {"setting": None, "source": None}


def check(value):
    """Raises ValueError unless value is one of SETTINGS. Returns it."""
    if value not in SETTINGS:
        raise ValueError(f"perception source must be one of {SETTINGS}, got {value!r}")
    return value


def setting():
    """The object source in use: the test override when one is set, else PERCEPTION_CFG["source"].

    Returns:
        str: "sim_truth" or "perception".

    Raises:
        ValueError: If the configured or overridden value is not one of SETTINGS.
    """
    value = _STATE["setting"] if _STATE["setting"] is not None else PERCEPTION_CFG["source"]
    return check(value)


def set_setting(value):
    """Overrides the setting for a run (None restores the config). The config itself is not changed.

    Args:
        value (str or None): "sim_truth", "perception", or None.

    Raises:
        ValueError: If the value is not one of SETTINGS.
    """
    _STATE["setting"] = None if value is None else check(value)


def register(source):
    """Remembers the one perception source of the current simulation (make_sim_world_model registers a new one; the passive log reads it)."""
    _STATE["source"] = source


def active():
    """The perception source of the current simulation (the one registered), or None. The passive log and the world models read this same one."""
    return _STATE["source"]


def clear():
    """Forgets the setting override and the registered source (the config's setting applies again)."""
    _STATE["setting"] = None
    _STATE["source"] = None
