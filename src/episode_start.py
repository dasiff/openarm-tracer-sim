"""The episode start, spawn and scene setup writes (four-doors rule, DECIDED 2026-12-04, task aa62 Part 3).

These write the simulator's INITIAL state: where the robot and the beaker start, and zero velocities at rest before an episode begins. They are
not commands the robot sends and not robot decisions, so they sit in the SIMULATOR TOOLS category of the guard
(experiments/four_doors_guard_test.py), with the reason written here. Each function does exactly the write the caller did before (values
unchanged).

Contents:
    set_qpos(data, index, values): the start pose of a body or the robot (positions and quaternions).
    set_qvel(data, index, value): zero velocities at rest before an episode, or during the settle.
"""


def set_qpos(data, index, values):
    """Sets the start positions: a slice or index of the generalised positions. SIMULATOR TOOLS (episode start, spawn, scene setup)."""
    data.qpos[index] = values


def set_qvel(data, index, value):
    """Sets the start velocities (usually zero): a slice or index of the generalised velocities. SIMULATOR TOOLS (episode start, scene setup)."""
    data.qvel[index] = value
