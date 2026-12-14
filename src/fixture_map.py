"""The fixed fixtures of the lab, from the lab map (task aa62 follow-up, Part 2).

The fixtures are the bench top and legs, walls, back counter, fume hood, cabinet, sink, safety station, gas manifold and knobs. Their numbers come from
data/safety_filter/lab_map.json (built from the scene by tools/survey_lab_map.py, fingerprinted by scene_sha256, checked for bench_open by LabMapSource).
Code that needs a fixed fixture's centre, half sizes, rotation or top height reads it here, not from the simulator's model or data. Nothing in this
module touches the simulator. Numbers are the map's (float64 values, as written by the survey).
"""

from functools import lru_cache
from pathlib import Path

import numpy as np

from src.safety_filter.world import LabMapSource

ROOT = Path(__file__).resolve().parents[1]
LAB_MAP = ROOT / "data" / "safety_filter" / "lab_map.json"


class FixtureMap:
    """Read-only access to the fixed fixtures by name (the names are the map's: bench_top, bench_leg_fl, wall_n, ...)."""

    def __init__(self, path=LAB_MAP):
        self._by_name = {o.id: o for o in LabMapSource(path).objects()}

    def names(self):
        return list(self._by_name)

    def has(self, name):
        return name in self._by_name

    def centre(self, name):
        """World centre (m), shape (3,)."""
        return np.asarray(self._by_name[name].centre, float)

    def half(self, name):
        """Box half sizes (m), shape (3,)."""
        return np.asarray(self._by_name[name].size, float)

    def rot(self, name):
        """World rotation, shape (3, 3)."""
        return self._by_name[name].rot_matrix()

    def shape(self, name):
        """The fixture's shape as the map gives it: "box" (every fixture of the current map) or "cylinder" (then half() gives the radius and the half height, in that order)."""
        return self._by_name[name].shape

    def top_z(self, name):
        """World z of the top face (m): the centre height plus the half height, the same sum the simulator's bench_top_z uses."""
        return float(self._by_name[name].centre[2] + self._by_name[name].size[2])


@lru_cache(maxsize=1)
def fixtures():
    """The one FixtureMap of this process (the file is read once)."""
    return FixtureMap()
