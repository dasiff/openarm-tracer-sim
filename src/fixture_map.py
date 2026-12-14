"""The fixed fixtures of the lab, from the lab map (task aa62 follow-up, Part 2).

The fixtures are the bench top and legs, walls, back counter, fume hood, cabinet, sink, safety station, gas manifold and knobs. Their numbers come from
data/safety_filter/lab_map.json (built from the scene by tools/survey_lab_map.py, fingerprinted by scene_sha256, checked for bench_open by LabMapSource).
Code that needs a fixed fixture's centre, half sizes, rotation or top height reads it here, not from the simulator's model or data. Nothing in this
module touches the simulator. Numbers are the map's (float64 values, as written by the survey).
"""

import json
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
        doc = json.loads(Path(path).read_text(encoding="utf-8"))
        # N5 (M586): the geom exactly as the scene defines it (type, size, pose at full precision), written by the survey from schema 3 on.
        self._exact = {f["name"]: f["exact"] for f in doc["fixtures"] if "exact" in f}

    def names(self):
        return list(self._by_name)

    def has(self, name):
        return name in self._by_name

    def exact(self, name):
        """The fixture's geom as the scene defines it (N5, M586): a dict with "type" (the simulator's geom type name, e.g. "box", "cylinder",
        "capsule"), "size" (the model's geom_size array, metres, shape (3,)), "pos" (world position, metres, shape (3,)) and "rot" (world rotation,
        shape (3, 3)). Full precision: these are the values the scene holds, not the rounded box of centre() and half(). KeyError if the name is not
        a fixture, or if the map was built before schema 3 (rebuild with tools/survey_lab_map.py)."""
        e = self._exact[name]
        return {"type": e["type"], "size": np.asarray(e["size"], float), "pos": np.asarray(e["pos"], float), "rot": np.asarray(e["rot"], float).reshape(3, 3)}

    def exact_names(self):
        """The fixtures that have an exact record (all of them, for a schema 3 map)."""
        return list(self._exact)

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
