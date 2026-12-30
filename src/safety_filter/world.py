"""World sources for the filter (M290): numbers in, objects out. No simulator, no scene file.

A world object is a WorldObject: id, shape ("box" or "capsule"), size (box half sizes, or radius and half
length for a capsule), centre and rotation in the world, and the graspable and round tags from the object
catalog (config.OBJECT_CATALOG).

Sources:
  LabMapSource      the fixed fixtures from data/safety_filter/lab_map.json (bench, walls, cabinets, ...).
  WorldModelAdapter TEMPORARY ground-truth stand-in (M290): reads the objects of a WorldModel object
                    (src/world_model.py) by duck typing; it does not import that module. Until perception
                    feeds the world model, its objects come from SimGroundTruthSource.
  WorldView         the objects of a source plus the held objects (removed from the world while held).
"""

import json
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from src.safety_filter.config import LAB_MAP_BENCH_OPEN, OBJECT_CATALOG


@dataclass(frozen=True)
class WorldObject:
    id: str
    shape: str                 # "box", "capsule" (its axis is the rotation's z column) or "cylinder" (flat ends, its axis is the z column)
    size: tuple                # box: half sizes (3); capsule: (radius, half length of the segment); cylinder: (radius, half height)
    centre: tuple              # world, metres
    rot: tuple                 # world rotation, row-major 3x3 (9 numbers)
    graspable: bool = False
    round: bool = False
    fixture: bool = False
    allowed_contact: bool = False  # Part 2: an allowed-contact surface (OBJECT_CATALOG): a held object may touch it, at the approach ceiling
    work_surface: bool = False  # Phase D fix 1: a work surface (OBJECT_CATALOG "work_surface", the bench top): a hand's push-stop beyond its margin is PUSH_STOP_BEYOND_M_WORK
    never_touch: bool = False  # SF-65: a never-touch object (e.g. a pet): no exemptions for fingers or held objects, own margin config.NEVER_TOUCH_MARGIN_M
    exempt_arms: frozenset = frozenset()  # task 4d5f item 1 (M384): the arms whose hand is exempt from this object (its target); set per tick by the plug-in
    surface_exempt_arms: frozenset = frozenset()  # M1068 (David Dec 28): the arms whose wrist, hand and held object are exempt from this object as a surface of the stack of the object they pick or place; set per tick by the plug-in
    neighbour_arms: frozenset = frozenset()  # M1074 (David Dec 28): the arms whose wrist, palm, fingers and held object treat this estimated object as an uncertain neighbour during a pick or place: exempt (no margin, no stop, no push; M1078), speed-limited in the sd zone; set per tick by the plug-in
    position_sd_m: float = 0.0  # M941 (David 2026-12-20): 1 standard deviation of the object's position, metres, horizontal (the fused sigma of an estimated object; 0 for truth and fixtures). Each world pair's margin grows by config.MARGIN_SD_FACTOR x this

    def rot_matrix(self):
        return np.asarray(self.rot, dtype=float).reshape(3, 3)

    def bound_radius(self):
        """Radius of a sphere around the centre that contains the object (for the match rule)."""
        if self.shape == "capsule":
            return float(self.size[0] + self.size[1])
        if self.shape == "cylinder":
            return float(np.hypot(self.size[0], self.size[1]))   # radius and half height
        return float(np.linalg.norm(self.size))


def _rot9(q_wxyz):
    import mujoco  # a math helper only (quaternion to matrix); no model or data is touched
    out = np.zeros(9)
    mujoco.mju_quat2Mat(out, np.asarray(q_wxyz, dtype=float))
    return out


class LabMapMismatch(RuntimeError):
    """The lab map was built for another bench_open setting than the filter expects (SF-8)."""


class LabMapSource:
    """The fixed fixtures of the lab, from lab_map.json (fingerprinted with the scene file, built for one bench_open setting)."""

    def __init__(self, path, expected_bench_open=None):
        """Raises LabMapMismatch if the map's bench_open differs from expected_bench_open (default config.LAB_MAP_BENCH_OPEN)."""
        if expected_bench_open is None:
            expected_bench_open = LAB_MAP_BENCH_OPEN
        doc = json.loads(Path(path).read_text(encoding="utf-8"))
        if doc.get("bench_open") != expected_bench_open:
            raise LabMapMismatch(f"lab map built for bench_open={doc.get('bench_open')}, filter expects {expected_bench_open}; rebuild with tools/survey_lab_map.py")
        self.scene_sha256 = doc["scene_sha256"]
        self.bench_open = doc["bench_open"]
        self._objects = [WorldObject(id=f["name"], shape="box", size=tuple(f["half"]),
                                     centre=tuple(f["center"]), rot=tuple(_rot9(f["quat"])),
                                     fixture=True, work_surface=bool(OBJECT_CATALOG.get(f["name"], {}).get("work_surface", False)))
                         for f in doc["fixtures"]]

    def objects(self):
        return list(self._objects)


def catalog_object(entry_id, position, axis=None, quat=None, position_sd_m=0.0):
    """A world object for a catalog type at a bottom-centre position (the way the world model keeps entries).

    quat (w, x, y, z), optional: the object's orientation from the world model. Given, the shape's centre is offset along the object's own axis
    and the shape is rotated to match (task aa62 Part 1: the held beaker tilts in the hand, and an upright cylinder missed it by 6 to 8 mm).
    Not given: upright, as before. position_sd_m (M941): the position's standard deviation, m (0 for a truth entry)."""
    spec = OBJECT_CATALOG.get(entry_id)
    if spec is None:
        raise KeyError(f"no catalog entry for {entry_id!r}")
    R = np.eye(3) if quat is None else _rot9(quat).reshape(3, 3)
    if spec.get("entry_at_top"):                      # the entry's position is the centre of the top face: the shape centre is one half height below it
        centre = np.asarray(position, float) - R @ np.array([0.0, 0.0, spec["half_m"][2]])
    else:
        centre = np.asarray(position, float) + R @ np.array([0.0, 0.0, spec["centre_above_bottom_m"]])
    if spec["shape"] == "capsule":
        size = (spec["radius_m"], spec["half_height_m"] - spec["radius_m"])   # the segment half length: the cylinder's half height less the radius (see OBJECT_CATALOG)
    elif spec["shape"] == "cylinder":
        size = (spec["radius_m"], spec["half_height_m"])     # Phase D fix 4: the true cylinder (radius, half height)
    else:
        size = tuple(spec["half_m"])
    return WorldObject(id=entry_id, shape=spec["shape"], size=tuple(size), centre=tuple(centre),
                       rot=tuple(R.ravel()), graspable=spec["graspable"], round=spec["round"],
                       allowed_contact=bool(spec.get("allowed_contact", False)), work_surface=bool(spec.get("work_surface", False)),
                       position_sd_m=float(position_sd_m))


class WorldModelAdapter:
    """TEMPORARY (M290): objects from a world model that holds ground truth from the simulator.

    Works on any object with entries(kind) and get(id); the entries need .id, .position (bottom centre) and
    .kind. Objects not in the catalog are skipped and listed in .skipped. Replace with perception later."""

    def __init__(self, world_model):
        self.world_model = world_model
        self.skipped = []

    def objects(self):
        out = []
        for e in self.world_model.entries():           # objects, and the catalog's fixtures (the hotplate is a fixture entry of the world model)
            sd = float(getattr(e, "position_sd_m", 0.0))    # M941: the entry's position sd (0 for truth and fixtures; entries of test fakes have none)
            if e.kind == "furniture":                  # M426 (task aa62, Part 3): loose furniture is a world object too, with no exemption: a box from its outline (xy) and height range (z), the same shape rule as the ray test's loose furniture and the full check's unknown objects
                geo = (getattr(e, "properties", None) or {}).get("geometry")     # aa62 follow-up (decision of David, Dec 6): the world model stores the enclosing box; read it as is (the same numbers as the outline below)
                if geo is not None:
                    out.append(WorldObject(id=e.id, shape="box", size=tuple(geo["half"]), centre=tuple(geo["centre"]), rot=tuple(geo["rot"]), position_sd_m=sd))
                    continue
                if e.outline is None or e.height_range is None:
                    continue
                xy = np.asarray(e.outline, float)
                z0, z1 = float(e.height_range[0]), float(e.height_range[1])
                lo, hi = xy.min(axis=0), xy.max(axis=0)
                out.append(WorldObject(id=e.id, shape="box", size=(float((hi[0] - lo[0]) / 2), float((hi[1] - lo[1]) / 2), float((z1 - z0) / 2)),
                                       centre=(float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2), float((z0 + z1) / 2)), rot=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), position_sd_m=sd))
                continue
            if e.kind not in ("object", "fixture"):
                continue
            fg = (getattr(e, "properties", None) or {}).get("filter_geometry")   # task 4d5f item 2 (M385): a scene object carries its own geometry (a test's post): no catalog entry needed; entries without properties (test fakes) have none
            if fg is not None:
                out.append(WorldObject(id=e.id, shape=fg["shape"], size=tuple(fg["size"]), centre=tuple(fg["centre"]), rot=tuple(fg["rot"]), fixture=e.kind == "fixture", position_sd_m=sd))
                continue
            if e.id not in OBJECT_CATALOG:
                if e.kind == "object":
                    self.skipped.append(e.id)
                continue
            cg = (getattr(e, "properties", None) or {}).get("catalog_geometry")   # M434 (task aa62 harness leftovers, follow-up 1): the world model stores the known object's exact catalog primitive at its pose; the shape is read here, not looked up
            if cg is not None and e.id in OBJECT_CATALOG:
                spec = OBJECT_CATALOG[e.id]                                 # the behaviour tags only (graspable, round, contact and work-surface rules); the shape is the entry's
                out.append(WorldObject(id=e.id, shape=cg["shape"], size=tuple(cg["size"]), centre=tuple(cg["centre"]), rot=tuple(cg["rot"]), graspable=spec["graspable"], round=spec["round"],
                                       allowed_contact=bool(spec.get("allowed_contact", False)), work_surface=bool(spec.get("work_surface", False)), position_sd_m=sd))
                continue
            quat = (getattr(e, "properties", None) or {}).get("quat")      # task aa62 Part 1: the world model's orientation (w, x, y, z), when it holds one
            out.append(catalog_object(e.id, e.position, quat=None if quat is None else tuple(quat), position_sd_m=sd))
        return out


class WorldView:
    """The world the filter sees: a source's objects, minus the held ones, plus the released ones."""

    def __init__(self, source):
        self.source = source
        self._removed = set()
        self._added = []
        self._extra = {}

    def objects(self):
        base = [o for o in self.source.objects() if o.id not in self._removed]
        return base + [o for o in self._added]

    def remove(self, obj_id):
        self._removed.add(obj_id)
        self._added = [o for o in self._added if o.id != obj_id]

    def add(self, obj: WorldObject):
        """Puts an object back (a release). The source's copy stays hidden: it was removed when it was held."""
        self._added.append(obj)

    def find(self, obj_id):
        for o in self.objects():
            if o.id == obj_id:
                return o
        return None
