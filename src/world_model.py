"""The world model of the MPVI pipeline: a knowledge base of the objects and fixtures (design plan 8, D4 addendum 2).

    world = WorldModel([SimGroundTruthSource(model, data, task_cfg)])
    world.refresh()                                   # the sources write what they know now
    world.get("beaker").properties["held_by"]         # every module reads objects only through this interface
    world.entries(kind="object")

Each entry (class Entry) is what the paper's knowledge base keeps and a little more: an id, a name and the phrases it answers to, a position (and an up axis) in the world frame,
properties (contents "empty" or "liquid", held_by "left" / "right" / None, hot, ...), how it was found ("map", "sim_ground_truth", later "detector", "operator") and when it was last
seen (sim time). Fixtures come from the lab map (kind "fixture"), the small objects from a source (kind "object").

A SOURCE is a callable source(world, t) that upserts entries. The sim ground-truth source reads the simulator; perception (design plan 13) later is another source that writes the same
entries with found = "detector", and nothing else changes. The scripted modules ask for object poses (object_pose), the navigation stances (stance), the bench height (bench_top_z) and an
object's height (object_height) through this class, never from the simulator directly.

Contents:
    Entry: one entry of the knowledge base.
    WorldModel: the knowledge base.
    SimGroundTruthSource: the source that reads the beaker, the hotplate and the bench from the simulator.
    StaticTaskSource: the same entries from the task configuration and the scene's heights (no simulation step; dry runs and the trace tool, experiments/mpvi_trace.py).
"""

from dataclasses import dataclass, field

import mujoco
import numpy as np

from src.task_beaker_hotplate import bench_top_z, task_heights
from src.task_config import BEAKER_CFG, TASK_CFG


BEAKER_PHRASES = ("beaker", "glass beaker")
HOTPLATE_PHRASES = ("hotplate", "hot plate")
HOTPLATE_SHAPE = {"kind": "box", "half": (0.09, 0.09)}          # m: the hotplate's footprint seen from above (models/objects/hotplate.xml: the base box), for the stance selection's obstacles and supports
BEAKER_SHAPE = lambda: {"kind": "cylinder", "radius": BEAKER_CFG["outer_diameter"] / 2}   # the beaker's footprint
BENCH_PHRASES = ("bench", "lab bench")


def _stance(task_cfg):
    """The staging stance of the test task's bench, as the "stance" property."""
    return {"xy": task_cfg["staging_xy"], "yaw": task_cfg["staging_yaw"], "pedestal_q": task_cfg["pedestal_q"]}


@dataclass
class Entry:
    """One object or fixture of the knowledge base.

    Attributes:
        id (str): Unique name ("beaker").
        name (str): What it is, for people ("beaker").
        phrases (tuple of str): The noun phrases it answers to ("beaker", "glass beaker"); the grounding matches the plan's phrases against them.
        kind (str): "object" (small, movable) or "fixture" (from the lab map).
        position (numpy.ndarray): (3,) world position: an object's bottom centre, a fixture's top centre (the bench: the stance point on its top).
        axis (numpy.ndarray or None): (3,) the up axis, None if unknown.
        properties (dict): contents ("empty" or "liquid"), held_by (None, "left" or "right"), height (the entry's own height above what it stands on), supported_by (the id of the entry it stands on, G1;
            None or missing for a surface root), surface (True for a surface root: the bench; it also has top_z), and so on.
        found (str): How it got here: "map", "sim_ground_truth", "detector" or "operator".
        last_seen (float): Sim time of the last update, seconds.
        outline (numpy.ndarray or None): (N, 2) world xy corners of the footprint seen from above, for navigation (an entry with an outline and a height_range is an obstacle for the base).
        height_range (tuple or None): (z_low, z_high) world heights the entry occupies, metres.
    """

    id: str
    name: str
    phrases: tuple
    kind: str
    position: np.ndarray
    axis: object = None
    properties: dict = field(default_factory=dict)
    found: str = "sim_ground_truth"
    last_seen: float = 0.0
    outline: object = None
    height_range: object = None

    def words(self):
        """Gives the words that describe this entry: the words of its phrases and its text-valued properties.

        Returns:
            set of str: Lower-case words.
        """
        out = {w for p in self.phrases for w in p.lower().split()}
        out |= {v.lower() for v in self.properties.values() if isinstance(v, str)}
        return out

    def describe(self):
        """Gives a one-line description with the position and the properties, for the operator and the logs.

        Returns:
            str: For example "beaker (object) at (0.70, 1.43, 0.84) m, contents liquid, held_by None".
        """
        props = ", ".join(f"{k} {v}" for k, v in self.properties.items() if k in ("contents", "held_by", "hot"))
        return f"{self.id} ({self.kind}) at ({self.position[0]:.2f}, {self.position[1]:.2f}, {self.position[2]:.2f}) m" + (f", {props}" if props else "")


class WorldModel:
    """The knowledge base. Modules read it; sources write it.

    Attributes:
        sources (list): The sources, called in order by refresh().
        time (float): The sim time of the latest refresh.
    """

    def __init__(self, sources=()):
        """Builds an empty knowledge base.

        Args:
            sources (iterable of callable): Sources source(world, t), called by refresh().
        """
        self.sources = list(sources)
        self.time = 0.0
        self._entries = {}
        self._obstacle_sig = {}
        self.obstacle_version = 0

    def upsert(self, entry):
        """Adds an entry or replaces the one with the same id.

        Args:
            entry (Entry): The entry; its last_seen is the time of the latest refresh unless the source set it.
        """
        self._entries[entry.id] = entry
        sig = None if entry.outline is None or entry.height_range is None else (tuple(np.round(np.asarray(entry.outline, float), 4).ravel().tolist()), tuple(np.round(entry.height_range, 4)))
        if self._obstacle_sig.get(entry.id) != sig:                       # only a real change counts (a source rewriting the same values every tick is no change: N3)
            self._obstacle_sig[entry.id] = sig
            self.obstacle_version += 1

    def obstacles(self):
        """Lists the entries that have an outline and a height range (what the navigation grid is built from).

        Returns:
            list[Entry]: The entries.
        """
        return [e for e in self._entries.values() if e.outline is not None and e.height_range is not None]

    def remove(self, entry_id):
        """Removes an entry (an object that is known to be gone). Does nothing if it is not there.

        Args:
            entry_id (str): The entry's id.
        """
        if self._entries.pop(entry_id, None) is not None and self._obstacle_sig.pop(entry_id, None) is not None:
            self.obstacle_version += 1

    def refresh(self, t=None):
        """Lets every source write what it knows now.

        Args:
            t (float or None): Sim time to give the sources. None keeps the time of the previous refresh.
        """
        if t is not None:
            self.time = float(t)
        for src in self.sources:
            src(self, self.time)

    def get(self, entry_id):
        """Gives an entry.

        Args:
            entry_id (str): Its id.

        Returns:
            Entry: The entry.

        Raises:
            KeyError: If the model has no such entry.
        """
        if entry_id not in self._entries:
            raise KeyError(f"the world model has no entry {entry_id!r}")
        return self._entries[entry_id]

    def entries(self, kind=None):
        """Lists the entries.

        Args:
            kind (str or None): "object" or "fixture" to list only those. Defaults to all.

        Returns:
            list[Entry]: The entries, in the order they were first added.
        """
        return [e for e in self._entries.values() if kind is None or e.kind == kind]

    def held_by(self, side):
        """Lists what a hand holds.

        Args:
            side (str): "left" or "right".

        Returns:
            list[Entry]: The entries whose held_by property is that side.
        """
        return [e for e in self._entries.values() if e.properties.get("held_by") == side]

    def object_pose(self, entry_id):
        """Gives an entry's pose as it is now (the sources are refreshed first).

        Args:
            entry_id (str): The entry's id.

        Returns:
            dict: {"position": (3,) copy, "axis": (3,) copy} as the modules use it.
        """
        self.refresh()
        e = self.get(entry_id)
        return {"position": np.array(e.position, float), "axis": None if e.axis is None else np.array(e.axis, float)}

    def object_height(self, entry_id):
        """Gives an object's height from its properties.

        Args:
            entry_id (str): The entry's id.

        Returns:
            float: Metres.
        """
        return float(self.get(entry_id).properties["height"])

    def bench_top_z(self):
        """Gives the height of the bench top (the "bench" fixture's top_z property).

        Returns:
            float: Metres.
        """
        return float(self.get("bench").properties["top_z"])

    def stance(self, target):
        """Gives the staging stance of a navigation target.

        The target is an entry id ("bench") or any phrase the planner wrote ("the beaker", "hotplate", "lab bench"): it is matched against the entries (src/grounding.resolve); a fixture with a
        "stance" property gives it, an object or fixture with a "location" property (the id of the fixture it stands on) gives that location's stance ("Navigate to the beaker" is a drive
        to the bench). A phrase that matches several entries with different stances is ambiguous.

        Args:
            target (str): The navigation segment's target.

        Returns:
            dict: {"xy", "yaw", "pedestal_q"}.

        Raises:
            KeyError: If nothing matches, or the matches have no stance or several different ones.
        """
        from src.grounding import resolve
        e = self._entries.get(target)
        found = [e] if e is not None else resolve(self, target)
        stances = []
        for f in found:
            where = f if "stance" in f.properties else self._entries.get(f.properties.get("location"))
            if where is not None and "stance" in where.properties and where.properties["stance"] not in stances:
                stances.append(where.properties["stance"])
        if not found:
            raise KeyError(f"the world model has no navigation target {target!r}")
        if not stances:
            raise KeyError(f"navigation target {target!r} ({', '.join(f.id for f in found)}) has no stance")
        if len(stances) > 1:
            raise KeyError(f"navigation target {target!r} is ambiguous: {', '.join(f.id for f in found)} have different stances")
        return stances[0]


SCENE_BODY_PREFIX = "scene_"   # task 4d5f item 2 (M385): a body with this name prefix is an object a test (or a scene) added to the simulation; the ground-truth source writes it into the world model as an entry, like the beaker and the hotplate


def scene_object_bodies(model):
    """The bodies named SCENE_BODY_PREFIX + id, with the id and the body's first geom: [(id, body id, geom id)]. Read once, from the model."""
    out = []
    for b in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or ""
        if not name.startswith(SCENE_BODY_PREFIX):
            continue
        geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == b]
        if not geoms:
            raise ValueError(f"scene object body {name!r} has no geom")
        out.append((name[len(SCENE_BODY_PREFIX):], b, geoms[0]))
    return out


class SimGroundTruthSource:
    """The source that reads the task scene from the simulator: the beaker (object), the hotplate and the bench (fixtures).

    Replaced by perception later (design plan 13): same entries, found = "detector".
    """

    def __init__(self, model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
        """Looks the bodies up.

        Args:
            model (mujoco.MjModel): The task model.
            data (mujoco.MjData): The live state, read at every call.
            task_cfg (dict): TASK_CFG, for the staging stance. Defaults to it.
            beaker_cfg (dict): BEAKER_CFG, for the beaker's height and liquid. Defaults to it.
        """
        self.model, self.data, self.task_cfg, self.beaker_cfg = model, data, task_cfg, beaker_cfg
        self.beaker_body = model.body(beaker_cfg["body"]).id
        self.hotplate_body = model.body("task_hotplate").id
        self.beaker_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == self.beaker_body}
        self.scene_objects = scene_object_bodies(model)              # task 4d5f item 2 (M385): the test-added objects (empty for the standard scene)
        self.fingers = {}
        for side in ("left", "right"):
            ids = []
            for name in ("left_finger_collision", "right_finger_collision"):
                gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"openarm_{side}_{name}")
                ids.append(gid)
            self.fingers[side] = {g for g in ids if g >= 0}

    def held_by(self):
        """Tells which hand holds the beaker: both finger geoms of that hand touch it.

        Returns:
            str or None: "left", "right" or None.
        """
        d = self.data
        touching = {side: set() for side in self.fingers}
        for i in range(d.ncon):
            c = d.contact[i]
            for g_f, g_b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if g_b in self.beaker_geoms:
                    for side, fingers in self.fingers.items():
                        if g_f in fingers:
                            touching[side].add(g_f)
        for side, got in touching.items():
            if self.fingers[side] and got == self.fingers[side]:
                return side
        return None

    def _scene_entry(self, oid, g, t):
        """The entry of one scene object (a cylinder or a box geom): bottom centre, up axis, the geometry the filter needs (properties "filter_geometry"), and the footprint
        and height range for navigation."""
        m, d = self.model, self.data
        typ = int(m.geom_type[g])
        size = np.array(m.geom_size[g], float)
        c, R = np.array(d.geom_xpos[g], float), np.array(d.geom_xmat[g], float).reshape(3, 3)
        if typ == mujoco.mjtGeom.mjGEOM_CYLINDER:
            shape, geo_size, half_z = "cylinder", (float(size[0]), float(size[1])), float(size[1])
            half_xy = float(size[0])
        elif typ == mujoco.mjtGeom.mjGEOM_BOX:
            shape, geo_size, half_z = "box", tuple(float(v) for v in size), float(size[2])
            half_xy = float(max(size[0], size[1]))
        else:
            raise ValueError(f"scene object {oid!r}: only cylinder and box geoms are supported (geom type {typ})")
        bottom = c - R[:, 2] * half_z
        top = c + R[:, 2] * half_z
        outline = np.array([[c[0] - half_xy, c[1] - half_xy], [c[0] + half_xy, c[1] - half_xy], [c[0] + half_xy, c[1] + half_xy], [c[0] - half_xy, c[1] + half_xy]])
        sh = {"kind": shape, "radius": float(size[0]), "half_height": float(size[1])} if shape == "cylinder" else {"kind": shape, "half": tuple(float(v) for v in size)}   # the shape the footprint and the stance code read (src/stance_select._footprint)
        props = {"height": 2.0 * half_z, "held_by": None, "shape": sh,
                 "filter_geometry": {"shape": shape, "size": geo_size, "centre": tuple(float(v) for v in c), "rot": tuple(float(v) for v in R.ravel())}}
        return Entry(oid, oid, (oid,), "object", bottom, R[:, 2].copy(), props, "sim_ground_truth", float(t), outline, (float(min(bottom[2], top[2])), float(max(bottom[2], top[2]))))

    def __call__(self, world, t):
        """Writes the beaker, the hotplate and the bench into the world model.

        Args:
            world (WorldModel): The knowledge base to write.
            t (float): The time the world model was last given (unused: this source stamps the entries with the simulator's own clock, data.time).
        """
        m, d, cfg = self.model, self.data, self.task_cfg
        t = float(d.time)
        world.time = t
        top_z = bench_top_z(m)
        hp_top = d.site("hotplate_top").xpos.copy()
        bpos = d.site("beaker_base").xpos.copy()
        on_plate = abs(bpos[2] - hp_top[2]) < 0.02 and abs(bpos[0] - hp_top[0]) < 0.075 and abs(bpos[1] - hp_top[1]) < 0.075      # the beaker's bottom is on the plate: supported by the hotplate
        world.upsert(Entry("beaker", "beaker", BEAKER_PHRASES, "object", bpos,
                           d.xmat[self.beaker_body].reshape(3, 3)[:, 2].copy(),
                           {"contents": "liquid" if self.beaker_cfg["liquid_mass"] > 0 else "empty", "height": self.beaker_cfg["height"], "held_by": self.held_by(), "location": "bench",
                            "supported_by": "hotplate" if on_plate else "bench", "shape": BEAKER_SHAPE()},
                           "sim_ground_truth", t))
        for oid, _b, g in self.scene_objects:                       # task 4d5f item 2 (M385): the scene's added objects, the same route as the beaker
            world.upsert(self._scene_entry(oid, g, t))
        world.upsert(Entry("hotplate", "hotplate", HOTPLATE_PHRASES, "fixture", hp_top,
                           d.xmat[self.hotplate_body].reshape(3, 3)[:, 2].copy(), {"location": "bench", "supported_by": "bench", "height": float(hp_top[2] - top_z), "shape": HOTPLATE_SHAPE}, "map", t))
        xy = cfg["staging_xy"]
        g = m.geom("bench_top")
        c, hs = d.geom_xpos[g.id], m.geom_size[g.id]                  # the open bench blocks its whole outline from the floor up (an overhang: A* never drives under it)
        outline = np.array([[c[0] - hs[0], c[1] - hs[1]], [c[0] + hs[0], c[1] - hs[1]], [c[0] + hs[0], c[1] + hs[1]], [c[0] - hs[0], c[1] + hs[1]]])
        world.upsert(Entry("bench", "bench", BENCH_PHRASES, "fixture", np.array([xy[0], xy[1], top_z]), None, {"top_z": top_z, "top_z_known": True, "surface": True, "stance": _stance(cfg)}, "map", t, outline, (0.0, top_z)))


class StaticTaskSource:
    """The task's entries from the configuration and the scene's heights (task_beaker_hotplate.task_heights: the same numbers the simulator source reads from the model, read once);
    nothing is read from a running simulation. The stance-time world: for dry runs of the grounding, the stance selection and the trace tool.

    The same ids, phrases and properties as SimGroundTruthSource, found = "config".
    """

    def __init__(self, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG, heights=None):
        """Keeps the configuration and the heights.

        Args:
            task_cfg (dict): TASK_CFG ("beaker_xy", "hotplate_xy", the staging stance).
            beaker_cfg (dict): BEAKER_CFG (height, liquid).
            heights (dict or None): task_beaker_hotplate.scene_heights of the scene ("bench_top", "plate_top", "beaker_z", "beaker_height"). Defaults to task_heights(task_cfg, beaker_cfg).
        """
        self.task_cfg, self.beaker_cfg = task_cfg, beaker_cfg
        self.heights = dict(heights) if heights is not None else task_heights(task_cfg, beaker_cfg)

    def __call__(self, world, t):
        """Writes the three entries; a hand-held state set on the beaker entry (held_by) is kept between calls.

        Args:
            world (WorldModel): The knowledge base to write.
            t (float): The time, seconds.
        """
        c, b, h = self.task_cfg, self.beaker_cfg, self.heights
        held = world._entries["beaker"].properties.get("held_by") if "beaker" in world._entries else None
        up = np.array([0.0, 0.0, 1.0])
        world.upsert(Entry("beaker", "beaker", BEAKER_PHRASES, "object", np.array([*c["beaker_xy"], h["beaker_z"]]), up,
                           {"contents": "liquid" if b["liquid_mass"] > 0 else "empty", "height": h["beaker_height"], "held_by": held, "location": "bench", "supported_by": "bench", "shape": BEAKER_SHAPE()}, "config", t))
        world.upsert(Entry("hotplate", "hotplate", HOTPLATE_PHRASES, "fixture", np.array([*c["hotplate_xy"], h["plate_top"]]), up,
                           {"location": "bench", "supported_by": "bench", "height": h["plate_top"] - h["bench_top"], "shape": HOTPLATE_SHAPE}, "config", t))
        world.upsert(Entry("bench", "bench", BENCH_PHRASES, "fixture", np.array([*c["staging_xy"], h["bench_top"]]), None,
                           {"top_z": h["bench_top"], "top_z_known": True, "surface": True, "stance": _stance(c)}, "config", t))
