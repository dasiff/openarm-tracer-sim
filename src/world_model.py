"""The world model of the MPVI pipeline: a knowledge base of the objects and fixtures (design plan 8, D4 addendum 2).

WORLD MODEL: the robot's memory of what is where.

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
    BasePose, robot_base_pose: the robot base's pose (the base pose is held by the world model, DECIDED 2026-12-02: the control loop, the base
        drive, staging, route following, the safety filter, the stance checks and the mock policy all get it here).
    SimGroundTruthSource: the source that reads the beaker, the hotplate, the bench, the loose furniture and the base from the simulator.
    StaticTaskSource: the same entries from the task configuration and the scene's heights (no simulation step; dry runs and the trace tool, experiments/mpvi_trace.py).

Loose furniture (every free-jointed body that is not the robot and not a task object: the lab stool, the waste bin, the rolling cart, the fire
extinguisher and the lab equipment on the bench) is NOT in the lab map. It enters here as entries of kind "furniture", with an outline and a
height range (the bounding box of its collidable geoms), found = "sim_ground_truth" (STAND-IN: exact sim truth until perception exists). Their
phrases are empty, so the grounding never matches a plan's words to them.

"STAND-IN: exact sim truth until perception/localizer exists" marks every method here that returns simulator truth.
"""

from collections import namedtuple
from dataclasses import dataclass, field

import mujoco
import numpy as np

from src import base_pose_source
from src.localization_map import loose_furniture_bodies
from src.safety_filter.world import catalog_object
from src.task_beaker_hotplate import bench_top_z, task_heights
from src.task_config import BEAKER_CFG, BEAKER_ID, BENCH_ID, HOTPLATE_BODY, HOTPLATE_ID, PERCEPTION_CFG, TASK_CFG


BEAKER_PHRASES = ("beaker", "glass beaker")
HOTPLATE_PHRASES = ("hotplate", "hot plate")
HOTPLATE_SHAPE = {"kind": "box", "half": (0.09, 0.09)}          # m: the hotplate's footprint seen from above (models/objects/hotplate.xml: the base box), for the stance selection's obstacles and supports
BEAKER_SHAPE = lambda: {"kind": "cylinder", "radius": BEAKER_CFG["outer_diameter"] / 2}   # the beaker's footprint
BENCH_PHRASES = ("bench", "lab bench")
_SIGNS = np.array([[a, b, c] for a in (-1.0, 1.0) for b in (-1.0, 1.0) for c in (-1.0, 1.0)])

BasePose = namedtuple("BasePose", "x y z yaw quat vx vy wz cov", defaults=(None,))   # metres (the free joint's origin), radians (about the world z axis), unit quaternion (w, x, y, z), world velocities (m/s, rad/s); cov: the estimate's spread (3x3 over x, y, heading) when the localizer gives it (navigation stage 6), else None


def robot_base_pose(model, data):
    """The robot base's pose: position, heading and orientation of its free joint.

    STAND-IN: exact sim truth until perception/localizer exists (the localizer and wheel odometry will fill the world model's base pose instead).

    Args:
        model (mujoco.MjModel): The task model (only used to check that the base is the first joint).
        data (mujoco.MjData): The live state (read at the call).

    Returns:
        BasePose: x, y, z, yaw (radians), quat (w, x, y, z), vx, vy (world m/s), wz (rad/s).
    """
    qw, qx, qy, qz = (float(v) for v in data.qpos[3:7])          # STAND-IN: exact sim truth until perception/localizer exists
    yaw = float(np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
    v = data.qvel[0:6]                                           # STAND-IN: the base's velocity (odometry on the robot): world x, y, z, then roll, pitch, yaw rates
    return BasePose(float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2]), yaw, (qw, qx, qy, qz), float(v[0]), float(v[1]), float(v[5]))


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
        position_sd_m (float): how sure the position is: 1 standard deviation of the position, metres, horizontal (the sigma the fusion reports
            for an estimated object, M941). 0.0 for a truth entry or a fixture (the position is exact). The safety filter adds
            config.MARGIN_SD_FACTOR times this to the margin of the entry's pairs.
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
    position_sd_m: float = 0.0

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
        self._base = None
        self._proto_names = None                                           # the object names the prototypes were built for (layer 2 of grounding, row M868)
        self._protos = {}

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

    def prototypes(self):
        """Gives one encoder prototype per catalogue object, for layer 2 of grounding (src/grounding_encoder.py; row M868, full catalogue decided 2026-12-21).

        The catalogue is OBJECT_SYNONYMS (src/task_config.py): every object of it has a prototype, found or not, so a phrase for an object not yet in the world model is
        still matched to it (and then searched for). The prototypes are stored here. They are built on the first call and rebuilt whenever the catalogue's object names change.

        Returns:
            dict: {catalogue name: numpy.ndarray} (unit vectors).

        Raises:
            ImportError: If the encoder package is not installed.
        """
        from src.grounding_encoder import build_prototypes          # lazy: the encoder is needed only for layer 2
        from src.task_config import OBJECT_SYNONYMS
        names = tuple(sorted(OBJECT_SYNONYMS))
        if names != self._proto_names:
            self._protos = build_prototypes(names)
            self._proto_names = names
        return self._protos

    def set_base_pose(self, pose):
        """Writes the robot base's pose (a source calls this: the simulator source with robot_base_pose; later the localizer).

        Args:
            pose (BasePose): The pose.
        """
        self._base = pose

    def base_pose(self):
        """Gives the robot base's pose as the latest source wrote it (STAND-IN: exact sim truth until the localizer exists).

        Returns:
            BasePose: x, y, z, yaw, quat.

        Raises:
            KeyError: If no source has written a base pose yet.
        """
        if self._base is None:
            raise KeyError("the world model has no robot base pose yet (no source has written one)")
        return self._base

    def set_held(self, side, entry_id):
        """Records what a hand holds, from the robot's own finger rule (src/holding.py via the control loop's obs["holding"]), not from contacts.

        Args:
            side (str): "left" or "right".
            entry_id (str or None): The entry the hand holds now, None when it holds nothing. Any other entry held by that hand is cleared.
        """
        for e in self._entries.values():
            if e.properties.get("held_by") == side and e.id != entry_id:
                e.properties["held_by"] = None
        if entry_id is not None and entry_id in self._entries:
            self._entries[entry_id].properties["held_by"] = side

    def plate_top_z(self):
        """The hotplate's top surface height, metres (the hotplate entry's position: its top centre). STAND-IN: the hotplate's pose is sim truth until perception.
        Row M1063 (the hotplate learned from the object recognizer and locator): with no hotplate entry yet, the height a hotplate would have on the bench, the bench top plus the catalogue
        height (a plate on the bench top; nothing is read from the simulator)."""
        try:
            return float(self.get(HOTPLATE_ID).position[2])
        except KeyError:
            return float(self.bench_top_z()) + float(_catalogue_height(HOTPLATE_ID))

    def held_by(self, side):
        """Lists what a hand holds, by the finger rule (set_held). The contact-based answer is the oracle's (src/oracle.ContactHeldOracle), for checks and logs only.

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
        return float(self.get(BENCH_ID).properties["top_z"])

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


def _catalogue_height(kind):
    """The height (m) of a known kind from the object catalogue (src/safety_filter/config.py OBJECT_CATALOG, sizes taken from the object model files): a box's is
    2 x its z half size, a cylinder's 2 x its half height. Row M1043 (David, Dec 24): the hotplate's recorded height is its own catalogue height, as the size of
    the beaker is catalogue knowledge, not 'its top minus the bench top' read from the scene."""
    from src.perception.locator import known_height      # lazy: the perception package imports this module
    return float(known_height(kind))


def _catalog_geometry(entry_id, position, quat=None):
    """The exact catalog primitive of a KNOWN object at its entry's pose (M434, decision of David, Dec 6; task aa62 harness leftovers, follow-up 1).

    Built by the filter's own catalog function (src/safety_filter/world.catalog_object), so the numbers are the ones the filter used before:
    shape, size, centre and rotation in the world frame. Stored as the entry property "catalog_geometry"; the filter reads it from there.
    """
    o = catalog_object(entry_id, position, quat=quat)
    return {"shape": o.shape, "size": tuple(float(v) for v in o.size), "centre": tuple(float(v) for v in o.centre), "rot": tuple(float(v) for v in o.rot)}


class SimGroundTruthSource:
    """The source that reads the task scene from the simulator: the beaker (object), the hotplate and the bench (fixtures).

    Replaced by perception later (design plan 13): same entries, found = "detector".
    """

    def __init__(self, model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG, objects=True, hotplate=True):
        """Looks the bodies up.

        Args:
            model (mujoco.MjModel): The task model.
            data (mujoco.MjData): The live state, read at every call.
            task_cfg (dict): TASK_CFG, for the staging stance. Defaults to it.
            beaker_cfg (dict): BEAKER_CFG, for the beaker's height and liquid. Defaults to it.
            objects (bool): True (default): this source writes the beaker and the scene objects from the simulator. False (perception, Job 13 step 2): it writes only
                the fixtures, the base and the loose furniture; src/perception/source.py writes the objects.
            hotplate (bool): True (default): this source writes the hotplate's entry from the simulator. False (row M1063, David Dec 25: the hotplate learned from the
                object recognizer and locator): it does not; src/perception/source.py writes the entry once the object recognizer and locator have confirmed the hotplate.
        """
        self.model, self.data, self.task_cfg, self.beaker_cfg = model, data, task_cfg, beaker_cfg
        self.objects = bool(objects)
        self.hotplate = bool(hotplate)
        self.beaker_name = beaker_cfg["body"]
        self.beaker_body = model.body(beaker_cfg["body"]).id
        self.hotplate_body = model.body(HOTPLATE_BODY).id
        self.beaker_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == self.beaker_body}
        self.scene_objects = scene_object_bodies(model)              # task 4d5f item 2 (M385): the test-added objects (empty for the standard scene)
        self.loose_bodies = loose_furniture_bodies(model)            # the loose furniture (free-jointed, not the robot, not a task object): entries of kind "furniture"
        # the geoms of each loose body, in increasing order (geom_bodyid never changes at run time); the collision test stays in _loose_entry because tests switch collisions on and off
        self._body_geoms = {b: [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) == b] for b in self.loose_bodies}

    def _loose_entry(self, body, t):
        """The entry of one loose furniture body: id = its body name, the bounding box of its collidable geoms as the outline (world xy) and the
        height range (world z) the navigation and the stance code read. STAND-IN: exact sim truth until perception exists."""
        m, d = self.model, self.data
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for g in self._body_geoms[body] if body in self._body_geoms else range(m.ngeom):
            if int(m.geom_bodyid[g]) != body or (m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0):
                continue
            centre = np.array(d.geom_xpos[g], float)
            rot = np.array(d.geom_xmat[g], float).reshape(3, 3)
            corners = centre + (m.geom_aabb[g, :3] + _SIGNS * m.geom_aabb[g, 3:]) @ rot.T
            lo, hi = np.minimum(lo, corners.min(axis=0)), np.maximum(hi, corners.max(axis=0))
        if not np.all(np.isfinite(lo)):
            raise ValueError(f"loose furniture body {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body)!r} has no collidable geom")
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body)
        outline = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
        pos = np.array(d.xpos[body], float)
        quat = np.array(d.xquat[body], float)
        # Decision aa62 (David, Dec 6): an UNKNOWN thing (loose furniture, clutter) is stored as an enclosing box: the world-frame box of its collidable
        # geoms, never smaller than the real geometry. The filter reads this box (src/safety_filter/world.py WorldModelAdapter); same arithmetic as before.
        geometry = {"kind": "box", "centre": (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2), float((lo[2] + hi[2]) / 2)),
                    "rot": (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
                    "half": (float((hi[0] - lo[0]) / 2), float((hi[1] - lo[1]) / 2), float((hi[2] - lo[2]) / 2))}
        return Entry(name, name, (), "furniture", pos, None, {"loose": True, "height": float(hi[2] - lo[2]), "body": name, "quat": quat, "geometry": geometry}, "sim_ground_truth", float(t), outline, (float(lo[2]), float(hi[2])))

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

    def _object_entries(self, world, d, t, hp_top):
        """The beaker and the scene objects from the simulator's state: the object part of this source (STAND-IN: exact sim truth until perception exists).

        Called by __call__ only when objects is True (the default). With objects False the perception source writes them instead (src/perception/source.py).
        """
        bpos = d.site("beaker_base").xpos.copy()
        on_plate = abs(bpos[2] - hp_top[2]) < 0.02 and abs(bpos[0] - hp_top[0]) < 0.075 and abs(bpos[1] - hp_top[1]) < 0.075      # the beaker's bottom is on the plate: supported by the hotplate
        prev = world._entries.get(BEAKER_ID)                          # held_by is the finger rule's answer (WorldModel.set_held), kept across refreshes; never contacts
        held = prev.properties.get("held_by") if prev is not None else None
        world.upsert(Entry(BEAKER_ID, BEAKER_ID, BEAKER_PHRASES, "object", bpos,
                           d.xmat[self.beaker_body].reshape(3, 3)[:, 2].copy(),
                           {"contents": "liquid" if self.beaker_cfg["liquid_mass"] > 0 else "empty", "height": self.beaker_cfg["height"], "held_by": held, "location": BENCH_ID,
                            "supported_by": HOTPLATE_ID if on_plate else BENCH_ID, "shape": BEAKER_SHAPE(), "body": self.beaker_name, "quat": np.array(d.xquat[self.beaker_body], float),
                            "catalog_geometry": _catalog_geometry(BEAKER_ID, bpos, np.array(d.xquat[self.beaker_body], float))},
                           "sim_ground_truth", t))
        for oid, _b, g in self.scene_objects:                       # task 4d5f item 2 (M385): the scene's added objects, the same route as the beaker
            world.upsert(self._scene_entry(oid, g, t))

    def __call__(self, world, t):
        """Writes the beaker, the hotplate and the bench into the world model.

        Args:
            world (WorldModel): The knowledge base to write.
            t (float): The time the world model was last given (unused: this source stamps the entries with the simulator's own clock, data.time).
        """
        m, d, cfg = self.model, self.data, self.task_cfg
        t = float(d.time)
        world.time = t
        estimate = base_pose_source.estimated_base_pose()     # NAV-10: the localizer's estimate when NAV_CFG base_pose_source says so
        world.set_base_pose(estimate if estimate is not None else robot_base_pose(m, d))   # else the sim truth stand-in
        for b in self.loose_bodies:                                   # the loose furniture: bounding boxes (STAND-IN: exact sim truth)
            world.upsert(self._loose_entry(b, t))
        top_z = bench_top_z(m)
        hp_top = d.site("hotplate_top").xpos.copy()
        if self.objects:                                             # PERCEPTION (Job 13 step 2): objects=False leaves the beaker and the scene objects to src/perception/source.py
            self._object_entries(world, d, t, hp_top)
        # Dec 24 (David): the hotplate is a free-jointed movable object, so its entry is kind "object" (it was "fixture"). The position stays the centre of its top face
        # (entry_at_top); "body", "quat" and "entry_offset_in_body" let a scratch state put the body where the entry says (src/scratch_state.py).
        if self.hotplate:                                           # row M1063: False = the hotplate comes from the object recognizer and locator (src/perception/source.py), no truth entry
            world.upsert(Entry(HOTPLATE_ID, HOTPLATE_ID, HOTPLATE_PHRASES, "object", hp_top,
                               d.xmat[self.hotplate_body].reshape(3, 3)[:, 2].copy(),
                               {"location": BENCH_ID, "supported_by": BENCH_ID, "height": _catalogue_height(HOTPLATE_ID), "shape": HOTPLATE_SHAPE, "catalog_geometry": _catalog_geometry(HOTPLATE_ID, hp_top),
                                "body": HOTPLATE_BODY, "quat": np.array(d.xquat[self.hotplate_body], float), "entry_at_top": True,
                                "entry_offset_in_body": np.array(m.site_pos[m.site("hotplate_top").id], float)}, "map", t))
        xy = cfg["staging_xy"]
        g = m.geom("bench_top")
        c, hs = d.geom_xpos[g.id], m.geom_size[g.id]                  # the open bench blocks its whole outline from the floor up (an overhang: A* never drives under it)
        outline = np.array([[c[0] - hs[0], c[1] - hs[1]], [c[0] + hs[0], c[1] - hs[1]], [c[0] + hs[0], c[1] + hs[1]], [c[0] - hs[0], c[1] + hs[1]]])
        world.upsert(Entry(BENCH_ID, BENCH_ID, BENCH_PHRASES, "fixture", np.array([xy[0], xy[1], top_z]), None, {"top_z": top_z, "top_z_known": True, "surface": True, "stance": _stance(cfg)}, "map", t, outline, (0.0, top_z)))


class BaseTruthSource:
    """The source that writes only the robot base pose into a world model (the control loop's base; the same route the full source uses).

    The pose is the localizer's estimate when base_pose_source is "localizer" (NAV-10); otherwise the STAND-IN exact sim truth (robot_base_pose reads the free joint).
    """

    def __init__(self, model, data):
        """Keeps the model and the live state.

        Args:
            model (mujoco.MjModel): The compiled model.
            data (mujoco.MjData): The live state, read at every call.
        """
        self.model, self.data = model, data

    def __call__(self, world, t):
        """Writes the base pose.

        Args:
            world (WorldModel): The knowledge base to write.
            t (float): The time (unused; the pose is stamped with the simulator's clock).
        """
        estimate = base_pose_source.estimated_base_pose()     # NAV-10: the localizer's estimate when base_pose_source is "localizer"
        world.set_base_pose(estimate if estimate is not None else robot_base_pose(self.model, self.data))


def make_sim_world_model(model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG, source=None):
    """Builds the world model (the knowledge base) for the simulation: the objects from the simulator's truth (default), or from the perception chain.

    The switch (src/perception_source.py, PERCEPTION_CFG["source"], default "sim_truth"; design plan section 18, row M549):
      "sim_truth": the single SimGroundTruthSource, exactly as before (STAND-IN: exact sim truth until perception exists);
      "perception": the same source without the objects (objects=False: the fixtures, the base, the loose furniture) plus the PerceptionSource
        (src/perception/source.py), which writes the beaker from the stand-in chain.
    One perception source per simulation (per (model, data) pair): when the registered source already belongs to this model and data, it is reused,
    so every world model of the simulation (the pick, the safety filter, the passive log's) shares one chain and one fusion. A new model or data
    gets a new source, which is registered.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): The live simulation state (read at every refresh).
        task_cfg (dict): TASK_CFG, for the staging stance.
        beaker_cfg (dict): BEAKER_CFG, for the beaker's height and liquid.
        source (str or None): "sim_truth" or "perception". None uses the switch. A caller that must stay on truth passes "sim_truth" (the stance
            search does under STANCE_SEARCH_CFG "oracle", row M931: src/stance_select.py).

    Returns:
        WorldModel: Refreshed once; every object_pose() call refreshes again.
    """
    from src import perception_source

    use = perception_source.setting() if source is None else perception_source.check(source)
    if use == perception_source.PERCEPTION:
        from src.perception.source import make_perception_source     # lazy: the perception package imports this module

        existing = perception_source.active()
        if existing is not None and existing.model is model and existing.data is data:
            objects = existing                                       # the same simulation: share its chain (one source per simulation)
        else:
            objects = make_perception_source(model, data, beaker_cfg)
            perception_source.register(objects)
        world = WorldModel([SimGroundTruthSource(model, data, task_cfg, beaker_cfg, objects=False, hotplate=not PERCEPTION_CFG.get("hotplate_from_camera", False)), objects])     # row M1063
    else:
        world = WorldModel([SimGroundTruthSource(model, data, task_cfg, beaker_cfg)])   # STAND-IN: exact sim truth until perception/localizer exists
    world.refresh(float(data.time))
    return world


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
        held = world._entries[BEAKER_ID].properties.get("held_by") if BEAKER_ID in world._entries else None
        up = np.array([0.0, 0.0, 1.0])
        world.upsert(Entry(BEAKER_ID, BEAKER_ID, BEAKER_PHRASES, "object", np.array([*c["beaker_xy"], h["beaker_z"]]), up,
                           {"contents": "liquid" if b["liquid_mass"] > 0 else "empty", "height": h["beaker_height"], "held_by": held, "location": BENCH_ID, "supported_by": BENCH_ID, "shape": BEAKER_SHAPE(),
                            "catalog_geometry": _catalog_geometry(BEAKER_ID, np.array([*c["beaker_xy"], h["beaker_z"]]))}, "config", t))
        world.upsert(Entry(HOTPLATE_ID, HOTPLATE_ID, HOTPLATE_PHRASES, "object", np.array([*c["hotplate_xy"], h["plate_top"]]), up,
                           {"location": BENCH_ID, "supported_by": BENCH_ID, "height": _catalogue_height(HOTPLATE_ID), "shape": HOTPLATE_SHAPE,
                           "catalog_geometry": _catalog_geometry(HOTPLATE_ID, np.array([*c["hotplate_xy"], h["plate_top"]])),
                           "body": HOTPLATE_BODY, "quat": np.array([1.0, 0.0, 0.0, 0.0]), "entry_at_top": True,
                           "entry_offset_in_body": np.array([0.0, 0.0, h["plate_top"] - h["bench_top"]])}, "config", t))
        world.upsert(Entry(BENCH_ID, BENCH_ID, BENCH_PHRASES, "fixture", np.array([*c["staging_xy"], h["bench_top"]]), None,
                           {"top_z": h["bench_top"], "top_z_known": True, "surface": True, "stance": _stance(c)}, "config", t))
