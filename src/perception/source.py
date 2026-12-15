"""The perception chain as a world-model source (design plan section 18.4; rows M479 to M483, M549). Job 13 step 2.

PerceptionSource is a source(world, t) (src/world_model.py): it writes the beaker entry from the perception chain, and nothing else.
One perception source serves every world model of one simulation (src/perception_source.py). Each call, on the simulator's clock (data.time; the
world model is refreshed often), the source first adds the calling world to its list of worlds. The chain below runs once per simulator time: the
first world that calls at a new time runs it, and a later world at the same time does not run it again. Every call then writes the beaker entry
into the calling world. The chain, once per simulator time, has these steps:
  1. a detection frame when the detector is due (rate_hz): capture the camera (src/perception/camera_frames.py, PERCEPTION STAND-IN) and run the
     detector on it;
  2. every frame whose detections are ready (delay_s after its capture): locate each object's box on its support (src/perception/locator.py; row M700 for
     a round object, row M822 for a flat box; the support planes in PERCEPTION_CFG["support"], row M823), and fuse the sightings (src/perception/fusion.py)
     with the frame's camera pose and its spot test (the "moved" rule, M481); a frame with no detections still counts (the empty spots).
     Row M824 (Dec 14 list item 5): the beaker, the loose furniture (the stool) and the test-added objects are fused, one object per body (labels
     are body ids, row M821); the confirmed ones are written to the world model as their own entries (ids such as "lab_stool_0").
     Row M825: a MAP FIXTURE (the hotplate) is located and logged only: each detection goes to the kinds log (src/perception/log.py make_kinds_log),
     never fused and never written to the world model (the world holds it from the map).
  3. a beaker that the world says is held (world.held_by) follows the pad, from the robot's kinematics (the sensors door, never the object);
     on release the fusion puts it at the last pad position;
  4. the beaker entry is written when the fusion holds a CONFIRMED beaker (found "detector"); a tentative or never-seen beaker is absent (M483).
There is no fallback to the simulator's truth for the beaker (M483).

Fixtures (the hotplate, the bench), the base pose and the loose furniture are written by SimGroundTruthSource(objects=False) before this source
(src/world_model.make_sim_world_model); this module reads no object state. The loose furniture the source writes from the truth (the stand-in for the
navigation) stays as it was: a perceived stool is a second entry with its own id (a duplicate in perception mode; see design plan 18.12 and the report).
Interim choices (design plan section 18, build notes): the beaker's shape, height and catalog geometry are the catalog's; it stands upright (tilt
upright, no tilt estimate); supported_by is the surface its estimate lies on. The test-added objects (M385) have a size from their scene body
(a stand-in, row M828): upright, footprint and height from that size.
"""

import math
import weakref
from collections import deque

import numpy as np
import mujoco

from src import robot_sensors as rs
from src.perception.detector import StandInDetector
from src.perception.fusion import PerceptionFusion, Sighting
from src.perception.locator import known_height, known_radius, locate, locate_flat_box
from src.safety_filter.config import OBJECT_CATALOG
from src.scratch_state import SensedKinematics
from src.sag_layer import _PadGeometry
from src.task_config import BEAKER_CFG, PERCEPTION_CFG
from src.world_model import BEAKER_PHRASES, BEAKER_SHAPE, HOTPLATE_SHAPE, SCENE_BODY_PREFIX, Entry, _catalog_geometry, scene_object_bodies

BEAKER = "beaker"
UPRIGHT_QUAT = np.array([1.0, 0.0, 0.0, 0.0])        # (w, x, y, z): the beaker stands upright (tilt upright, the interim choice)
UP = np.array([0.0, 0.0, 1.0])
ON_PLATE_Z_TOL_M = 0.02                             # m: the estimate counts as on the hotplate when its height is within this of the plate top (as SimGroundTruthSource's on_plate test)


def _in_plate_footprint(p, plate_xy):
    """True when the point (x, y) lies within the hotplate's footprint (HOTPLATE_SHAPE half size) around the plate's top centre plate_xy."""
    half = float(HOTPLATE_SHAPE["half"][0])
    return abs(float(p[0]) - float(plate_xy[0])) <= half and abs(float(p[1]) - float(plate_xy[1])) <= half


def _in_outline(p, outline):
    """True when the point (x, y) lies in the axis-aligned box of an entry's outline (world xy corners). No outline: True (nothing to test)."""
    if outline is None:
        return True
    xy = np.asarray(outline, float)
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    return bool(lo[0] <= float(p[0]) <= hi[0] and lo[1] <= float(p[1]) <= hi[1])


class ObjectInfo:
    """What the robot knows of one object label (row M821): its kind, its scene body, its size and support, and where it goes.

    Attributes:
        label (str): the object's id in the detector and the fusion (one per body): "beaker", "hotplate", "lab_stool", or a test object's id.
        kind (str): the kind ("beaker", "hotplate", "stool", "scene_object"): what the detector's known kinds and the per-kind values are keyed by.
        body (str): the scene body the camera labels (the stand-in camera reads it; src/perception/camera_frames.py).
        shape (str): "cylinder" or "box". A cylinder is located by the ray at mid-height (row M700); a box by the flat-box fit (row M822).
        height_m (float): the object's height, m. radius_m (cylinder), half_m (box: the half sizes), both m.
        fused (bool): True: the object's sightings are fused and it is written to the world model; False: a map fixture, located and logged only (row M825).
        entry_kind (str): the world entry's kind when fused: "object" (test-added) or "furniture" (loose).
        support (tuple of str): the planes tried in order: "hotplate", "bench", "floor" (PERCEPTION_CFG["support"]).
        strict_bench (bool): True: a hit on the bench plane must lie in the bench outline (every kind but the beaker; the beaker keeps the old rule).
    """

    def __init__(self, label, kind, body, shape, height_m, radius_m=0.0, half_m=None, fused=True, entry_kind="object", support=("bench",)):
        self.label, self.kind, self.body, self.shape = label, kind, body, shape
        self.height_m, self.radius_m = float(height_m), float(radius_m)
        self.half_m = None if half_m is None else tuple(float(v) for v in half_m)
        self.fused, self.entry_kind, self.support = bool(fused), entry_kind, tuple(support)
        self.strict_bench = kind != BEAKER


def default_objects(cfg=PERCEPTION_CFG, beaker_cfg=BEAKER_CFG, model=None):
    """The object table: {label: ObjectInfo} for the beaker, the map fixture (the hotplate), the known loose furniture (cfg loose_kinds) and, when a
    model is given, the test-added objects (scene_<id> bodies; sizes from their geoms, a stand-in: row M828). Rows M820 to M825. The scene reads are
    in src/perception/camera_frames.py (the stand-in module)."""
    from src.perception.camera_frames import body_present, scene_object_sizes

    sup = cfg["support"]
    fixtures = set(cfg["map_fixture_kinds"])
    logged_only = set(cfg.get("logged_only_kinds", ()))     # row M824: located and logged, not fused (the stool; NEEDS A DECISION)
    if not isinstance(model, mujoco.MjModel):
        model = None                                          # a stand-in model (a test's placeholder) has no scene bodies to read: the fixed entries only
    out = {}
    bc = OBJECT_CATALOG["beaker"]
    out[BEAKER] = ObjectInfo(BEAKER, BEAKER, beaker_cfg["body"], "cylinder", 2.0 * bc["half_height_m"], radius_m=bc["radius_m"],
                             fused=True, entry_kind="object", support=sup["beaker"])
    for kind in ("hotplate",):
        hc = OBJECT_CATALOG[kind]
        body = cfg["kind_bodies"][kind]
        out[kind] = ObjectInfo(kind, kind, body, "box", 2.0 * hc["half_m"][2], half_m=hc["half_m"], fused=kind not in fixtures, entry_kind="fixture",
                               support=sup[kind])
    for body, kind in cfg["loose_kinds"].items():
        if model is not None and not body_present(model, body):
            continue                                          # this scene has no such loose body
        fk = cfg["furniture_kinds"][kind]
        out[body] = ObjectInfo(body, kind, body, fk["shape"], 2.0 * fk["half_height_m"], radius_m=fk["radius_m"], fused=kind not in logged_only,
                               entry_kind="furniture", support=sup[kind])
    if model is not None:
        for oid, (shape, size) in scene_object_sizes(model).items():     # the test-added objects (row M828, stand-in sizes from the body's geom)
            if shape == "cylinder":
                out[oid] = ObjectInfo(oid, "scene_object", SCENE_BODY_PREFIX + oid, "cylinder", 2.0 * size[1], radius_m=size[0], fused=True,
                                      entry_kind="object", support=sup["scene_object"])
            else:
                out[oid] = ObjectInfo(oid, "scene_object", SCENE_BODY_PREFIX + oid, "box", 2.0 * size[2], half_m=size, fused=True,
                                      entry_kind="object", support=sup["scene_object"])
    return out


class PerceptionSource:
    """The beaker from the perception chain (see the module docstring). One instance per simulation: every world model of the simulation calls it,
    and the chain (camera, detector, fusion, held beaker) is kept once, so the worlds cannot disagree about the beaker.

    Attributes:
        frames: the camera (CameraFrames, or a stub in tests): capture(world, t) -> CameraFrame.
        detector (StandInDetector): due(t), detect(...), ready(t).
        fusion (PerceptionFusion): update(...), set_held, release, objects.
        cfg (dict): PERCEPTION_CFG (the delay, delay_s, is read from it).
        beaker_cfg (dict): BEAKER_CFG (the beaker's body name, height and liquid for the entry).
        stats (dict): counts of the frames captured, the detections seen and the sightings fused (for the logs and the tests).
        last_capture (dict or None): the camera of the latest detection frame (believed pose, ORACLE truth), for the passive log's camera columns.
        kind_rows (list of dict): one record per detection of a known kind other than the beaker (row M723): its box, its located position on the
            bench top (known height, no fusion) and its sigma. Written by the passive kinds log (src/perception/log.py make_kinds_log).
    """

    def __init__(self, frames, detector, fusion, cfg=PERCEPTION_CFG, beaker_cfg=BEAKER_CFG, model=None, data=None, pad_fn=None, objects=None):
        """Keeps the parts. model and data are needed only for the default pad position (the robot's kinematics) and the clock; pad_fn(world, side)
        -> (3,) pad position replaces the kinematics (tests). objects: the object table ({label: ObjectInfo}, default_objects); None: the beaker,
        the hotplate and the known loose kinds from cfg (no test objects: they need the model)."""
        self.frames, self.detector, self.fusion = frames, detector, fusion
        self.cfg, self.beaker_cfg = cfg, beaker_cfg
        self.model, self.data = model, data
        self.pad_fn = pad_fn if pad_fn is not None else self._pad_from_kinematics
        self.objects = default_objects(cfg, beaker_cfg, model) if objects is None else dict(objects)   # row M821: one entry per object label
        self._pending = deque()        # camera frames waiting for their detections' delay (in capture order)
        self._worlds = []              # weak references to every world model that has called this source (the hold is looked for in all of them)
        self._tick_t = None            # the simulator time the chain last ran at (None before the first call): the chain runs once per time
        self._kin = {}                 # id(world) -> (weak reference to the world, SensedKinematics): one scratch kinematics per world
        self._pads = {}
        self._held = None              # (fusion object name, side) while the robot holds the beaker
        self.last_capture = None       # the camera of the latest detection frame (for the passive log's camera columns; see _capture_record)
        self._last_pad = None          # the pad position at the last tick the beaker was held
        self._entries_out = set()      # names of the non-beaker entries this source wrote (in the last tick), so the old ones are removed
        self.stats = {"frames": 0, "detections": 0, "sightings": 0, "kind_detections": 0}
        self.kind_rows = []            # row M723: the map fixtures' located detections (logged, not fused; row M825)

    # ---- the source -----------------------------------------------------------------------------------

    def __call__(self, world, t):
        """Writes the beaker entry into this world (see the module docstring). The chain runs only at a new simulator time (the first world to call at
        that time runs it); the entry is written into every calling world. t (the world model's time) is not used: the simulator's clock is."""
        now = float(self.data.time)
        self._add_world(world)
        if now != self._tick_t:
            self._tick_t = now
            self._chain(world, now)
        self._export(world, now)
        self._export_objects(world, now)

    def _add_world(self, world):
        """Remembers the calling world (once, by identity) as a weak reference, so the source does not keep a world alive. Dead references are dropped."""
        self._worlds = [r for r in self._worlds if r() is not None]
        if not any(r() is world for r in self._worlds):
            self._worlds.append(weakref.ref(world))

    def _chain(self, world, now):
        """One tick of the chain at simulator time now: the detection frame when due, the ready frames' sightings, the held beaker's follow.
        world is the calling world: it is the one the camera stand-in and the locator read the fixtures from."""
        if self.detector.due(now):
            frame = self.frames.capture(world, now)
            self._pending.append(frame)
            self.last_capture = _capture_record(frame)
            self.stats["frames"] += 1
            self.detector.detect(frame.boxes, frame.cam_pos, _forward(frame.cam_R), frame.speed_mps, now)
        dets = self.detector.ready(now)
        beaker_dets = [d for d in dets if d.label == BEAKER]
        self.stats["detections"] += len(beaker_dets)
        self.stats["kind_detections"] += len(dets) - len(beaker_dets)
        by_frame = {}
        for d in dets:
            by_frame.setdefault(d.t_capture, []).append(d)
        side, holding_world = self._holding_any()
        delay = float(self.cfg["delay_s"])
        while self._pending and self._pending[0].t + delay <= now:          # the same test as the detector's ready(): t_capture + delay_s <= now
            fr = self._pending.popleft()
            frame_dets = by_frame.get(fr.t, [])
            found = []
            frame_dets = [d for d in frame_dets if self._listed(d.label)]
            for d in frame_dets:
                info = self._info(d.label)
                if not info.fused:
                    continue                                                 # a map fixture: logged below, not fused (row M825)
                if info.label == BEAKER and side is not None:
                    continue                                                 # a held beaker is not located: it is where the pad is (M482), so its sightings are not used
                s = self._sighting(world, d, fr, info)
                if s is not None:
                    found.append(s)
            self.stats["sightings"] += len(found)
            self.fusion.update(found, fr.t, fr.cam_pos, _forward(fr.cam_R), fr.visible_spots_fn)
            for d in frame_dets:
                if not self._listed(d.label):
                    continue
                info = self._info(d.label)
                if not info.fused:
                    self.kind_rows.append(self._kind_record(world, d, fr, now, info))   # row M723 / M825: the map fixture is located and logged
        self._follow_held(holding_world, side)

    def _listed(self, label):
        """True when the object table has the label. A detection whose label is not listed (a known kind the table has no body for, e.g. a
        test's own label) is skipped and counted in stats["unlisted"]: the table is where the sizes and the supports come from."""
        if label in self.objects:
            return True
        self.stats["unlisted"] = self.stats.get("unlisted", 0) + 1
        return False

    def _info(self, label):
        """The ObjectInfo of a listed label (row M821)."""
        return self.objects[label]

    # ---- one sighting -----------------------------------------------------------------------------------

    def _support_hit(self, world, info, det, fr, sigma_px):
        """The object's position on its first support plane that holds it (PERCEPTION_CFG support, row M823): (plane name, (pos, sigma_m, grazing))
        or (None, None). The hotplate's top is tried first where the object's ray lands inside the hotplate's footprint (the world's hotplate
        entry); the bench top next (for a kind other than the beaker, the hit must be in the bench outline); the floor last (floor_z_m)."""
        for plane in info.support:
            hit = self._hit_on(world, info, det, fr, plane, sigma_px)
            if hit is None:
                continue
            if plane == "hotplate" and not _in_plate_footprint(hit[0], world.get("hotplate").position):
                continue
            if plane == "bench" and info.strict_bench and not _in_outline(hit[0], world.get("bench").outline):
                continue
            return plane, hit
        return None, None

    def _hit_on(self, world, info, det, fr, plane, sigma_px):
        """The object's located position on one plane, with the sigma and the grazing angle: the ray at mid-height for a cylinder (row M700, with the
        box-centre bias of row M710), the flat-box fit for a box (row M822). None if the ray misses. The plane's height is its support height."""
        z = self._plane_z(world, plane)
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        if info.shape == "box":
            hit = locate_flat_box(det.center_uv, sigma_px, *cam, z, info.half_m)
            if hit is None:
                return None
            return hit[0], hit[1], None
        return locate(det.center_uv, sigma_px, *cam, z, info.height_m, info.radius_m, float(self.cfg["box_bias_coef"]))

    def _plane_z(self, world, plane):
        """The height of a support plane, metres: the hotplate's top (the world's hotplate entry), the bench top (the bench fixture), or the floor."""
        if plane == "hotplate":
            return world.plate_top_z()
        if plane == "bench":
            return float(world.get("bench").properties["top_z"])
        return float(self.cfg["floor_z_m"])

    def _sighting(self, world, det, fr, info=None):
        """Locates one detection of a fused object (the beaker by default): on its first support plane that holds it (_support_hit). None if no plane holds it.
        The steady-offset part (the fusion's floor) is taken on the same plane."""
        info = self._info(det.label) if info is None else info
        plane, hit = self._support_hit(world, info, det, fr, det.sigma_px)
        if hit is None:
            return None
        pos, sigma_m, _ = hit
        # the steady-offset part only (the fusion's floor), on the same plane; the bias part is systematic per viewpoint, so it goes in the floor too
        floor = self._hit_on(world, info, det, fr, plane, det.offset_sigma_px)
        floor_m = floor[1] if floor is not None else 0.0
        return Sighting(info.label, np.asarray(pos, float), float(sigma_m), float(floor_m))

    def _kind_record(self, world, det, fr, now, info=None):
        """One detection of a map fixture (row M825; the hotplate): located on its support (the bench top; the box fit of row M822), with the record's
        sigma and grazing angle (the mid-height ray's). No fusion: the world holds the fixture from the map."""
        info = self._info(det.label) if info is None else info
        plane, hit = self._support_hit(world, info, det, fr, det.sigma_px)
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        ray = locate(det.center_uv, det.sigma_px, *cam, self._plane_z(world, "bench"), info.height_m, info.radius_m, float(self.cfg["box_bias_coef"]))
        u0, v0, u1, v1 = det.box
        rec = {"sim_t": float(now), "capture_t": float(fr.t), "kind": det.label, "box": (u0, v0, u1, v1), "px": int(det.px),
               "center_uv": (float(det.center_uv[0]), float(det.center_uv[1])), "sigma_px": float(det.sigma_px),
               "located": None, "sigma_m": None, "grazing_deg": None}
        if hit is not None:
            pos, sigma_m, _ = hit
            grazing = None if ray is None else math.degrees(ray[2])
            rec.update(located=(float(pos[0]), float(pos[1]), float(pos[2])), sigma_m=float(sigma_m), grazing_deg=grazing)
        return rec

    # ---- held objects -----------------------------------------------------------------------------------

    @staticmethod
    def _holding_side(world):
        """"left" or "right" when the world says that hand holds the beaker (the finger rule, WorldModel.set_held), else None."""
        for s in ("left", "right"):
            if any(e.id == BEAKER for e in world.held_by(s)):
                return s
        return None

    def _holding_any(self):
        """(side, world) of the first live world that says a hand holds the beaker, else (None, None). The worlds of one simulation share the chain,
        so the hold is looked for in all of them: a hold said by one world counts for every call."""
        for r in self._worlds:
            w = r()
            if w is None:
                continue
            side = self._holding_side(w)
            if side is not None:
                return side, w
        return None, None

    def _follow_held(self, holding_world, side):
        """The beaker follows the pad while a world says a hand holds it; on release the fusion keeps it at the last pad position.
        holding_world is the world that says so (the pad is read through it); both are None when nothing is held."""
        name = self._beaker_name()
        if side is not None and name is not None:
            pad = np.asarray(self.pad_fn(holding_world, side), float)
            self.fusion.set_held(name, pad)
            self._held, self._last_pad = (name, side), pad
        elif self._held is not None:
            name_held, _ = self._held
            if name_held in self.fusion.objects and self._last_pad is not None:
                self.fusion.release(name_held, self._last_pad)
            self._held = None

    def _pad_from_kinematics(self, world, side):
        """The pad centre of one arm from the sensed joints and the world's base pose, on the robot's scratch kinematics (the sensors door).
        One scratch kinematics per world (its base pose differs between worlds); it is made again only when the entry is missing or its world is gone."""
        entry = self._kin.get(id(world))
        if entry is None or entry[0]() is not world:
            entry = (weakref.ref(world), SensedKinematics(self.model, world))
            self._kin[id(world)] = entry
        if side not in self._pads:
            self._pads[side] = _PadGeometry(self.model, side)
        kin = entry[1]
        sensed = {int(a): float(v) for a, v in zip(kin.robot_qadr, rs.joint_angles(self.data, kin.robot_qadr))}
        p, _ = self._pads[side].pad_pose(kin.refresh(sensed))
        return p

    # ---- the entry --------------------------------------------------------------------------------------

    def _beaker_name(self):
        """The fusion object that is the beaker (the first confirmed one, by name), or None."""
        names = sorted(o.name for o in self.fusion.objects.values() if o.label == BEAKER and o.status == "confirmed")
        return names[0] if names else None

    def _export(self, world, now):
        """Writes the beaker entry from the confirmed beaker object; removes it when no confirmed beaker is held any more."""
        name = self._beaker_name()
        if name is None:
            world.remove(BEAKER)
            return
        o = self.fusion.objects[name]
        try:
            held_by = world.get(BEAKER).properties.get("held_by")       # the finger rule's answer (WorldModel.set_held), kept across refreshes
        except KeyError:
            held_by = None
        plate = world.get("hotplate")
        pos = np.asarray(o.estimate, float).copy()
        on_plate = abs(float(pos[2]) - world.plate_top_z()) < ON_PLATE_Z_TOL_M and _in_plate_footprint(pos, plate.position)
        bc = self.beaker_cfg
        props = {"contents": "liquid" if bc["liquid_mass"] > 0 else "empty", "height": bc["height"], "held_by": held_by,
                 "location": "bench", "supported_by": "hotplate" if on_plate else "bench", "shape": BEAKER_SHAPE(), "body": bc["body"],
                 "quat": UPRIGHT_QUAT.copy(), "catalog_geometry": _catalog_geometry(BEAKER, pos), "sigma_m": float(o.sigma_m)}
        world.upsert(Entry(BEAKER, BEAKER, BEAKER_PHRASES, "object", pos, UP.copy(), props, "detector", float(now)))


    def _export_objects(self, world, now):
        """Writes the confirmed fused objects other than the beaker (row M824): the loose furniture and the test objects, each as its own entry with its own
        id (the fusion's name, e.g. "lab_stool_0"). An entry this source wrote earlier and no longer has (the fusion merged or dropped it) is removed."""
        current = {}
        for o in self.fusion.objects.values():
            info = self.objects.get(o.label)
            if info is None or not info.fused or o.label == BEAKER or o.status != "confirmed":
                continue
            current[o.name] = (o, info)
        for e in world.entries():
            if e.found == "detector" and e.id != BEAKER and e.id not in current:
                world.remove(e.id)
        for name, (o, info) in current.items():
            world.upsert(self._object_entry(world, o, info, now))
        self._entries_out = set(current)

    def _object_entry(self, world, o, info, now):
        """The world entry of one fused object: its estimate (bottom centre), its size, its outline and height range (the navigation's obstacle
        rule), and for a test object its filter geometry (upright, the stand-in; row M828)."""
        pos = np.asarray(o.estimate, float).copy()
        h = info.height_m
        if info.shape == "box":
            half_x, half_y = info.half_m[0], info.half_m[1]
            shape = {"kind": "box", "half": tuple(info.half_m)}
        else:
            half_x = half_y = info.radius_m
            shape = {"kind": "cylinder", "radius": info.radius_m, "half_height": h / 2.0}
        outline = np.array([[pos[0] - half_x, pos[1] - half_y], [pos[0] + half_x, pos[1] - half_y], [pos[0] + half_x, pos[1] + half_y], [pos[0] - half_x, pos[1] + half_y]])
        props = {"height": h, "held_by": None, "shape": shape, "sigma_m": float(o.sigma_m), "kind_of_object": info.kind, "label": info.label}
        plate = world.get("hotplate")                        # the plane the estimate lies on, as the beaker's supported_by (the same tests as the beaker's export)
        if "hotplate" in info.support and abs(float(pos[2]) - world.plate_top_z()) < ON_PLATE_Z_TOL_M and _in_plate_footprint(pos, plate.position):
            props["supported_by"] = "hotplate"
        elif "bench" in info.support and abs(float(pos[2]) - self._plane_z(world, "bench")) < ON_PLATE_Z_TOL_M:
            props["supported_by"] = "bench"
        if info.entry_kind == "object":                      # a test object: its filter geometry (the filter reads it; no catalog entry needed)
            geo = ("box", tuple(info.half_m)) if info.shape == "box" else ("cylinder", (info.radius_m, h / 2.0))
            props["filter_geometry"] = {"shape": geo[0], "size": tuple(float(v) for v in geo[1]), "centre": tuple(float(v) for v in pos + np.array([0.0, 0.0, h / 2.0])),
                                        "rot": (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)}
        return Entry(o.name, o.name, (), info.entry_kind, pos, UP.copy(), props, "detector", float(now), outline, (float(pos[2]), float(pos[2]) + h))


def _forward(cam_R):
    """The camera's viewing direction: its -z axis (the columns of cam_R are the camera's axes in the world)."""
    return -np.asarray(cam_R, dtype=float)[:, 2]


def _capture_record(fr):
    """The camera of one detection frame, as the passive log reads it (design plan 18.8): the believed position and forward direction (unit vector,
    world frame), the capture time, and the ORACLE true position and forward direction (None when the frame carries none, as in the tests' stubs)."""
    oracle_pos = None if fr.oracle_cam_pos is None else np.asarray(fr.oracle_cam_pos, dtype=float).copy()
    oracle_fwd = None if fr.oracle_cam_R is None else _forward(fr.oracle_cam_R)
    return {"t": float(fr.t), "cam_pos": np.asarray(fr.cam_pos, dtype=float).copy(), "forward": _forward(fr.cam_R),
            "oracle_cam_pos": oracle_pos, "oracle_forward": oracle_fwd}


def make_perception_source(model, data, beaker_cfg=BEAKER_CFG, seed=0):
    """The perception source for this simulation: the camera stand-in, the stand-in detector (seeded: the run seed plus seed_offset), the fusion.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live state (read at every call through the doors).
        beaker_cfg (dict): BEAKER_CFG.
        seed (int): The run's seed for the detector's random numbers. Defaults to 0.

    Returns:
        PerceptionSource: Not yet registered (make_sim_world_model registers it).
    """
    from src.perception.camera_frames import make_camera_frames

    objects = default_objects(PERCEPTION_CFG, beaker_cfg, model)                    # row M821: one object per body (the labels are body ids)
    bodies = {label: info.body for label, info in objects.items()}                  # the scene body of each object label (row M720, M821)
    frames = make_camera_frames(model, data, bodies)                                # PERCEPTION STAND-IN: the only reader of object truth
    kinds = {label: info.kind for label, info in objects.items()}
    detector = StandInDetector(PERCEPTION_CFG, seed, glass_objects=(BEAKER,), label_kinds=kinds)
    fusion = PerceptionFusion(PERCEPTION_CFG)
    return PerceptionSource(frames, detector, fusion, PERCEPTION_CFG, beaker_cfg, model=model, data=data, objects=objects)
