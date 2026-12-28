"""The perception chain as a world-model source (design plan section 18.4; rows M479 to M483, M549). Job 13 step 2.

PerceptionSource is a source(world, t) (src/world_model.py): it writes the beaker entry from the perception chain, and nothing else.
One perception source serves every world model of one simulation (src/perception_source.py). Each call, on the simulator's clock (data.time; the
world model is refreshed often), the source first adds the calling world to its list of worlds. The chain below runs once per simulator time: the
first world that calls at a new time runs it, and a later world at the same time does not run it again. Every call then writes the beaker entry
into the calling world. The chain, once per simulator time, has these steps:
  1. a detection frame when the detector is due (rate_hz): capture the camera (src/perception/camera_frames.py, PERCEPTION STAND-IN) and run the
     detector on it;
  2. every frame whose detections are ready (delay_s after its capture): locate each beaker box on the bench top, or on the hotplate top when the
     ray hits inside the hotplate's footprint (src/perception/locator.py; the box centre aimed at the plane raised by half the beaker's height, row M700), and fuse the sightings (src/perception/fusion.py) with the frame's
     camera pose and its spot test (the "moved" rule, M481); a frame with no detections still counts (the empty spots);
     A beaker detection of an UNSETTLED object (fusion field unsettled, row M945) is located from the frame's depth image with the depth locator
     (src/perception/depth_locator.py) instead; the frame carries a depth image only while an object is unsettled or held (rows M945, M947).
     Other known kinds (the hotplate and any later kind; rows M723, M921 to M923): each detection is located on the bench top with its known height,
     written to the kinds log (src/perception/log.py make_kinds_log) and fused, one PerceptionFusion per kind (its own state; the beaker's fusion is
     not touched, so the beaker's estimate does not depend on them). A confirmed object of a kind other than the hotplate becomes its own world-model
     entry (kind "object", found "detector"). The hotplate's entry is the simulator's truth fixture and stays so unless
     PERCEPTION_CFG hotplate_from_perception is True: then its position x and y come from the confirmed fused estimate.
  3. the robot moves things (src/perception/robot_moves.py, rows M946, M947; Step 2d-1; row M1051, Dec 25: the same rules and numbers for EVERY movable object,
     each known kind has its own RobotMoves on its fusion, self.kind_moves; the text below says "the beaker" for the one rule): a finger that presses the beaker pushes it with the pad
     (the estimate moves, the beaker is unsettled and located by depth until seen resting); a beaker is HELD only on grasp evidence from the
     robot's own finger signals (travel and squeeze, read through the sensors door; the pad from the kinematics), never from the world model's
     held_by or the plan. A held beaker follows the hand plus the grasp offset with a fixed slip sd; the sightings only check it for slip (depth
     located while held); a drop or a release is judged from the fingers. A release puts the beaker at the hand's position plus the grasp offset
     (height included, no surface lookup at the release) and records the plan's destination, by name only, as its 'resting on' (row M996; the plan's
     destination is set by set_place_destination). The pad is read only when a finger presses or the beaker is held;
  4. the beaker entry is written when the fusion holds a CONFIRMED beaker (found "detector"); a tentative or never-seen beaker is absent (M483).
There is no fallback to the simulator's truth for the beaker (M483).

Row M998 (A9) (David, Dec 22): the support surface of each beaker sighting (hotplate, bench or floor) is chosen by _choose_support. Each sighting keeps a
light tag (the detection, its frame's pose, and the surface). When a claimed sighting's surface differs from the surface of the older sightings already
fused into the same object, _resurface locates those older sightings again on the new surface and recomputes the object's position from them
(fusion.rebuild_evidence). The count is in stats["resurfaced"].

Fixtures (the hotplate, the bench), the base pose and the loose furniture are written by SimGroundTruthSource(objects=False) before this source
(src/world_model.make_sim_world_model); this module reads no object state.
Interim choices (design plan section 18, build notes): the beaker's shape, height and catalog geometry are the catalog's; it stands upright (tilt
upright, no tilt estimate); supported_by is the surface its estimate lies on; scene objects of the test scenes (M385) are not detected yet.
"""

import copy
import dataclasses
import math
import weakref
from collections import deque
from types import SimpleNamespace

import numpy as np

from src import robot_sensors as rs
from src.perception.depth_locator import Viewpoint, estimate as depth_estimate
from src.perception.detector import StandInDetector
from src.end_of_run_report import status_of_object
from src import head as _head_mod
from src import neck_drive
from src import robot_specs
from src.perception import look_routine as lr
from src.perception.fusion import PerceptionFusion, Sighting
from src.perception.look_result import STILL, apply_look
from src.perception.locator import expected_box_px, known_footprint, known_height, known_radius, locate, occlusion_px
from src.perception.robot_moves import RobotMoves, footprint
from src.perception import known_occluders as ko
from src.perception import clear_pixels as cp
from src.perception.visible_features import image_cut_px, visible_fix
from src.scratch_state import SensedKinematics, _box, _frame_from_up, robot_occluders
from src.gripper_geometry import gripper_frame
from src.safety_filter.config import OBJECT_CATALOG
from src.sag_layer import _PadGeometry
from src.task_config import BEAKER_CFG, BEAKER_ID, BENCH_ID, DEPTH_LOCATOR_CFG, HOTPLATE_ID, LOOK_CFG, LOOK_ROUTINE_CFG, PERCEPTION_CFG
from src.world_model import BEAKER_PHRASES, BEAKER_SHAPE, HOTPLATE_PHRASES, HOTPLATE_SHAPE, Entry, _catalog_geometry

BEAKER = BEAKER_ID
UPRIGHT_QUAT = np.array([1.0, 0.0, 0.0, 0.0])        # (w, x, y, z): the beaker stands upright (tilt upright, the interim choice)
UP = np.array([0.0, 0.0, 1.0])
HOTPLATE = HOTPLATE_ID
CLASSIC_METHOD = "centre_ray_bench_standin"        # row M990, PROVISIONAL: the stand-in for the classic-CV estimate (box-centre ray to the bench top, no height, radius or occlusion term; not a real classic locator, which is not built)
ON_PLATE_Z_TOL_M = 0.02                             # m: the estimate counts as on the hotplate when its height is within this of the plate top (as SimGroundTruthSource's on_plate test)


def _in_plate_footprint(p, plate_xy):
    """True when the point (x, y) lies within the hotplate's footprint (HOTPLATE_SHAPE half size) around the plate's top centre plate_xy."""
    half = float(HOTPLATE_SHAPE["half"][0])
    return abs(float(p[0]) - float(plate_xy[0])) <= half and abs(float(p[1]) - float(plate_xy[1])) <= half


def _plate_entry(world):
    """The world model's hotplate entry, or None when it has none (row M1063: with hotplate_from_camera the entry exists only once the object recognizer and locator have confirmed the hotplate)."""
    try:
        return world.get(HOTPLATE_ID)
    except KeyError:
        return None



_LAB_MAP_SHAPES = {}


def _lab_map_shapes():
    """Row M989: the lab map's fixture boxes (data/safety_filter/lab_map.json, read once) as occluder shapes. The microscope base is not on the map."""
    if "shapes" not in _LAB_MAP_SHAPES:
        import json
        import mujoco
        from src.scratch_state import _LAB_MAP
        out = []
        if _LAB_MAP.exists():
            for f in json.loads(_LAB_MAP.read_text())["fixtures"]:
                R = np.zeros(9)
                mujoco.mju_quat2Mat(R, np.asarray(f["quat"], float))
                out.append(_box(f["center"], R.reshape(3, 3), f["half"]))
        _LAB_MAP_SHAPES["shapes"] = out
    return _LAB_MAP_SHAPES["shapes"]

class _AllObjects:
    """A read-only view of every fusion object of a source (the beaker's fusion and every other kind's), for LookState.next_name, which only reads `.objects`
    (row M1043, M1024: one look rule for every movable object)."""

    def __init__(self, source):
        self._source = source

    @property
    def objects(self):
        return self._source._all_objects()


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
            bench top (known height) and its sigma, and (rows M921, M923) the fused estimate of that kind's nearest object after the frame's update
            ("fused": (x, y, z) or None, "fused_sigma_m", "fused_status", "fused_n"). Written by the passive kinds log (src/perception/log.py make_kinds_log).
        kind_fusions (dict): label -> PerceptionFusion, one per known kind other than the beaker (row M921), made when the kind is first needed.
    """

    def __init__(self, frames, detector, fusion, cfg=PERCEPTION_CFG, beaker_cfg=BEAKER_CFG, model=None, data=None, pad_fn=None, kind_fusion_factory=None,
                 enabled=True, finger_fn=None):
        """Keeps the parts. model and data are needed only for the default pad position (the robot's kinematics) and the clock; pad_fn(world, side)
        -> (3,) pad position replaces the kinematics (tests). kind_fusion_factory() -> PerceptionFusion makes the fusion of each other known kind
        (default: PerceptionFusion(cfg)). enabled: False until enable() is called; a disabled source captures nothing and writes nothing (row M942:
        the episode runner enables it when the robot has spawned). True (default) for the tests and experiments that build a source directly.
        finger_fn(world, side) -> (finger travel m, gripper actuator force N[, gripper target m, row M992]) or None: the robot's finger signals (default: the sensors door, from
        model and data; None when there is no model, as in the stub tests). Row M946/M947: the held and pushed decisions read these."""
        self.frames, self.detector, self.fusion = frames, detector, fusion
        self.cfg, self.beaker_cfg = cfg, beaker_cfg
        self.model, self.data = model, data
        self.enabled = bool(enabled)   # row M942: the camera does nothing before enable() (the runner calls it right after the robot's spawn)
        self.pad_fn = pad_fn if pad_fn is not None else self._pad_from_kinematics
        self._pad_is_kinematic = pad_fn is None     # rows M1000, M1001: the pad frame (grasp offset, release sd) is read from the kinematics only with the default pad_fn
        self.finger_fn = finger_fn if finger_fn is not None else self._finger_from_sensors
        self.moves = RobotMoves(fusion)  # rows M946, M947: the push, hold, drop and release rules for the beaker (src/perception/robot_moves.py)
        self.last_moves = []           # the events of the latest tick (push, grasp, drop:<reason>, release, settled), for the logs and tests
        self.kind_moves = {}           # label -> RobotMoves of that kind's fusion (row M1051, David Dec 25: the same push, hold, drop and release rules for EVERY movable object); made with the kind's fusion
        self.last_kind_moves = {}      # label -> the events of the latest tick for that kind (the beaker's are last_moves)
        self._fingers = {}             # side -> (finger joint qpos address, gripper actuator id), looked up once from the model
        self._pending = deque()        # camera frames waiting for their detections' delay (in capture order)
        self._worlds = []              # weak references to every world model that has called this source (the hold is looked for in all of them)
        self._last_world = None        # weak reference to the world that called this source last (the world tick() reads the fixtures from)
        self._tick_t = None            # the simulator time the chain last ran at (None before the first call): the chain runs once per time
        self._kin = {}                 # id(world) -> (weak reference to the world, SensedKinematics): one scratch kinematics per world
        self._pads = {}
        self._gripper_lengths = {}     # row M1000: side -> (pad_length_m, pad_height_m) from gripper_frame, read once per side
        self._destination = None       # row M996: (destination entry id, id of the object the place step places) of the place step now starting, set by set_place_destination (row M1055: with the object)
        self.last_capture = None       # the camera of the latest detection frame (for the passive log's camera columns; see _capture_record)
        self.stats = {"frames": 0, "detections": 0, "sightings": 0, "kind_detections": 0, "resurfaced": 0}
        self.kind_rows = []            # row M723: the other known kinds' located detections (logged; fused per kind, rows M921 to M923)
        self.last_sighting = None      # row M990: the latest beaker sighting and its classic-CV stand-in (the log's sighting columns; _disagreement_record)
        self.sighting_rows = []        # row M990: every beaker sighting's record, in order (logging only)
        self.extra_known_shapes = None  # row M989: optional callable () -> list of occluder shapes added to the known ones (the rendered-image check's stand-in arm); None in a run
        self.last_prediction = None     # row M989: the latest known-occluder prediction (dict of ko.predict) or None; for tests and the offline checks
        self.removed_occluder_geoms = set()  # row M989 amended: geom names of the robot shapes left out as the camera's housing or as containing the camera (ko.drop_camera_shapes); "<unnamed>" for an unnamed geom
        self._sight_path = None        # row M990: which path the last _sighting call used (depth, visible_features, box_centre_plate, box_centre_bench)
        self.diag_enabled = False      # logging only: True when the sighting log is on (the per-sighting rows below are then written)
        self.sighting_diag_rows = []   # logging only: one plain dict per beaker sighting (the sighting log, src/perception/log.py make_sighting_log)
        self._diag_phase = "before_pick"   # logging only: the task phase for the rows: before_pick, held or after_release (set in _moves_tick)
        self._diag_fix = None          # logging only: the VisibleFix of the latest _sighting call (None when it did not use the visible features)
        self._diag_surface = None      # logging only: the support-surface choice of the latest sighting (row M994; set by _choose_support and _sighting)
        self._diag_pred = None         # logging only: the known-occluder prediction of the latest _sighting call (None when there was none)
        self._diag_last_true = None    # logging only: the true beaker position at the latest processed frame (set in _chain; orientation only), for the event rows
        self._kind_factory = kind_fusion_factory if kind_fusion_factory is not None else (lambda: PerceptionFusion(cfg))
        self.kind_fusions = {}         # label -> PerceptionFusion (row M921): one state per known kind other than the beaker
        self._written = set()          # ids of every extra entry this source has ever written (each world removes the ones not confirmed now)
        # Step 2e-2 (rows M960 to M967): the look routine. A look is a detection frame aimed at an object's zone (src/perception/look_routine.py).
        self.looks = lr.LookState(LOOK_ROUTINE_CFG)
        self.arm_busy = False                      # row M964: set by the orchestrator (set_arm_busy); no look starts while the arm moves
        self.arm_to_safe_pose_requested = False    # row M965: a look blocked by the arm asks for the arm to go to its safe pose (take_arm_to_safe_pose_request)
        self._search = None                        # row M1064: the neck-only search for an object no one has seen yet (begin_search); None when there is none

    # ---- the source -----------------------------------------------------------------------------------

    def __call__(self, world, t):
        """Writes the beaker entry into this world (see the module docstring). The chain runs only at a new simulator time (the first world to call at
        that time runs it); the entry is written into every calling world. t (the world model's time) is not used: the simulator's clock is.
        While the source is disabled (before the robot's spawn, row M942) the world gets no beaker from it, and the chain does not run."""
        now = float(self.data.time)
        self._add_world(world)
        self._last_world = weakref.ref(world)
        if not self.enabled:
            return
        if now != self._tick_t:
            self._tick_t = now
            self._chain(world, now)
        self._export(world, now)

    def enable(self):
        """Starts the camera (row M942): called by the episode runner right after the robot is spawned. Idempotent."""
        self.enabled = True

    def tick(self):
        """Runs the chain once at the simulator's current time (row M943: the camera ticks every control tick from the spawn until the episode ends,
        not only when a world is refreshed). The world it reads the fixtures and the believed base pose from is the world that called this source last.
        Nothing happens while the source is disabled, before any world has called it, or when the chain has already run at this time. The worlds get the beaker entry at their next refresh, as before."""
        if not self.enabled or self._last_world is None:
            return
        world = self._last_world()
        now = float(self.data.time)
        if world is None or now == self._tick_t:
            return
        self._tick_t = now
        self._chain(world, now)

    def _add_world(self, world):
        """Remembers the calling world (once, by identity) as a weak reference, so the source does not keep a world alive. Dead references are dropped."""
        self._worlds = [r for r in self._worlds if r() is not None]
        if not any(r() is world for r in self._worlds):
            self._worlds.append(weakref.ref(world))

    def _chain(self, world, now):
        """One tick of the chain at simulator time now: the detection frame when due, the ready frames' sightings, the held beaker's follow.
        world is the calling world: it is the one the stand-in's camera side and the locator read the fixtures from."""
        if self.detector.due(now):
            sweep = self._search_aim(world, now)    # row M1064: a neck-only search frame (no depth) replaces this detection frame while a search runs
            aim = None if sweep is not None else self._look_aim(world, now)        # row M960: a due look replaces this detection frame (aimed at the zone, with depth)
            if sweep is not None:
                frame = self.frames.capture(world, now, readings=sweep)
            elif aim is not None:
                frame = self.frames.capture(world, now, want_depth=True, readings=aim[1])
                frame.look = aim[0]
            else:
                # row M945: the depth image is asked for only while an object is unsettled or held (the normal path renders nothing extra)
                if self._needs_depth():
                    frame = self.frames.capture(world, now, want_depth=True)
                elif self._kinds_need_depth():      # row M1055: only another kind needs depth: the beaker does not use this frame's depth (_beaker_view) and its noise stream is not drawn from
                    frame = self.frames.capture(world, now, want_depth=True, depth_stream="kinds")
                    frame.depth_kinds_only = True
                else:
                    frame = self.frames.capture(world, now)
            self._pending.append(frame)
            self.last_capture = _capture_record(frame)
            self.stats["frames"] += 1
            self.detector.detect(frame.boxes if getattr(frame, "objects", None) is None else frame.objects, frame.cam_pos, _forward(frame.cam_R), frame.speed_mps, now, image_size=(frame.width, frame.height))
        dets = self.detector.ready(now)
        beaker_dets = [d for d in dets if d.label == BEAKER]
        self.stats["detections"] += len(beaker_dets)
        self.stats["kind_detections"] += len(dets) - len(beaker_dets)
        by_frame = {}
        for d in dets:
            by_frame.setdefault(d.t_capture, []).append(d)
        name = self._beaker_name()
        held = name is not None and self.moves.is_held(name)
        seen, slip_seen = [], []            # the beaker's claimed sightings (resting check, row M946) and its slip-check base points (held, row M947)
        kind_seen, kind_slip = {}, {}       # row M1051: the same two lists for each other known kind (label -> list), filled by _kinds_frame
        delay = float(self.cfg["delay_s"])
        while self._pending and self._pending[0].t + delay <= now:          # the same test as the detector's ready(): t_capture + delay_s <= now
            fr_k = self._pending.popleft()          # the frame as captured (the other kinds use its depth)
            fr = self._beaker_view(fr_k)            # row M1055: the beaker sees depth only when the beaker's own fusion asked for it
            if self.diag_enabled:
                self._diag_last_true = _plain(getattr(fr, "oracle_beaker_pos", None))     # logging only: the truth at this frame, for the event rows
            frame_dets = by_frame.get(fr.t, [])
            beaker_frame = [d for d in frame_dets if d.label == BEAKER]
            diag_items = []                     # logging only (diag_enabled): (detection, sighting or None, path, fix, pred) for each beaker detection of this frame
            if held:
                # a held beaker is not located into the fusion (it is where the hand is, row M947): its depth-located base points are the slip check only
                found = []
                for d in beaker_frame:
                    if getattr(fr, "depth", None) is None:
                        continue
                    s = self._depth_sighting(world, d, fr)
                    if s is None:
                        continue
                    slip_seen.append((s.pos, float(s.sigma_m)))
                    if self.diag_enabled:
                        diag_items.append((d, s, "held_depth", None, None, None))
            else:
                found = []
                for d in beaker_frame:
                    s_ = self._sighting(world, d, fr)
                    found.append(s_)
                    if self.diag_enabled:
                        diag_items.append((d, s_, self._sight_path, self._diag_fix, self._diag_pred, self._diag_surface))
                for d, s_ in zip(beaker_frame, found):
                    if s_ is not None:
                        try:
                            self._disagreement_record(world, d, fr, s_)
                        except Exception:   # row M990: the disagreement log is logging only; it must never stop a run (a world without a bench entry, for one)
                            self.last_sighting = None
            sightings = [s for s in found if s is not None]
            self.stats["sightings"] += len(sightings)
            before = set(self.fusion.objects)
            vp_before = {k: len(o.viewpoints) for k, o in self.fusion.objects.items()} if self.diag_enabled else None     # logging only: evidence counts before the update
            claimed = self.fusion.update(sightings, fr.t, fr.cam_pos, _forward(fr.cam_R), fr.visible_spots_fn)
            self._resurface(world, sightings, claimed)
            made = self._diag_made(sightings, claimed, before) if self.diag_enabled else None     # logging only: new objects matched to sightings as _judge_look matches them
            if getattr(fr, "look", None) is not None:
                self._judge_look(fr, sightings, claimed, before)
            if self.diag_enabled:
                self._diag_rows(fr, now, name, held, diag_items, claimed, made, vp_before)
            if name is not None:
                seen += [(sightings[i], fr.cam_pos, _forward(fr.cam_R)) for i, n in claimed.items() if n == name]
            kinds = self._kinds_frame(world, frame_dets, fr_k, now, kind_seen, kind_slip)
            if getattr(fr, "look", None) is not None:
                for label, (k_sightings, k_claimed, k_before) in kinds.items():          # row M1043 (M1024): a look at an object of another kind is judged the same way, on that kind's fusion
                    self._judge_look(fr_k, k_sightings, k_claimed, k_before, fusion=self.kind_fusions[label])
        self._moves_tick(world, now, name, seen, slip_seen, kind_seen, kind_slip)

    # ---- the sighting log (logging only; written only when diag_enabled) -------------------------------

    def _resurface(self, world, sightings, claimed):
        """Row M998 (A9) (David, Dec 22): when the support surface of a claimed sighting differs from the surface of sightings already fused into the same
        object, the older sightings are located again on the NEW surface (_sighting with forced_surface), and the object's position is recomputed from
        them (fusion.rebuild_evidence). The sightings of this tick are left out (they already have the new surface). A sighting with no tag (the depth
        path) is never re-located, and an entry whose re-location gives no answer keeps its old sighting. At most once per object per tick. The
        logging fields the re-location would touch are saved and restored; the count goes to stats["resurfaced"]."""
        tick_ids = {id(s) for s in sightings}
        done = set()
        for i, name in claimed.items():
            new = sightings[i]
            if new.tag is None or name in done:
                continue
            o = self.fusion.objects[name]
            if o.held:
                continue
            new_surface = new.tag["surface"]

            def needs(e):
                tag = e["s"].tag
                return id(e["s"]) not in tick_ids and tag is not None and tag["surface"] is not None and tag["surface"] != new_surface

            if not any(needs(e) for e in o.evidence):
                continue
            done.add(name)
            saved = (getattr(self, "_diag_surface", None), self._sight_path, self._diag_fix, self._diag_pred, self.last_prediction)
            new_list = []
            try:
                for e in o.evidence:
                    old = e["s"]
                    if needs(e):
                        s2 = self._sighting(world, old.tag["det"], old.tag["frame"], forced_surface=new_surface)
                        new_list.append(s2 if s2 is not None else old)
                    else:
                        new_list.append(old)
            finally:
                self._diag_surface, self._sight_path, self._diag_fix, self._diag_pred, self.last_prediction = saved
            self.fusion.rebuild_evidence(name, new_list)
            self.stats["resurfaced"] += 1

    def _diag_made(self, sightings, claimed, before):
        """Logging only: which unclaimed sighting made which new object: the unclaimed sightings in order, matched in order to the new objects (as
        _judge_look matches them). Returns {sighting index: object name}."""
        unclaimed = [i for i in range(len(sightings)) if i not in claimed]
        new = [k for k in self.fusion.objects if k not in before]
        return dict(zip(unclaimed, new))

    def _diag_rows(self, fr, now, name, held, diag_items, claimed, made, vp_before):
        """Logging only: appends one row per beaker sighting of this frame to sighting_diag_rows. A held frame's rows are its depth sightings (the
        fused object is the held beaker); otherwise the rows follow the sightings in order, each with its fused object (the claimed one, or the new
        one it made)."""
        if held:
            for d, s, path, _fix, _pred, _surf in diag_items:
                self.sighting_diag_rows.append(self._diag_row(fr, now, d, s, path, None, None, name, False, False, vp_before))
            return
        kept = [it for it in diag_items if it[1] is not None]          # the same order as sightings (None entries are not sightings)
        for i, (d, s, path, fix, pred, surf) in enumerate(kept):
            fused = claimed.get(i) if i in claimed else made.get(i)
            self.sighting_diag_rows.append(self._diag_row(fr, now, d, s, path, fix, pred, fused, i in claimed, i in made, vp_before, surf))

    def _diag_row(self, fr, now, d, s, path, fix, pred, fused_name, claimed_flag, born, vp_before, surf=None):
        """Logging only: one sighting's row (plain numbers, lists, strings and bools; None where a value does not exist). The fused fields are read
        from the fusion object after the update. surf: the support-surface choice of this sighting (self._diag_surface, row M994), or None."""
        o = self.fusion.objects.get(fused_name) if fused_name is not None else None
        clean = fr.boxes.get(BEAKER)
        oc_R = getattr(fr, "oracle_cam_R", None)
        oc = getattr(fr, "oracle_occlusion", None)
        return {
            "phase": self._diag_phase,
            "capture_t": float(fr.t),
            "sim_t": float(now),
            "path": path,
            "cam_believed_pos": _plain(fr.cam_pos),
            "cam_believed_R": _plain(np.asarray(fr.cam_R, dtype=float).reshape(-1)),
            "cam_true_pos": _plain(getattr(fr, "oracle_cam_pos", None)),
            "cam_true_R": None if oc_R is None else _plain(np.asarray(oc_R, dtype=float).reshape(-1)),
            "fovy_deg": float(fr.fovy_deg),
            "width": int(fr.width),
            "height": int(fr.height),
            "box": [float(v) for v in d.box],
            "clean_box": None if clean is None else [float(v) for v in clean[:4]],
            "px": int(d.px),
            "sigma_px": float(d.sigma_px),
            "offset_sigma_px": float(d.offset_sigma_px),
            "edge_cov_px": _plain(d.edge_cov_px),
            "offset_draw_id": int(d.offset_draw_id),
            "steady_offset_ref_px": _plain(d.steady_offset_ref_px),
            "box_scale_k": float(d.box_scale_k),
            "est": _plain(s.pos),
            "sd": float(s.sigma_m),
            "floor_m": float(s.floor_m),
            "cov_xy": _plain(s.cov_xy),
            "edges_used": list(fix.edges) if fix is not None else None,
            "fix_shift_m": float(fix.shift_m) if fix is not None else None,
            "pred_hidden": None if pred is None else [bool(v) for v in pred["hidden"]],
            "pred_cut_px": float(pred["cut_px"]) if pred is not None else None,
            "pred_covered_frac": None if pred is None or pred.get("covered_frac") is None else float(pred["covered_frac"]),
            "true_beaker": _plain(getattr(fr, "oracle_beaker_pos", None)),
            "occlusion_truth": oc,
            "fused_name": fused_name,
            "fused_est": None if o is None else _plain(o.estimate),
            "fused_sd": None if o is None else float(o.sigma_m),
            "fused_status": None if o is None else o.status,
            "fused_n": None if o is None else int(o.n_sightings),
            "fused_n_viewpoints": None if o is None else len(o.viewpoints),
            "fused_prec": None if o is None else float(o.prec),
            "fused_floor_m": None if o is None else float(o.floor_m),
            "fused_held": None if o is None else bool(o.held),
            "claimed": bool(claimed_flag),
            "evidence_added": False if o is None else bool(len(o.viewpoints) > vp_before.get(fused_name, 0)),
            "born": bool(born),
            # row M994 (logging only): the support-surface choice of this sighting (see _choose_support)
            "surface": None if surf is None else surf["surface"],
            "surface_rule": None if surf is None else surf["rule"],
            "surface_scores": None if surf is None else surf["scores"],
            "old_rule_surface": None if surf is None else surf["old_rule_surface"],
        }

    # ---- the neck-only search for an object nobody has seen yet (row M1064, David Dec 25) -------------

    def begin_search(self, labels, now):
        """Starts a neck-only search (row M1064): the robot stays where it is and only the neck turns. The neck goes through its allowed pan range in steps of half the
        camera's horizontal field of view, at the tilt angles that cover the bench top from where the camera is (steps of half the vertical field of view from the
        nearest to the farthest bench point), and takes confirm_sightings detection frames at each aim (the existing number of sightings that confirm an object), so an
        object seen at one aim is confirmed there. The time between two aims is the neck's own move time at HEAD_CFG speed_limit_deg_s (the head controller's minimum-jerk
        move, 1.875 x the distance over the speed limit). The frames go through the same detector, locator and fusions as every other frame (the beaker's and every
        kind's). Does nothing when a search is running already (the labels are added). labels: the object kinds the step needs (only used for the result)."""
        if self._search is not None and not self._search["done"]:
            self._search["labels"] |= set(labels)
            return
        self._search = {"labels": set(labels), "queue": None, "i": 0, "here": 0, "next_t": float(now), "end_t": None, "done": False,
                        "prev": (float(robot_specs.HEAD_CFG["home_pan_deg"]), float(robot_specs.HEAD_CFG["home_tilt_below_level_deg"])), "t0": float(now), "frames": 0}

    def search_running(self):
        """True while a neck-only search is under way (begun and not finished)."""
        return self._search is not None and not self._search["done"]

    def search_report(self):
        """The finished (or running) search as a plain dict {"running", "frames", "aims", "t0"}, or None when no search was begun (logging)."""
        S = self._search
        if S is None:
            return None
        return {"running": not S["done"], "frames": S["frames"], "aims": None if S["queue"] is None else len(S["queue"]), "t0": S["t0"]}

    def label_found(self, label):
        """True when the fusion of this kind has a confirmed object (the beaker's own fusion for the beaker)."""
        fusion = self.fusion if label == BEAKER else self.kind_fusions.get(label)
        return fusion is not None and any(o.label == label and o.status == "confirmed" for o in fusion.objects.values())

    def _plan_sweep(self, world):
        """The (pan, tilt) aims of the sweep, in degrees: every pan of the neck's allowed range in steps of half the horizontal field of view (both ends included),
        times the tilts that cover the bench top. Each aim is moved to the nearest allowed one (neck_drive.clamp, the table of NAV-81 to NAV-83); an aim with no allowed
        place is dropped, and aims that clamp to the same place are taken once. The order: pan left to right, the tilt rows alternating (the shortest moves)."""
        spec = robot_specs
        w, h = spec.EAGLE_RESOLUTION
        fovy = float(spec.EAGLE_FOVY_DEG)
        fovx = 2.0 * math.degrees(math.atan(math.tan(math.radians(fovy / 2.0)) * w / h))
        p_lo, p_hi = (float(v) for v in spec.HEAD_CFG["pan_range_deg"])
        t_lo, t_hi = (float(v) for v in spec.HEAD_CFG["tilt_below_level_range_deg"])
        pans = list(np.arange(p_lo, p_hi, fovx / 2.0)) + [p_hi]
        cam = np.asarray(self.frames._believed_camera(world)[0], float)
        bench = world.get(BENCH_ID)
        top = float(bench.properties["top_z"])
        corners = np.asarray(bench.outline, float)
        lo, hi = corners.min(axis=0), corners.max(axis=0)
        nearest = np.array([min(max(cam[0], lo[0]), hi[0]), min(max(cam[1], lo[1]), hi[1])])
        d_near = float(np.hypot(*(nearest - cam[:2])))
        d_far = float(max(np.hypot(*(c - cam[:2])) for c in corners))
        below = lambda d: math.degrees(math.atan2(cam[2] - top, max(d, 1e-6)))
        t_far, t_near = min(max(below(d_far), t_lo), t_hi), min(max(below(d_near), t_lo), t_hi)
        tilts = list(np.arange(t_far, t_near, fovy / 2.0)) + [t_near]
        aims, seen = [], set()
        for k, pan in enumerate(pans):
            for tilt in (tilts if k % 2 == 0 else tilts[::-1]):
                c = neck_drive.clamp(float(pan), float(tilt))
                if c["hold"]:
                    continue
                key = (round(c["pan_deg"], 3), round(c["tilt_below_level_deg"], 3))
                if key not in seen:
                    seen.add(key)
                    aims.append(key)
        return aims

    def _search_aim(self, world, now):
        """The neck readings of the search frame due now, or None (no search, still moving, or done). Called once per due detection frame."""
        S = self._search
        if S is None or S["done"]:
            return None
        if S["queue"] is None:
            S["queue"] = self._plan_sweep(world)
            if S["queue"]:                              # the neck first moves from its working pose to the first aim
                first, prev = S["queue"][0], S["prev"]
                S["next_t"] = float(now) + 1.875 * max(abs(first[0] - prev[0]), abs(first[1] - prev[1])) / float(robot_specs.HEAD_CFG["speed_limit_deg_s"])
        queue = S["queue"]
        if S["i"] >= len(queue):                       # every aim is taken: wait for the last frames' detections (the detection delay), then finish
            if S["end_t"] is None:
                S["end_t"] = float(now) + float(self.cfg["delay_s"]) + 1.0 / float(self.cfg["rate_hz"])
            if now >= S["end_t"]:
                S["done"] = True
            return None
        if now < S["next_t"]:                          # the neck is still moving to this aim
            return None
        pan, tilt = queue[S["i"]]
        readings = lr.aim_readings(pan, tilt)
        if readings is None:                           # the neck cannot reach it (the table allows it, the head's own limits do not): skip the aim
            S["i"] += 1
            return None
        S["frames"] += 1
        S["here"] += 1
        if S["here"] >= int(self.cfg["confirm_sightings"]):          # enough frames here: the neck goes on to the next aim
            S["here"] = 0
            S["i"] += 1
            if S["i"] < len(queue):
                nxt = queue[S["i"]]
                move_s = 1.875 * max(abs(nxt[0] - pan), abs(nxt[1] - tilt)) / float(robot_specs.HEAD_CFG["speed_limit_deg_s"])
                S["next_t"] = float(now) + move_s
        return readings

    # ---- the look routine (Step 2e-2, rows M960 to M967) ---------------------------------------------

    def _look_aim(self, world, now):
        """The look due now, as (object name, head readings), or None. Starts it (LookState.started) when it is made; an aim the neck cannot reach is
        refused (no retry for that reason). No look starts before the first detection frame (the aim pivots on its believed camera position)."""
        name = self.looks.next_name(_AllObjects(self), self.arm_busy, now)          # row M1043 (M1024): every movable object, the beaker's and every other kind's
        if name is None or self.last_capture is None:
            return None
        o = self._all_objects()[name]
        reason = o.look_reason
        pan, tilt = lr.aim_angles(self.last_capture["cam_pos"], float(world.base_pose().yaw), o.estimate)
        readings = lr.aim_readings(pan, tilt)
        if readings is None:
            self.looks.refused(name, reason, now)
            return None
        self.looks.started(name, reason)
        return name, readings

    def _surface_now(self):
        """Row M1002: the surface chosen for the latest sighting (self._diag_surface["surface"]) when it is one of "hotplate", "bench" or "floor"; else None.
        Returns None when self._diag_surface is missing or not a dict (it is set only by _sighting, so it may not exist yet)."""
        choice = getattr(self, "_diag_surface", None)
        if not isinstance(choice, dict):
            return None
        surface = choice.get("surface")
        return surface if surface in (HOTPLATE_ID, BENCH_ID, "floor") else None

    def _judge_look(self, fr, sightings, claimed, before, fusion=None):
        """Judges the look frame fr at its object (row M950, rules in src/perception/look_result.py): the zone is read from the frame's depth and
        robot mask, the detector's sightings say whether the object is on its spot and whether an unknown same-kind sighting is near it (its object
        was made by this frame's update: the names are matched in order). A blocked look asks for the arm's safe pose (row M965).
        fusion: the fusion that holds the looked-at object and whose update made `claimed` and `before` (default: the beaker's; row M1043, M1024: another
        kind's fusion for a look at an object of that kind). Does nothing when the frame's look is not at an object of this fusion."""
        fusion = self.fusion if fusion is None else fusion
        name = fr.look
        o = fusion.objects.get(name)
        if o is None:
            return
        made = dict(zip([i for i in range(len(sightings)) if i not in claimed], [k for k in fusion.objects if k not in before]))
        present = any(n == name for n in claimed.values())
        near_m = float(LOOK_CFG["near_m"])
        cands = []                                  # (distance, estimate, sigma_m, fusion object name or None) of the unknown same-kind sightings near the object
        for i in made:
            s = sightings[i]
            d = float(np.linalg.norm(np.asarray(s.pos, dtype=float) - o.estimate))
            if s.label == o.label and d <= near_m:
                cands.append((d, np.asarray(s.pos, dtype=float).copy(), float(s.sigma_m), made.get(i)))
        # row M1031 (David, Dec 24; replaces the born-since-last-seen window of row M972): an unknown same-kind object born on an ordinary frame counts too,
        # not only one born on this look's frame, but it is merged into this object only if BOTH (a) it has the same shape and size (a sighting carries no
        # measured shape or size; both come from the catalogue by kind label, so the same kind label is the test) AND (b) the two were never in view in the
        # same frame (fusion's seen_together). A second object that was in view together with this one is a separate object, however close.
        for k, b in fusion.objects.items():
            if k == name or k in made.values() or not b.unclaimed_birth or b.held or b.label != o.label or b.birth_t is None:
                continue
            if k in o.seen_together or name in b.seen_together:
                continue
            d = float(np.linalg.norm(b.estimate - o.estimate))
            if d <= near_m:
                cands.append((d, np.asarray(b.estimate, dtype=float).copy(), float(b.sigma_m), k))
        nearby = None
        if cands:
            _d, est, sig, nm = min(cands, key=lambda c: c[0])          # the nearest; the first one wins a tie
            nearby = {"estimate": est, "sigma_m": sig, "name": nm}
        fp = footprint(o.label)
        pts = lr.zone_points(o.estimate, o.sigma_m, 0.0 if fp is None else fp[1])
        read = lr.read_zone(pts, fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, fr.depth, fr.robot_mask)
        look, info = lr.make_look(read, lr.view_angle_deg(fr.cam_pos, o.estimate), present, nearby)
        verdict = apply_look(fusion, name, look)
        if verdict.kind == STILL and o.support is None and isinstance(getattr(self, "_diag_surface", None), dict):
            o.support = self._surface_now()             # row M1002: a look that finds the object resting sets its 'resting on' again (the latest sighting's surface)
        retry = self.looks.judged(name, verdict.kind, info["blocked_by_arm"], fr.t,
                                  {**info, "clear": look["clear"], "object_present": present, "nearby_sighting": nearby is not None})
        if verdict.merged_name is not None:
            self.looks.forget(verdict.merged_name)          # the merged object is gone: its look bookkeeping goes with it
        if retry and info["blocked_by_arm"]:
            self.arm_to_safe_pose_requested = True          # only a blocked look asks for the arm's move (row M965); a partial repeat does not (row M970)

    def set_arm_busy(self, busy):
        """The orchestrator says whether an arm move is under way (row M964). Looks wait while it is."""
        self.arm_busy = bool(busy)

    def take_arm_to_safe_pose_request(self):
        """True once when a blocked look asked for the arm's safe pose (row M965); the request is cleared by reading it."""
        v = self.arm_to_safe_pose_requested
        self.arm_to_safe_pose_requested = False
        return v

    def _all_objects(self):
        """Every fusion object of every known kind, {name: object}: the beaker's fusion and each other kind's fusion (row M1043, M1024). Names are unique
        across them (each is '<label>_<k>')."""
        out = dict(self.fusion.objects)
        for fusion in self.kind_fusions.values():
            out.update(fusion.objects)
        return out

    def _fusion_of(self, name):
        """The fusion that holds the object called name (the beaker's, or one kind's)."""
        if name in self.fusion.objects:
            return self.fusion
        for fusion in self.kind_fusions.values():
            if name in fusion.objects:
                return fusion
        raise KeyError(name)

    def note_pick_failed(self, name):
        """A failed pick of the object named `name` (its object name, or its label, for example "beaker"): asks for a look at it (reason
        "failed_pick", row M949). The confirmed object is preferred when there are several of that label. Returns the object's name, or None."""
        objects = self._all_objects()                                        # row M1043 (M1024): every movable object
        cands = [k for k, o in objects.items() if k == name or o.label == name]
        if not cands:
            return None
        target = sorted(cands, key=lambda k: (objects[k].status != "confirmed", k))[0]
        self._fusion_of(target).request_look(target, "failed_pick")
        return target

    def lost_labels(self):
        """The labels of the objects with status "lost" (row M950), sorted: the orchestrator skips the later steps that name them (row M968)."""
        return sorted({o.label for o in self._all_objects().values() if o.status == "lost"})

    def start_final_looks(self, labels, t):
        """At the plan's end (row M967): asks for one final look at every object of the given labels (the task's touched objects). The episode
        waits for them up to final_look_max_s from t. Returns the object names asked for (empty: nothing to look at)."""
        want = set(labels)
        names = sorted(k for k, o in self._all_objects().items() if o.label in want)          # row M1043 (M1024): every movable object
        for k in names:
            self._fusion_of(k).request_look(k, "final")
            self.looks.final_pending.add(k)
        self.looks.final_deadline = float(t) + float(LOOK_ROUTINE_CFG["final_look_max_s"])
        return names

    def final_looks_waiting(self, t):
        """True while the episode should wait for the final looks (row M967): some are still wanted and the time limit has not run out."""
        return self.looks.waiting(t)

    def report_statuses(self):
        """The end-of-run report's statuses (row M953; row M1051, David Dec 25: every movable object, one rule; row M1055: keyed by world-model id): {id: found,
        moved or lost}. The beaker's id is BEAKER_ID and the hotplate's HOTPLATE_ID, each from the kind's fusion object (the confirmed one when there are several,
        the beaker's rule). Any other kind has one world-model entry per object, whose id is the fusion object's name ("stool_0"): every object of it gets its own
        key. A kind with no object in its fusion (never sensed) has no key."""
        out = {}
        for label, fusion in ((BEAKER, self.fusion), *self.kind_fusions.items()):
            objs = sorted((o for o in fusion.objects.values() if o.label == label), key=lambda o: (o.status != "confirmed", o.name))
            if not objs:
                continue
            if label in (BEAKER, HOTPLATE):
                out[BEAKER_ID if label == BEAKER else HOTPLATE_ID] = status_of_object(objs[0])
            else:
                for o in objs:
                    out[o.name] = status_of_object(o)
        return out

    def set_place_destination(self, entry_id, object_id):
        """The plan's destination of the place step now starting, by name only (row M996): the release OF THE OBJECT THAT STEP PLACES records it as that object's
        'resting on'. None clears it. object_id (row M1055, David Dec 25): the world-model id of the object the step places (the plan's "manipulated" entry);
        another object's release never takes this destination. REQUIRED (row M1057, David's delegation, Dec 25: the beaker default of M1056 is removed);
        the orchestrator passes the step's own object, and None there gives the destination to no object."""
        self._destination = None if entry_id is None else (str(entry_id), None if object_id is None else str(object_id))

    def _moves_tick(self, world, now, name, seen, slip_seen, kind_seen=None, kind_slip=None):
        """The robot's own signals for this tick (rows M946, M947): each hand's finger travel and squeeze (the sensors door) and, only when a finger
        presses or an object is held, the pad position (kinematics) and its pad frame (row M1000). The rules of src/perception/robot_moves.py then
        decide the push, the grasp, the drop and the release. A release puts the object at the hand's position plus the grasp offset (height included,
        no surface lookup at the release) and records the plan's destination, by name only, as its 'resting on' (row M996). The support height passed
        to the grasp comes from the object's world-model entry (supported_by), only for "bench" and "floor". world is the calling world (the pad is
        read through it); None when no world is given.
        Row M1051 (David, Dec 25): the same rules and numbers for EVERY movable object. The beaker is stepped by self.moves as before; every other known
        kind is stepped by its own RobotMoves (self.kind_moves) on its tracked object, with kind_seen / kind_slip (label -> lists) from _kinds_frame."""
        kind_seen, kind_slip = kind_seen or {}, kind_slip or {}
        movers = [(BEAKER, self.moves, self.fusion, name, seen, slip_seen, BEAKER)]          # label, moves, fusion, tracked name, seen, slip looks, world-model entry id
        for label, fusion in self.kind_fusions.items():
            mv = self.kind_moves.setdefault(label, RobotMoves(fusion))
            nm = self._tracked_name(fusion, label)
            entry_id = HOTPLATE_ID if label == HOTPLATE else nm                              # the hotplate's entry is "hotplate"; another kind's entry is its object's name
            movers.append((label, mv, fusion, nm, kind_seen.get(label, []), kind_slip.get(label, []), entry_id))
        held_side = None if name is None else self.moves.held_side(name)
        hands = {}
        for side in ("left", "right"):
            sig = self.finger_fn(world, side)
            if sig is None:
                continue
            travel, force = float(sig[0]), float(sig[1])
            target = float(sig[2]) if len(sig) > 2 else None                          # row M992: the gripper target (the commanded finger travel)
            needs = any(mv.needs_pad(force, nm is not None and mv.held_side(nm) == side) for _l, mv, _f, nm, _s, _sl, _e in movers)
            pad = np.asarray(self.pad_fn(world, side), float) if needs else None
            frame = self._pad_frame(world, side) if needs else None                    # row M1000: the pad frame, or None (no kinematics pad)
            if frame is None:
                hands[side] = (pad, travel, force) if target is None else (pad, travel, force, target)
            else:
                hands[side] = (pad, travel, force, target, frame)
        for label, mv, fusion, nm, seen_l, slip_l, entry_id in movers:
            support_z = None                                                          # row M1000: the height of the surface the object stood on
            sup = None
            try:
                sup = world.get(entry_id).properties.get("supported_by") if entry_id is not None else None
            except (KeyError, AttributeError):
                sup = None
            try:
                if sup == BENCH_ID:
                    support_z = float(world.get(BENCH_ID).properties["top_z"])
                elif sup == "floor":
                    support_z = float(self.cfg["floor_z_m"])
            except (KeyError, AttributeError):
                support_z = None
            events = mv.step(now, nm, hands, seen_l, slip_l, support_z=support_z)
            if "release" in events and nm is not None:
                mine = self._destination is not None and entry_id is not None and self._destination[1] == entry_id      # row M1055: only the object the plan step places
                fusion.objects[nm].support = self._destination[0] if mine else None   # row M996: the plan's destination, by name only, is the 'resting on' (None when unset or another object's)
                if mine:
                    self._destination = None                                          # row M996 (manager decision): the destination is consumed by the release it was for
            if nm is not None and any(str(e) == "grasp" or str(e) == "push" or str(e).startswith("drop") for e in events):
                fusion.objects[nm].support = None                                     # row M995: a grasp, a push or a drop ends the release's support (the export derives it again)
            if label == BEAKER and "settled" in events and nm is not None and isinstance(getattr(self, "_diag_surface", None), dict):
                fusion.objects[nm].support = self._surface_now()                      # row M1002: resting again after a push or drop: the latest sighting's surface (the beaker's sightings only) is the 'resting on'
            if label == BEAKER:
                self.last_moves = events
                if "grasp" in events:                                                 # logging only: the phase of the sighting log's rows
                    self._diag_phase = "held"
                if "release" in events or any(str(e).startswith("drop") for e in events):
                    self._diag_phase = "after_release"
            else:
                self.last_kind_moves[label] = events
        if self.diag_enabled and (self.last_moves or self.moves.notes):       # logging only: one event row per tick with robot-move events or notes (no "path" key: intended)
            o = self.fusion.objects.get(name) if name is not None else None
            frame_side = held_side                                                       # logging only (row M1000): the holding hand, as before the step
            if frame_side is None and "grasp" in self.last_moves:                        # logging only: on a grasp tick the grasping side from the grasp log
                frame_side = (self.moves.grasp_log or {}).get("side")
            frame_R = None                                                               # logging only: the holding hand's pad rotation as read on this tick
            if frame_side in hands and len(hands[frame_side]) > 4 and isinstance(hands[frame_side][4], dict) and "R" in hands[frame_side][4]:
                frame_R = np.asarray(hands[frame_side][4]["R"], float).tolist()
            self.sighting_diag_rows.append({
                "event": [str(e) for e in self.last_moves], "notes": list(self.moves.notes),
                "sim_t": float(now), "phase_after": self._diag_phase,
                "beaker_name": name,
                "fused_est": None if o is None else _plain(o.estimate), "fused_sd": None if o is None else float(o.sigma_m),
                "fused_prec": None if o is None else float(o.prec), "fused_n_viewpoints": None if o is None else len(o.viewpoints),
                "fused_held": None if o is None else bool(o.held), "fused_unsettled": None if o is None else bool(o.unsettled),
                "true_beaker": self._diag_last_true,
                "grasp_log": self.moves.grasp_log, "release_sd": self.moves.release_sd,
                "frame_R": frame_R})     # rows M1000, M1001: plain Python values (floats, strings, lists, None)

    def _finger_from_sensors(self, world, side):
        """PERCEPTION STAND-IN input for the finger signals (rows M946, M947, M992): the finger joint position, the gripper actuator force and the gripper
        target (the commanded finger travel, rs.commanded) of one hand, read through the robot's sensors (src/robot_sensors.py), the same reads the
        holding verdict makes. None without a model (the stub tests)."""
        if self.model is None or self.data is None:
            return None
        if side not in self._fingers:
            jid = self.model.joint(f"openarm_{side}_finger_joint1").id
            aid = self.model.actuator(f"{side}_gripper_ctrl").id
            self._fingers[side] = (int(self.model.jnt_qposadr[jid]), int(aid))
        q_adr, a_id = self._fingers[side]
        return rs.joint_angle(self.data, q_adr), rs.actuator_effort(self.data, a_id), float(rs.commanded(self.data)[a_id])

    # ---- one sighting -----------------------------------------------------------------------------------

    def _needs_depth(self):
        """True when the BEAKER's fusion has an unsettled or a held object (the frames are then asked for depth: rows M945, M947). Row M1055 (David, Dec 25):
        as before row M1051, only the beaker's own fusion decides this; another kind's need is _kinds_need_depth."""
        return any(o.unsettled or o.held for o in self.fusion.objects.values())

    def _kinds_need_depth(self):
        """True when the fusion of some other known kind has an unsettled or a held object (row M1055): that kind is then located by depth, and only that kind."""
        return any(o.unsettled or o.held for fusion in self.kind_fusions.values() for o in fusion.objects.values())

    @staticmethod
    def _beaker_view(fr):
        """The frame as the beaker's rules see it (row M1055): a frame whose depth was captured only for another kind (depth_kinds_only) has no depth and no robot mask
        for the beaker, so the beaker is located exactly as when no other object needs depth. Any other frame is returned as it is."""
        if not getattr(fr, "depth_kinds_only", False):
            return fr
        view = copy.copy(fr)
        view.depth, view.robot_mask = None, None
        return view

    def _label_fusion(self, label):
        """The fusion that holds the objects of this label: the beaker's for the beaker, else the kind's own (row M1051); the beaker's fusion when the kind has none yet."""
        return self.fusion if label == BEAKER else self.kind_fusions.get(label, self.fusion)

    def _unsettled_label(self, label):
        """True when the fusion of this label has an unsettled object of it (row M945; the association is by label, see the design plan; row M1051: any known kind)."""
        return any(o.unsettled and o.label == label for o in self._label_fusion(label).objects.values())

    def _depth_sighting(self, world, det, fr):
        """PERCEPTION STAND-IN input, depth locator (row M945): one beaker detection of an UNSETTLED object, located from the frame's depth image
        with src/perception/depth_locator.py instead of the bench plane. The depth locator returns the object's CENTRE; the fusion keeps the base
        point (as locate() does), so the centre is dropped by half the catalogue height. The sigma is the depth locator's (its own floor included),
        and the steady-offset part for the fusion's floor is the depth locator's catalogue-equivalent floor for the offset sd only.
        None when the box has no depth in it (the caller then uses the bench plane).
        Row M993 (David, Dec 21): with known_occluders on and an unsettled or held object of this kind in the fusion, the depth is taken only from
        the box's central pixels that no known occluder covers (src/perception/clear_pixels.py). Fewer than depth_min_clear_px such pixels: None."""
        depth_src, clear = fr.depth, None
        ref_obj = next((o for o in sorted(self._label_fusion(det.label).objects.values(), key=lambda o: o.name) if o.label == det.label and (o.unsettled or o.held)), None)
        if bool(self.cfg.get("known_occluders", False)) and ref_obj is not None:
            # Row M993: the reference point is the object's estimate raised to mid-height; the occluder shapes are cut at its depth
            h0 = known_height(det.label)
            h0 = 0.0 if h0 is None else h0
            ref = np.asarray(ref_obj.estimate, float) + np.array([0.0, 0.0, 0.5 * h0])
            depth_ref = float(np.dot(ref - np.asarray(fr.cam_pos, float), -np.asarray(fr.cam_R, float)[:, 2]))
            mask = cp.occluder_mask(self._known_shapes(world, fr), fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, depth_ref)
            clear = cp.clear_depth_samples(fr.depth, det.box, mask, DEPTH_LOCATOR_CFG["center_frac"])
            if clear.size < int(self.cfg["depth_min_clear_px"]):
                return None
            depth_src = None
        vp = Viewpoint(fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, det.box, depth=depth_src, depth_samples=clear, sigma_px=det.sigma_px)
        est = depth_estimate([vp])
        if est is None:
            return None
        floor = depth_estimate([Viewpoint(fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, det.box, depth=depth_src, depth_samples=clear,
                                          sigma_px=det.offset_sigma_px)])
        h = known_height(det.label)
        h = 0.0 if h is None else h
        pos = np.asarray(est.pos3, float) - np.array([0.0, 0.0, 0.5 * h])
        return Sighting(det.label, pos, float(est.sigma_m), float(floor.sigma_catalogue_m))

    def _sighting(self, world, det, fr, forced_surface=None):
        """Locates one beaker detection: on the hotplate top when its ray hits inside the hotplate's footprint, else on the bench top. None if the ray misses.
        Row M945: a detection of an unsettled object is located from the frame's depth image instead (_depth_sighting); when the frame has no depth
        or the box has none, it falls through to the bench plane below, as before.
        Row M998 (A9): forced_surface ("hotplate", "bench" or "floor") gives the support surface instead of the choice (_choose_support); None when that surface
        is not valid for this detection. The returned sighting carries a light tag (_sighting_tag) so that it can be located again later; the depth-path
        sighting has none."""
        self._diag_fix = None                  # logging only (the sighting log's extras)
        self._diag_pred = None
        self._diag_surface = None              # logging only: the support-surface choice of this sighting (row M994; set by _choose_support)
        if self._unsettled_label(det.label) and getattr(fr, "depth", None) is not None:
            sight = self._depth_sighting(world, det, fr)
            if sight is not None:
                self._sight_path = "depth"
                return sight
        plate = _plate_entry(world)                 # row M1063: None while the object recognizer and locator have not confirmed the hotplate (no truth entry); its height is then the bench top plus the catalogue height
        plate_z = world.plate_top_z()
        bench_z = float(world.get(BENCH_ID).properties["top_z"])
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        # Row M700 (David, 2026-12-14): a KNOWN kind is aimed at its box centre, which is at mid-height, so the ray meets the plane raised by half its
        # catalogue height and the base is that point dropped by half the height. An unknown kind has no height (None): 0, the support plane as before.
        h = known_height(det.label)
        h = 0.0 if h is None else h
        # Row M710 (David, 2026-12-14, item 2b): the box centre of a round known kind is pulled along the line of sight; its bias term uses the radius.
        r = known_radius(det.label)
        coef = float(self.cfg["box_bias_coef"])
        # Row M994 (David, Dec 21): the support surface (hotplate, bench or floor) is chosen by _choose_support, for every sighting
        chosen = self._choose_support(world, det, fr, plate, plate_z, bench_z, h, r, coef, forced=forced_surface)
        if chosen is None:
            return None
        surface_name, surface_z, hit = chosen
        # Row M900 (occlusion): a box cut short by something in front (the arms) moves its centre. The box is compared with the box an unobstructed
        # object of this kind would have at the located place (src/perception/locator.py expected_box_px); the shortfall adds a pixel sd.
        # Rows M983, M986 (Step 3b, David, Dec 20): visible-feature positioning. The position is fitted to the box edges that are clearly visible (an edge cut
        # off by the image border counts as hidden, on any side; src/perception/visible_features.py). None (fewer than visible_feature_min_edges edges
        # usable, or the switch off) keeps the old path below: the centre, and the occlusion term widens the sd.
        pred = None
        if h > 0.0 and r > 0.0 and bool(self.cfg.get("visible_features", False)) and bool(self.cfg.get("known_occluders", False)):
            pred = self._predict_occlusion(world, fr, hit[0][:2], surface_z, h, r)       # row M989: occlusion predicted from what the robot knows
        self.last_prediction = pred
        self._diag_pred = pred                 # logging only (the sighting log's extras)
        pred_hidden = None if pred is None else pred["hidden"]
        pred_occ_px = 0.0 if pred is None else float(self.cfg["occlusion_coef"]) * pred["cut_px"]
        if h > 0.0 and r > 0.0 and bool(self.cfg.get("visible_features", False)):
            fix = visible_fix(det.box, det.sigma_px, det.offset_sigma_px, *cam[:2], *cam[2:], surface_z, h, r, coef, hit[0][:2],
                              self.cfg["visible_feature_tol_px"], self.cfg["visible_feature_max_shift_m"], self.cfg["visible_feature_min_edges"], cfg=self.cfg,
                              edge_cov=getattr(det, "edge_cov_px", None), edge_cov_floor=getattr(det, "edge_cov_floor_px", None),
                              hidden_extra=pred_hidden, occ_px=pred_occ_px)
            if fix is not None:
                self._sight_path = "visible_features"
                self._diag_fix = fix                # logging only (the sighting log's extras)
                s = Sighting(BEAKER, np.asarray(fix.pos, float), float(fix.sigma_m), float(fix.floor_m), cov_xy=fix.cov)
                s.tag = _sighting_tag(det, fr, surface_name)
                return s
        occ = 0.0
        if h > 0.0 and r > 0.0 and float(self.cfg.get("occlusion_coef", 0.0)) > 0.0:
            cut_px = occlusion_px(det.box, expected_box_px(hit[0], *cam[:2], *cam[2:], h, r))
            if bool(self.cfg.get("visible_features", False)):
                # Row M986: no usable feature left, so the centre is kept; the part the IMAGE BORDER cuts off widens the sd like an arm's cut (the clipped expected box above does not see it)
                cut_px = max(cut_px, image_cut_px(hit[0][:2], *cam[:2], *cam[2:], surface_z, h, r))
                if pred is not None:
                    cut_px = max(cut_px, pred["cut_px"])       # row M989: the predicted known occluder's strip, by the same rule
            occ = float(self.cfg["occlusion_coef"]) * cut_px
            if occ > 0.0:
                hit = locate(det.center_uv, det.sigma_px, *cam, surface_z, h, r, coef, occ)
        pos, sigma_m, _ = hit
        # the steady-offset part only (the fusion's floor), on the same raised plane; the bias part and the occlusion part are systematic per viewpoint, so they go in the floor too
        floor = locate(det.center_uv, det.offset_sigma_px, *cam, float(pos[2]), h, r, coef, occ)
        floor_m = floor[1] if floor is not None else 0.0
        self._sight_path = "box_centre_plate" if surface_name == HOTPLATE_ID else "box_centre_bench"
        s = Sighting(BEAKER, np.asarray(pos, float), float(sigma_m), float(floor_m))
        s.tag = _sighting_tag(det, fr, surface_name)
        return s

    def _choose_support(self, world, det, fr, plate, plate_z, bench_z, h, r, coef, forced=None):
        """Row M994 (David, Dec 21): the support surface of one beaker sighting, chosen from three candidates: the hotplate top, the bench top and the
        floor (PERCEPTION_CFG floor_z_m). The ray to each surface is located as in locate(). A candidate is valid when its hit exists and:
        the hotplate's hit lies in the plate's footprint; the bench's hit only has to exist (row M999); the floor's hit exists. The choice follows these rules
        in order; a rule that gives no answer falls to the next:
          (1) depth (only when the frame has depth and known_occluders is on): each valid candidate gets a depth score from the box's clear pixels
              (_depth_support_score). The candidate with the smallest score is chosen when the score is within gate_sigma. When no candidate passes,
              and every valid candidate other than the floor could be scored, the depth matches no known surface: the fused beaker is marked moved
              (fusion.mark_moved_by_surface) and the sighting is not made (None). Otherwise the rule gives no answer.
          (2) world model: the beaker entry's supported_by, when that candidate is known.
          (3) agreement: the first beaker object that is not lost and not held (fusion order by name) has an estimate; the known candidate whose base
              point is nearest to it is chosen (the floor only when it is the only known candidate or nearer than the nearest other one).
          (4) old rule: the hotplate when known, else the bench when known; neither: no sighting (None).
        "Known" candidates are the valid ones, except that when any beaker object of this kind in the fusion is unsettled (just pushed or dropped and
        not yet seen resting, row M1002), the hotplate is not a known height: rules (2) to (4) then use only the bench and the floor (the map surfaces).
        Rule (1), the depth, may still choose the hotplate.
        Returns (name, surface_z, hit) of the chosen candidate, or None. self._diag_surface records the choice (logging only)."""
        levels = {HOTPLATE_ID: plate_z, BENCH_ID: bench_z, "floor": float(self.cfg["floor_z_m"])}
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        hits = {n: locate(det.center_uv, det.sigma_px, *cam, z, h, r, coef) for n, z in levels.items()}
        valid = {}
        if plate is not None and hits[HOTPLATE_ID] is not None and _in_plate_footprint(hits[HOTPLATE_ID][0], plate.position):     # row M1063: no hotplate known, no hotplate candidate
            valid[HOTPLATE_ID] = hits[HOTPLATE_ID]
        if hits[BENCH_ID] is not None:
            valid[BENCH_ID] = hits[BENCH_ID]
        if hits["floor"] is not None:
            valid["floor"] = hits["floor"]
        old_rule = HOTPLATE_ID if HOTPLATE_ID in valid else (BENCH_ID if hits[BENCH_ID] is not None else None)     # logging: what the old rule chose
        scores = {n: None for n in valid}
        if not valid:
            self._diag_surface = {"surface": None, "rule": "none", "scores": scores, "old_rule_surface": old_rule}
            return None
        if forced is not None:
            # Row M998 (A9) (David, Dec 22): the surface is given (a sighting located again on the surface its object now rests on); no rule below runs
            ok = forced in valid
            self._diag_surface = {"surface": forced if ok else None, "rule": "forced", "scores": scores, "old_rule_surface": old_rule}
            return (forced, levels[forced], valid[forced]) if ok else None
        choice, rule = None, None
        # row M1002 (David): while a beaker of this kind is unsettled (just pushed or dropped, not yet seen resting), the hotplate is not a known height;
        # rules (2) to (4) then use only the bench and the floor
        unsettled = any(o.unsettled for o in self.fusion.objects.values() if o.label == det.label)
        known = {n: v for n, v in valid.items() if n != HOTPLATE_ID} if unsettled else valid
        # (1) depth, from clear pixels only (row M993 switch)
        if getattr(fr, "depth", None) is not None and bool(self.cfg.get("known_occluders", False)):
            shapes = self._known_shapes(world, fr)
            for n, hit in valid.items():
                scores[n] = self._depth_support_score(shapes, det, fr, levels[n], hit, h)
            usable = {n: s for n, s in scores.items() if s is not None}
            if usable:
                best = min(usable, key=usable.get)
                if usable[best] <= float(self.cfg["gate_sigma"]):
                    choice, rule = best, "depth"
                elif all(scores[n] is not None for n in valid if n != "floor"):
                    # no known surface matches the depth: the beaker is moved (the first beaker object by name gets the flag and a look)
                    beaker = next((o.name for o in sorted(self.fusion.objects.values(), key=lambda o: o.name) if o.label == det.label), None)
                    if beaker is not None:
                        self.fusion.mark_moved_by_surface(beaker)
                    self._sight_path = "no_surface"
                    self._diag_surface = {"surface": None, "rule": "none", "scores": scores, "old_rule_surface": old_rule}
                    return None
        # (2) world model: the entry's supported_by, when that candidate is valid (a world without the beaker gives no answer)
        if rule is None:
            try:
                sup = world.get(BEAKER).properties.get("supported_by")
            except (KeyError, AttributeError):
                sup = None
            if sup in known:
                choice, rule = sup, "world"
        # (3) agreement with the current estimate of the first beaker object that is not lost and not held
        if rule is None and known:
            obj = next((o for o in sorted(self.fusion.objects.values(), key=lambda o: o.name)
                        if o.label == det.label and o.status != "lost" and not o.held), None)
            if obj is not None:
                dist = {n: float(np.linalg.norm(np.asarray(hit[0], float) - np.asarray(obj.estimate, float))) for n, hit in known.items()}
                others = [n for n in known if n != "floor"]
                choice = min(others, key=dist.get) if others else None
                if "floor" in known and (choice is None or dist["floor"] < dist[choice]):
                    choice = "floor"
                rule = "estimate"
        # (4) the old rule
        if rule is None:
            if HOTPLATE_ID in known:
                choice = HOTPLATE_ID
            elif BENCH_ID in known:
                choice = BENCH_ID
            else:
                self._diag_surface = {"surface": None, "rule": "none", "scores": scores, "old_rule_surface": old_rule}
                return None
            rule = "old"
        self._diag_surface = {"surface": choice, "rule": rule, "scores": scores, "old_rule_surface": old_rule}
        return choice, levels[choice], valid[choice]

    def _depth_support_score(self, shapes, det, fr, surface_z, hit, h):
        """Row M994: the depth score of one candidate support surface (for _choose_support rule 1), or None when the reading is unusable.
        The reference point is the candidate's box centre (its base point raised by half the height). The known occluders are only those above the
        candidate surface (a shape whose top is not above it is that surface, not an occluder); the depth is taken from the box's clear pixels
        (fewer than depth_min_clear_px: None). The score is the distance from the depth's centre estimate to the reference centre, in units of the
        combined sd (the depth's sd and the ray's sd)."""
        centre = np.asarray(hit[0], float) + np.array([0.0, 0.0, 0.5 * h])
        depth_ref = float(np.dot(centre - np.asarray(fr.cam_pos, float), -np.asarray(fr.cam_R, float)[:, 2]))
        shapes_c = [s for s in shapes if ko._top_z(s) > float(surface_z) + ko._SUPPORT_EPS_M]
        mask = cp.occluder_mask(shapes_c, fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, depth_ref)
        samples = cp.clear_depth_samples(fr.depth, det.box, mask, DEPTH_LOCATOR_CFG["center_frac"])
        if samples.size < int(self.cfg["depth_min_clear_px"]):
            return None
        vp = Viewpoint(fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, det.box, depth=None, depth_samples=samples, sigma_px=det.sigma_px)
        est = depth_estimate([vp])
        if est is None:
            return None
        return float(np.linalg.norm(np.asarray(est.pos3, float) - centre)) / max(math.hypot(float(est.sigma_m), float(hit[1])), 1e-12)

    def _known_shapes(self, world, fr):
        """Row M989: the known occluders as simple shapes: (a) the robot's own links at the sensed joints on the world model's base pose, (b) the lab map's
        fixtures, (c) the world model's objects and loose furniture at their estimated places (the beaker itself left out), (d) extra_known_shapes()."""
        shapes = []
        if self.model is not None and self.data is not None:
            entry = self._kin.get(id(world))
            if entry is None or entry[0]() is not world:
                entry = (weakref.ref(world), SensedKinematics(self.model, world))
                self._kin[id(world)] = entry
            kin = entry[1]
            sensed = {int(a): float(v) for a, v in zip(kin.robot_qadr, rs.joint_angles(self.data, kin.robot_qadr))}
            robot_shapes = robot_occluders(self.model, kin.refresh(sensed))
            kept, removed = ko.drop_camera_shapes(robot_shapes, fr.cam_pos, self.cfg["camera_housing_geoms"])
            shapes += kept
            self.removed_occluder_geoms.update(s.get("geom") or "<unnamed>" for s in removed)
        shapes += _lab_map_shapes()
        entries = world.entries() if hasattr(world, "entries") else []
        for e in entries:
            p = e.properties
            if e.id == BEAKER:
                continue
            if e.id == HOTPLATE_ID and "height" in p and "shape" in p:
                up = np.asarray(e.axis, float)
                hh = float(p["height"])
                hx, hy = p["shape"]["half"]
                shapes.append(_box(np.asarray(e.position, float) - up * hh / 2, _frame_from_up(up), (hx, hy, hh / 2)))
            elif e.kind == "furniture" and getattr(e, "outline", None) is not None and getattr(e, "height_range", None) is not None:
                xy = np.asarray(e.outline, float)
                z0, z1 = e.height_range
                lo, hi = xy.min(axis=0), xy.max(axis=0)
                shapes.append(_box(((lo + hi) / 2).tolist() + [(z0 + z1) / 2], np.eye(3), ((hi - lo) / 2).tolist() + [(z1 - z0) / 2]))
        if self.extra_known_shapes is not None:
            shapes += list(self.extra_known_shapes())
        return shapes

    def _predict_occlusion(self, world, fr, base_xy, surface_z, h, r):
        """Row M989: the predicted partial occlusion of the beaker at base_xy (ko.predict) from the known shapes, by the frame's camera."""
        return ko.predict(self._known_shapes(world, fr), base_xy, surface_z, fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height, h, r,
                          float(self.cfg["visible_feature_tol_px"]))

    def _disagreement_record(self, world, det, fr, sight):
        """Row M990 (Step 3c, David, Dec 20; logging only): one beaker sighting, with the classic-CV stand-in estimate of the same box. The stand-in is
        the box-centre ray to the bench top with no height, radius or occlusion correction (locate with the defaults): the simple method the detector
        output gives. Its estimate is never used by the chain. Kept as self.last_sighting (the log's columns) and appended to self.sighting_rows."""
        bench_z = float(world.get(BENCH_ID).properties["top_z"])
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        classic = locate(det.center_uv, det.sigma_px, *cam, bench_z)
        chain = np.asarray(sight.pos, float)
        rec = {"capture_t": float(fr.t), "chain": tuple(float(v) for v in chain), "chain_sigma_m": float(sight.sigma_m), "chain_path": self._sight_path,
               "classic": None, "classic_sigma_m": None, "disagree_xy_m": None, "disagree_3d_m": None, "classic_method": CLASSIC_METHOD}
        if classic is not None:
            cpos, csig, _ = classic
            dv = chain - np.asarray(cpos, float)
            rec.update(classic=tuple(float(v) for v in cpos), classic_sigma_m=float(csig), disagree_xy_m=float(np.hypot(dv[0], dv[1])),
                       disagree_3d_m=float(np.linalg.norm(dv)))
        self.last_sighting = rec
        self.sighting_rows.append(rec)

    @staticmethod
    def _tracked_name(fusion, label):
        """The fusion object of this label that the robot-moves rules track: the first confirmed one, by name (the beaker's rule, _beaker_name), or None."""
        names = sorted(o.name for o in fusion.objects.values() if o.label == label and o.status == "confirmed")
        return names[0] if names else None

    def _kind_held(self, label):
        """True when the tracked object of this other known kind is held by grasp evidence (row M1051)."""
        fusion, mv = self.kind_fusions.get(label), self.kind_moves.get(label)
        if fusion is None or mv is None:
            return False
        name = self._tracked_name(fusion, label)
        return name is not None and mv.is_held(name)

    def _kinds_frame(self, world, frame_dets, fr, now, kind_seen=None, kind_slip=None):
        """The other known kinds of one frame (rows M723, M921): locate each detection, fuse the sightings of each kind in that kind's own fusion
        (also when the frame has none of it: the empty-spot rule), and record each detection with the fused estimate after the update.
        Row M1051 (David, Dec 25): the same robot-moves inputs as the beaker's. A held object of a kind is not located into its fusion; its depth-located base
        points go to kind_slip[label] (the slip check). The claimed sightings of the tracked object go to kind_seen[label] (the resting check). Both are
        dicts the caller passes (label -> list); None leaves them out."""
        labels = [k for k in self.detector.kinds if k != BEAKER]
        if not labels:
            return {}
        located, sightings = [], {k: [] for k in labels}
        held = {k: self._kind_held(k) for k in labels}
        for d in frame_dets:
            if d.label == BEAKER:
                continue
            rec, sight = self._kind_locate(world, d, fr, now)
            located.append(rec)
            if d.label in held and held[d.label]:
                sight = None                        # a held object is where the hand is (row M947): the depth point is the slip check only
                if getattr(fr, "depth", None) is not None:
                    s_ = self._depth_sighting(world, d, fr)
                    if s_ is not None and kind_slip is not None:
                        kind_slip.setdefault(d.label, []).append((s_.pos, float(s_.sigma_m)))
            if sight is not None and d.label in sightings:
                sightings[d.label].append(sight)
        results = {}
        for label in labels:
            if label not in self.kind_fusions:
                self.kind_fusions[label] = self._kind_factory()
            fusion = self.kind_fusions[label]
            self.kind_moves.setdefault(label, RobotMoves(fusion))        # row M1051: the kind's own push, hold, drop and release rules
            before = set(fusion.objects)
            # row M1043 (David, Dec 24; M1024 withdraws M922): every kind gets the spot test, the hotplate included (the old "fixed kind" rule is gone). The camera
            # stand-in counts every free-jointed body as occupied and the hotplate is free-jointed, so a present hotplate that was missed is not read as an empty spot.
            claimed = fusion.update(sightings[label], fr.t, fr.cam_pos, _forward(fr.cam_R), fr.visible_spots_fn)
            tracked = self._tracked_name(fusion, label)
            if tracked is not None and kind_seen is not None:
                kind_seen.setdefault(label, []).extend((sightings[label][i], fr.cam_pos, _forward(fr.cam_R)) for i, n in claimed.items() if n == tracked)
            results[label] = (sightings[label], claimed, before)
        for rec in located:
            self._attach_fused(rec)
            self.kind_rows.append(rec)
        return results

    def _kind_locate(self, world, det, fr, now):
        """One detection of a known kind other than the beaker, located on the bench top with its known height (row M700: the box centre at
        mid-height). Returns (record, Sighting or None). Only the bench plane is tried (the hotplate's top is not, so an object standing on the
        hotplate is located on the bench plane: a stated limit; the hotplate itself is on the bench).
        Row M1075 (David, Dec 28): with box_kinds_footprint on, a box-shaped kind (the hotplate and the other boxes) has its catalogue footprint (a tuple,
        square to the bench) in the box-centre bias term, and its visible edges are fitted as a beaker's are (visible_fix). Round kinds are unchanged."""
        bench_z = float(world.get(BENCH_ID).properties["top_z"])
        cam = (fr.cam_pos, fr.cam_R, fr.fovy_deg, fr.width, fr.height)
        h = known_height(det.label)
        h = 0.0 if h is None else h
        r = known_footprint(det.label) if self.cfg.get("box_kinds_footprint", False) else known_radius(det.label)
        coef = float(self.cfg["box_bias_coef"])
        hit = locate(det.center_uv, det.sigma_px, *cam, bench_z, h, r, coef)
        u0, v0, u1, v1 = det.box
        rec = {"sim_t": float(now), "capture_t": float(fr.t), "kind": det.label, "box": (u0, v0, u1, v1), "px": int(det.px),
               "center_uv": (float(det.center_uv[0]), float(det.center_uv[1])), "sigma_px": float(det.sigma_px),
               "located": None, "sigma_m": None, "grazing_deg": None,
               "fused": None, "fused_sigma_m": None, "fused_status": None, "fused_n": None}
        sight = None
        if hit is not None:
            pos, sigma_m, grazing = hit
            rec.update(located=(float(pos[0]), float(pos[1]), float(pos[2])), sigma_m=float(sigma_m), grazing_deg=math.degrees(grazing))
            floor = locate(det.center_uv, det.offset_sigma_px, *cam, bench_z, h, r, coef)       # the steady-offset part only (the fusion's floor), as for the beaker
            sight = Sighting(det.label, np.asarray(pos, float), float(sigma_m), float(floor[1]) if floor is not None else 0.0)
            # Row M1075 (David, Dec 28; PROVISIONAL): a box-shaped kind gets the beaker's visible-edge fit (visible_fix, with its catalogue footprint, square
            # to the bench). None (fewer than visible_feature_min_edges edges usable, or the fit moves too far) keeps the box-centre position above.
            if isinstance(r, tuple) and h > 0.0 and bool(self.cfg.get("visible_features", False)) and bool(self.cfg.get("box_kinds_footprint", False)):
                fix = visible_fix(det.box, det.sigma_px, det.offset_sigma_px, *cam[:2], *cam[2:], bench_z, h, r, coef, hit[0][:2],
                                  self.cfg["visible_feature_tol_px"], self.cfg["visible_feature_max_shift_m"], self.cfg["visible_feature_min_edges"], cfg=self.cfg,
                                  edge_cov=getattr(det, "edge_cov_px", None), edge_cov_floor=getattr(det, "edge_cov_floor_px", None),
                                  hidden_extra=None, occ_px=0.0)
                if fix is not None:
                    sight = Sighting(det.label, np.asarray(fix.pos, float), float(fix.sigma_m), float(fix.floor_m), cov_xy=fix.cov)
                    rec.update(located=(float(fix.pos[0]), float(fix.pos[1]), float(fix.pos[2])), sigma_m=float(fix.sigma_m))
        if self._unsettled_label(det.label) and getattr(fr, "depth", None) is not None:      # row M1051 (the beaker's rule, M945): an unsettled object is located from the depth image
            depth_sight = self._depth_sighting(world, det, fr)
            if depth_sight is not None:
                sight = depth_sight
        return rec, sight

    def _attach_fused(self, rec):
        """Adds the fused estimate of the kind's object nearest to the record's located point (None when there is none, or the record is not located)."""
        fusion = self.kind_fusions.get(rec["kind"])
        if fusion is None or rec["located"] is None:
            return
        pts = [o for o in fusion.objects.values() if o.label == rec["kind"]]
        if not pts:
            return
        loc = np.asarray(rec["located"], float)
        o = min(pts, key=lambda q: float(np.linalg.norm(q.estimate - loc)))
        rec.update(fused=(float(o.estimate[0]), float(o.estimate[1]), float(o.estimate[2])), fused_sigma_m=float(o.sigma_m),
                   fused_status=o.status, fused_n=int(o.n_sightings))

    # ---- held objects -----------------------------------------------------------------------------------

    def _pad_pose(self, world, side):
        """The pad frame of one arm from the sensed joints and the world's base pose, on the robot's scratch kinematics (the sensors door): (p, R),
        the position (3,) and the rotation (3, 3) of _PadGeometry.pad_pose. One scratch kinematics per world (its base pose differs between worlds);
        it is made again only when the entry is missing or its world is gone."""
        entry = self._kin.get(id(world))
        if entry is None or entry[0]() is not world:
            entry = (weakref.ref(world), SensedKinematics(self.model, world))
            self._kin[id(world)] = entry
        if side not in self._pads:
            self._pads[side] = _PadGeometry(self.model, side)
        kin = entry[1]
        sensed = {int(a): float(v) for a, v in zip(kin.robot_qadr, rs.joint_angles(self.data, kin.robot_qadr))}
        return self._pads[side].pad_pose(kin.refresh(sensed))

    def _pad_from_kinematics(self, world, side):
        """The pad centre of one arm from the sensed joints and the world's base pose (see _pad_pose): the position only."""
        p, _ = self._pad_pose(world, side)
        return p

    def _pad_frame(self, world, side):
        """The pad frame of one hand for the grasp offset and the release sd (rows M1000, M1001): {"R": (3, 3) pad rotation (columns: the squeeze axis, the
        pad-height axis, the along-the-fingers axis), "pad_length_m", "pad_height_m"} (gripper_frame). None when the pad is not read from the
        kinematics (a test's pad_fn) or there is no model."""
        if not self._pad_is_kinematic or self.model is None:
            return None
        _, R = self._pad_pose(world, side)
        if side not in self._gripper_lengths:
            g = gripper_frame(self.model, side)
            self._gripper_lengths[side] = (float(g["pad_length_m"]), float(g["pad_height_m"]))
        pad_length_m, pad_height_m = self._gripper_lengths[side]
        return {"R": R, "pad_length_m": pad_length_m, "pad_height_m": pad_height_m}

    # ---- the entry --------------------------------------------------------------------------------------

    def _beaker_name(self):
        """The fusion object that is the beaker (the first confirmed one, by name), or None."""
        names = sorted(o.name for o in self.fusion.objects.values() if o.label == BEAKER and o.status == "confirmed")
        return names[0] if names else None

    def _export(self, world, now):
        """Writes the beaker entry from the confirmed beaker object; removes it when no confirmed beaker is held any more."""
        self._export_kinds(world, now)
        name = self._beaker_name()
        if name is None:
            world.remove(BEAKER)
            return
        o = self.fusion.objects[name]
        try:
            held_by = world.get(BEAKER).properties.get("held_by")       # the finger rule's answer (WorldModel.set_held), kept across refreshes
        except KeyError:
            held_by = None
        plate = _plate_entry(world)
        pos = np.asarray(o.estimate, float).copy()
        on_plate = plate is not None and abs(float(pos[2]) - world.plate_top_z()) < ON_PLATE_Z_TOL_M and _in_plate_footprint(pos, plate.position)
        bc = self.beaker_cfg
        props = {"contents": "liquid" if bc["liquid_mass"] > 0 else "empty", "height": bc["height"], "held_by": held_by,
                 "location": BENCH_ID, "supported_by": o.support if o.support is not None else (HOTPLATE_ID if on_plate else BENCH_ID),
                 "shape": BEAKER_SHAPE(), "body": bc["body"],
                 "quat": UPRIGHT_QUAT.copy(), "catalog_geometry": _catalog_geometry(BEAKER, pos), "sigma_m": float(o.sigma_m)}
        world.upsert(Entry(BEAKER, BEAKER, BEAKER_PHRASES, "object", pos, UP.copy(), props, "detector", float(now),
                           position_sd_m=float(o.sigma_m)))      # M941: the fused position sd (horizontal) the safety filter's margin reads

    def _export_kinds(self, world, now):
        """Writes the other known kinds' confirmed objects (rows M921 to M923).
        The hotplate: nothing, unless PERCEPTION_CFG hotplate_from_perception is True; then the world model's 'hotplate' entry (a truth fixture written
        before this source) takes the confirmed fused estimate's x and y (its height stays the fixture's top centre; properties and phrases are kept,
        the catalog geometry is rebuilt at the new position; found "detector"). With it False the fused hotplate is only in the kinds log.
        Any other kind: each confirmed object is its own entry, id = the fusion object's name ("<label>_<k>"), kind "object", found "detector",
        phrases (the kind's name,), position = the base point on the support surface as the locator returns it, properties with the catalogue height.
        An entry whose object is no longer confirmed is removed."""
        wanted = set()
        for label, fusion in self.kind_fusions.items():
            confirmed = sorted((o for o in fusion.objects.values() if o.label == label and o.status == "confirmed"), key=lambda q: q.name)
            if label == HOTPLATE:
                if self.cfg.get("hotplate_from_camera", False):
                    if confirmed:                         # row M1063: the entry comes from the object recognizer and locator alone (no truth fixture is written), and goes when no hotplate is confirmed
                        world.upsert(self._hotplate_entry(world, confirmed[0], now))
                    else:
                        world.remove(HOTPLATE_ID)
                elif confirmed and self.cfg.get("hotplate_from_perception", False):
                    self._overwrite_hotplate(world, confirmed[0], now)
                continue
            if label in (BEAKER, HOTPLATE) or label not in OBJECT_CATALOG:
                continue            # no entry for a kind without a catalogue shape (the height and shape come from it); the names "beaker" and "hotplate" are the two fixed entries (row M923)
            for o in confirmed:
                wanted.add(o.name)
                world.upsert(self._kind_entry(world, label, o, now))
        self._written |= wanted
        for gone in sorted(self._written - wanted):          # every calling world drops the entries whose object is not confirmed (remove does nothing if absent)
            world.remove(gone)

    def _hotplate_entry(self, world, o, now):
        """The 'hotplate' entry written from the object recognizer and locator alone (row M1063, David Dec 25). Position = the centre of its top face: x and y from the confirmed fused
        estimate, z = the estimate's base height (the bench top) plus the catalogue height. Size and shape: the catalogue's. Facing: UNKNOWN, so there is no
        "quat" property (nothing in the object recognizer stand-in measures the hotplate's yaw: no knob is seen); every reader that wants one takes the unrotated box (the
        world collision, the full check) or leaves the entry out (the scratch state). Found "detector"; the fused position sd is the entry's."""
        h = float(known_height(HOTPLATE))
        pos = np.array([float(o.estimate[0]), float(o.estimate[1]), float(o.estimate[2]) + h])
        props = {"location": BENCH_ID, "supported_by": BENCH_ID, "height": h, "shape": HOTPLATE_SHAPE, "catalog_geometry": _catalog_geometry(HOTPLATE, pos),
                 "body": PERCEPTION_CFG["kind_bodies"][HOTPLATE], "entry_at_top": True, "facing": None, "sigma_m": float(o.sigma_m)}
        return Entry(HOTPLATE_ID, HOTPLATE_ID, HOTPLATE_PHRASES, "object", pos, UP.copy(), props, "detector",
                     float(o.last_seen if o.last_seen is not None else now), position_sd_m=float(o.sigma_m))

    @staticmethod
    def _overwrite_hotplate(world, o, now):
        """The 'hotplate' entry with the fused estimate's x and y (see _export_kinds)."""
        try:
            e = world.get(HOTPLATE)
        except KeyError:
            return
        pos = np.array([float(o.estimate[0]), float(o.estimate[1]), float(e.position[2])])
        props = dict(e.properties)
        props["catalog_geometry"] = _catalog_geometry(HOTPLATE, pos)
        props["sigma_m"] = float(o.sigma_m)
        world.upsert(dataclasses.replace(e, position=pos, properties=props, found="detector", last_seen=float(now)))

    def _kind_entry(self, world, label, o, now):
        """The entry of one confirmed object of a known kind other than the beaker and the hotplate."""
        spec = OBJECT_CATALOG[label]
        if spec["shape"] == "cylinder":
            shape = {"kind": "cylinder", "radius": float(spec["radius_m"]), "half_height": float(spec["half_height_m"])}
        else:
            shape = {"kind": "box", "half": tuple(float(v) for v in spec["half_m"])}
        pos = np.asarray(o.estimate, float).copy()
        try:
            held_by = world.get(o.name).properties.get("held_by")     # row M1055, as the beaker's: the finger rule's answer (WorldModel.set_held) is kept across refreshes
        except KeyError:
            held_by = None
        plate = _plate_entry(world)                                    # row M1055, as the beaker's: on the hotplate when the estimate is at the plate top inside its footprint
        on_plate = plate is not None and abs(float(pos[2]) - world.plate_top_z()) < ON_PLATE_Z_TOL_M and _in_plate_footprint(pos, plate.position)
        supported_by = o.support if o.support is not None else (HOTPLATE_ID if on_plate else BENCH_ID)     # the release's 'resting on' first (row M996), else the surface the estimate lies on
        props = {"height": known_height(label), "held_by": held_by, "location": BENCH_ID, "supported_by": supported_by, "shape": shape, "sigma_m": float(o.sigma_m)}
        return Entry(o.name, label, (label,), "object", pos, UP.copy(), props, "detector",
                     float(o.last_seen if o.last_seen is not None else now), position_sd_m=float(o.sigma_m))   # M941: the fused position sd


def _sighting_tag(det, fr, surface_name):
    """Row M998 (A9): the light record a beaker sighting keeps so that it can be located again on another support surface (_resurface): the detection, the
    camera pose and size of its frame (no images: depth None, no robot mask), the frame time, and the surface it was located on."""
    frame = SimpleNamespace(cam_pos=fr.cam_pos, cam_R=fr.cam_R, fovy_deg=fr.fovy_deg, width=fr.width, height=fr.height, depth=None, t=getattr(fr, "t", None), robot_mask=None)
    return {"det": det, "frame": frame, "surface": surface_name}


def _plain(x):
    """Logging only: a value (array, tuple or number) as nested plain Python lists and floats; None stays None."""
    if x is None:
        return None
    return np.asarray(x, dtype=float).tolist()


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
    Made DISABLED (row M942): it captures nothing until the episode runner calls enable() after the robot's spawn.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live state (read at every call through the doors).
        beaker_cfg (dict): BEAKER_CFG.
        seed (int): The run's seed for the detector's random numbers. Defaults to 0.

    Returns:
        PerceptionSource: Not yet registered (make_sim_world_model registers it).
    """
    from src.perception.camera_frames import make_camera_frames

    bodies = {BEAKER: beaker_cfg["body"], **PERCEPTION_CFG["kind_bodies"]}          # the scene bodies of the known kinds (row M720)
    frames = make_camera_frames(model, data, bodies, depth_seed=seed)               # PERCEPTION STAND-IN: the only reader of object truth; depth noise seeded (row M945)
    detector = StandInDetector(PERCEPTION_CFG, seed, glass_objects=(BEAKER,))
    fusion = PerceptionFusion(PERCEPTION_CFG)
    return PerceptionSource(frames, detector, fusion, PERCEPTION_CFG, beaker_cfg, model=model, data=data, enabled=False)
