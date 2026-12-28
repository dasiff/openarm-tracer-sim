"""PERCEPTION STAND-IN: the fake object detector (design plan section 18.2; rows M473 to M477, M549).

OBJECT RECOGNIZER: names objects and boxes them. In the simulator it is a STAND-IN built from the simulator's render plus noise (this file); a real one would be a recognition net.

This is the only module allowed to read the simulator's true object state (M473), and it is labelled as a stand-in.
It does not touch the simulator itself: the caller passes the object boxes (from boxes_from_segmentation, computed from the
camera's segmentation image) and the camera pose. Everything here is plain numpy, so it is testable without a scene.

Image convention: pixels, u to the right and v down from the top-left corner; a box is (u0, v0, u1, v1) with u1, v1 the
pixel edges just past the last pixel (so the box width is u1 - u0).

Error model (per detection, per object, per axis; sd in pixels):
  scale  = (longer box side) / ref_box_px          (errors scale with the object's size in the image)
  glass  = glass_factor for the glass objects, else 1
  steady offset: a random 2-D offset with sd offset_px, drawn once per object and kept until the camera has turned
         more than redraw_angle_deg or moved more than redraw_move_m since it was drawn;
  wobble: a new random 2-D error with sd wobble_px every frame;
  blur:   a new random 2-D error with sd blur_px_per_mps * camera speed every frame.
  Row M988 (David, Dec 21; PROVISIONAL): the wobble keeps its total sd wobble_px on every edge, but a share of its variance,
  detector_edge_independent_frac (0.5), is drawn separately for each of the four edges, and the rest moves the whole box with the steady offset and
  the blur (the whole-box shift). The noisy box is then cut to the image (a real detector's box never leaves the image), when image_size is given.
  sigma_px = scale * glass * sqrt(offset_px^2 + (1 - frac/2) wobble_px^2 + blur_sd^2) (the total sd of the box CENTRE per axis, what locate() takes);
  offset_sigma_px = scale * glass * offset_px (the steady part only; fusion uses it as the floor);
  edge_cov_px, edge_cov_floor_px: the 4 x 4 covariance (left, top, right, bottom) of the edges' errors per look, and its steady part.

Known kinds (item 2c, rows M720, M721; PROVISIONAL): the detector reports every object in view whose kind is in cfg["known_kinds"] (the
open-vocabulary prompt set) and nothing else: an unknown label in boxes is not reported. Each kind takes its own error values from
cfg["per_kind"][kind] (offset_px, wobble_px, miss_full_px, miss_none_px); a kind not listed uses the top-level values. The beaker has its
own random stream (the run's seed, as before); every other kind has a separate one, so adding a kind does not change the beaker's draws.

One entry per object (row M1039, David Dec 24 15:47): the stand-in recognizer gives the detector a LIST of ObjectBox entries, one per visible object, each with its label
(objects_from_segmentation). Two same-kind objects in one frame are two entries with the same label, and two detections: a recognition net (GroundingDINO) reports a
box and a label per detection and has no object identity, and neither does a Detection. The entry's `instance` (the scene body's name) is used only inside the stand-in,
so that each object keeps its own steady offset and its own redraw record; it is not on the Detection. The old form, a dict {label: (u0, v0, u1, v1, px)}, is still accepted
(one entry per label, the instance being the label). With one object per label the draws, their order and every output are the same as before the change.

Misses: an object of px >= miss_full_px pixels is always detected; px < miss_none_px never; between them the chance rises
linearly (miss_curve "linear"). False alarms are not built: false_alarm_rate must stay 0 (for every kind).
Rate and delay: detect() runs at most rate_hz times per second of sim time (due(t) says so); each detection is ready
delay_s after its frame (ready(t) returns the ones that are ready and removes them).
The random numbers come from np.random.default_rng(run seed + seed_offset), so a run repeats exactly.
"""

from __future__ import annotations

import math
import zlib
from dataclasses import dataclass

import numpy as np
from src.task_config import BEAKER_ID

PER_KIND_KEYS = ("offset_px", "wobble_px", "miss_full_px", "miss_none_px")   # the error values that can differ by kind (row M721)


@dataclass
class Detection:
    label: str                      # the object's name as the caller keyed it, for example "beaker"
    box: tuple                      # (u0, v0, u1, v1) in pixels after the errors were added
    center_uv: tuple                # (u, v) in pixels: the centre of box (the locator's input)
    px: int                         # visible pixels of the object in this frame (from the segmentation)
    t_capture: float                # sim time of the frame, s
    t_ready: float                  # sim time when the detection can be used: t_capture + delay_s, s
    sigma_px: float                 # total sd of the error per axis, pixels (steady + wobble + blur)
    offset_sigma_px: float = 0.0    # the steady-offset part only, pixels (the fusion floor, M479)
    edge_cov_px: object = None      # (4, 4) px^2: covariance of the four edges' errors (left, top, right, bottom) in this look, steady part included (M988); None when not known
    edge_cov_floor_px: object = None  # (4, 4) px^2: the steady-offset part of edge_cov_px (M988)
    offset_draw_id: int = -1          # logging only: which steady-offset draw of this label this detection used (0 = first); -1 = not known
    steady_offset_ref_px: object = None  # logging only: the steady offset (du, dv) in reference pixels used in this frame; None = not known
    box_scale_k: float = 0.0          # logging only: the scale k (box size / ref box, times glass factor) used in this frame


@dataclass
class ObjectBox:
    """One visible object in a frame, as the stand-in reports it to the detector (row M1039): the net's form, a box and a label per detection."""
    label: str                      # the object's kind, for example "beaker" (two beakers in one frame have the same label)
    instance: str                   # the scene body's name: stand-in only (keeps each object's steady offset apart); the net has no such field
    box: tuple                      # (u0, v0, u1, v1) in pixels, the visible pixels' box before any error
    px: int                         # visible pixels of this object


def objects_from_segmentation(seg_geom_ids, geom_to_instance):
    """One ObjectBox per visible object, from a 2-D integer array of geom ids (-1 = background) (row M1039).

    geom_to_instance maps a geom id to (label, instance); the geoms of one instance are one object (their pixels are summed). An object with no visible pixel is left out.
    Returns a list sorted by (label, instance): the same order every run.
    """
    seg = np.asarray(seg_geom_ids)
    if seg.ndim != 2:
        raise ValueError("segmentation must be a 2-D array of geom ids")
    geoms_of = {}
    for gid, key in geom_to_instance.items():
        geoms_of.setdefault((str(key[0]), str(key[1])), []).append(int(gid))
    out = []
    for (label, instance) in sorted(geoms_of):
        mask = np.isin(seg, geoms_of[(label, instance)])
        px = int(mask.sum())
        if px == 0:
            continue
        rows = np.nonzero(mask.any(axis=1))[0]
        cols = np.nonzero(mask.any(axis=0))[0]
        out.append(ObjectBox(label, instance, (float(cols[0]), float(rows[0]), float(cols[-1] + 1), float(rows[-1] + 1)), px))
    return out


def boxes_from_segmentation(seg_geom_ids, geom_to_object):
    """Visible pixel count and box per object, from a 2-D integer array of geom ids (-1 = background).

    geom_to_object maps a geom id to an object name; several geoms may belong to one object (their pixels are summed).
    Returns {name: (u0, v0, u1, v1, px)} for every object with at least one visible pixel.
    """
    seg = np.asarray(seg_geom_ids)
    if seg.ndim != 2:
        raise ValueError("segmentation must be a 2-D array of geom ids")
    geoms_of = {}
    for gid, name in geom_to_object.items():
        geoms_of.setdefault(name, []).append(int(gid))
    boxes = {}
    for name, gids in geoms_of.items():
        mask = np.isin(seg, gids)
        px = int(mask.sum())
        if px == 0:
            continue
        rows = np.nonzero(mask.any(axis=1))[0]
        cols = np.nonzero(mask.any(axis=0))[0]
        boxes[name] = (float(cols[0]), float(rows[0]), float(cols[-1] + 1), float(rows[-1] + 1), px)
    return boxes


def miss_chance(px, cfg):
    """Chance that a visible object of px pixels is NOT detected this frame (linear between the two limits). cfg: the object's values (its kind's)."""
    full, none = cfg["miss_full_px"], cfg["miss_none_px"]
    if px >= full:
        return 0.0
    if px < none:
        return 1.0
    detect_p = (px - none) / (full - none)     # 0 at miss_none_px, 1 at miss_full_px
    return 1.0 - detect_p


class StandInDetector:
    """PERCEPTION STAND-IN. Call due(t); when it is True, call detect(...) with the frame; call ready(t) to get the results."""

    def __init__(self, cfg, seed, glass_objects=(BEAKER_ID,)):
        if cfg["miss_curve"] != "linear":
            raise ValueError(f"miss_curve {cfg['miss_curve']!r} is not built (only \"linear\")")
        if cfg["false_alarm_rate"] != 0:
            raise NotImplementedError("false alarms are not built; false_alarm_rate must be 0 (design plan section 18.2)")
        if cfg["miss_full_px"] <= cfg["miss_none_px"]:
            raise ValueError("miss_full_px must be larger than miss_none_px")
        self.cfg = cfg
        self.glass = set(glass_objects)
        self.kinds = tuple(cfg.get("known_kinds", (BEAKER_ID,)))       # the open-vocabulary prompt set (row M720): the only kinds reported
        self.per_kind = cfg.get("per_kind", {})
        for kind, values in self.per_kind.items():
            unknown = set(values) - set(PER_KIND_KEYS)
            if unknown:
                raise ValueError(f"per_kind[{kind!r}] has keys that cannot differ by kind: {sorted(unknown)}")
            if kind not in self.kinds:
                raise ValueError(f"per_kind[{kind!r}] is set for a kind that is not in known_kinds")
        self.seed = int(seed) + int(cfg["seed_offset"])
        self.rng = np.random.default_rng(self.seed)                  # the beaker's stream (as before the kinds; row M722)
        self._kind_rngs = {}                                         # label -> its own stream, for the other kinds (row M722)
        self._period = 1.0 / float(cfg["rate_hz"])
        self._last_t = None
        self._offsets = {}          # instance (the label, for the dict form) -> (steady offset in reference pixels (2,), camera position, camera forward)
        self._draw_ids = {}         # instance -> count of steady-offset draws so far (logging only)
        self._queue = []            # detections waiting for their delay

    def due(self, t):
        """True when a new detection frame may run at sim time t (at most rate_hz per second)."""
        return self._last_t is None or t - self._last_t >= self._period - 1e-9

    def detect(self, boxes, cam_pos, cam_forward, cam_speed_mps, t, image_size=None):
        """Run one frame. boxes: a list of ObjectBox (one per object, from objects_from_segmentation; row M1039) or the old dict {name: (u0, v0, u1, v1, px)} from boxes_from_segmentation (one entry per label). Returns the new detections
        (they are also queued for ready()). image_size: (width, height) in pixels; the noisy box is cut to it (M988); None: not cut. Returns [] if the frame is not due. A label that is not a known kind is skipped (row M720)."""
        if not self.due(t):
            return []
        self._last_t = t
        pos = np.asarray(cam_pos, dtype=float)
        fwd = np.asarray(cam_forward, dtype=float)
        fwd = fwd / np.linalg.norm(fwd)
        out = []
        if isinstance(boxes, dict):                  # the old form: one entry per label, the label is also its instance
            entries = [(label, label, boxes[label]) for label in sorted(boxes)]
        else:                                        # one entry per object: (label, instance) order, the same draw order every run
            entries = sorted(((b.label, b.instance, (*b.box, b.px)) for b in boxes), key=lambda e: (e[0], e[1]))
        for label, inst, entry in entries:
            if label not in self.kinds:
                continue                             # not a known kind: not reported
            cfg = self._kind_cfg(label)              # this kind's values (row M721)
            rng = self._rng_of(label)
            u0, v0, u1, v1, px = entry
            if rng.random() < miss_chance(px, cfg):
                continue                             # missed this frame
            scale = max(u1 - u0, v1 - v0) / float(cfg["ref_box_px"])
            glass = float(cfg["glass_factor"]) if label in self.glass else 1.0
            k = scale * glass
            steady = self._steady_offset(inst, pos, fwd, rng, cfg)
            blur_sd = float(cfg["blur_px_per_mps"]) * max(float(cam_speed_mps), 0.0)
            frac = float(cfg["detector_edge_independent_frac"])      # row M988: the share of the wobble variance that is independent per edge
            wob = float(cfg["wobble_px"])
            wobble = rng.normal(0.0, wob * math.sqrt(1.0 - frac), 2)                 # the whole-box part
            blur = rng.normal(0.0, blur_sd, 2)
            edge_noise = rng.normal(0.0, wob * math.sqrt(frac), 4) * k               # the per-edge part (u0, v0, u1, v1)
            err = (steady + wobble + blur) * k
            du, dv = float(err[0]), float(err[1])
            box = (u0 + du + edge_noise[0], v0 + dv + edge_noise[1], u1 + du + edge_noise[2], v1 + dv + edge_noise[3])
            if image_size is not None:                                                # row M988: noise first, then the cut to the image
                w_img, h_img = float(image_size[0]), float(image_size[1])
                box = (min(max(box[0], 0.0), w_img), min(max(box[1], 0.0), h_img), min(max(box[2], 0.0), w_img), min(max(box[3], 0.0), h_img))
                box = (box[0], box[1], max(box[2], box[0]), max(box[3], box[1]))
            off = float(cfg["offset_px"])
            rigid_var = (off ** 2 + wob ** 2 * (1.0 - frac) + blur_sd ** 2) * k * k
            indep_var = wob ** 2 * frac * k * k
            pair = np.zeros((4, 4))
            pair[0, 0] = pair[0, 2] = pair[2, 0] = pair[2, 2] = 1.0                  # u0, u1 share the whole-box shift
            pair[1, 1] = pair[1, 3] = pair[3, 1] = pair[3, 3] = 1.0                  # v0, v1 likewise
            edge_cov = rigid_var * pair + indep_var * np.eye(4)
            edge_cov_floor = (off * k) ** 2 * pair
            total_sd = math.sqrt(rigid_var + 0.5 * indep_var)                        # the box centre's sd per axis
            det = Detection(
                label=label,
                box=box,
                center_uv=((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0),
                px=int(px),
                t_capture=float(t),
                t_ready=float(t) + float(cfg["delay_s"]),
                sigma_px=total_sd,
                offset_sigma_px=k * float(cfg["offset_px"]),
                edge_cov_px=edge_cov,
                edge_cov_floor_px=edge_cov_floor,
                offset_draw_id=self._draw_ids.get(inst, -1),
                steady_offset_ref_px=(float(steady[0]), float(steady[1])),
                box_scale_k=float(k),
            )
            out.append(det)
        self._queue.extend(out)
        return out

    def ready(self, t):
        """The queued detections whose t_ready is at or before t. They are removed from the queue."""
        ready = [d for d in self._queue if d.t_ready <= t]
        self._queue = [d for d in self._queue if d.t_ready > t]
        return ready

    def _kind_cfg(self, label):
        """The values for one kind: the top-level PERCEPTION_CFG values, with the kind's own per_kind entries over them (row M721)."""
        return {**self.cfg, **self.per_kind.get(label, {})}

    def _rng_of(self, label):
        """The random stream of one kind: the beaker's stream, or the kind's own stream (made once from the run's seed and the kind's name; row M722)."""
        if label == "beaker":
            return self.rng
        if label not in self._kind_rngs:
            self._kind_rngs[label] = np.random.default_rng([self.seed, zlib.crc32(label.encode("utf-8"))])
        return self._kind_rngs[label]

    def _steady_offset(self, label, pos, fwd, rng=None, cfg=None):
        """The object's steady offset (reference pixels), drawn again only past the redraw thresholds. label: the object's key (its instance; the label in the dict form).
        rng and cfg: the kind's (default: the beaker's)."""
        rng = self.rng if rng is None else rng
        cfg = self.cfg if cfg is None else cfg
        rec = self._offsets.get(label)
        if rec is None or self._viewpoint_changed(rec, pos, fwd):
            rec = (rng.normal(0.0, float(cfg["offset_px"]), 2), pos.copy(), fwd.copy())
            self._offsets[label] = rec
            self._draw_ids[label] = self._draw_ids.get(label, -1) + 1
        return rec[0]

    def _viewpoint_changed(self, rec, pos, fwd):
        _, old_pos, old_fwd = rec
        cos_turn = float(np.clip(np.dot(fwd, old_fwd), -1.0, 1.0))
        turned_deg = math.degrees(math.acos(cos_turn))
        moved = float(np.linalg.norm(pos - old_pos))
        return turned_deg > float(self.cfg["redraw_angle_deg"]) or moved > float(self.cfg["redraw_move_m"])
