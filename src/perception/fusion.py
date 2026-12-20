"""World-model fusion (design plan section 18.4; rows M479 to M483, M549). Real code, kept when the real detector arrives.

Per object: a best estimate (position) and an uncertainty sigma_m, plus the bookkeeping the rules need.
  Evidence: each sighting from a NEW viewpoint (not within redraw_angle_deg and redraw_move_m of a viewpoint already used for that
  object) is fused in by precision weighting: prec = sum 1/s_i^2, estimate = sum(p_i / s_i^2) / prec, sigma = 1/sqrt(prec).
  Sightings from a used viewpoint are claimed (matched) and counted nothing else: they do not shrink the uncertainty (M479).
  Floor: sigma never falls below floor / sqrt(number of viewpoints used), where floor is the steady-offset part of the sigma
  from locate (the steady offset is redrawn only for a new viewpoint, so each new viewpoint draws a new offset).
  Approximation: the per-sighting sigmas are treated as independent; the floor is the only place the steady part is used.

Rules (section 18.4):
  (a) matching: a sighting is claimed by the same-label object whose zone (gate_sigma x combined sigma) holds it; the nearest fit (distance / zone sd) wins;
  (b) same viewpoint counts once (above);
  (c) unclaimed sightings become tentative objects, confirmed after confirm_sightings sightings (every claimed sighting counts here,
      also from a used viewpoint: "seen 3 times"; only the uncertainty follows the one-per-viewpoint rule);
  (d) "moved": an object's old spot counts as seen empty when visible_spots_fn(spot) is True and nothing matched it;
      empty_count resets on any match. When empty_count >= moved_empty_sightings AND an unclaimed-born object of the
      same label is seen now, outside the object's zone, and that object first appeared AFTER the object was last seen (one seen
      before that, alongside it, is a real second object and is never merged), the object moves to it and that object is removed. Until both hold, both are kept
      and the object's moved_flag is "uncertain";
  (e) held objects follow the gripper (set_held) and do not take the detector's position; release puts them at the release point.

Object names: "<label>_<k>" with k counting per label, so the names are stable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

_EPS_VAR = 1e-12


@dataclass
class Sighting:
    label: str          # the object kind, for example "beaker"
    pos: np.ndarray     # (3,) world position on the surface, from locate()
    sigma_m: float      # total position sd along the surface, metres (from locate, total pixel sd)
    floor_m: float      # the steady-offset part of that sd, metres (from locate with the offset sd only)


@dataclass
class WorldObject:
    name: str
    label: str
    estimate: np.ndarray                        # (3,) best position, metres
    sigma_m: float                              # uncertainty, metres (the floor applies)
    n_sightings: int = 0                        # sightings claimed (every frame that matched; held objects do not count)
    status: str = "tentative"                   # "tentative" or "confirmed"
    viewpoints: list = field(default_factory=list)   # [(camera position, camera forward)] of the evidence used
    empty_count: int = 0                        # expected sightings in a row with the spot in view and nothing there
    moved_flag: object = None                   # None, "uncertain" (both possibilities kept) or "moved"
    held: bool = False                          # True while the gripper holds it (follows set_held, ignores the detector)
    unsettled: bool = False                     # True while the object is not yet seen resting (just pushed by the robot): its sightings are located by depth (row M945). Set and cleared by set_unsettled
    look_needed: bool = False                   # True when a look is needed to confirm the position (a drop, or a release); read by the look routine of a later task (row M947). Set by set_look_needed
    unclaimed_birth: bool = False               # True if the object was born from an unclaimed sighting (a "moved" candidate)
    last_seen: object = None                    # sim time of the last update that claimed a sighting for it
    birth_t: object = None                      # sim time of the update that created it
    prec: float = 0.0                           # sum of 1/sigma^2 over the evidence used
    wsum: np.ndarray = field(default_factory=lambda: np.zeros(3))   # sum of position/sigma^2 over the evidence used
    floor_m: float = 0.0                        # steady-offset part of the newest evidence, metres


def _unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


class PerceptionFusion:
    """Keeps the world model's objects. update() takes one frame's sightings; set_held() and release() take the arm's events."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.objects = {}           # name -> WorldObject
        self._count = {}            # label -> how many objects of that label were named so far

    # ---- helpers -------------------------------------------------------------------------------------------

    def _same_viewpoint(self, obj, cam, fwd):
        """True if (cam, fwd) is within the redraw thresholds of a viewpoint already used for obj."""
        for vc, vf in obj.viewpoints:
            turn = math.degrees(math.acos(float(np.clip(np.dot(fwd, vf), -1.0, 1.0))))
            if turn <= self.cfg["redraw_angle_deg"] and float(np.linalg.norm(cam - vc)) <= self.cfg["redraw_move_m"]:
                return True
        return False

    def is_new_viewpoint(self, obj, cam, fwd):
        """True if (cam, fwd) is outside the redraw thresholds of every viewpoint already used for obj (the same test as the evidence rule (b)).
        Public for the fast-check trigger (item 2e, row M752); it changes no state."""
        return not self._same_viewpoint(obj, cam, fwd)

    @staticmethod
    def _sigma(obj):
        fused = 1.0 / math.sqrt(max(obj.prec, _EPS_VAR))
        floor = obj.floor_m / math.sqrt(max(len(obj.viewpoints), 1))
        return max(fused, floor)

    @staticmethod
    def _add_evidence(obj, s, cam, fwd):
        var = max(float(s.sigma_m) ** 2, _EPS_VAR)
        obj.prec += 1.0 / var
        obj.wsum = obj.wsum + np.asarray(s.pos, dtype=float) / var
        obj.estimate = obj.wsum / obj.prec
        obj.viewpoints.append((cam.copy(), fwd.copy()))
        obj.floor_m = float(s.floor_m)
        obj.sigma_m = PerceptionFusion._sigma(obj)

    def _new_object(self, s, t, cam, fwd):
        k = self._count.get(s.label, 0)
        self._count[s.label] = k + 1
        obj = WorldObject(name=f"{s.label}_{k}", label=s.label, estimate=np.asarray(s.pos, dtype=float).copy(),
                          sigma_m=float(s.sigma_m), unclaimed_birth=True, last_seen=t, birth_t=t)
        self._add_evidence(obj, s, cam, fwd)
        obj.n_sightings = 1
        if obj.n_sightings >= self.cfg["confirm_sightings"]:
            obj.status = "confirmed"
        self.objects[obj.name] = obj
        return obj

    # ---- the frame update ----------------------------------------------------------------------------------

    def update(self, sightings, t, cam_pos, cam_forward, visible_spots_fn=None):
        """One frame's sightings (a list of Sighting) at sim time t, with the camera pose of that frame.

        visible_spots_fn(pos3) -> bool: True if that spot is in view and not hidden (used for the "moved" empty count).
        None means no spot can be seen empty, so no object is ever counted as moved.
        Returns claimed: {sighting index: object name} for the sightings that matched an object (row M946 reads it; the return value changes no state).
        """
        cam = np.asarray(cam_pos, dtype=float)
        fwd = _unit(cam_forward)
        gate = float(self.cfg["gate_sigma"])

        # (a) matching: each sighting goes to the best-fitting same-label object whose zone holds it
        claimed = {}                                    # sighting index -> object name
        unclaimed = []                                  # sighting indices no object claimed
        for i, s in enumerate(sightings):
            best_name, best_score = None, None
            for o in self.objects.values():
                if o.label != s.label:
                    continue
                zone_sd = max(math.hypot(o.sigma_m, float(s.sigma_m)), _EPS_VAR)
                d = float(np.linalg.norm(np.asarray(s.pos, dtype=float) - o.estimate))
                if d <= gate * zone_sd:
                    score = d / zone_sd
                    if best_score is None or score < best_score:
                        best_name, best_score = o.name, score
            if best_name is None:
                unclaimed.append(i)
            else:
                claimed[i] = best_name

        # (b) evidence: a new viewpoint is fused in; a used viewpoint is only counted as matched (held objects take no evidence)
        for i, name in claimed.items():
            o = self.objects[name]
            o.last_seen = t
            o.empty_count = 0
            if o.held:
                continue
            if not self._same_viewpoint(o, cam, fwd):
                self._add_evidence(o, sightings[i], cam, fwd)
            o.n_sightings += 1
            if o.status == "tentative" and o.n_sightings >= self.cfg["confirm_sightings"]:
                o.status = "confirmed"
        matched = set(claimed.values())

        # empty count for the spots in view that nothing matched (d)
        if visible_spots_fn is not None:
            for o in self.objects.values():
                if o.name in matched or o.held:
                    continue
                if visible_spots_fn(o.estimate):
                    o.empty_count += 1

        # (c) unclaimed sightings become tentative objects
        for i in unclaimed:
            self._new_object(sightings[i], t, cam, fwd)

        # (d) moved: the old spot is seen empty AND an unclaimed-born object of the same label is seen elsewhere now
        empty_needed = int(self.cfg["moved_empty_sightings"])
        for o in list(self.objects.values()):
            if o.name not in self.objects or o.held:
                continue
            cands = [p for p in self.objects.values()
                     if p is not o and p.unclaimed_birth and not p.held and p.label == o.label and p.last_seen == t
                     and o.last_seen is not None and p.birth_t > o.last_seen
                     and float(np.linalg.norm(p.estimate - o.estimate)) > gate * o.sigma_m]
            old_spot_empty = o.empty_count >= empty_needed
            if old_spot_empty and cands:
                p = min(cands, key=lambda c: float(np.linalg.norm(c.estimate - o.estimate)))
                o.estimate = p.estimate.copy()
                o.sigma_m = p.sigma_m
                o.prec, o.wsum, o.floor_m = p.prec, p.wsum.copy(), p.floor_m
                o.viewpoints = list(p.viewpoints)
                o.empty_count = 0
                o.moved_flag = "moved"
                del self.objects[p.name]
            elif old_spot_empty or cands:
                o.moved_flag = "uncertain"
            elif o.moved_flag == "uncertain":
                o.moved_flag = None
        return claimed

    # ---- the arm's events (e) ------------------------------------------------------------------------------

    def set_held(self, name, pad_pos, sigma_m=None):
        """The gripper holds object `name` at pad_pos (world, metres). It follows the gripper and ignores the detector's position.
        Call every frame while it is held. sigma_m (optional, row M947): the held position's sd, metres; None leaves the sd as it is."""
        o = self.objects[name]
        o.held = True
        o.estimate = np.asarray(pad_pos, dtype=float).copy()
        if sigma_m is not None:
            o.sigma_m = float(sigma_m)

    def set_position(self, name, pos, sigma_m):
        """Puts object `name` at pos with sd sigma_m (row M946/M947: a push, a drop or a release by the robot). The precision (the evidence) is
        restarted from that Gaussian, so later sightings are fused onto it and the sd cannot fall below the value set here by old evidence."""
        o = self.objects[name]
        o.estimate = np.asarray(pos, dtype=float).copy()
        o.sigma_m = float(sigma_m)
        var = max(o.sigma_m ** 2, _EPS_VAR)
        o.prec = 1.0 / var
        o.wsum = o.estimate / var
        o.empty_count = 0

    def reseed(self, name, items):
        """Re-seeds object `name` from a list of (Sighting, cam_pos, cam_forward) (row M946: the object is seen resting again): its evidence
        is restarted from these sightings only, with the same precision rule as update(). The viewpoints are restarted too."""
        o = self.objects[name]
        o.prec, o.wsum, o.viewpoints = 0.0, np.zeros(3), []
        for s, cam, fwd in items:
            self._add_evidence(o, s, np.asarray(cam, dtype=float), _unit(fwd))
        o.n_sightings = max(o.n_sightings, len(items))

    def set_look_needed(self, name, look_needed):
        """Sets or clears the look_needed flag of object `name` (row M947). Changes nothing else."""
        self.objects[name].look_needed = bool(look_needed)

    def set_unsettled(self, name, unsettled):
        """Marks object `name` unsettled (True: just pushed, not yet seen resting; its sightings are then located by depth, row M945) or settled (False).
        Changes nothing else: matching, evidence and the 3 sd rule are the same either way. Later tasks call it; nothing in this module does."""
        self.objects[name].unsettled = bool(unsettled)

    def release(self, name, pos):
        """The object `name` is let go at pos (world, metres). It is placed at that point; its uncertainty is kept as it was (open)."""
        o = self.objects[name]
        o.held = False
        o.estimate = np.asarray(pos, dtype=float).copy()
        o.empty_count = 0
