"""World-model fusion (design plan section 18.4; rows M479 to M483, M549, M948 to M953). Real code, kept when the real detector arrives.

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
  (d) LOOK TRIGGERS (row M949; the old "moved" rule, 5 empty looks, is REMOVED, row M948): update() only asks for a look. It sets look_needed
      on an object (with the reason) when (1) an unknown same-kind sighting lies within near_m of a known object ("unknown_sighting");
      (2) the object's spot is in view and nothing claimed it ("not_found"; a lost object is not asked again). A failed pick (request_look
      "failed_pick") and a sensed contact (robot_moves.py, "contact") set it too. A look decides (look_result.py, rows M950 to M951): a clear
      look can make the object moved (merged into the nearby sighting) or lost; nothing else changes an object's position or status.
  (e) held objects follow the gripper (set_held) and do not take the detector's position; release puts them at the release point.
  Status: "tentative", "confirmed", or "lost" (mark_lost, from a clear look on a bare spot with no nearby sighting; row M950). A lost object's
  later sightings still claim it (they are counted) but do not change its status (a simplification, row M953).

Object names: "<label>_<k>" with k counting per label, so the names are stable.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from src.task_config import LOOK_CFG

_EPS_VAR = 1e-12


@dataclass
class Sighting:
    label: str          # the object kind, for example "beaker"
    pos: np.ndarray     # (3,) world position on the surface, from locate()
    sigma_m: float      # total position sd along the surface, metres (from locate, total pixel sd)
    floor_m: float      # the steady-offset part of that sd, metres (from locate with the offset sd only)
    cov_xy: object = None   # (2, 2) m^2 or None: the full position covariance of the sighting (visible-feature fit, M987). NOT used downstream: the fusion weights, the 3 sd match rule and WorldObject.sigma_m take the one number sigma_m (the larger axis of this ellipse); PROVISIONAL
    tag: object = None      # the source's light record of how the sighting was located (row M998 (A9): the detection, a light frame and the support surface name); the fusion only stores it


@dataclass
class WorldObject:
    name: str
    label: str
    estimate: np.ndarray                        # (3,) best position, metres
    sigma_m: float                              # uncertainty, metres (the floor applies)
    n_sightings: int = 0                        # sightings claimed (every frame that matched; held objects do not count)
    status: str = "tentative"                   # "tentative", "confirmed" or "lost" (row M950: a clear look on a bare spot with no nearby sighting)
    viewpoints: list = field(default_factory=list)   # [(camera position, camera forward)] of the evidence used
    moved_flag: object = None                   # None or "moved" (set only by a MOVED look, row M950; the old "uncertain" flag is removed, row M948)
    held: bool = False                          # True while the gripper holds it (follows set_held, ignores the detector)
    unsettled: bool = False                     # True while the object is not yet seen resting (just pushed by the robot): its sightings are located by depth (row M945). Set and cleared by set_unsettled
    look_needed: bool = False                   # True when a look is needed (row M949). Set by request_look / set_look_needed; cleared by a decided look (look_result.apply_look)
    look_reason: object = None                  # why the look is needed: the first trigger since the flag was last cleared ("unknown_sighting", "not_found", "failed_pick", "contact", "release", "drop:<reason>")
    unclaimed_birth: bool = False               # True if the object was born from an unclaimed sighting (a "moved" candidate)
    last_seen: object = None                    # sim time of the last update that claimed a sighting for it
    birth_t: object = None                      # sim time of the update that created it
    seen_together: set = field(default_factory=set)   # names of the objects that were in view in the same frame as this one (claimed or born in one update); read by the clear look's merge rule (row M1031)
    prec: float = 0.0                           # sum of 1/sigma^2 over the evidence used
    wsum: np.ndarray = field(default_factory=lambda: np.zeros(3))   # sum of position/sigma^2 over the evidence used
    floor_m: float = 0.0                        # steady-offset part of the newest evidence, metres
    support: object = None                      # the name of the surface the object rests on: "hotplate", "bench" or "floor", set by the source at a release (row M995); None = not known, the export derives it from the height
    prior: object = None                        # None, or (pos (3,), var float): the Gaussian the precision was restarted from by set_position (row M998 (A9))
    evidence: list = field(default_factory=list)   # one dict per piece of evidence used: {"s": Sighting, "cam": camera position (3,), "fwd": forward (3,)} (row M998 (A9))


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
        obj.evidence.append({"s": s, "cam": cam.copy(), "fwd": fwd.copy()})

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

        visible_spots_fn(pos3) -> bool: True if that spot is in view and not hidden (used for the "not found" look trigger, row M949).
        None means no spot is ever checked, so no look is asked for on that account.
        Returns claimed: {sighting index: object name} for the sightings that matched an object (row M946 reads it; the return value changes no state
        except the look flags set by the triggers).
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
            if o.held:
                continue
            if not self._same_viewpoint(o, cam, fwd):
                self._add_evidence(o, sightings[i], cam, fwd)
            o.n_sightings += 1
            if o.status == "tentative" and o.n_sightings >= self.cfg["confirm_sightings"]:
                o.status = "confirmed"
        matched = set(claimed.values())

        # look triggers (d, row M949): an unknown same-kind sighting near a known object, and a spot in view with nothing claimed there
        known = list(self.objects.values())             # the objects before this frame's new ones
        near_m = float(LOOK_CFG["near_m"])
        for i in unclaimed:
            s = sightings[i]
            for o in known:
                if o.label == s.label and not o.held and float(np.linalg.norm(np.asarray(s.pos, dtype=float) - o.estimate)) <= near_m:
                    self.request_look(o.name, "unknown_sighting")
        if visible_spots_fn is not None:
            for o in known:
                if o.name in matched or o.held or o.status == "lost":
                    continue
                if visible_spots_fn(o.estimate):
                    self.request_look(o.name, "not_found")

        # (c) unclaimed sightings become tentative objects
        in_view = set(matched)                          # the objects in view in this frame: the ones that claimed a sighting and the ones just born (row M1031)
        for i in unclaimed:
            in_view.add(self._new_object(sightings[i], t, cam, fwd).name)
        for name in in_view:
            self.objects[name].seen_together |= in_view - {name}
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
        """Puts object `name` at pos with sd sigma_m (row M946/M947: a push, a drop or a release by the robot; row M950: a MOVED look). The precision
        (the evidence) is restarted from that Gaussian, so later sightings are fused onto it and the sd cannot fall below the value set here by old evidence."""
        o = self.objects[name]
        o.estimate = np.asarray(pos, dtype=float).copy()
        o.sigma_m = float(sigma_m)
        var = max(o.sigma_m ** 2, _EPS_VAR)
        o.prec = 1.0 / var
        o.wsum = o.estimate / var
        o.prior = (o.estimate.copy(), var)      # row M998 (A9): the restart point, kept so rebuild_evidence can recompute the later evidence
        o.evidence = []

    def rebuild_evidence(self, name, new_sightings):
        """Row M998 (A9) (David, Dec 22): recomputes object `name` from its prior and its evidence with NEW sightings (one per entry of obj.evidence, in the same
        order), after the support surface of the evidence has changed. The prior (set by set_position) is the starting precision and sum, as there;
        each new sighting is then added the way _add_evidence adds it (prec, wsum, estimate, floor from the newest sighting, sd by _sigma).
        The viewpoints are not touched. The entries keep their cam and fwd; their sightings are replaced. A held object is left as it is, and so is
        an object with no evidence (its sd is then the value set by set_position)."""
        o = self.objects[name]
        if o.held or not o.evidence:
            return
        if len(new_sightings) != len(o.evidence):
            raise ValueError(f"rebuild_evidence({name}): {len(new_sightings)} sightings for {len(o.evidence)} evidence entries")
        if o.prior is not None:
            pos, var = o.prior
            var = max(float(var), _EPS_VAR)
            o.prec = 1.0 / var
            o.wsum = np.asarray(pos, dtype=float) / var
        else:
            o.prec = 0.0
            o.wsum = np.zeros(3)
        for e, s in zip(o.evidence, new_sightings):
            var = max(float(s.sigma_m) ** 2, _EPS_VAR)
            o.prec += 1.0 / var
            o.wsum = o.wsum + np.asarray(s.pos, dtype=float) / var
            o.floor_m = float(s.floor_m)
            e["s"] = s
        o.estimate = o.wsum / o.prec
        o.sigma_m = PerceptionFusion._sigma(o)

    def clear_viewpoints(self, name):
        """Forgets the viewpoints already counted for object `name`, so the next look counts as new evidence (row M1003: called when the robot grasps, releases, pushes or drops it)."""
        self.objects[name].viewpoints = []

    def reseed(self, name, items):
        """Settle step (row M946, changed by row M993, David Dec 21): object `name` has been seen resting again, from a list of
        (Sighting, cam_pos, cam_forward). The resting sightings are FUSED INTO the object's current estimate, not used to replace it: the
        hand-based estimate (set by the drop or release) keeps its precision and its viewpoints. Each sighting, in order, is then handled by the
        normal rules: (i) it is fused only if it lies within gate_sigma times the combined sd of the object and the sighting (the same 3 sd
        match rule as update()); a sighting outside that gate is not fused and asks for a look (reason "unknown_sighting"); (ii) a sighting
        from a viewpoint already used for the object is not fused again (the same-viewpoint rule, as update()). Nothing is reset."""
        o = self.objects[name]
        gate = float(self.cfg["gate_sigma"])
        for s, cam, fwd in items:
            cam = np.asarray(cam, dtype=float)
            fwd = _unit(fwd)
            zone_sd = max(math.hypot(o.sigma_m, float(s.sigma_m)), _EPS_VAR)
            d = float(np.linalg.norm(np.asarray(s.pos, dtype=float) - o.estimate))
            if d > gate * zone_sd:
                self.request_look(name, "unknown_sighting")
                continue
            if not self._same_viewpoint(o, cam, fwd):
                self._add_evidence(o, s, cam, fwd)
        o.n_sightings = max(o.n_sightings, len(items))

    def request_look(self, name, reason):
        """Asks for a look at object `name` because of `reason` (row M949). The flag is set; the reason is kept (the first one since the flag was last cleared).
        Changes nothing else; the look itself decides (look_result.apply_look)."""
        self.set_look_needed(name, True, reason)

    def set_look_needed(self, name, look_needed, reason=None):
        """Sets or clears the look_needed flag of object `name` (row M947; reason row M949). Setting keeps an earlier reason, except that a drop
        ("drop:<reason>") replaces it, so a drop always gets its own look (row M971); clearing drops the reason. Changes nothing else."""
        o = self.objects[name]
        if look_needed:
            o.look_needed = True
            if o.look_reason is None or (reason is not None and str(reason).startswith("drop:")):
                o.look_reason = reason
        else:
            o.look_needed = False
            o.look_reason = None

    def mark_lost(self, name):
        """Object `name` is LOST (row M950: a clear look on a bare spot, no unknown sighting nearby). Its status becomes "lost"; its position is kept."""
        self.objects[name].status = "lost"

    def is_lost(self, name):
        """True when object `name` has the "lost" status (row M950)."""
        return self.objects[name].status == "lost"

    def lost_names(self):
        """The names of the objects with the "lost" status, sorted (the end-of-run report and skip_dependents read them; row M953)."""
        return sorted(o.name for o in self.objects.values() if o.status == "lost")

    def set_unsettled(self, name, unsettled):
        """Marks object `name` unsettled (True: just pushed, not yet seen resting; its sightings are then located by depth, row M945) or settled (False).
        Changes nothing else: matching, evidence and the 3 sd rule are the same either way. Later tasks call it; nothing in this module does."""
        self.objects[name].unsettled = bool(unsettled)

    def release(self, name, pos):
        """The object `name` is let go at pos (world, metres). It is placed at that point; its uncertainty is kept as it was (open)."""
        o = self.objects[name]
        o.held = False
        o.estimate = np.asarray(pos, dtype=float).copy()

    def mark_moved_by_surface(self, name):
        """Object `name` is marked MOVED because its sighting's depth matches no known support surface (row M994, David Dec 21). In plain words: the
        beaker is seen, but not where the robot thinks it stands, so its flag becomes "moved" and a look is asked for (reason "no_surface").
        Its position and status are kept until that look decides."""
        o = self.objects[name]
        o.moved_flag = "moved"
        o.support = None                    # row M1002: a moved object is not known to rest on any surface until it is seen resting again
        self.request_look(name, "no_surface")
