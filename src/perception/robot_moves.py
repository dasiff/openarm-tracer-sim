"""The robot moves things (Step 2d-1, David, Dec 20; rows M946 accidental push, M947 held object). Pure logic: no simulator, no MuJoCo.

One object at a time (the source calls step() once per simulator time for the object it tracks). Everything the robot decides comes from its own
sensors and the world model: the pad position (kinematics, through the sensors door), the finger travel and the gripper squeeze (the robot's
own encoders and actuator), the catalogue shape of the object (the catalogue is the world model's), and the camera sightings the fusion has
claimed (or the depth locator's base points while the object is held). Nothing here reads the simulator's object state.

Contact: a finger PRESSES an object when the squeeze (minus the gripper actuator force) is at least press_squeeze_N AND the pad is on the object:
within its catalogue radius or footprint, grown by contact_margin_m, and between its base and its top, grown by the same margin.
A press of an object the robot does not hold also asks for a look at it (look_needed, reason "contact"; row M949).

(A) Accidental push (object not held): while a finger presses it, the object moves with the pad. The estimate is the estimate at the first press
    plus the pad's horizontal displacement since then; the sd becomes max(sd, |displacement| / reach_sd_n), so 2 sd reaches back to the old spot.
    The object is UNSETTLED from the first press. It becomes settled again when settle_count consecutive resting sightings (no finger pressing)
    lie within settle_radius_m of each other: then the fusion is re-seeded from those sightings.
    With a gripper target (row M992) a push may not START while the target is tighter than the fingers (t < travel - target_margin_m); a push
    already under way continues while the finger presses.
(B) Held object: "held" is set only on grasp evidence: the travel is in held_travel_range_m (PICK_PLACE_CFG), the squeeze is at least
    hold_squeeze_N, the pad is on the object, and the fingers have stopped (hand-stall speed, PICK_PLACE_CFG stall_speed_m_s), for grasp_confirm_s. With a gripper
    target (row M992) the target must also be tighter than the fingers by more than target_margin_m (t < travel - m).
    The grasp offset (object estimate minus pad) is stored at that moment. While held: estimate = pad + offset, sd = slip_sd_m (fixed).
    Drop: the squeeze falls below hold_squeeze_N, OR the fingers close past the travel of the grasp by past_width_m, OR a camera sighting is
    slip_check_m or more from the hand-predicted position. Then the object is not held, its estimate is the hand's last position, its sd is
    widened to height_above_floor / reach_sd_n, and it is UNSETTLED and look_needed.
    Release: with a gripper target (row M992) the target is more open than the fingers by more than target_margin_m (t > travel + m), tested first,
    whatever the squeeze says. Without a target, the fingers open past the grasp travel by release_open_m (the old rule). Either way the estimate
    is the hand's position at the release plus the grasp offset (row M995: the beaker stays where the fingers held it, not at the finger pad),
    sd = slip_sd_m, and look_needed is set (so the place check looks); not unsettled. The height of that estimate is then set by the source from
    the support surface under it (the hotplate top or the bench top; PerceptionSource._settle_release, row M995).
    With a target the 5 mm finger-opening test decides nothing: it is only logged in notes ("finger_opening_5mm"; "release_by_target" on a release by target).
The camera sightings of a held object never move its estimate (they are used only for the slip check).
"""

import math

import numpy as np

from src.perception.locator import known_height
from src.safety_filter.config import OBJECT_CATALOG
from src.task_config import PICK_PLACE_CFG, ROBOT_MOVES_CFG

PUSH, GRASP, DROP, RELEASE, SETTLED = "push", "grasp", "drop", "release", "settled"


def footprint(label):
    """(shape, hx, hy, height) of a KNOWN kind from the catalogue (m): a cylinder gives (radius, radius, height), a box its half sizes and height
    (2 x its z half size). None for an unknown kind (no shape, so no contact can be judged)."""
    spec = OBJECT_CATALOG.get(label)
    if spec is None:
        return None
    h = known_height(label)
    if spec["shape"] == "cylinder":
        r = float(spec["radius_m"])
        return ("cylinder", r, r, float(h))
    hx, hy, _hz = (float(v) for v in spec["half_m"])
    return ("box", hx, hy, float(h))


def pad_on_object(label, est, pad, cfg=ROBOT_MOVES_CFG):
    """True when the pad (3,) touches the object whose base point is est (3,): inside its footprint grown by contact_margin_m, and between its base
    and its top grown by the same margin. False for an unknown kind or a missing pad."""
    fp = footprint(label)
    if fp is None or pad is None:
        return False
    shape, hx, hy, height = fp
    m = float(cfg["contact_margin_m"])
    dx, dy = float(pad[0] - est[0]), float(pad[1] - est[1])
    if shape == "cylinder":
        inside = math.hypot(dx, dy) <= hx + m
    else:
        inside = abs(dx) <= hx + m and abs(dy) <= hy + m
    dz = float(pad[2] - est[2])
    return bool(inside and -m <= dz <= height + m)


def squeeze_of(force):
    """The squeeze (N, positive when the fingers close on something): minus the gripper actuator force (negative while closing)."""
    return -float(force)


def _target_of(hand):
    """The gripper target (m, the finger travel the robot commanded) of a hand tuple (pad, travel, force[, target]); None when the tuple has no 4th element."""
    return float(hand[3]) if len(hand) > 3 else None


class _State:
    """What the tracker knows about one object."""

    def __init__(self):
        self.push = None          # the press in progress: {"side", "pad0" (xy), "base" (3,), "sd0"}, or None
        self.held_side = None     # the hand that holds the object, or None
        self.offset = None        # grasp offset: object estimate minus pad (3,), stored at the grasp
        self.travel0 = None       # finger travel (m) at the grasp
        self.grasp_t0 = {}        # side -> sim time the grasp evidence began (None or absent: not begun)
        self.run = []             # resting sightings in a row: list of (Sighting, cam, forward)


class RobotMoves:
    """The push, hold, drop and release rules for the objects of one fusion. Call step() once per simulator time.

    Attributes:
        fusion (PerceptionFusion): the fusion whose objects are moved (set_position, set_held, release, reseed, set_unsettled, set_look_needed).
        cfg (dict): ROBOT_MOVES_CFG.
        pick (dict): PICK_PLACE_CFG (the held travel range and the stall speed are read from it).
    """

    def __init__(self, fusion, cfg=ROBOT_MOVES_CFG, pick=PICK_PLACE_CFG):
        self.fusion, self.cfg, self.pick = fusion, cfg, pick
        self._st = {}             # object name -> _State
        self._travel = {}         # side -> (t, travel) at the previous step, for the finger speed
        self.notes = []           # logging only: the notes of the latest step ("finger_opening_5mm", "release_by_target"); reset at each step

    # ---- queries ------------------------------------------------------------------------------------------

    def held_side(self, name):
        """The hand that holds object `name` (by grasp evidence), or None."""
        st = self._st.get(name)
        return None if st is None else st.held_side

    def is_held(self, name):
        """True while object `name` is held by grasp evidence."""
        return self.held_side(name) is not None

    def needs_pad(self, side_force, held):
        """True when the pad position of a hand is needed this tick: the hand holds the object, or it presses hard enough to touch it."""
        return bool(held) or squeeze_of(side_force) >= min(float(self.cfg["press_squeeze_N"]), float(self.cfg["hold_squeeze_N"]))

    # ---- one tick -----------------------------------------------------------------------------------------

    def step(self, t, name, hands, seen=(), slip_seen=()):
        """One tick at sim time t for object `name` (None: no object yet; only the finger speeds are kept).

        hands: {side: (pad, travel_m, force_N)} or {side: (pad, travel_m, force_N, target_m)} (row M992: the gripper target, the finger travel the
        robot commanded). pad is the (3,) pad position, or None when it was not read (not needed: see needs_pad).
        seen: [(Sighting, cam_pos, cam_forward)] the fusion claimed for this object this tick (used for the resting check).
        slip_seen: [(3,) base points] located sightings of this object's kind this tick (used for the slip check while held).
        Returns the list of events of this tick: "push", "grasp", "drop:<reason>", "release", "settled" (empty when nothing changed).
        self.notes is reset here and then holds this tick's logging notes.
        """
        self.notes = []
        speeds = self._speeds(t, hands)
        if name is None or name not in self.fusion.objects:
            return []
        o = self.fusion.objects[name]
        st = self._st.setdefault(name, _State())
        if st.held_side is not None:
            return self._held_tick(t, name, o, st, hands, slip_seen)
        return self._free_tick(t, name, o, st, hands, speeds, seen)

    def _speeds(self, t, hands):
        """Finger travel speed per hand (m/s) from this tick and the previous one (0.0 before the second tick, so no grasp is judged on one tick)."""
        out = {}
        for side, hand in hands.items():
            travel = hand[1]
            prev = self._travel.get(side)
            dt = None if prev is None else t - prev[0]
            out[side] = 0.0 if (dt is None or dt <= 0.0) else abs(travel - prev[1]) / dt
            self._travel[side] = (t, travel)
        return out

    def _pressing(self, o, hands):
        """{side: True} for the hands that press this object now (squeeze at least press_squeeze_N and the pad on the object)."""
        out = {}
        for side, hand in hands.items():
            pad, force = hand[0], hand[2]
            out[side] = (pad is not None and squeeze_of(force) >= float(self.cfg["press_squeeze_N"]) and pad_on_object(o.label, o.estimate, pad, self.cfg))
        return out

    def _push_may_start(self, hand):
        """True when a press may START a push: no gripper target, or the target is not tighter than the fingers (t >= travel - target_margin_m; row M992)."""
        target = _target_of(hand)
        return target is None or target >= float(hand[1]) - float(self.cfg["target_margin_m"])

    def _free_tick(self, t, name, o, st, hands, speeds, seen):
        """The object is not held: the grasp test, then the push (press) or the resting check."""
        events = []
        pressing = self._pressing(o, hands)
        if any(pressing.values()):
            self.fusion.request_look(name, "contact")          # a sensed contact asks for a look (row M949)
        # (B) grasp evidence: fingers in the width range, squeezing, pad on the object, fingers stopped, for grasp_confirm_s;
        # with a gripper target (row M992) the target must also be tighter than the fingers by more than target_margin_m
        lo, hi = self.pick["held_travel_range_m"]
        m = float(self.cfg["target_margin_m"])
        for side, hand in hands.items():
            pad, travel, force = hand[0], hand[1], hand[2]
            target = _target_of(hand)
            ok = (pressing.get(side, False) and lo <= travel <= hi and squeeze_of(force) >= float(self.cfg["hold_squeeze_N"])
                  and speeds.get(side, 0.0) < float(self.pick["stall_speed_m_s"]) and (target is None or target < travel - m))
            if not ok:
                st.grasp_t0.pop(side, None)
                continue
            t0 = st.grasp_t0.setdefault(side, t)
            if t - t0 >= float(self.cfg["grasp_confirm_s"]) - 1e-12:
                st.held_side, st.offset, st.travel0 = side, np.asarray(o.estimate, float) - np.asarray(pad, float), float(travel)
                st.push, st.grasp_t0, st.run = None, {}, []
                self.fusion.set_held(name, np.asarray(pad, float) + st.offset, sigma_m=float(self.cfg["slip_sd_m"]))
                return events + [GRASP]
        # (A) accidental push: a press moves the object with the pad
        press_side = next((s for s in hands if pressing.get(s) and self._push_may_start(hands[s])), None)
        if st.push is None and press_side is not None:
            pad = np.asarray(hands[press_side][0], float)
            st.push = {"side": press_side, "pad0": pad[:2].copy(), "base": np.asarray(o.estimate, float).copy(), "sd0": float(o.sigma_m)}
        if st.push is not None:
            p = st.push
            if pressing.get(p["side"]):
                pad = np.asarray(hands[p["side"]][0], float)
                disp = pad[:2] - p["pad0"]
                dist = float(np.linalg.norm(disp))
                if dist > 0.0:
                    est = p["base"] + np.array([disp[0], disp[1], 0.0])
                    sd = max(p["sd0"], dist / float(self.cfg["reach_sd_n"]))
                    self.fusion.set_position(name, est, sd)
                if dist >= float(self.cfg["push_min_m"]) and not o.unsettled:
                    self.fusion.set_unsettled(name, True)              # the object has really moved: unsettled until seen resting
                    events.append(PUSH)
            else:
                st.push = None                      # the press has ended: the object stays where the press left it
        # resting check (row M946): unsettled, no finger on it, the claimed sightings in a row within settle_radius_m
        if o.unsettled and not any(pressing.values()):
            events += self._resting(name, st, seen)
        elif any(pressing.values()):
            st.run = []
        return events

    def _resting(self, name, st, seen):
        """Adds this tick's claimed sightings to the resting run; a run of settle_count within settle_radius_m settles the object (re-seed)."""
        radius, need = float(self.cfg["settle_radius_m"]), int(self.cfg["settle_count"])
        for item in seen:
            pos = np.asarray(item[0].pos, float)
            if st.run and max(float(np.linalg.norm(pos - np.asarray(q[0].pos, float))) for q in st.run) > radius:
                st.run = []
            st.run.append(item)
        if len(st.run) >= need:
            self.fusion.reseed(name, list(st.run))
            self.fusion.set_unsettled(name, False)
            st.run = []
            return [SETTLED]
        return []

    def _held_tick(self, t, name, o, st, hands, slip_seen):
        """The object is held: release, drop or follow the hand. No decision when the holding hand gave no signal this tick."""
        side = st.held_side
        if side not in hands or hands[side][0] is None:
            return []
        hand = hands[side]
        pad, travel, force = hand[0], hand[1], hand[2]
        pad = np.asarray(pad, float)
        slip_sd = float(self.cfg["slip_sd_m"])
        target = _target_of(hand)
        m = float(self.cfg["target_margin_m"])
        opened_5mm = travel > st.travel0 + float(self.cfg["release_open_m"])
        if opened_5mm:
            self.notes.append("finger_opening_5mm")                                        # logged whether or not a target is given; it decides only without one (row M992)
        releasing = opened_5mm if target is None else target > travel + m                  # row M992: a target more open than the fingers releases, first
        if releasing:                                                                      # the hand opened: a release
            if target is not None:
                self.notes.append("release_by_target")
            place = pad + st.offset                                                        # row M995: the beaker's place is the hand's position plus the grasp offset (read before the offset is cleared)
            self.fusion.release(name, place)
            self.fusion.set_position(name, place, slip_sd)
            self.fusion.set_look_needed(name, True, "release")
            st.held_side, st.offset, st.travel0 = None, None, None
            return [RELEASE]
        reason = None
        if squeeze_of(force) < float(self.cfg["hold_squeeze_N"]):
            reason = "pressure"
        elif travel < st.travel0 - float(self.cfg["past_width_m"]):
            reason = "past_width"
        else:
            predicted = pad + st.offset
            if any(float(np.linalg.norm(np.asarray(p, float) - predicted)) > float(self.cfg["slip_check_m"]) for p in slip_seen):
                reason = "slip"
        if reason is not None:                                                             # a drop: the estimate at the hand's last position
            self.fusion.release(name, pad)
            sd = max(slip_sd, float(pad[2]) / float(self.cfg["reach_sd_n"]))              # 2 sd reaches down to the floor (height above floor = pad z)
            self.fusion.set_position(name, pad, sd)
            self.fusion.set_unsettled(name, True)
            self.fusion.set_look_needed(name, True, f"drop:{reason}")
            st.held_side, st.offset, st.travel0 = None, None, None
            return [f"{DROP}:{reason}"]
        self.fusion.set_held(name, pad + st.offset, sigma_m=slip_sd)                       # follow the hand; the camera does not move it
        return []
