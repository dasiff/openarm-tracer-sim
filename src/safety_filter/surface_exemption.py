"""The surface exemption of a pick or place (row M1068, David Dec 28): which surfaces are exempt now, for which hand, and the speed limit in their danger zones.

One object per plug-in. It is called once per filter call (SafetyFilterPlugin, through the inputs function) with the command's exempt context, the filter's own
world objects and the placed robot shapes at the SENSED joints. It never reads the simulator: the object, the primitive and the destination come from the plan
step (the command's exempt_context), what x rests on and the thicknesses from the world model's entries (entry_fn), the fixtures from the lab map.

Rules it applies (David's rule, row M1068):
  1 surfaces      exempt_stack.resolve_stack (the surface x rests on or goes onto, plus the lower ones that pass the thickness test, never past fixed furniture)
  2 parts         config.SURFACE_EXEMPT_PARTS of the hand whose step it is (the pair rule in touch.py reads WorldObject.surface_exempt_arms)
  3 speed         inside an exempt surface's danger zone (config MARGINS arm_world_m + MARGIN_SD_FACTOR x the surface's sd) the exempt parts are limited to
                  speed_m_s at the tool point, any direction (braking.process zone_speed_limit)
  4 start / end   starts when the step's context appears (the pick or place begins), ends for a surface once the context is gone (the step ended, failed or
                  was aborted) AND every exempt part of that hand is outside that surface's danger zone. Full margin at all other times.
A missing link in the stack is not guessed: the walk stops there and the reason is in events (see exempt_stack).
"""
import math

import numpy as np

from src.safety_filter import config as cfg
from src.safety_filter.exempt_stack import resolve_stack
from src.safety_filter.touch import as_placed, gap_between

SIDES = ("left", "right")


def _points(shape):
    """The points of a placed shape whose motion stands for the shape's speed: a capsule's two ends, else the centre."""
    if shape.kind == "capsule":
        return [np.asarray(shape.a, float), np.asarray(shape.b, float)]
    return [np.asarray(shape.centre, float)]


class SurfaceExemption:
    def __init__(self, entry_fn, speed_m_s=None, margin_m=None, sd_factor=None, filter_ids=None):
        """entry_fn(world-model id) -> None or {fixed, supported_by, height, sd}. speed_m_s: the zone speed limit (None: no limit, the exemption still applies)."""
        self.entry_fn = entry_fn
        self.speed = None if speed_m_s is None else float(speed_m_s)
        self.margin = float(cfg.MARGINS["arm_world_m"] if margin_m is None else margin_m)
        self.factor = float(cfg.MARGIN_SD_FACTOR if sd_factor is None else sd_factor)
        self.filter_ids = dict(cfg.SURFACE_FILTER_IDS if filter_ids is None else filter_ids)
        self.latch = {s: {} for s in SIDES}          # side -> {filter object id: {"tagged": bool, "zone": m, "wm_id": str}}
        self.tag_key = {s: None for s in SIDES}      # side -> the (object, primitive, destination) the latch was resolved for
        self.events = []                             # (t, side, text): every start, end and missing link (for the report and the recording)
        self.stack_rows = []                         # (t, side, key, rows): the stack table of every resolution
        self.stats = {}                              # (side, surface id, part class) -> smallest gap (m) while a surface was exempt; part class: link7 palm finger held other
        self.speed_stats = {}                        # side -> {"top_in_zone": m/s, "zone_ticks": n}
        self.limit = np.full(2, np.inf)              # this call's zone speed limit per arm (m/s)
        self._prev = {}                              # side -> (t, {shape id: points}) of the previous call, for the exempt parts' speeds
        self.skipped_pairs = set()                   # (part shape id, surface id) pairs the gap function cannot answer (box against box)

    # ------------------------------------------------------------------
    def update(self, t, context, objects, placed, held_placed):
        """One call. context: {side: {"object", "primitive", "destination"}} from the command (empty when none). objects: the filter's WorldObjects (this
        tick's list). placed: the robot's PlacedShapes at the sensed joints. held_placed: {side: PlacedShape or None}. Returns the objects with
        surface_exempt_arms set (a new list; the same objects when nothing is exempt)."""
        import dataclasses
        by_id = {o.id: o for o in objects}
        self.limit = np.full(2, np.inf)
        for i, side in enumerate(SIDES):
            ctx = (context or {}).get(side)
            key = None if not ctx else (ctx.get("object"), ctx.get("primitive"), ctx.get("destination"))
            if key != self.tag_key[side]:
                for ent in self.latch[side].values():
                    ent["tagged"] = False                    # the old step's surfaces stay until the parts are out of their zones
                self.tag_key[side] = key
                if key is not None:
                    self._resolve(t, side, key, by_id)
            parts = self._parts(side, placed, held_placed.get(side))
            for sid in list(self.latch[side]):
                ent = self.latch[side][sid]
                obj = by_id.get(sid)
                if obj is None:
                    if not ent["tagged"]:
                        del self.latch[side][sid]
                        self.events.append((t, side, f"exemption of {sid} ended (the object is not in the world list)"))
                    continue
                ent["zone"] = self.margin + self.factor * float(obj.position_sd_m)
                gaps = self._gaps(parts, as_placed(obj))
                inside = any(g < ent["zone"] for part, g in gaps.values() if part in cfg.SURFACE_EXEMPT_PARTS)
                self._record_gaps(side, sid, gaps)
                ent["inside"] = inside
                if not ent["tagged"] and not inside:
                    del self.latch[side][sid]
                    self.events.append((t, side, f"exemption of {sid} ended: the step is over and the wrist, hand and held object are outside its danger zone ({ent['zone'] * 1000:.1f} mm)"))
            self._speeds(t, side, i, parts)
        out = []
        for o in objects:
            arms = frozenset(s for s in SIDES if o.id in self.latch[s])
            out.append(dataclasses.replace(o, surface_exempt_arms=arms) if arms != o.surface_exempt_arms else o)
        return out

    # ------------------------------------------------------------------
    def _resolve(self, t, side, key, by_id):
        obj_id, prim, dest = key
        res = resolve_stack(obj_id, prim, dest, self.entry_fn, self.margin, self.factor)
        self.stack_rows.append((t, side, key, res.rows))
        for n in res.notes:
            self.events.append((t, side, f"stack: {n}"))
        names = []
        for wm in res.surfaces:
            for fid in self.filter_ids.get(wm, (wm,)):
                if fid in by_id:
                    ent = self.latch[side].setdefault(fid, {"tagged": True, "zone": 0.0, "wm_id": wm, "inside": False})
                    ent["tagged"] = True
                    names.append(fid)
                else:
                    self.events.append((t, side, f"stack: surface {fid!r} (world model {wm!r}) is not in the filter's world list: not exempted"))
        self.events.append((t, side, f"exemption started for {prim} of {obj_id!r}: exempt surfaces {names}"))

    def _parts(self, side, placed, held):
        """{shape id: (part class, PlacedShape)} for the hand's exempt parts and every other part of the arm (the other parts are only measured, never exempted)."""
        out = {}
        for s in placed:
            if s.arm == side:
                out[s.id] = (s.part if s.part in cfg.SURFACE_EXEMPT_PARTS else "other", s)
        if held is not None:
            out["held"] = ("held", held)
        return out

    def _gaps(self, parts, surface):
        out = {}
        for sid, (cls, shp) in parts.items():
            try:
                g = float(gap_between(shp, surface)[0])
            except ValueError:
                self.skipped_pairs.add((sid, surface.id))
                continue
            out[sid] = (cls, g)
        return out

    def _record_gaps(self, side, surface_id, gaps):
        for sid, (cls, g) in gaps.items():
            k = (side, surface_id, cls)
            if k not in self.stats or g < self.stats[k]:
                self.stats[k] = g

    def _speeds(self, t, side, i, parts):
        """The exempt parts' point speeds since the previous call; inside any exempt surface's danger zone they set this arm's zone speed limit."""
        pts = {sid: _points(shp) for sid, (cls, shp) in parts.items() if cls != "other"}
        prev = self._prev.get(side)
        self._prev[side] = (t, pts)
        active = [ent for ent in self.latch[side].values() if ent.get("inside")]
        if active and self.speed is not None:
            self.limit[i] = self.speed
        if prev is None or not active or t <= prev[0]:
            return
        dt = t - prev[0]
        top = 0.0
        for sid, p in pts.items():
            q = prev[1].get(sid)
            if q is not None and len(q) == len(p):
                top = max(top, max(float(np.linalg.norm(a - b)) / dt for a, b in zip(p, q)))
        st = self.speed_stats.setdefault(side, {"top_in_zone": 0.0, "zone_ticks": 0})
        st["zone_ticks"] += 1
        st["top_in_zone"] = max(st["top_in_zone"], top)

    def report(self):
        """JSON-ready summary: events, stack tables, smallest gaps, speeds."""
        return {"events": [(float(t), s, x) for t, s, x in self.events],
                "stacks": [{"t": float(t), "side": s, "object": k[0], "primitive": k[1], "destination": k[2], "rows": rows} for t, s, k, rows in self.stack_rows],
                "smallest_gap_m": {f"{s}|{sf}|{c}": float(v) for (s, sf, c), v in sorted(self.stats.items())},
                "zone_speed": self.speed_stats, "zone_speed_limit_m_s": self.speed, "skipped_pairs": sorted(f"{a}|{b}" for a, b in self.skipped_pairs)}
