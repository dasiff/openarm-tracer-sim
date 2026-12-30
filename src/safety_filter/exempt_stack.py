"""Which surfaces are exempt while the robot picks up or places an object (row M1068, David Dec 28). Pure: no simulator, no filter state.

The rule (David): when the robot picks up or places object x, the surface x rests on (pick) or is going onto (place) is exempt from the safety margin,
whatever that surface is. A surface lower in the stack is also exempt only if the total thickness of the objects between it and x is less than
margin + sd_factor x sd, where sd combines the position uncertainties of those objects and of that lower surface as independent sources (root of the
sum of squares, the way the localizer's independent errors are combined). Go no further down than that, and never past the first fixed piece of
furniture (a fixture or furniture entry). Objects beside x or beside the stack are not part of it.

Where everything comes from (never from the scripted source's step names, never from simulator truth):
  x and the primitive         the plan step (the manipulation module's grounded "manipulated" id and its primitive)
  the destination             the plan step (grounded "destination", place only)
  what x rests on             the world model entry's "supported_by" (the 'resting on' record)
  thickness                   the entry's "height" (the catalogue height written by the world model)
  sd                          the entry's position_sd_m (0 for truth entries and the lab map's fixtures)
  fixed furniture             the entry's "fixed" flag (the caller sets it from the lab map's fixtures and furniture entries; the hotplate is a fixture entry in the truth world but it is a movable object, so the kind alone is not used)
A link that is missing is not guessed: the walk stops there and says why (StackResult.notes).
"""
import math
from dataclasses import dataclass, field



@dataclass
class StackResult:
    surfaces: list = field(default_factory=list)     # world-model ids of the exempt surfaces, top first
    rows: list = field(default_factory=list)         # one dict per surface looked at: id, exempt, thickness_between_m, sd_m, limit_m (what the report shows)
    notes: list = field(default_factory=list)        # why the walk stopped early, or why nothing is exempt (missing links)


def resolve_stack(object_id, primitive, destination, entry_fn, margin_m, sd_factor):
    """The exempt surfaces for one pick or place. entry_fn(id) -> None or a dict {fixed, supported_by, height, sd} (supported_by and height may be None).
    margin_m: the base margin of an arm part against a world object (config.MARGINS["arm_world_m"]); sd_factor: config.MARGIN_SD_FACTOR."""
    res = StackResult()
    if primitive not in ("pick", "place"):
        res.notes.append(f"primitive {primitive!r} is not a pick or a place: nothing exempt")
        return res
    if primitive == "pick":
        ex = entry_fn(object_id)
        s0 = None if ex is None else ex.get("supported_by")
        if ex is None:
            res.notes.append(f"pick: the world model has no entry for {object_id!r}: nothing exempt")
            return res
        if s0 is None:
            res.notes.append(f"pick: the entry of {object_id!r} has no 'resting on' record: nothing exempt")
            return res
    else:
        s0 = destination
        if s0 is None:
            res.notes.append("place: the plan names no destination: nothing exempt")
            return res
    res.surfaces.append(str(s0))
    cur = entry_fn(s0)
    if cur is None:
        res.rows.append({"id": str(s0), "exempt": True, "why": "named by the plan or the 'resting on' record; no world-model entry, so no stack below it"})
        res.notes.append(f"no world-model entry for {s0!r}: only it is exempt, nothing below it")
        return res
    res.rows.append({"id": str(s0), "exempt": True, "why": "the surface x rests on (pick) or goes onto (place)"})
    between, var = 0.0, 0.0
    while True:
        if cur.get("fixed"):
            res.notes.append(f"{res.surfaces[-1]!r} is fixed furniture: the walk ends here")
            return res
        low_id = cur.get("supported_by")
        if low_id is None:
            res.notes.append(f"{res.surfaces[-1]!r} has no 'resting on' record: nothing below it is exempt")
            return res
        h = cur.get("height")
        if h is None:
            res.notes.append(f"{res.surfaces[-1]!r} has no thickness (height): nothing below it is exempt")
            return res
        between += float(h)
        var += float(cur.get("sd") or 0.0) ** 2
        low = entry_fn(low_id)
        if low is None:
            res.notes.append(f"no world-model entry for {low_id!r} (under {res.surfaces[-1]!r}): the walk ends")
            return res
        sd = math.sqrt(var + float(low.get("sd") or 0.0) ** 2)
        limit = float(margin_m) + float(sd_factor) * sd
        ok = between < limit
        res.rows.append({"id": str(low_id), "exempt": ok, "thickness_between_m": between, "sd_m": sd, "limit_m": limit})
        if not ok:
            return res
        res.surfaces.append(str(low_id))
        cur = low
