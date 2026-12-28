"""The look result: what a look at an object's spot decides (Step 2e-1, David, Dec 20; rows M948 to M953; PROVISIONAL, sim not run). Pure logic.

A look is a camera look at the spot of one object. Only a CLEAR look counts (row M950): the whole uncertainty zone, the base footprint
included, is seen with depth, and the viewing angle above the surface is at least LOOK_CFG min_view_angle_deg (row M951). A partial or hidden
look changes nothing. The sighting part (what is seen) and the view angle are the caller's; look_is_clear() gives the angle test.

Rules for an object that is NOT held (row M950), in this order:
  not clear                               -> UNCHANGED: the flag stays, nothing else changes.
  clear, object present                   -> STILL: the object stays where it is; look_needed is cleared. An unknown sighting nearby is a
                                             different object (a stranger) and is kept as its own object.
  clear, not present, surface not bare   -> UNCHANGED: something else is on the spot, so the look cannot tell where the object went.
  clear, not present, surface bare, an unknown same-kind sighting nearby
                                          -> MOVED: the estimate goes to that sighting and its sd is reset to the sighting's sd; the
                                             sighting's own object (if the fusion has one) is merged into this object and removed.
  clear, not present, surface bare, none  -> LOST: the object's status becomes "lost" (it is not in the world model; skip_dependents may read it).
A HELD object is never judged (UNCHANGED): the gripper has it. A hidden or undetected object is never lost, because a look that is not clear
never counts (the "hidden" case above).

Public: judge_look(obj, look) -> LookVerdict (changes nothing); apply_look(fusion, name, look) -> LookVerdict (applies it to the fusion).
look is a dict: "clear" (bool), "surface_bare" (bool), "object_present" (bool), "nearby_unknown_sighting" (None, or a dict with
"estimate" (3,), "sigma_m" (float) and optionally "name", the fusion object that is that sighting).
"""

from dataclasses import dataclass

import numpy as np

from src.task_config import LOOK_CFG

UNCHANGED, STILL, MOVED, LOST = "unchanged", "still_there", "moved", "lost"


@dataclass
class LookVerdict:
    kind: str                           # UNCHANGED, STILL, MOVED or LOST
    estimate: object = None             # MOVED: the (3,) new estimate (the nearby sighting's position)
    sigma_m: object = None              # MOVED: the new sd, metres (the nearby sighting's sd)
    merged_name: object = None          # MOVED: the fusion object that was that sighting (removed), or None


def look_is_clear(zone_seen_with_depth, view_angle_deg, cfg=LOOK_CFG):
    """True when a look counts as CLEAR (row M951): the whole zone with its base footprint is seen with depth AND the viewing angle above the
    surface is at least min_view_angle_deg."""
    return bool(zone_seen_with_depth) and float(view_angle_deg) >= float(cfg["min_view_angle_deg"])


def judge_look(obj, look):
    """The verdict of one look at object obj (a WorldObject; only its held flag is read). Changes nothing (row M950)."""
    if not look.get("clear"):
        return LookVerdict(UNCHANGED)                       # a partial or hidden look counts for nothing
    if getattr(obj, "held", False):
        return LookVerdict(UNCHANGED)                       # a held object is never judged lost or moved
    if look.get("object_present"):
        return LookVerdict(STILL)
    if not look.get("surface_bare"):
        return LookVerdict(UNCHANGED)                       # something else is on the spot: the look cannot tell where it went
    near = look.get("nearby_unknown_sighting")
    if near is not None:
        return LookVerdict(MOVED, estimate=np.asarray(near["estimate"], dtype=float).copy(), sigma_m=float(near["sigma_m"]),
                           merged_name=near.get("name"))
    return LookVerdict(LOST)


def apply_look(fusion, name, look):
    """Judges one look at object `name` and applies the verdict to the fusion (row M950). Returns the verdict.

    UNCHANGED leaves everything as it was (look_needed stays set). Any other verdict is a decided look, so look_needed is cleared.
    MOVED: set_position(name, estimate, sigma) (the precision restarts from that Gaussian), moved_flag "moved", and the merged object removed.
    LOST: status "lost" (fusion.mark_lost).
    """
    obj = fusion.objects[name]
    verdict = judge_look(obj, look)
    if verdict.kind == UNCHANGED:
        return verdict
    fusion.set_look_needed(name, False)
    if verdict.kind == MOVED:
        fusion.set_position(name, verdict.estimate, verdict.sigma_m)
        obj.moved_flag = "moved"
        obj.support = None                  # row A5: a moved object is not known to rest on any surface until it is seen resting again
        merged = verdict.merged_name
        if merged is not None and merged != name and merged in fusion.objects:
            del fusion.objects[merged]
    elif verdict.kind == LOST:
        fusion.mark_lost(name)
    return verdict
