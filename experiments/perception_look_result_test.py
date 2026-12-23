"""PERCEPTION look result: "moved" and "lost" (Step 2e-1, David, Dec 20; rows M948 to M953; PROVISIONAL, sim not run). Pure numpy: no scene, no simulation.

The rules are src/perception/look_result.py (judge_look, apply_look) on the real fusion (src/perception/fusion.py) and the real robot-moves
tracker (src/perception/robot_moves.py, for the contact trigger). The old 5-empty-looks rule (row M481) is removed (row M948).

Checks:
  1. a clear look on a bare spot with an unknown same-kind sighting nearby -> MOVED: the estimate goes to that sighting, its sd is the
     sighting's sd, the merged object is removed, moved_flag "moved", look_needed cleared;
  2. a clear look on a bare spot with no sighting nearby -> LOST: status "lost", position kept, look_needed cleared, lost_names() lists it;
  3. a partial look (not clear) changes nothing, with or without a nearby sighting: the flag and the status stay as they were;
  4. hidden or undetected is never lost: a look that is not clear; a clear look on a spot that is not bare; no update() call ever marks lost;
  5. a held object is never lost or moved, even on a clear look on a bare spot;
  6. a clear look with the object present -> still there: estimate kept, look_needed cleared, not lost;
  7. a stranger (an unknown same-kind object beside the present one) is kept: both objects stay;
  8. the old 5-empty-looks rule is gone: 8 frames of an empty spot in view with a sighting elsewhere give no "moved", no "uncertain", no
     merge; the config has no moved_empty_sightings; the object has no empty_count field; the spot instead asks for a look ("not_found");
  9. the look triggers (row M949): an unknown same-kind sighting near a known object asks ("unknown_sighting"); a different kind does not;
     a far sighting does not; a failed pick (request_look) asks; a finger press on an object the robot does not hold asks ("contact"), a
     resting hand does not;
 10. the config: LOOK_CFG min_view_angle_deg is 20 deg, look_is_clear uses it (19.9 deg not clear, 20 deg clear, no zone is not clear);
 11. judge_look changes nothing (the estimate, the status and the flag are the same after it);
 12. the report status (src/end_of_run_report.py status_of_object, row M953): lost, moved, found; object_row takes the status given.

Run: python experiments/perception_look_result_test.py   (exit 0 = pass).
"""

import dataclasses
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.end_of_run_report import STATUS_FOUND, STATUS_LOST, STATUS_MOVED, object_row, status_of_object  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting, WorldObject  # noqa: E402
from src.perception.look_result import LOST, MOVED, STILL, UNCHANGED, apply_look, judge_look, look_is_clear  # noqa: E402
from src.perception.robot_moves import RobotMoves  # noqa: E402
from src.task_config import LOOK_CFG, PERCEPTION_CFG, ROBOT_MOVES_CFG  # noqa: E402

FAILS = []
DOWN = np.array([0.0, 0.0, -1.0])
VP0 = np.array([0.0, 0.0, 1.0])
ALL_VISIBLE = lambda p: True  # noqa: E731
NEVER_VISIBLE = lambda p: False  # noqa: E731


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def S(label, x, y=0.0, z=0.0, sigma=0.01, floor=0.0):
    return Sighting(label=label, pos=np.array([x, y, z], dtype=float), sigma_m=sigma, floor_m=floor)


def look(clear=True, bare=True, present=False, near=None):
    return {"clear": clear, "surface_bare": bare, "object_present": present, "nearby_unknown_sighting": near}


def near_of(obj, name=None):
    """The nearby-sighting dict for a fusion object (its estimate and sd, and its name for the merge)."""
    return {"estimate": obj.estimate.copy(), "sigma_m": obj.sigma_m, "name": name if name is not None else obj.name}


def beaker_at(x, sigma=0.01):
    """A fusion with one beaker at x (one sighting, one viewpoint: tentative)."""
    fus = PerceptionFusion(PERCEPTION_CFG)
    fus.update([S("beaker", x, sigma=sigma)], 1.0, VP0, DOWN, ALL_VISIBLE)
    return fus


def beakers(fus):
    return sorted(o.name for o in fus.objects.values() if o.label == "beaker")


def main():
    print("1. bare spot + unknown same-kind sighting nearby -> moved")
    fus = beaker_at(0.5)
    fus.update([S("beaker", 0.62, sigma=0.02)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN, ALL_VISIBLE)     # 12 cm away: a new object, near
    o, cand = fus.objects["beaker_0"], fus.objects["beaker_1"]
    check("the unknown sighting makes a new object and asks for a look at the known one (reason unknown_sighting)",
          cand.unclaimed_birth and o.look_needed and o.look_reason == "unknown_sighting", f"reason {o.look_reason}")
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=False, near=near_of(cand)))
    check("verdict MOVED", v.kind == MOVED, v.kind)
    check("the estimate goes to the nearby sighting (0.62 m)", abs(o.estimate[0] - 0.62) < 1e-9, f"{o.estimate[0]:.4f}")
    check("the sd is reset to the sighting's sd (0.02 m)", abs(o.sigma_m - 0.02) < 1e-12, f"{o.sigma_m:.5f}")
    check("the merged object is removed (one beaker left) and moved_flag is 'moved'", beakers(fus) == ["beaker_0"] and o.moved_flag == "moved", str(beakers(fus)))
    check("look_needed is cleared by the decided look", not o.look_needed and o.look_reason is None)

    print("2. bare spot alone -> lost")
    fus = beaker_at(0.5)
    fus.request_look("beaker_0", "not_found")
    o = fus.objects["beaker_0"]
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=False, near=None))
    check("verdict LOST, status 'lost', the position is kept", v.kind == LOST and o.status == "lost" and abs(o.estimate[0] - 0.5) < 1e-9,
          f"{v.kind} {o.status}")
    check("lost_names() lists it and is_lost() says so; look_needed cleared", fus.lost_names() == ["beaker_0"] and fus.is_lost("beaker_0") and not o.look_needed)

    print("3. a partial look changes nothing")
    fus = beaker_at(0.5)
    fus.request_look("beaker_0", "not_found")
    o = fus.objects["beaker_0"]
    before = (o.status, o.estimate.copy(), o.moved_flag)
    v1 = apply_look(fus, "beaker_0", look(clear=False, bare=True, present=False, near=None))
    v2 = apply_look(fus, "beaker_0", look(clear=False, bare=True, present=False, near=near_of(o)))
    check("not clear: UNCHANGED twice, status, estimate and flag as before, look_needed still set",
          v1.kind == UNCHANGED and v2.kind == UNCHANGED and o.status == before[0] and np.allclose(o.estimate, before[1]) and o.moved_flag == before[2]
          and o.look_needed and o.look_reason == "not_found")

    print("4. hidden or undetected is never lost")
    fus = beaker_at(0.5)
    o = fus.objects["beaker_0"]
    v = apply_look(fus, "beaker_0", look(clear=False, bare=True, present=False))
    check("a look that is not clear on a bare spot: not lost", v.kind == UNCHANGED and o.status != "lost")
    v = apply_look(fus, "beaker_0", look(clear=True, bare=False, present=False))
    check("a clear look, object absent, but something else on the spot (not bare): not lost", v.kind == UNCHANGED and o.status != "lost")
    fus = PerceptionFusion(PERCEPTION_CFG)
    fus.update([S("beaker", 0.5)], 1.0, VP0, DOWN, NEVER_VISIBLE)
    for k in range(2, 12):
        fus.update([], float(k), VP0, DOWN, NEVER_VISIBLE)                 # the spot is out of view for ten frames
    o = fus.objects["beaker_0"]
    check("an object out of view for 10 frames is not lost, not moved and not asked for a look", o.status != "lost" and o.moved_flag is None and not o.look_needed)

    print("5. a held object is never lost or moved")
    fus = beaker_at(0.5)
    fus.set_held("beaker_0", (0.5, 0.0, 0.1))
    o = fus.objects["beaker_0"]
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=False, near=None))
    check("held, clear look on a bare spot: UNCHANGED, not lost", v.kind == UNCHANGED and o.status != "lost" and o.held)
    fus.update([S("beaker", 0.9, sigma=0.02)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN, ALL_VISIBLE)
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=False, near=near_of(fus.objects["beaker_1"])))
    check("held, with a nearby unknown sighting: still UNCHANGED, the estimate is the pad's", v.kind == UNCHANGED and np.allclose(o.estimate, [0.5, 0.0, 0.1]))

    print("6. a clear look with the object present -> still there")
    fus = beaker_at(0.5)
    fus.request_look("beaker_0", "not_found")
    o = fus.objects["beaker_0"]
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=True, near=None))
    check("verdict STILL: estimate kept, look_needed cleared, not lost, no moved flag",
          v.kind == STILL and abs(o.estimate[0] - 0.5) < 1e-9 and not o.look_needed and o.status != "lost" and o.moved_flag is None)

    print("7. a stranger (an unknown same-kind object beside the present one) is kept")
    fus = beaker_at(0.5)
    fus.update([S("beaker", 0.62, sigma=0.02)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN, ALL_VISIBLE)
    o, cand = fus.objects["beaker_0"], fus.objects["beaker_1"]
    v = apply_look(fus, "beaker_0", look(clear=True, bare=True, present=True, near=near_of(cand)))
    check("present and a stranger nearby: STILL, both objects kept, the estimate unchanged",
          v.kind == STILL and beakers(fus) == ["beaker_0", "beaker_1"] and abs(o.estimate[0] - 0.5) < 1e-9 and o.moved_flag is None)

    print("8. the old 5-empty-looks rule is gone")
    check("PERCEPTION_CFG has no moved_empty_sightings key", "moved_empty_sightings" not in PERCEPTION_CFG)
    check("WorldObject has no empty_count field", "empty_count" not in {f.name for f in dataclasses.fields(WorldObject)})
    fus = PerceptionFusion(PERCEPTION_CFG)
    fus.update([S("beaker", 0.5)], 1.0, VP0, DOWN, ALL_VISIBLE)
    for k in range(1, 9):
        fus.update([S("beaker", 0.9)], 1.0 + k, VP0, DOWN, ALL_VISIBLE)     # 8 frames: the old spot in view and empty, a sighting 0.4 m away
    o = fus.objects["beaker_0"]
    check("8 empty frames and a sighting elsewhere: both kept, no moved flag, not lost (no count can decide now)",
          beakers(fus) == ["beaker_0", "beaker_1"] and o.moved_flag is None and o.status != "lost", str(beakers(fus)))
    check("the empty spot asks for a look instead (reason not_found), and the far sighting is not a near-trigger",
          o.look_needed and o.look_reason == "not_found", f"reason {o.look_reason}")

    print("9. the look triggers")
    fus = beaker_at(0.5)
    fus.update([S("cup", 0.62, sigma=0.02)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN, ALL_VISIBLE)
    check("a different kind near the beaker does not ask for a look at it (unless it is seen empty)", fus.objects["beaker_0"].look_reason != "unknown_sighting")
    fus = beaker_at(0.5)
    fus.update([S("beaker", 0.9, sigma=0.02)], 2.0, np.array([0.5, 0.0, 1.0]), DOWN, None)
    check("a far same-kind sighting (0.4 m) does not ask for a look (no spot test given)", not fus.objects["beaker_0"].look_needed)
    fus = beaker_at(0.5)
    fus.request_look("beaker_0", "failed_pick")
    check("a failed pick asks for a look (reason failed_pick)", fus.objects["beaker_0"].look_needed and fus.objects["beaker_0"].look_reason == "failed_pick")
    hands = {"left": (np.array([0.5, 0.0, 0.02]), 0.02, -5.0)}                 # squeeze 5 N, pad on the beaker
    fus = beaker_at(0.5)
    RobotMoves(fus, ROBOT_MOVES_CFG).step(1.0, "beaker_0", hands)
    check("a finger press on the beaker asks for a look (reason contact)", fus.objects["beaker_0"].look_needed and fus.objects["beaker_0"].look_reason == "contact",
          f"reason {fus.objects['beaker_0'].look_reason}")
    fus = beaker_at(0.5)
    RobotMoves(fus, ROBOT_MOVES_CFG).step(1.0, "beaker_0", {"left": (np.array([0.5, 0.0, 0.02]), 0.02, 0.0)})
    check("a hand that is not pressing (no squeeze) does not ask for a look", not fus.objects["beaker_0"].look_needed)

    print("10. the config and the view-angle test")
    check("LOOK_CFG min_view_angle_deg is 20 deg", abs(float(LOOK_CFG["min_view_angle_deg"]) - 20.0) < 1e-12)
    check("a clear zone at 19.9 deg is not clear; at 20 deg it is; no zone is never clear",
          not look_is_clear(True, 19.9) and look_is_clear(True, 20.0) and not look_is_clear(False, 60.0))

    print("11. judge_look changes nothing")
    fus = beaker_at(0.5)
    o = fus.objects["beaker_0"]
    v = judge_look(o, look(clear=True, bare=True, present=False, near={"estimate": np.array([0.62, 0.0, 0.0]), "sigma_m": 0.02}))
    check("judge_look returns MOVED with the estimate, and the object is unchanged",
          v.kind == MOVED and np.allclose(v.estimate, [0.62, 0.0, 0.0]) and abs(o.estimate[0] - 0.5) < 1e-9 and o.status != "lost" and o.moved_flag is None)

    print("12. report status (row M953)")
    lost_obj = WorldObject(name="b", label="beaker", estimate=np.zeros(3), sigma_m=0.01, status="lost")
    moved_obj = WorldObject(name="b", label="beaker", estimate=np.zeros(3), sigma_m=0.01, moved_flag="moved")
    found_obj = WorldObject(name="b", label="beaker", estimate=np.zeros(3), sigma_m=0.01)
    check("status_of_object: lost, moved, found", status_of_object(lost_obj) == STATUS_LOST and status_of_object(moved_obj) == STATUS_MOVED
          and status_of_object(found_obj) == STATUS_FOUND)

    class OneEntryWorld:
        """A stub world model with one entry, "beaker"; any other id is missing (KeyError), as in the real world model."""

        def get(self, oid):
            if oid != "beaker":
                raise KeyError(oid)
            return SimpleNamespace(position=np.array([0.6, 0.0, 0.1]), position_sd_m=0.01)

    world = OneEntryWorld()
    check("object_row takes the given status; without one it is found", object_row(world, "beaker", None, status=STATUS_MOVED)["status"] == STATUS_MOVED
          and object_row(world, "beaker", None)["status"] == STATUS_FOUND)

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
