"""Forced scenario 3 (task 2f, David Dec 20; rows M948 to M953, M965): the beaker is MOVED while its old spot is HIDDEN by the arm. Real chain (source,
fusion, look routine, look rules) with a stub camera and a scripted world. No simulator.

    python experiments/forced_moved_hidden_test.py      (exit 0 = all checks pass)

Script: the beaker stands at EST = (0.30, 0, 0) and is seen. At t = 1.0 s somebody moves it 10 cm in +y (to NEW) and the arm comes over the old spot
(it hides EST; NEW is still in view, so the detector reports the beaker at NEW on normal frames). The blocked look asks for the arm's safe
pose; the arm is busy while it moves (MOVE_S), and it leaves the spot when the move ends (the stub paints nothing over EST). The blocked look is
tried again after the move (M964, M965).

Checks:
  1 while the arm hides the old spot: no look verdict is moved or lost (every look is unchanged, and at least one look is blocked by the arm);
  2 the blocked look asks for the arm's safe pose (M965) and the look stays asked (look_needed set, not lost, no moved flag);
  3 after the retreat the clear look sees a bare spot with an unknown beaker sighting nearby: the verdict is MOVED (row M950);
  4 the beaker's estimate goes to the new spot (within 1.5 cm) with the sd of that sighting, and moved_flag is "moved";
  5 the sighting's own object is merged into the beaker and removed (one beaker left);
  6 the beaker is not lost.
Premise (checked, not a rule): the detector saw the beaker at NEW on normal frames, so that sighting was already its own object before the look.
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from forced_scene import BEAKER, CAM, EST, FLOOR, FWD, SD, Camera, Checks, arm, make_source, project_point, run, seed_beaker  # noqa: E402
from src.perception.fusion import Sighting  # noqa: E402

check = Checks()
NEW = EST + np.array([0.0, 0.10, 0.0])     # the beaker's true base point after the move (10 cm: its footprint must lie outside the old zone, about 5.5 cm)
T_MOVE, T_HIDDEN_END, T_END = 1.0, 2.0, 3.5     # the arm is over the spot from T_MOVE until its safe-pose move ends (MOVE_S after the blocked look's request)
MOVE_S = 0.5                                     # s: the arm's move to its safe pose (the stub's time for it)


def arm_over_old_spot():
    """An arm region that covers the old spot's centre pixel and not the new spot's (the new spot's centre is about 31 px higher in the image)."""
    u, v, _ = project_point(EST + np.array([0.0, 0.0, 0.05]))
    return arm((int(u - 40), int(u + 40), int(v - 4), int(v + 50)))


def main():
    scene, src, fus, world, _hand = make_source(EST)
    name = seed_beaker(fus, EST)
    state = {"requests": 0, "move_end": None, "retreat_t": None}

    def hook(t):
        if t == T_MOVE:
            scene.obj = NEW.copy()
            scene.paint = [arm_over_old_spot()]
        if src.take_arm_to_safe_pose_request():          # the orchestrator sends the arm to its safe pose (M965): the arm is busy while it moves
            state["requests"] += 1
            state["move_end"] = t + MOVE_S
            src.set_arm_busy(True)
        if state["move_end"] is not None and t >= state["move_end"] - 1e-9:
            scene.paint = []                             # the move ends with the arm off the spot (the retreat)
            state["retreat_t"], state["move_end"] = t, None
            src.set_arm_busy(False)

    run(src, world, 0.0, T_HIDDEN_END, hook=hook)
    o = fus.objects[name]
    hidden = list(src.looks.results)
    print("  -- hidden period: looks so far:", [(r["t"], r["verdict"], r["blocked_by_arm"], r["clear"]) for r in hidden])
    check("0. premise: the detector saw the beaker at its new spot on normal frames, so that sighting is an object of its own already",
          any(k != name and fus.objects[k].label == "beaker" for k in fus.objects), f"objects {sorted(fus.objects)}")
    check("1. while the arm hides the old spot no look is moved or lost; the looks are blocked by the arm (unchanged)",
          bool(hidden) and all(r["verdict"] == "unchanged" for r in hidden) and any(r["blocked_by_arm"] for r in hidden),
          f"verdicts {[r['verdict'] for r in hidden]}")
    check("2. the blocked look asked for the arm's safe pose (M965); the look stays asked; not lost, no moved flag",
          state["requests"] >= 1 and o.look_needed and o.status != "lost" and o.moved_flag is None, f"requests {state['requests']} look_needed {o.look_needed}")

    run(src, world, T_HIDDEN_END + 0.05, T_END, hook=hook)
    after = [r for r in src.looks.results if state["retreat_t"] is not None and r["t"] >= state["retreat_t"]]
    clear_after = [r for r in after if r["clear"]]
    check("3. after the retreat the clear look sees a bare spot and the unknown sighting nearby: its verdict is MOVED",
          bool(clear_after) and clear_after[-1]["verdict"] == "moved", f"clear looks {[(r['t'], r['verdict']) for r in clear_after]}")
    check("4. the beaker's estimate goes to the new spot (within 1.5 cm) and carries the moved flag",
          float(np.linalg.norm(o.estimate - NEW)) <= 0.015 and o.moved_flag == "moved", f"estimate {np.round(o.estimate, 4)} flag {o.moved_flag}")
    beakers = sorted(k for k in fus.objects if fus.objects[k].label == "beaker")
    check("5. the sighting's own object is merged into the beaker and removed (one beaker left)", beakers == [name], f"beaker objects {beakers}")
    check("6. the beaker is not lost", o.status != "lost", f"status {o.status}")

    # 7 (row M1031, David Dec 24): the merge rule's other side. A real SECOND beaker, in view in the same frame as the known one, is not merged into it
    # even when it lies within near_m (0.15 m) of the known one's empty spot. The candidate choice is PerceptionSource._judge_look, so the look is judged
    # on a look frame of the stub camera, as forced_hidden_not_moved_test does. Both beakers are born in ONE update (seen together); then the known one
    # is gone from its spot (the stub shows a bare bench) and a clear look at that spot is judged.
    scene7, src7, fus7, world7, _hand7 = make_source(None)
    fus7.update([Sighting(BEAKER, EST.copy(), SD, FLOOR), Sighting(BEAKER, NEW.copy(), SD, FLOOR)], 0.0, CAM.copy(), FWD.copy(), None)
    known, second = sorted(fus7.objects)
    fr7 = Camera(scene7).capture(world7, 1.0, want_depth=True, readings=(0.0, 0.0))
    fr7.look = known
    src7._judge_look(fr7, [], {}, set(fus7.objects))
    look7 = src7.looks.results[-1] if src7.looks.results else {}
    check("7. a real second beaker seen in the same frame as the known one is not merged, even 10 cm from its empty spot: both objects stay, the known one is "
          "not moved, the look is clear and finds nothing to merge",
          sorted(fus7.objects) == [known, second] and fus7.objects[known].moved_flag is None and float(np.linalg.norm(fus7.objects[known].estimate - EST)) < 1e-9
          and float(np.linalg.norm(fus7.objects[second].estimate - NEW)) < 1e-9 and bool(look7.get("clear")) and look7.get("verdict") != "moved",
          f"objects {sorted(fus7.objects)} look {look7.get('verdict')} clear {look7.get('clear')} flag {fus7.objects[known].moved_flag}")
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
