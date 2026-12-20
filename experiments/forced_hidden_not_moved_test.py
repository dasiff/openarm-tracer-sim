"""Forced scenario 5 (task 2f, David Dec 20; rows M948, M950, M951, M964): the beaker is HIDDEN but NOT MOVED. Real chain and look rules with a stub camera;
no simulator.

    python experiments/forced_hidden_not_moved_test.py      (exit 0 = all checks pass)

Script: the beaker stands still at EST = (0.30, 0, 0). From t = 1.0 s the arm covers the spot, so the beaker is not seen. Then 20 looks at the spot are judged
(the arm over it, or a depth hole over half the zone with the beaker still on the spot): none of them is clear.

Checks:
  1 with the spot hidden nothing asks for a look (no not-found look, no unknown sighting): the beaker is not even asked about;
  2 after 4 s hidden the beaker is not lost and has no moved flag, its estimate has not moved;
  3 twenty partial looks (arm or hole, never clear) change nothing: every verdict is unchanged, none is clear, the estimate and flags as before;
  4 never lost, no matter how many partial looks: status is not lost after all of them;
  5 when the arm leaves, the beaker is seen on its spot again: it is still there (not lost, not moved), its estimate is where it was;
  6 the orchestrator's lost rule does not fire for it (no lost label).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from forced_scene import EST, Camera, Checks, arm, hole, make_source, object_rect, project_point, run, seed_beaker  # noqa: E402

check = Checks()
T_HIDE, T_END = 1.0, 5.0
N_LOOKS = 20


def arm_over_spot():
    u, v, _ = project_point(EST + np.array([0.0, 0.0, 0.05]))
    return arm((int(u - 40), int(u + 40), int(v - 40), int(v + 40)))


def main():
    scene, src, fus, world, _hand = make_source(EST)
    name = seed_beaker(fus, EST)
    o = fus.objects[name]

    def hook(t):
        if t == T_HIDE:
            scene.paint = [arm_over_spot()]

    run(src, world, 0.0, T_END, hook=hook)
    check("1. with the spot hidden nothing asks for a look: no look is requested and no look was made",
          not o.look_needed and o.look_reason is None and src.looks.results == [], f"look {o.look_needed} {o.look_reason} results {len(src.looks.results)}")
    check("2. after 4 s hidden the beaker is not lost, has no moved flag, and its estimate has not moved",
          o.status != "lost" and o.moved_flag is None and float(np.linalg.norm(o.estimate - EST)) < 1e-9, f"status {o.status} flag {o.moved_flag} estimate {o.estimate}")

    est_before, flag_before = o.estimate.copy(), o.moved_flag
    u0, u1, v0, v1 = object_rect(EST)
    um = (u0 + u1) // 2
    partial_kinds = []
    for i in range(N_LOOKS):
        scene.paint = [arm_over_spot()] if i % 2 == 0 else [hole((u0, um, v0, v1))]     # the arm over the spot, or a depth hole over the left half of the beaker
        partial_kinds.append("arm" if i % 2 == 0 else "hole")
        fr = Camera(scene).capture(world, 5.0 + 0.1 * i, want_depth=True, readings=(0.0, 0.0))   # a look frame of the stub camera, from the scene now
        fr.look = name
        src._judge_look(fr, [], {}, set(fus.objects))            # the beaker is not sighted on a look that cannot see it
    verdicts = [r["verdict"] for r in src.looks.results]
    check("3. twenty partial looks (arm or hole) change nothing: every verdict is unchanged, none is clear, the estimate and the flag as before",
          len(verdicts) == N_LOOKS and all(v == "unchanged" for v in verdicts) and not any(r["clear"] for r in src.looks.results)
          and np.allclose(o.estimate, est_before) and o.moved_flag == flag_before, f"verdicts {sorted(set(verdicts))} n {len(verdicts)}")
    check("4. never lost, no matter how many partial looks: the status is not lost", o.status != "lost", f"status {o.status} after {len(verdicts)} looks")
    check("4b. the partial looks were of both kinds (the arm blocked some, the hole the others)",
          sum(1 for r in src.looks.results if r["blocked_by_arm"]) == N_LOOKS // 2 and sum(1 for r in src.looks.results if not r["zone_with_depth"]) == N_LOOKS // 2,
          f"blocked {sum(1 for r in src.looks.results if r['blocked_by_arm'])} zone without depth {sum(1 for r in src.looks.results if not r['zone_with_depth'])}")

    scene.paint = []
    run(src, world, 6.0, 7.0)
    check("5. when the arm leaves the beaker is seen on its spot again: still there, not lost, not moved, estimate where it was",
          o.status != "lost" and o.moved_flag is None and float(np.linalg.norm(o.estimate - est_before)) < 0.02, f"status {o.status} flag {o.moved_flag} estimate {np.round(o.estimate, 4)}")
    check("6. the orchestrator's lost rule has no label to skip: no lost labels", src.lost_labels() == [], f"lost {src.lost_labels()}")
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
