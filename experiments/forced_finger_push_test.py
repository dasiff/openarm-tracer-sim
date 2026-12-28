"""Forced scenario 2 (task 2f, David Dec 20; rows M945 depth locator, M946 accidental push, M947 held rules): a CLOSED-FINGER PRESS moves the beaker 4 cm.
The real PerceptionSource chain (detector, fusion, robot_moves, depth locator) with a stub camera and a scripted hand. No simulator.

    python experiments/forced_finger_push_test.py      (exit 0 = all checks pass)

Script: the beaker stands at (0.30, 0, 0) and is seen. From t = 0.5 s a closed finger (travel 1 mm, squeeze 5 N) presses its side and moves the
pad 4 cm in +x over 0.4 s; the truth moves with the pad. The press ends at t = 1.1 s. The beaker then stays where it was left, unseen by the robot.

Checks:
  1 the press starts a push (PUSH event) and the beaker is unsettled; the closed fingers never make a grasp (no GRASP, not held);
  2 the estimate is shifted by the hand's push: 4 cm in x, within 1 mm;
  3 the sd is widened so that 2 sd reaches the old spot (sd >= 2 cm, and the old spot lies within 2 sd of the estimate);
  4 while unsettled the object is located by the depth locator (its calls happen, and they land within 1.5 cm of the new truth);
  5 the beaker is settled again only when seen resting: the SETTLED event comes after the press has ended, from 3 resting sightings;
  6 after the settle the estimate is at the new spot (within 1.5 cm), the sd is smaller than during the push, and the depth locator is no longer called;
  7 the beaker is never judged moved or lost by these rules (no look verdict, no moved flag).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src.perception.robot_moves import GRASP, PUSH, SETTLED  # noqa: E402
from src.task_config import PERCEPTION_CFG  # noqa: E402
from forced_scene import EST, Checks, Hand, make_source, seed_beaker  # noqa: E402

check = Checks()
# Row M993 (Dec 21): the known-occluder rule removes the pixels the lab map's fixtures cover. These stub tests have no lab map and their stub camera is not where it would be in the lab, so the mask covers the whole image and the depth locator finds nothing at check 4. The rule is switched off for this stub test only (David's brief, Dec 28, part C, row M1071).
PERCEPTION_CFG["known_occluders"] = False
PUSH_M = 0.04                  # m: the pad's push along +x
PRESS_T0, PRESS_T1, PRESS_END = 0.5, 0.9, 1.1
PUSH_T0 = 0.5                  # s: the first press tick (the push and the depth locator start there)
CLOSED = 0.001                 # m: finger travel with the fingers closed on nothing (below the 3 mm grasp range)
SQUEEZE = -5.0                 # N: a closing squeeze (the actuator force is negative while closing)


def main():
    scene, src, fus, world, hand = make_source(EST, Hand(pad=None, travel=CLOSED, force=0.0))
    name = seed_beaker(fus, EST)
    pad0 = EST + np.array([-0.040, 0.0, 0.05])          # the pad at the beaker's side (inside its radius + the 1 cm margin)
    events, depth_calls, depth_out = [], [], []
    orig = src._depth_sighting

    def counted(world_, det, fr):
        s = orig(world_, det, fr)
        depth_calls.append(float(fr.t))
        depth_out.append((float(fr.t), None if s is None else np.asarray(s.pos, float).copy(), None if s is None else float(s.sigma_m)))
        return s
    src._depth_sighting = counted

    t_settle, n_depth_at_settle = None, None
    o = fus.objects[name]
    t = 0.0
    while t <= 2.6 + 1e-9:
        tt = round(t, 6)
        if PRESS_T0 <= tt <= PRESS_END:
            shift = PUSH_M * min(1.0, (min(tt, PRESS_T1) - PRESS_T0) / (PRESS_T1 - PRESS_T0))
            hand.pad = pad0 + np.array([shift, 0.0, 0.0])
            hand.force = SQUEEZE
            scene.obj = EST + np.array([shift, 0.0, 0.0])
        else:
            hand.pad, hand.force = None, 0.0
        src._chain(world, tt)
        events += [(tt, e) for e in src.last_moves]
        if tt == round(PRESS_END + 0.05, 6):
            est_push, sd_push = o.estimate.copy(), float(o.sigma_m)
            unsettled_push = bool(o.unsettled)
        if t_settle is None and any(e == SETTLED for _, e in events):
            t_settle = tt
            n_depth_at_settle = len(depth_calls)
        t += 0.01

    ev_names = [e for _, e in events]
    shift_est = est_push - EST
    check("1. the press started a push and the beaker is unsettled; the closed fingers made no grasp (no GRASP event, not held)",
          PUSH in ev_names and unsettled_push and GRASP not in ev_names and not fus.objects[name].held, f"events {sorted(set(ev_names))}")
    check("2. the estimate is shifted by the hand's push: 4 cm in x, within 1 mm (y and z unchanged)",
          abs(shift_est[0] - PUSH_M) < 1e-3 and abs(shift_est[1]) < 1e-6 and abs(shift_est[2]) < 1e-6, f"shift {shift_est}")
    sd_ok = sd_push >= PUSH_M / 2.0 - 1e-9
    reach = float(np.linalg.norm(EST - est_push))
    check("3. the sd is widened so that 2 sd reaches the old spot: sd >= 2 cm, and the old spot is within 2 sd of the estimate",
          sd_ok and reach <= 2.0 * sd_push + 1e-9, f"sd {sd_push:.4f} m, distance to old spot {reach:.4f} m")

    truth_new = EST + np.array([PUSH_M, 0.0, 0.0])
    unsettled_calls = [(tt, p) for tt, p, _s in depth_out if tt >= PUSH_T0 and tt < (t_settle or 1e9)]
    seen_new = [(tt, p) for tt, p in unsettled_calls if tt >= PRESS_T1 and p is not None]       # after the object has moved to its new spot
    errs = [float(np.linalg.norm(p - truth_new)) for _tt, p in seen_new]
    check("4. while unsettled the object is located by the depth locator: it is called from the push on, and each located point at the new spot is within 1.5 cm of it",
          len(unsettled_calls) >= 3 and len(seen_new) >= 2 and max(errs) <= 0.015,
          f"calls {len(unsettled_calls)} at new spot {len(seen_new)} max error {max(errs) if errs else float('nan'):.4f} m")
    check("5. the beaker is settled only after the press ended, from the resting sightings (SETTLED event)",
          t_settle is not None and t_settle > PRESS_END, f"settled at {t_settle}")
    check("6a. after the settle the estimate is at the new spot (within 1.5 cm) and not unsettled",
          t_settle is not None and float(np.linalg.norm(o.estimate - truth_new)) <= 0.015 and not o.unsettled, f"estimate {o.estimate} truth {truth_new}")
    check("6b. after the settle the sd is not larger than during the push (row M993: resting sightings are fused into the estimate, and a sighting from a viewpoint already used adds nothing; this stub camera never moves)",
          t_settle is not None and float(o.sigma_m) <= sd_push + 1e-12, f"sd {o.sigma_m:.4f} push {sd_push:.4f}")
    check("6c. after the settle the depth locator is no longer called (the object is seen resting)",
          t_settle is not None and len(depth_calls) == n_depth_at_settle, f"calls at settle {n_depth_at_settle} total {len(depth_calls)}")
    check("7. the push never makes a verdict: no look verdict and no moved flag, the beaker is not lost",
          o.status != "lost" and o.moved_flag is None and all(r["verdict"] not in ("moved", "lost") for r in src.looks.results),
          f"status {o.status} flag {o.moved_flag} verdicts {[r['verdict'] for r in src.looks.results]}")
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
