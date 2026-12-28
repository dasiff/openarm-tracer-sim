"""Forced scenario 6 (task 2f, David Dec 20; rows M946, M947, M949): a DROP WHILE HELD, three ways. The real chain (source, robot_moves, fusion, look
routine) with a stub camera and a scripted hand. No simulator.

    python experiments/forced_drop_held_test.py      (exit 0 = all checks pass)

Script for each case: the beaker stands at EST = (0.30, 0, 0). A closed-fingers grasp at pad_on = EST + (0.02, 0, 0.05) (fingers close from 44 mm to
the 36.8 mm beaker width, squeeze 5 N, then stop): the beaker is HELD on grasp evidence. At t = 1.0 s the drop happens:
  pressure    the squeeze falls to 0 (below the 2 N hold level);
  past_width  the fingers close 4 mm past the grasp travel (more than past_width_m = 3 mm);
  slip        the sighting puts the beaker 10 cm away from the hand (its truth moved off the hand; the depth-located base point is the slip check).

Checks, per case, at the tick of the drop:
  1 the beaker was held before the drop (grasp evidence, fusion held flag set);
  2 the drop event has the right reason (drop:pressure, drop:past_width, drop:slip);
  3 not held any more (robot_moves and the fusion);
  4 the estimate is at the pad plus the grasp offset (within 1 mm; rows M996, M1002), not at the sighting;
  5 the sd is widened down to the floor: sd = height above the floor / reach_sd_n (2 sd reaches the floor from the pad height);
  6 the object is unsettled and a look is requested for it: 6a look_needed; 6b the look's reason is the drop; 6c it is the routine's next look;
  7 the drop itself makes no look verdict and changes no status (counted at the drop tick, so the grasp-time look is not the drop's).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src.task_config import PERCEPTION_CFG, ROBOT_MOVES_CFG  # noqa: E402
from forced_scene import EST, Checks, Hand, make_source, seed_beaker  # noqa: E402

check = Checks()
# Row M993 (Dec 21): the known-occluder rule removes the pixels the lab map's fixtures cover. These stub tests have no lab map and their stub camera is not where it would be in the lab, so the mask covers the whole image and the depth locator finds nothing (a held beaker's slip looks never arrive). The rule is switched off for this stub test only (David's brief, Dec 28, part C, row M1071).
PERCEPTION_CFG["known_occluders"] = False
OPEN, GRIP = 0.044, 0.0368          # m: finger travel open, and at the 70 mm beaker's grasp (the 36.8 mm width)
PAD_ON = EST + np.array([0.02, 0.0, 0.05])
GRASP_OFFSET = EST - PAD_ON         # m: where the beaker sits relative to the pad at the grasp (the beaker stands at EST while the pad closes at PAD_ON)
T_CLOSE0, T_CLOSE1, T_DROP, T_END = 0.5, 0.6, 1.0, 1.6
SQUEEZE = -5.0                      # N: a closing squeeze
CASES = ("pressure", "past_width", "slip")
REASON = {"pressure": "drop:pressure", "past_width": "drop:past_width", "slip": "drop:slip"}


def run_case(kind):
    """Runs one case; returns the record taken at the drop tick (and the held flags before it)."""
    hand = Hand(pad=None, travel=OPEN, force=0.0)
    scene, src, fus, world, _ = make_source(EST, hand)
    name = seed_beaker(fus, EST)
    rec = {"name": name, "held_before": None, "drop": None}
    t = 0.0
    while t <= T_END + 1e-9:
        tt = round(t, 6)
        if tt < T_CLOSE0:
            hand.pad, hand.travel, hand.force = None, OPEN, 0.0
            scene.obj = EST.copy()
        elif tt < T_CLOSE1:
            frac = (tt - T_CLOSE0) / (T_CLOSE1 - T_CLOSE0)
            hand.pad, hand.travel, hand.force = PAD_ON.copy(), OPEN - (OPEN - GRIP) * frac, SQUEEZE
            scene.obj = EST.copy()
        elif tt < T_DROP:
            hand.pad, hand.travel, hand.force = PAD_ON.copy(), GRIP, SQUEEZE
            scene.obj = EST.copy()
        else:
            hand.pad = PAD_ON.copy()
            hand.travel, hand.force = GRIP, SQUEEZE
            if kind == "pressure":
                hand.force = 0.0
            elif kind == "past_width":
                hand.travel = GRIP - 0.004
            else:
                scene.obj = EST + np.array([0.10, 0.0, 0.0])    # the sighting puts it 10 cm from the hand
        if abs(tt - (T_DROP - 0.05)) < 1e-9:
            rec["held_before"] = (src.moves.is_held(name), fus.objects[name].held, np.round(fus.objects[name].estimate, 4).tolist())
            rec["n_verdicts_before"] = len(src.looks.results)
        src._chain(world, tt)
        drops = [e for e in src.last_moves if str(e).startswith("drop:")]
        if drops and rec["drop"] is None:
            o = fus.objects[name]
            rec["drop"] = {"event": drops[0], "t": tt, "held": (src.moves.is_held(name), o.held), "estimate": o.estimate.copy(),
                           "sigma": float(o.sigma_m), "unsettled": bool(o.unsettled), "look_needed": bool(o.look_needed),
                           "look_reason": o.look_reason, "next_look": src.looks.next_name(fus, False), "status": o.status,
                           "n_verdicts": len(src.looks.results)}
        t += 0.01
    return rec


def main():
    for kind in CASES:
        print(f"\n{kind}:")
        rec = run_case(kind)
        d = rec["drop"]
        held_before = rec["held_before"]
        check(f"{kind} 1. the beaker was held before the drop (grasp evidence: robot_moves and fusion agree)",
              held_before is not None and held_before[0] is True and held_before[1] is True, f"before {held_before}")
        if d is None:
            check(f"{kind} 2. the drop happened (a drop event)", False, "no drop event in the run")
            continue
        check(f"{kind} 2. the drop event is {REASON[kind]}", d["event"] == REASON[kind], f"event {d['event']} at t={d['t']}")
        check(f"{kind} 3. not held any more (robot_moves and the fusion)", d["held"] == (False, False), f"held {d['held']}")
        check(f"{kind} 4. the estimate is at the pad plus the grasp offset (within 1 mm), not at the camera's sighting (rows M996, M1002)",
              float(np.linalg.norm(d["estimate"] - (PAD_ON + GRASP_OFFSET))) < 1e-3, f"estimate {np.round(d['estimate'], 4)} pad {PAD_ON} grasp offset {GRASP_OFFSET}")
        floor_sd = max(float(ROBOT_MOVES_CFG["slip_sd_m"]), float(PAD_ON[2]) / float(ROBOT_MOVES_CFG["reach_sd_n"]))
        check(f"{kind} 5. the sd is widened down to the floor: sd = height / reach_sd_n (2 sd reaches the floor from the pad height)",
              abs(d["sigma"] - floor_sd) < 1e-9 and 2.0 * d["sigma"] >= PAD_ON[2] - 1e-9, f"sd {d['sigma']:.4f} wanted {floor_sd:.4f}")
        check(f"{kind} 6a. unsettled, and a look is requested (look_needed)", d["unsettled"] and d["look_needed"], f"unsettled {d['unsettled']} look {d['look_needed']}")
        check(f"{kind} 6b. the look's reason is the drop ({REASON[kind]})", d["look_reason"] == REASON[kind],
              f"reason {d['look_reason']!r}: the first trigger since the flag was last cleared (an earlier 'contact' from the grasp is kept)")
        check(f"{kind} 6c. the drop's look is the next look the routine makes (row M971: the drop replaces the kept reason)", d["next_look"] == rec["name"],
              f"next look {d['next_look']}: the routine skips an object whose look reason it already tried")
        check(f"{kind} 7. the drop made no look verdict and no status change", d["n_verdicts"] == rec["n_verdicts_before"] and d["status"] == "confirmed",
              f"verdicts before {rec['n_verdicts_before']} at drop {d['n_verdicts']} status {d['status']}")
    print()
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
