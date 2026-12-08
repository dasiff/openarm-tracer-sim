"""Safety filter with the torso camera's bracket and pan-tilt head (camera-head task, DECIDED by David 2026-12-07; PROVISIONAL, sim only).

The bracket and the head are robot body for the filter (common shapes, margin config robot_robot_m = 3 cm, M288), at their working pose.
An arm commanded into the bracket or the head is stopped short of them.

    python experiments/camera_head_filter_test.py     (exit 0 = pass; no simulation stepping: the robot-only model, the shapes and the resolver)

a. the bracket and head shapes are in the filter's shapes file;
b. the right hand is found at a reachable pose inside a bracket or head shape (the raw command intrudes: smallest gap < 0);
c. a command that goes from home to that pose, over 300 ticks, is stopped: it never gets closer to the bracket and head than the margin
   (robot_robot_m, less 3 mm for the step's quantisation), and the filter acts (a tick is not PASS);
d. the pair that stops it involves a bracket or head shape.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from safety_filter_resolver_fixtures import HOME, ik, model_and_shapes, new_resolver, state_of  # noqa: E402

from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.touch import gap_between  # noqa: E402

ARM = "right"
TICKS = 300          # the command goes from home to the target over this many ticks (2 s at 150 Hz)
SLACK = 0.003        # m: the step's quantisation allowed on the margin
NEEDED = {"head_bracket_plate", "head_bracket_upright", "head_pan_servo", "head_pan_yoke", "head_tilt_servo"}
fails = []


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info and not ok else ""))
    if not ok:
        fails.append(name)


def arm_vs_head(placed):
    """The smallest gap (m) between the arm's shapes and the bracket and head shapes, and the pair."""
    best = (9.0, None)
    head = [p for p in placed if p.id.startswith("head_")]
    for a in (p for p in placed if p.arm == ARM):
        for b in head:
            g = float(gap_between(a, b)[0])
            if g < best[0]:
                best = (g, (a.id, b.id))
    return best


def main():
    res = new_resolver()
    _, sh = model_and_shapes()
    placed = sh.place(state_of(HOME))
    ids = {p.id for p in placed}
    check("a the bracket and head shapes are in the filter's shapes file", NEEDED <= ids, f"missing {sorted(NEEDED - ids)}")

    rot = res.kin.hand_pose(state_of(HOME), ARM)[1]
    chosen = None
    for p in placed:
        if not p.id.startswith("head_") or p.centre is None:
            continue
        for off in ([0, 0, 0], [0, 0.02, 0], [0, -0.02, 0], [0, 0, 0.02], [0, 0, -0.02], [-0.02, 0, 0]):
            target = np.asarray(p.centre, float) + np.array(off, float)
            q = ik(res, HOME, ARM, target, rot, iters=60)
            g, pair = arm_vs_head(sh.place(state_of(q)))
            if g < 0.0 and pair is not None:
                chosen = (p.id, target, q, g, pair)
                break
        if chosen is not None:
            break
    if chosen is None:
        check("b the right hand reaches a pose inside a bracket or head shape", False, "no reachable pose found")
        print("FILTER TEST FAIL", fails)
        sys.exit(1)
    name, target, q_raw, g_raw, pair_raw = chosen
    check("b the right hand reaches a pose inside a bracket or head shape", True,
          f"target at {name} (raw command: gap {g_raw * 1000:.1f} mm, pair {pair_raw})")

    last = np.array(HOME, float)
    worst = (9.0, None)
    first_act = None
    statuses = []
    for k in range(1, TICKS + 1):
        raw = HOME + (np.asarray(q_raw, float) - HOME) * (k / TICKS)
        filtered, st = res.step(raw, last, state_of(last))
        last = np.array(filtered, float)
        g, pair = arm_vs_head(sh.place(state_of(last)))
        if g < worst[0]:
            worst = (g, pair)
        statuses.append(st.status)
        if st.status != "PASS" and first_act is None:
            first_act = (k, st)
    margin = float(cfg.MARGINS["robot_robot_m"])
    need = margin - SLACK
    check("c the arm is stopped: it never gets closer than the margin to the bracket and head", worst[0] >= need,
          f"closest {worst[0] * 1000:.1f} mm ({worst[1]}), margin {margin * 1000:.0f} mm")
    check("c the filter acts (a tick is not PASS)", first_act is not None, f"statuses {sorted(set(statuses))}")
    if first_act is not None:
        k, st = first_act
        check("d the pair that stops it involves a bracket or head shape", st.worst_pair is not None and any(str(x).startswith("head_") for x in st.worst_pair),
              f"tick {k}: {st.status} {st.hold_reason} worst pair {st.worst_pair}")
    print("FILTER TEST", "PASS" if not fails else "FAIL", fails if fails else "")
    sys.exit(0 if not fails else 1)


if __name__ == "__main__":
    main()
