"""Safety filter: the left shoulder against the neck (David 2026-12-11; M547). No physics, the neck ON (it is part of the hardware).

The two real shoulder-neck pairs found overnight on 2026-12-11:
  left_link1_2 (shoulder) against eagle_cam_body_box (the camera box), closing when left joint 1 turns positive from the zombie pose;
  left_link1_3 (shoulder) against head_bracket_plate (the bracket plate), closing when left joint 1 turns negative.
For each pair: a step of left joint 1 of 0.02 rad (one tick, right arm at the zombie pose)
  - while the pair is clear of the robot-robot margin (30 mm): the filter lets the arm move (PASS, output = the raw command);
  - while the pair is closer than the margin and closing: the filter freezes or slows the arm (HOLD, or STEP_SHORTENED with the
    output short of the raw command), the pair named as the worst one, and the output's gap not smaller than the raw command's.
Poses (joint 1 turns from the zombie pose, rad; gaps measured 2026-12-11, scratch sf_explore3):
  camera box: clear 0.00 -> +0.02 (33.9 -> 33.0 mm); inside +0.12 -> +0.14 (28.9 -> 28.2 mm)
  bracket plate: clear -0.40 -> -0.42 (33.7 -> 33.2 mm); inside -0.60 -> -0.62 (28.9 -> 28.4 mm)

Run: python experiments/safety_filter_neck_margin_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from safety_filter_resolver_fixtures import HOME, model_and_shapes, new_resolver, state_of  # noqa: E402

from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.shapes import RobotState  # noqa: E402
from src.safety_filter.touch import gap_between  # noqa: E402

FAILS = []
BASE = RobotState()
STEP = 0.02                      # rad: one tick of left joint 1
MARGIN = cfg.MARGINS["robot_robot_m"]
CASES = [  # pair (shoulder shape, neck shape), joint-1 turn at last (rad), step sign, clear?
    (("left_link1_2", "eagle_cam_body_box"), 0.00, +1, True),
    (("left_link1_2", "eagle_cam_body_box"), 0.12, +1, False),
    (("left_link1_3", "head_bracket_plate"), -0.40, -1, True),
    (("left_link1_3", "head_bracket_plate"), -0.60, -1, False),
]


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def turned(d):
    q = HOME.copy()
    q[0, 0] += d
    return q


def gap(q, pair):
    _, sh = model_and_shapes()
    placed = {s.id: s for s in sh.place(state_of(q))}
    return float(gap_between(placed[pair[0]], placed[pair[1]])[0])


def main():
    _, sh = model_and_shapes()
    ids = {s["id"] for s in sh.specs}
    check("the neck is in the filter's shapes (camera box, bracket plate)", {"eagle_cam_body_box", "head_bracket_plate"} <= ids)
    for pair, d0, sign, clear in CASES:
        last, raw = turned(d0), turned(d0 + sign * STEP)
        g_last, g_raw = gap(last, pair), gap(raw, pair)
        out, st = new_resolver().step(raw.copy(), last.copy(), BASE)
        g_out = gap(out, pair)
        name = f"{pair[0]} vs {pair[1]}, joint 1 {d0:+.2f} -> {d0 + sign * STEP:+.2f} rad"
        detail = (f"(gap last {g_last * 1000:.1f}, raw {g_raw * 1000:.1f}, out {g_out * 1000:.1f} mm; {st.status} {st.hold_reason!r}, "
                  f"fraction {st.fraction:.3f}, worst {st.worst_pair})")
        if clear:
            check(f"clear of the margin: {name}: the setup is clear (gaps over {MARGIN * 1000:.0f} mm)", min(g_last, g_raw) > MARGIN, detail)
            check(f"clear of the margin: {name}: the filter lets the arm move (PASS, output = raw)", st.status == "PASS" and np.array_equal(out, raw), detail)
        else:
            moved = (out[0, 0] - last[0, 0]) / (raw[0, 0] - last[0, 0])
            check(f"inside the margin: {name}: the setup is inside and closing", g_raw < g_last < MARGIN, detail)
            check(f"inside the margin: {name}: the filter freezes or slows the arm (HOLD, or STEP_SHORTENED short of raw)",
                  (st.status == "HOLD" and np.array_equal(out, last)) or (st.status == "STEP_SHORTENED" and 0.0 <= moved < 1.0), f"moved {moved:.3f} of the step {detail}")
            check(f"inside the margin: {name}: that pair is the worst one", st.worst_pair is not None and set(st.worst_pair) == set(pair), detail)
            check(f"inside the margin: {name}: the output's gap is not smaller than the raw command's", g_out >= g_raw - 1e-9, detail)
    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
