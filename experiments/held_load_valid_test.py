"""Test of the held-load validity flag (src/held_load_valid.py, M362 revised 2026-12-01). Exit 0 on pass.

Checks, on synthetic measured joint angles at 150 Hz:
  1. still arm: valid;
  2. fast move (0.5 rad/s on one joint): invalid while it moves;
  3. chatter (+-0.02 rad at 40 Hz, zero net motion): valid (the smoothing cancels it);
  4. a steady slow move at 0.1 rad/s: valid (below the 0.25 rad/s threshold);
  5. the two arms are independent (one fast, one still).
"""
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.held_load_valid import HeldLoadValidity  # noqa: E402
from src.task_config import PICK_PLACE_CFG as P  # noqa: E402

HZ = 150.0


def run(profile, seconds, sides=("left", "right")):
    """profile(t) -> {side: (7,) joint angles}. Returns {side: array of validity per tick}."""
    v = HeldLoadValidity(sides, P["held_load_valid_window_s"], P["held_load_valid_speed_rad_s"], P["held_load_valid_acc_rad_s2"])
    out = {s: [] for s in sides}
    for k in range(int(seconds * HZ)):
        t = k / HZ
        r = v.update(t, profile(t))
        for s in sides:
            out[s].append(r[s])
    return {s: np.array(out[s]) for s in sides}


def still(t):
    q = np.zeros(7)
    return {"left": q.copy(), "right": q.copy()}


def fast(t):
    q = np.zeros(7)
    q[0] = 0.5 * t if t < 1.0 else 0.5                          # 0.5 rad/s for 1 s, then still
    return {"left": q.copy(), "right": np.zeros(7)}


def chatter(t):
    q = np.zeros(7)
    q[2] = 0.02 * math.sin(2 * math.pi * 40 * t)                # 40 Hz, zero net motion
    return {"left": q.copy(), "right": np.zeros(7)}


def slow(t):
    q = np.zeros(7)
    q[1] = 0.1 * t                                              # 0.1 rad/s steady
    return {"left": q.copy(), "right": np.zeros(7)}


def fast_left_only(t):
    q = np.zeros(7)
    q[0] = 0.5 * t
    return {"left": q.copy(), "right": np.zeros(7)}


ok = True


def check(name, cond):
    global ok
    print(("PASS " if cond else "FAIL ") + name)
    ok = ok and bool(cond)


r = run(still, 1.0)
check("still arm is valid on both arms", r["left"].all() and r["right"].all())

r = run(fast, 1.5)
moving = r["left"][int(0.2 * HZ):int(0.9 * HZ)]                  # after the window has filled, while it moves
check("fast move (0.5 rad/s) is invalid while it moves", (~moving).all())
check("fast move: valid again once it stops (after 0.3 s)", r["left"][int(1.3 * HZ):].all())

r = run(chatter, 1.0)
check("chatter with zero net motion stays valid", r["left"][int(0.2 * HZ):].all())

r = run(slow, 1.0)
check("slow steady move (0.1 rad/s) stays valid", r["left"][int(0.2 * HZ):].all())

r = run(fast_left_only, 1.0)
check("the arms are independent: the still right arm stays valid", r["right"].all())
check("the moving left arm is invalid", (~r["left"][int(0.2 * HZ):int(0.9 * HZ)]).all())

print("PASS ALL" if ok else "FAIL")
sys.exit(0 if ok else 1)
