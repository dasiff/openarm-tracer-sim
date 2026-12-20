"""Braking rest latch (M954, PROVISIONAL): an arm at rest with a little room to a pair (room above 0, below the tick cushion) must not latch
the stop forever. Pure synthetic check (no MuJoCo, no scene): the left arm's tool point moves 0.5 m per rad of joint 0, one fixed obstacle.

Cases:
  A  switch False (the old behaviour): the arm at rest with room 1.0 mm (cushion 1.33 mm) latches the stop and stays at rest.
  B  switch True (default): the same arm, the same source command, creeps forward into the room; it never enters the margin.
  C  switch True, moving approach: an arm moving toward the obstacle at 0.15 m/s still stops before the margin.
Run: python experiments/safety_filter_braking_rest_latch_test.py   (exit 0 = all pass).
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.braking import BrakingLayer, stop_gap  # noqa: E402

fails = []


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info and not ok else ""))
    if not ok:
        fails.append(name)


D = cfg.derived()
DT = D["tick_dt_s"]
CUSH = D["tick_cushion_m"]
MARGIN = cfg.MARGINS["arm_world_m"]
SG = stop_gap(MARGIN, None)
ROOM_REST = 0.001                                       # m: the room of the failing case (1.0 mm, below the 1.33 mm cushion)
check("setup: the rest room is above 0 and below the tick cushion", 0.0 < ROOM_REST < CUSH, f"cushion {CUSH:.5f}")
check("config: the switch exists and defaults to True", bool(cfg.BRAKING.get("rest_no_cushion", False)) is True)


def tool_lin(q, state):
    q = np.asarray(q, float)
    out = np.zeros((2, 3))
    out[:, 0] = 0.5 * q[:, 0]
    return out


def wall(gap0, ida="left_palm_2", idb="bench_top"):
    """The obstacle is fixed in space: at joint 0 = 0 the gap is gap0; moving the joint toward it lowers the gap by 0.5 m per rad."""
    def fn(q, state):
        x = 0.5 * float(np.asarray(q, float)[0, 0])
        pa = np.array([x, 0.0, 0.0])
        return [[(gap0 - x, MARGIN, None, ida, idb, np.array([1.0, 0.0, 0.0]), pa, stop_gap(MARGIN, None))], None]
    return fn


def run(switch, gap0, v0, target_rad, ticks, prev_v=None):
    """Feeds the layer one tick at a time: the source keeps commanding joint 0 = target_rad; the sent command is the next 'last'.
    Returns (min gap over the run, final joint 0 (rad), final brake flag, final room, list of the gaps)."""
    tun = dict(cfg.BRAKING, rest_no_cushion=switch)
    lay = BrakingLayer(tool_lin, tun=tun)
    lay.v[0] = v0
    lay.a[0] = 0.0
    if v0 > 0:
        lay._prev_pa[(0, "left_palm_2", "bench_top")] = np.array([-v0 * DT, 0.0, 0.0])
    fn = wall(gap0)
    last = np.zeros((2, 7))
    raw = last.copy()
    raw[0, 0] = target_rad
    gaps = []
    for _ in range(ticks):
        out, info = lay.process(last, raw, None, fn)
        last = np.asarray(out, float)
        gaps.append(gap0 - 0.5 * last[0, 0])
    final_gap = gaps[-1]
    return min(gaps), float(last[0, 0]), bool(lay._braking[0]), final_gap - SG, gaps


# ---- case A: the old behaviour latches and freezes ----
minA, xA, brA, roomA, _ = run(False, SG + ROOM_REST, 0.0, 0.5, 600)
check("A switch False: the arm at rest with 1.0 mm room stays stopped (no creep)", abs(xA) < 1e-9, f"joint0 {xA:.3e} rad")
check("A switch False: the stop stays latched at the end (the freeze)", brA)
check("A switch False: the room is still 1.0 mm", abs(roomA - ROOM_REST) < 1e-9, f"room {roomA:.6f}")

# ---- case B: the new behaviour creeps into the room and never enters the margin ----
minB, xB, brB, roomB, gapsB = run(True, SG + ROOM_REST, 0.0, 0.5, 600)
check("B switch True: the arm moves forward from rest (creeps into the room)", xB > 1e-4, f"joint0 {xB:.6f} rad, room {roomB*1e3:.4f} mm")
check("B switch True: the gap never goes below the margin (no entry into the margin)", minB >= MARGIN - 1e-12, f"min gap {minB*1e3:.4f} mm, margin {MARGIN*1e3:.1f} mm")
check("B switch True: the creep ends at the stop target (room within 0.2 mm of 0; the last pulse overshoots it by a fraction of a mm)",
      abs(roomB) < 2e-4, f"room {roomB*1e3:.4f} mm")

# ---- case C: a moving approach still stops before the margin ----
V_APP = 0.15
minC, xC, brC, roomC, gapsC = run(True, SG + 0.10, V_APP, 0.5, 900, prev_v=V_APP)
check("C moving approach at 0.15 m/s from 10 cm room stops before the margin (switch True)", minC >= MARGIN - 1e-12,
      f"min gap {minC*1e3:.3f} mm, margin {MARGIN*1e3:.1f} mm")
check("C the moving approach stops (the gap is still over the last 100 ticks)", max(gapsC[-100:]) - min(gapsC[-100:]) < 1e-9)
minCF, _, _, _, gapsCF = run(False, SG + 0.10, V_APP, 0.5, 900, prev_v=V_APP)
check("C the moving approach is unchanged by the switch (same gap series with switch False)", np.allclose(gapsC, gapsCF, atol=1e-12))

print(f"{len(fails)} failed" if fails else "ALL PASS")
sys.exit(1 if fails else 0)
