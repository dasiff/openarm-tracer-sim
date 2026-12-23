"""Jump-through guard landing push (M955, PROVISIONAL): a step shortened by the guard (SF-46) lands a held part at gap about 0 against a
zero-margin surface; the residual shortfall is under stop_m and used to be dropped, so the next tick held the arm (SHORTEN_ZERO) for
about 340 ticks in closed-loop seed 3 (this test's scene is a synthetic stand-in for it, not the seed 3 scene). Switch: RESOLVER["guard_landing_push"] (True = the first sweep after a guard shortening pushes every
pair with a shortfall above 0).

Pure check (no MuJoCo, no scene file): the real left arm of the robot-only model (fixtures of the resolver tests), ONE joint moving
(joint 3 by the clipped command of 3.33 mrad per tick; the other joints stay where they are), a synthetic held capsule hanging below
the left palm, and a synthetic allowed-contact plate (zero margin, HELD_SURFACE_MARGIN_M) whose top is set so the capsule touches it at
the contact pose. The source keeps commanding past the contact.

Cases:
  A  switch False (the old rule): the guard shortens the step at the contact, the residual is dropped, and the tick holds (SHORTEN_ZERO)
     for the rest of the run (361 of the 400 ticks of this test).
  B  switch True (default): the same scene never holds for more than 3 ticks in a row (in fact it never holds), and the gap never goes
     below the margin by more than the existing tolerance (stop_m).
  C  switch True, a second scene (the held capsule 9 cm below the palm, otherwise the same): the same two checks.
  D  switch True, the moving approach at the start is unchanged: the first 20 ticks (before any contact) are the same as with switch False.

Run: source .venv/bin/activate; python experiments/safety_filter_guard_landing_test.py   (exit 0 = all pass).
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT))
from safety_filter_resolver_fixtures import HOME, new_resolver, state_of  # noqa: E402

from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.resolver import HOLD  # noqa: E402
from src.safety_filter.shapes import RobotState  # noqa: E402
from src.safety_filter.touch import gap_between, shape_of  # noqa: E402
from src.safety_filter.world import WorldObject  # noqa: E402

fails = []


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info and not ok else ""))
    if not ok:
        fails.append(name)


BASE = RobotState()
CLIP = 3.33e-3                                          # rad per tick: the clipped source command (the step the arm can take per tick)
JOINT = 3                                               # the one moving joint (left arm, index 3)
CONTACT_TRAVEL = -0.1                                   # rad: the held part touches the plate at this travel of the joint
TARGET_TRAVEL = -0.4                                    # rad: the source keeps commanding past the contact
TICKS = 400
PLATE_HALF = 0.03                                       # m: half width of the plate (a 6 cm square under the held part only). A wider plate lets the palm press it too, and then the wrist reaches its joint limit (a JOINT_LIMITS hold, a different check; see the report)
MARGIN = cfg.HELD_SURFACE_MARGIN_M                      # m: the zero margin of a held part against an allowed-contact surface
TOL = cfg.RESOLVER["stop_m"]                            # m: the existing tolerance below the margin (the shape re-check's pass line)

check("setup: the held-surface margin is zero (the case the deadlock came from)", MARGIN == 0.0, f"margin {MARGIN}")
check("setup: the switch exists and defaults to True", cfg.RESOLVER.get("guard_landing_push") is True)
check("setup: the clipped command is 3.33 mrad per tick", abs(CLIP - 3.33e-3) < 1e-12)


class HeldCapsule:
    """A held part with the interface of touch.HeldTracker (placed(side, hand_pos, hand_rot)): a capsule hanging at offset_world from the hand."""

    def __init__(self, offset_world):
        self.offset_world = np.asarray(offset_world, float)
        self.held = {}

    def placed(self, side, hand_pos, hand_rot):
        if side != "left":
            return None
        return shape_of("left_held", "capsule", (0.02, 0.03), np.asarray(hand_pos, float) + self.offset_world, np.eye(3), "left", "held",
                        body="openarm_left_link7")


def plate_shape(top, cxy):
    return shape_of("plate", "box", (PLATE_HALF, PLATE_HALF, 0.01), (cxy[0], cxy[1], top - 0.01), np.eye(3), "world", "world", allowed_contact=True)


def held_gap(res, held, q, top, cxy):
    """Exact gap of the held part to the plate at the joint angles q (the same pair the filter measures)."""
    p, r = res.kin.hand_pose(state_of(q), "left")
    return float(gap_between(held.placed("left", p, r), plate_shape(top, cxy))[0])


def scene(res, off_z):
    """The held capsule and the plate: the plate's top is set (bisection) so the capsule touches it at the contact pose."""
    p, _ = res.kin.hand_pose(state_of(HOME), "left")
    offset = np.array([0.0, 0.0, off_z])
    held = HeldCapsule(offset)
    cxy = (p + offset)[:2]
    qc = HOME.copy()
    qc[0, JOINT] += CONTACT_TRAVEL
    lo, hi = -0.5, 1.2
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if held_gap(res, held, qc, mid, cxy) > 0:
            lo = mid
        else:
            hi = mid
    top = 0.5 * (lo + hi)
    plate = WorldObject(id="plate", shape="box", size=(PLATE_HALF, PLATE_HALF, 0.01), centre=(cxy[0], cxy[1], top - 0.01), rot=tuple(np.eye(3).ravel()),
                        allowed_contact=True)
    return held, plate, top, cxy


def run(flag, off_z, ticks=TICKS):
    """The source keeps commanding TARGET_TRAVEL at CLIP per tick; the sent command is the next 'last'. Returns the statuses, the gaps
    at each sent pose (exact, the held part to the plate), the number of ticks held in a row (longest run), and the joint values."""
    res = new_resolver()
    held, plate, top, cxy = scene(res, off_z)
    old = cfg.RESOLVER["guard_landing_push"]
    cfg.RESOLVER["guard_landing_push"] = flag
    try:
        last = np.array(HOME, float)
        target = last.copy()
        target[0, JOINT] += TARGET_TRAVEL
        statuses, gaps, joints = [], [], []
        longest = run_len = 0
        for _ in range(ticks):
            raw = last.copy()
            raw[0, JOINT] = last[0, JOINT] + np.clip(target[0, JOINT] - last[0, JOINT], -CLIP, CLIP)
            out, st = res.step(raw, last, BASE, world_objects=[plate], held=held)
            statuses.append((st.status, st.hold_reason))
            run_len = run_len + 1 if st.status == HOLD else 0
            longest = max(longest, run_len)
            last = np.asarray(out, float)
            gaps.append(held_gap(res, held, last, top, cxy))
            joints.append(float(last[0, JOINT]))
    finally:
        cfg.RESOLVER["guard_landing_push"] = old
    holds = [h for s, h in statuses if s == HOLD]
    return statuses, gaps, longest, holds, joints


# ---- case A: the old rule holds at the contact ----
stA, gapA, longA, holdA, _ = run(False, -0.06)
check("A switch False: the arm holds with SHORTEN_ZERO at the contact (the deadlock is reproduced)",
      len(holdA) > 0 and all(h == "SHORTEN_ZERO" for h in holdA), f"hold ticks {len(holdA)}, reasons {sorted(set(holdA))}")
check("A switch False: the hold lasts for most of the run", longA >= 200, f"longest hold run {longA} ticks")

# ---- case B: the landing push never holds and keeps the margin tolerance ----
stB, gapB, longB, holdB, _ = run(True, -0.06)
check("B switch True: the arm never holds for more than 3 ticks in a row", longB <= 3, f"longest hold run {longB} ticks")
check("B switch True: the gap never goes below the margin by more than the existing tolerance (stop_m)",
      min(gapB) >= MARGIN - TOL, f"min gap {min(gapB) * 1e3:.4f} mm, margin {MARGIN * 1e3:.2f} mm, tolerance {TOL * 1e3:.2f} mm")
check("B switch True: the landing push is used (KONG_PUSH ticks at the contact)",
      sum(1 for s, _ in stB if s == "KONG_PUSH") > 0, f"KONG_PUSH ticks {sum(1 for s, _ in stB if s == 'KONG_PUSH')}")

# ---- case C: a second geometry, the same two checks ----
stC, gapC, longC, holdC, _ = run(True, -0.09)
check("C switch True (other geometry, capsule 9 cm below the palm): never holds for more than 3 ticks", longC <= 3, f"longest hold run {longC} ticks")
check("C switch True (other geometry): the gap stays above the margin less the tolerance", min(gapC) >= MARGIN - TOL, f"min gap {min(gapC) * 1e3:.4f} mm")

# ---- case D: before the contact the switch changes nothing ----
stD0, gapD0, _, _, jD0 = run(False, -0.06, ticks=20)
stD1, gapD1, _, _, jD1 = run(True, -0.06, ticks=20)
check("D before any contact (first 20 ticks) the statuses and joint values are the same with the switch on and off",
      stD0 == stD1 and np.allclose(jD0, jD1, atol=1e-12), f"statuses equal {stD0 == stD1}")

print(f"{len(fails)} failed" if fails else "ALL PASS")
sys.exit(1 if fails else 0)
