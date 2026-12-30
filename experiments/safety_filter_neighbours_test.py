"""Safety filter: uncertain neighbours of a pick or place (M1074, M1078, David Dec 28). No simulation stepping.

During a pick or place (the window of the surface exemption, row M1068), an ESTIMATED object (position_sd_m > 0) that is not the target and not a
surface of its support stack is an uncertain neighbour for the hand that does the step. The wrist (link7), palm, fingers and held object of that
hand are EXEMPT from it (touch.py, row M1078): no margin, no stop by the braking layer and no push by the push solver. Inside the neighbour's
zone (base + MARGIN_SD_FACTOR x sd) they are only speed-limited to the surface-exemption zone speed (surface_exemption.py, unchanged).
Every other part of the arm (forearm, elbow, upper arm, the other hand) keeps base + MARGIN_SD_FACTOR x sd. The rule is switched by
SAFETY_FILTER_PLUGIN_CFG "uncertain_neighbours" (default on); with it off the Dec 20 margin rule applies to every estimated object.

Checks: the pair rules with and without the neighbour arm (touch.py), the surface exemption's neighbour latch (surface_exemption.py), its speed
limit inside the zone, the switch, and that the target and the destination are not neighbours. (The cache keys are not checked here.)
Run: python experiments/safety_filter_neighbours_test.py   (exit 0 = pass)"""
import dataclasses
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model  # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState  # noqa: E402
from src.safety_filter.surface_exemption import SurfaceExemption  # noqa: E402
from src.safety_filter.touch import Exempt, Rule, as_placed, gap_between, pair_rule, shape_of  # noqa: E402
from src.safety_filter.world import catalog_object  # noqa: E402

fails = []
SD = 0.02            # m: the position sd of the estimated beaker in these checks (20 mm)
BASE = cfg.MARGINS["arm_world_m"]
ZONE_SD = cfg.MARGIN_SD_FACTOR * SD


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info and not ok else ""))
    if not ok:
        fails.append(name)


rs = RobotShapes(load_robot_only_model(), ROOT / "data" / "safety_filter" / "robot_shapes.json")
st = RobotState(pedestal_m=0.155, q_left=(0.394, -0.257, 0.271, 2.201, -0.065, 0.477, 0.227), q_right=(-0.394, 0.257, -0.271, 2.201, 0.065, -0.477, -0.227))
placed = rs.place(st)
palm = next(p for p in placed if p.part == "palm" and p.arm == "left")
palm_r = next(p for p in placed if p.part == "palm" and p.arm == "right")
link7 = next(p for p in placed if p.part == "link7" and p.arm == "left")
finger = next(p for p in placed if p.part == "finger" and p.arm == "left")
forearm = next(p for p in placed if p.part == "link5" and p.arm == "left")     # a part NOT in SURFACE_EXEMPT_PARTS: keeps base + 3 sd
EYE = np.eye(3)


def beaker_at_gap(shape, gap, sd):
    """A beaker (catalog cylinder, position_sd_m = sd) whose surface is `gap` m from the shape (bisection along +x)."""
    base = np.asarray(shape.centre, float) if shape.kind != "capsule" else (shape.a + shape.b) / 2
    mk = lambda t: catalog_object("beaker", base + np.array([t, 0.0, 0.0]), position_sd_m=sd)  # noqa: E731
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if gap_between(shape, as_placed(mk(mid)))[0] < gap:
            lo = mid
        else:
            hi = mid
    return mk((lo + hi) / 2)


beaker_plain = beaker_at_gap(palm, 0.03, SD)                                              # 3 cm from the left palm, sd 20 mm
beaker_nb = dataclasses.replace(beaker_plain, neighbour_arms=frozenset({"left"}))         # the same object, a neighbour of the left hand
beaker_none = dataclasses.replace(beaker_plain, neighbour_arms=frozenset())               # the same object, not a neighbour
w_nb = as_placed(beaker_nb)
w_none = as_placed(beaker_none)

# ---- (a)-(b) with the left hand as a neighbour: wrist, palm, fingers and held object are exempt (M1078: no margin, no stop, no push) ----
r_palm = pair_rule(palm, w_nb)
check("(a) neighbour: left palm vs beaker is exempt (no margin, no stop, no push)",
      isinstance(r_palm, Exempt), str(r_palm))
r_l7 = pair_rule(link7, w_nb)
check("(b) neighbour: left link7 (wrist) vs beaker is exempt (no margin, no stop, no push)",
      isinstance(r_l7, Exempt), str(r_l7))
r_fi = pair_rule(finger, w_nb)
check("(b) neighbour: left finger vs beaker is exempt (no margin, no stop, no push)",
      isinstance(r_fi, Exempt), str(r_fi))
palm_c = (palm.a + palm.b) / 2 if palm.kind == "capsule" else np.asarray(palm.centre, float)
held = shape_of("left_held_probe", "capsule", (0.02, 0.05), tuple(palm_c + np.array([0.0, 0.0, 0.2])), EYE, "left", "held")
r_held = pair_rule(held, w_nb)
check("(b) neighbour: left held object vs beaker is exempt (no margin, no stop, no push)",
      isinstance(r_held, Exempt), str(r_held))

# ---- (c) no neighbour arm: the Dec 20 rule (base + 3 sd) and the finger stays exempt -----------------------------------------
r_palm0 = pair_rule(palm, w_none)
check("(c) not a neighbour: left palm vs beaker has margin arm_world_m + 3 x 20 mm",
      isinstance(r_palm0, Rule) and abs(r_palm0.margin - (BASE + ZONE_SD)) < 1e-12, str(r_palm0))
check("(c) not a neighbour: left finger vs beaker stays Exempt (fingers are never checked against the world)",
      isinstance(pair_rule(finger, w_none), Exempt))

# ---- (d) the other hand and the forearm keep base + 3 sd ---------------------------------------------------------------------
r_palm_r = pair_rule(palm_r, w_nb)
check("(d) neighbour of the LEFT hand: the RIGHT palm still has margin arm_world_m + 3 x 20 mm",
      isinstance(r_palm_r, Rule) and abs(r_palm_r.margin - (BASE + ZONE_SD)) < 1e-12, str(r_palm_r))
r_fa = pair_rule(forearm, w_nb)
check("(d) neighbour of the left hand: the left forearm (not an exempt part) still has margin arm_world_m + 3 x 20 mm",
      isinstance(r_fa, Rule) and abs(r_fa.margin - (BASE + ZONE_SD)) < 1e-12, str(r_fa))

# ---- (e) the surface exemption's neighbour latch -----------------------------------------------------------------------------
def neighbour_arms_after(ex, context):
    out = ex.update(0.0, context, [beaker_plain], placed, {})
    return next(o for o in out if o.id == "beaker").neighbour_arms


CUP_PICK = {"left": {"object": "cup", "primitive": "pick", "destination": None}}
ex_on = SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True)     # no world-model entry: the stack is empty, so no surface is exempt
got_on = neighbour_arms_after(ex_on, CUP_PICK)
check("(e) pick of cup: the estimated beaker is a neighbour of the left hand", got_on == frozenset({"left"}), str(got_on))
check("(e) the neighbour latch is in the report as on (neighbour_rule)", ex_on.report()["neighbour_rule"] is True)
check("(e) the smallest gap of the neighbour is recorded under 'neighbour:beaker'",
      ("left", "neighbour:beaker", "palm") in ex_on.stats and abs(ex_on.stats[("left", "neighbour:beaker", "palm")] - 0.03) < 1e-4,
      str(ex_on.stats))
got_none = neighbour_arms_after(SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True), {})
check("(e) no pick or place (empty context): the beaker is not a neighbour", got_none == frozenset(), str(got_none))
got_self = neighbour_arms_after(SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True),
                                {"left": {"object": "beaker", "primitive": "pick", "destination": None}})
check("(e) the beaker is the target of the pick: it is not a neighbour", got_self == frozenset(), str(got_self))
ex_dest = SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True)
out_dest = ex_dest.update(0.0, {"left": {"object": "cup", "primitive": "place", "destination": "beaker"}}, [beaker_plain], placed, {})
got_dest = next(o for o in out_dest if o.id == "beaker")
check("(e) the beaker is the destination of the place: it is the exempt surface (surface_exempt_arms), not a neighbour",
      got_dest.surface_exempt_arms == frozenset({"left"}) and got_dest.neighbour_arms == frozenset(), f"{got_dest.surface_exempt_arms} {got_dest.neighbour_arms}")
got_off = neighbour_arms_after(SurfaceExemption(lambda eid: None, speed_m_s=0.04), CUP_PICK)
check("(e) switch off (neighbours=False): the beaker is not a neighbour during the same pick", got_off == frozenset(), str(got_off))

# ---- (f) the speed limit inside the neighbour's zone (base + 3 sd = 7 cm for a 20 mm sd) ----------------------------------------
ex_in = SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True)
ex_in.update(0.0, CUP_PICK, [beaker_plain], placed, {})
check("(f) inside the zone (palm 3 cm from a beaker of sd 20 mm): the left limit is 0.04 m/s", ex_in.limit[0] == 0.04, str(ex_in.limit))
check("(f) inside the zone: the right arm has no limit (inf)", bool(np.isinf(ex_in.limit[1])), str(ex_in.limit))
beaker_far = beaker_at_gap(palm, 0.5, SD)
ex_far = SurfaceExemption(lambda eid: None, speed_m_s=0.04, neighbours=True)
ex_far.update(0.0, CUP_PICK, [beaker_far], placed, {})
check("(f) far away (50 cm): the neighbour is latched but the left limit is inf", np.isinf(ex_far.limit[0]) and "beaker" in ex_far.nlatch["left"],
      str(ex_far.limit))

# ---- (g) the left wrist: exempt from the left hand's neighbour, but base + 3 sd from the same object without the neighbour arm ------
r_l7_plain = pair_rule(link7, w_none)
check("(g) left link7 (wrist): exempt from the neighbour beaker, and a Rule with margin arm_world_m + 3 x 20 mm from the plain beaker",
      isinstance(pair_rule(link7, w_nb), Exempt) and isinstance(r_l7_plain, Rule) and abs(r_l7_plain.margin - (BASE + ZONE_SD)) < 1e-12,
      f"neighbour: {pair_rule(link7, w_nb)}  plain: {r_l7_plain}")

print(f"{'all checks passed' if not fails else str(len(fails)) + ' FAILED'}")
sys.exit(1 if fails else 0)
