"""Safety filter: margins of ESTIMATED world objects (M941, David 2026-12-20). No simulation stepping.

A world object whose position is estimated (World Entry position_sd_m > 0, the fused sigma) gets its world-pair margins plus
config.MARGIN_SD_FACTOR x that sd (PROVISIONAL, 3). sd 0 (truth source, fixtures) gives the base margin exactly. Also checked: the pairs-examined
search distance includes the extra margin; the plug-in's event fields (link, object, margin, sd, gap) are recorded and saved; the world model
adapter copies the entry's sd.
Run: python experiments/safety_filter_estimated_margin_test.py   (exit 0 = pass)"""
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.safety_filter import config as cfg  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model  # noqa: E402
from src.safety_filter.resolver import FilterStatus, KONG_PUSH, PASS  # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState  # noqa: E402
from src.safety_filter.touch import (Rule, _aabb_arrays, as_placed, evaluate_pairs, gap_between, max_sd_margin, pair_rule, shape_of,  # noqa: E402
                                     wake_dist)
from src.safety_filter.world import WorldModelAdapter, WorldObject, catalog_object  # noqa: E402
from src.safety_filter_plugin import SafetyFilterPlugin  # noqa: E402
from src.world_model import Entry  # noqa: E402

fails = []
SD = 0.0084          # m: the sd of the example (8.4 mm)


def check(name, ok, info=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info and not ok else ""))
    if not ok:
        fails.append(name)


rs = RobotShapes(load_robot_only_model(), ROOT / "data" / "safety_filter" / "robot_shapes.json")
st = RobotState(pedestal_m=0.155, q_left=(0.394, -0.257, 0.271, 2.201, -0.065, 0.477, 0.227), q_right=(-0.394, 0.257, -0.271, 2.201, 0.065, -0.477, -0.227))
placed = rs.place(st)
palm = next(p for p in placed if p.part == "palm" and p.arm == "left")
EYE = tuple(np.eye(3).ravel())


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


def old_rule_values(margin):
    """What the rule was before M941 for a base margin: activation and release (the same formulas as touch._rule)."""
    w = wake_dist()
    return max(margin + cfg.PUSH_START_BEYOND_M, w), max(margin + cfg.PUSH_STOP_BEYOND_M, w)


# ---- config and the formula -------------------------------------------------------------------------------------------------
check("config: MARGIN_SD_FACTOR is 3.0 (PROVISIONAL, M941)", cfg.MARGIN_SD_FACTOR == 3.0)
check("config: the base arm_world margin is still 10 mm", cfg.MARGINS["arm_world_m"] == 0.01)

# ---- an estimated beaker against the palm: the margin is 10 mm + 3 x sd ---------------------------------------------------
truth = beaker_at_gap(palm, 0.04, 0.0)
est = beaker_at_gap(palm, 0.04, SD)
r_truth = pair_rule(palm, as_placed(truth))
r_est = pair_rule(palm, as_placed(est))
check("sd 0 (truth object): palm vs beaker is an arm-world Rule with margin exactly 10 mm",
      isinstance(r_truth, Rule) and r_truth.kind == "arm-world" and r_truth.margin == 0.01 and r_truth.sd_margin_m == 0.0, str(r_truth))
a_old, r_old = old_rule_values(0.01)
check("sd 0: activation and release are the same as before M941",
      abs(r_truth.activation - a_old) < 1e-15 and abs(r_truth.release - r_old) < 1e-15, f"{r_truth.activation} {r_truth.release}")
check("sd 8.4 mm: palm vs beaker margin is 10 + 3 x 8.4 = 35.2 mm",
      isinstance(r_est, Rule) and abs(r_est.margin - 0.0352) < 1e-12 and abs(r_est.sd_margin_m - 0.0252) < 1e-12, str(r_est))
check("sd 8.4 mm: the rule records its sd", isinstance(r_est, Rule) and r_est.position_sd_m == SD)
a_e, r_e = old_rule_values(0.0352)
check("sd 8.4 mm: activation and release follow the new margin",
      abs(r_est.activation - a_e) < 1e-15 and abs(r_est.release - r_e) < 1e-15)

# decisions: the same gap, the same object, sd 0 keeps the old decision; the estimated object is in its margin at 2 cm
for gap, want_truth, want_est in ((0.04, False, False), (0.005, True, True), (0.02, False, True)):
    got_t = [r.in_margin for r in evaluate_pairs([palm], [beaker_at_gap(palm, gap, 0.0)]) if r.a == "beaker" or r.b == "beaker"]
    got_e = [r.in_margin for r in evaluate_pairs([palm], [beaker_at_gap(palm, gap, SD)]) if r.a == "beaker" or r.b == "beaker"]
    check(f"decision at a {gap * 1000:.0f} mm gap, sd 0: in_margin is {want_truth} (as before)", got_t == [want_truth], str(got_t))
    check(f"decision at a {gap * 1000:.0f} mm gap, sd 8.4 mm: in_margin is {want_est}", got_e == [want_est], str(got_e))

# ---- the search distance includes the extra margin -----------------------------------------------------------------------
big_sd = 0.06                     # m: margin 0.01 + 3 x 0.06 = 0.19 m, larger than the stopping distance (wake_dist) of this build
check("max_sd_margin: 0 for no estimated object, 3 x sd for one", max_sd_margin([]) == 0.0 and abs(max_sd_margin([truth, est]) - 0.0252) < 1e-12)
far = beaker_at_gap(palm, 0.175, big_sd)
lo_, hi_ = _aabb_arrays([palm, as_placed(far)])
sep = float(np.maximum(lo_[0] - hi_[1], lo_[1] - hi_[0]).max())
old_max_act = max(max(cfg.MARGINS.values()) + cfg.PUSH_START_BEYOND_M, wake_dist())     # the search distance before M941 (no never-touch object here)
check("setup: the pair is beyond the old search distance (box separation above it)", sep > old_max_act, f"sep {sep:.4f} old {old_max_act:.4f}")
found = [r for r in evaluate_pairs([palm], [far]) if r.b == "beaker" or r.a == "beaker"]
check("the pair is examined and found inside its 19 cm margin (estimated object, sd 6 cm)", len(found) == 1 and found[0].in_margin, str(found))
found0 = [r for r in evaluate_pairs([palm], [beaker_at_gap(palm, 0.175, 0.0)]) if r.b == "beaker" or r.a == "beaker"]
check("the same gap with sd 0 is not examined (beyond the old search distance)", found0 == [], str(found0))

# ---- held object, palm on an allowed-contact surface, never-touch: the same rule, the object's sd ---------------------------
palm_c = (palm.a + palm.b) / 2 if palm.kind == "capsule" else np.asarray(palm.centre, float)
held = shape_of("left_held_probe", "capsule", (0.02, 0.05), tuple(palm_c + np.array([0.0, 0.0, 0.2])), np.eye(3), "left", "held")
bench_top = WorldObject(id="bench", shape="box", size=(0.6, 0.4, 0.05), centre=(0.5, 0.0, 0.0), rot=EYE, fixture=True, work_surface=True)
check("fixture (sd 0): held object vs the bench keeps the 10 mm held-world margin",
      pair_rule(held, as_placed(bench_top)).margin == 0.01 and pair_rule(held, as_placed(bench_top)).sd_margin_m == 0.0)
hot_truth = WorldObject(id="hotplate", shape="box", size=(0.1, 0.1, 0.02), centre=(0.2, 0.2, 0.0), rot=EYE, fixture=True, allowed_contact=True)
hot_est = WorldObject(id="hotplate", shape="box", size=(0.1, 0.1, 0.02), centre=(0.2, 0.2, 0.0), rot=EYE, fixture=True, allowed_contact=True, position_sd_m=SD)
check("held object vs allowed-contact surface: zero margin, also with sd (held-surface gets no extra)",
      pair_rule(held, as_placed(hot_est)).margin == 0.0 and pair_rule(held, as_placed(hot_truth)).margin == 0.0)
check("palm vs allowed-contact surface, sd 0: margin 10 mm as before", pair_rule(palm, as_placed(hot_truth)).margin == 0.01)
check("palm vs allowed-contact surface, sd 8.4 mm: margin 35.2 mm", abs(pair_rule(palm, as_placed(hot_est)).margin - 0.0352) < 1e-12)
ob_sd = WorldObject(id="held_obj_probe", shape="box", size=(0.03, 0.03, 0.03), centre=(0.3, 0.3, 0.3), rot=EYE, graspable=True, position_sd_m=SD)
ob_truth = WorldObject(id="held_obj_probe", shape="box", size=(0.03, 0.03, 0.03), centre=(0.3, 0.3, 0.3), rot=EYE, graspable=True)
check("held object vs a non-contact world object, sd 8.4 mm: 10 + 25.2 = 35.2 mm",
      abs(pair_rule(held, as_placed(ob_sd)).margin - 0.0352) < 1e-12 and pair_rule(held, as_placed(ob_truth)).margin == 0.01)
nt = beaker_at_gap(palm, 0.04, SD)
nt = WorldObject(id=nt.id, shape=nt.shape, size=nt.size, centre=nt.centre, rot=nt.rot, never_touch=True, position_sd_m=SD)
check("never-touch object with sd: 50 mm + 25.2 mm", abs(pair_rule(palm, as_placed(nt)).margin - (0.05 + 0.0252)) < 1e-12)

# ---- the world model adapter copies the entry's sd; sd 0 gives the object exactly as before -------------------------------
class FakeWorld:
    def __init__(self, entries):
        self._e = entries

    def entries(self):
        return list(self._e)


pos = np.array([0.5, 0.1, 0.9])
e_est = Entry("beaker", "beaker", ("beaker",), "object", pos, None, {}, "detector", 0.0, position_sd_m=SD)
e_truth = Entry("beaker", "beaker", ("beaker",), "object", pos, None, {}, "sim_ground_truth", 0.0)
objs_est = WorldModelAdapter(FakeWorld([e_est])).objects()
objs_truth = WorldModelAdapter(FakeWorld([e_truth])).objects()
check("adapter: the entry's position_sd_m is copied to the WorldObject", len(objs_est) == 1 and objs_est[0].position_sd_m == SD)
check("adapter: an entry with sd 0 gives the same WorldObject as catalog_object with no sd (byte-identical path)",
      len(objs_truth) == 1 and objs_truth[0] == catalog_object("beaker", pos))
check("Entry default: position_sd_m is 0.0", Entry("x", "x", (), "object", pos).position_sd_m == 0.0)

# ---- the event fields: the plug-in records link, object, margin, sd and gap of the worst pair; saved to the recording ----------
beaker_obj = catalog_object("beaker", (0.5, 0.1, 0.9), position_sd_m=SD)
script = [FilterStatus(status=KONG_PUSH, worst_pair=("left_link7", "beaker"), worst_gap=0.02, worst_shortfall=0.001,
                       worst_margin=0.0352, worst_sd=SD), FilterStatus()]
calls = {"n": 0}


def fake_filter(raw, last, state, world_objects, held):
    k = calls["n"]
    calls["n"] += 1
    return np.array(raw, float), script[k]


def fake_inputs(holding):
    return None, [beaker_obj], None


ARM0 = {"left": [0.0] * 7, "right": [0.0] * 7}
with tempfile.TemporaryDirectory() as d:
    plug = SafetyFilterPlugin("shadow", fake_filter, fake_inputs, run_name="event_probe", out_dir=d)
    plug.process(ARM0, {}, ARM0, t=0.10)
    plug.process(ARM0, {}, ARM0, t=0.11)
    r = plug.rec
    check("event fields: status of the KONG_PUSH tick is recorded", r["status"][0] == KONG_PUSH and r["status"][1] == PASS, str(r["status"]))
    check("event fields: link is the robot shape of the pair", r["worst_link"][0] == "left_link7" and r["worst_link"][1] == "", str(r["worst_link"]))
    check("event fields: object is the world object of the pair", r["worst_object"][0] == "beaker" and r["worst_object"][1] == "", str(r["worst_object"]))
    check("event fields: margin used (m)", abs(r["worst_margin"][0] - 0.0352) < 1e-12 and np.isnan(r["worst_margin"][1]), str(r["worst_margin"]))
    check("event fields: object sd (m)", abs(r["worst_sd"][0] - SD) < 1e-12 and np.isnan(r["worst_sd"][1]), str(r["worst_sd"]))
    check("event fields: distance (worst gap, m) and time (s)", abs(r["worst_gap"][0] - 0.02) < 1e-12 and abs(r["t"][0] - 0.10) < 1e-12)
    plug.save()
    z = np.load(Path(d) / "event_probe.npz", allow_pickle=False)
    names = set(z.files)
    check("saved recording: the new event keys are in the file", {"worst_link", "worst_object", "worst_margin", "worst_sd"} <= names, str(sorted(names)))
    check("saved recording: the old keys are still there (status, worst_gap, worst_pair, sweep_log, raw)",
          {"status", "worst_gap", "worst_pair", "sweep_log", "raw"} <= names)
    check("saved recording: object text reads back", str(z["worst_object"][0]) == "beaker" and str(z["worst_link"][0]) == "left_link7")

print(f"{'all checks passed' if not fails else str(len(fails)) + ' FAILED'}")
sys.exit(1 if fails else 0)
