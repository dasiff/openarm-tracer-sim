"""Safety filter: the zone speed limit clips the sent step of an arm inside an exempt surface's danger zone (rows M1068, M1101).

Part A (no simulation): a BrakingLayer driven by a fake arm (tool point x = 0.5 x joint 1) and a zone part that moves about twice as fast as the
tool point. Without the zone limit a fast arm exceeds the zone speed; with it, every sent step is clipped to the zone speed, the profile follows
the clipped step, and the arm still moves. Other arms and slow commands are not changed.
Part B (no simulation): SurfaceExemption.limit_parts names the exempt parts inside an active danger zone (the palm, and the held object).
Run: python experiments/safety_filter_zone_clip_test.py   (exit 0 = pass)"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.safety_filter.braking import BrakingLayer  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model  # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState  # noqa: E402
from src.safety_filter.surface_exemption import SurfaceExemption  # noqa: E402
from src.safety_filter.touch import as_placed, gap_between, shape_of  # noqa: E402
from src.safety_filter.world import catalog_object  # noqa: E402

ZONE = 0.04                   # m/s: the zone speed limit of an exempt surface's danger zone (the existing value)
TICKS = 120                   # ticks of each fast run (about 0.8 s at 150 Hz)
FAST_STEP = 0.02              # rad per tick on joint 1 of the commanded arm: a source far ahead of the arm
SLOW_STEP = 0.0005            # rad per tick on joint 1: the value from the brief (see the Needs a decision list: it is above ZONE for the zone part)
MEASURED_FAST = (0.12, 0.0)   # m/s: the measured hand speed of arms 0 and 1 in the fast runs (arm 0 is faster than its profile)

fails = []
results = []


def check(name, ok, info=""):
    """Prints PASS or FAIL for one check, with its numbers, and collects the failures."""
    ok = bool(ok)
    results.append(ok)
    print(("PASS " if ok else "FAIL ") + name + (f"  {info}" if info else ""))
    if not ok:
        fails.append(name)


def fake_tool(q, state):
    """Tool point of both arms: (2, 3), x = 0.5 x joint 1 (the fake arm of the braking tests)."""
    return np.asarray(q)[:, :3] * np.array([[0.5, 0.3, 0.2], [0.1, 0.4, 0.6]])


def fake_part_displacement(i, q_from, q_to, state):
    """Metres the fastest zone part of arm i moves between two poses: about twice the tool point's motion."""
    return np.linalg.norm((np.asarray(q_to)[:3] - np.asarray(q_from)[:3]) * np.array([1.0, 0.6, 0.3]))


DT = BrakingLayer(fake_tool).dt
ZONE_KWARGS = {"zone_limit": np.array([ZONE, np.inf]), "zone_displacement_fn": fake_part_displacement}


def run_arm(ticks, step, arm=0, measured=None, zone_kwargs=None):
    """Runs one layer for `ticks` ticks of a joint-1 step on `arm`, the source one step ahead of the last sent pose.

    Returns (sent poses (ticks, 2, 7), profile speed of arm 0 after each tick (ticks,), the layer).
    """
    layer = BrakingLayer(fake_tool)
    last = np.zeros((2, 7))
    poses, speeds = [], []
    for _ in range(ticks):
        if measured is not None:
            layer.last_measure = {"pos": np.zeros((2, 3)), "vel": np.zeros((2, 3)), "speed": np.array(measured, float), "accel": np.zeros(2)}
        raw = last.copy()
        raw[arm, 0] += step
        out, _ = layer.step(last, raw, None, **(zone_kwargs or {}))
        poses.append(np.array(out, float))
        speeds.append(float(layer.v[0]))
        last = out
    return np.array(poses), np.array(speeds), layer


def zone_part_speeds(poses, arm=0):
    """The zone part's speed of arm `arm` for each sent step (m/s): its displacement over one tick divided by dt."""
    prev = np.concatenate([np.zeros((1, 2, 7)), poses[:-1]])
    return np.array([fake_part_displacement(arm, prev[k, arm], poses[k, arm], None) / DT for k in range(len(poses))])


def tool_speeds(poses, arm=0):
    """The tool point's speed of arm `arm` for each sent step (m/s)."""
    prev = np.concatenate([np.zeros((1, 2, 7)), poses[:-1]])
    return np.array([np.linalg.norm(fake_tool(poses[k], None)[arm] - fake_tool(prev[k], None)[arm]) / DT for k in range(len(poses))])


# ---- Part A: BrakingLayer, no simulation ----
fast_free, _, _ = run_arm(TICKS, FAST_STEP, measured=MEASURED_FAST)
free_speed = zone_part_speeds(fast_free)
check("A1 (sensitivity): without the zone limit the fast arm's zone part exceeds ZONE", free_speed.max() > ZONE,
      f"largest zone part speed {free_speed.max():.5f} m/s, ZONE {ZONE} m/s")

fast_clip, clip_profile, _ = run_arm(TICKS, FAST_STEP, measured=MEASURED_FAST, zone_kwargs=ZONE_KWARGS)
clip_speed = zone_part_speeds(fast_clip)
check("A1: with the zone limit every tick's zone part speed is <= ZONE (1e-6 relative)", clip_speed.max() <= ZONE * (1 + 1e-6),
      f"largest {clip_speed.max():.8f} m/s")
bound = 0.5 * (ZONE * 0.5) * TICKS * DT
check("A1: the arm still moves: final joint 1 is above half the distance it would cover at ZONE x 0.5", fast_clip[-1, 0, 0] > bound,
      f"final joint 1 {fast_clip[-1, 0, 0]:.5f} m, bound {bound:.5f} m (= 0.5 x {ZONE * 0.5} m/s x {TICKS * DT:.3f} s)")

clipped = np.flatnonzero(clip_speed >= ZONE * (1 - 1e-6))
tools = tool_speeds(fast_clip)
excess = [clip_profile[k] - tools[k] for k in clipped]
check("A5: on every clipped tick the profile speed layer.v[0] is <= the tool speed of the step sent (+1e-9)",
      len(clipped) > 0 and all(e <= 1e-9 for e in excess),
      f"clipped ticks {len(clipped)}, largest profile minus sent tool speed {max(excess) if excess else float('nan'):.3e} m/s")

for label, kwargs in (("zone_limit=[inf, inf]", {"zone_limit": np.array([np.inf, np.inf]), "zone_displacement_fn": fake_part_displacement}),
                      ("zone_limit=None", {"zone_limit": None, "zone_displacement_fn": fake_part_displacement})):
    with_inf, _, _ = run_arm(60, FAST_STEP, measured=MEASURED_FAST, zone_kwargs=kwargs)
    no_args, _, _ = run_arm(60, FAST_STEP, measured=MEASURED_FAST)
    check(f"A2: {label}: 60-tick output identical to a run with no zone arguments", np.array_equal(with_inf, no_args))

slow_free, _, _ = run_arm(TICKS, SLOW_STEP)
slow_zone, _, _ = run_arm(TICKS, SLOW_STEP, zone_kwargs=ZONE_KWARGS)
check("A3: slow command (0.0005 rad per tick): output identical with and without the zone limit", np.array_equal(slow_free, slow_zone),
      f"largest zone part speed without the limit {zone_part_speeds(slow_free).max():.5f} m/s, ZONE {ZONE} m/s")

right_free, _, _ = run_arm(TICKS, FAST_STEP, arm=1, measured=(0.0, MEASURED_FAST[0]))
right_zone, _, _ = run_arm(TICKS, FAST_STEP, arm=1, measured=(0.0, MEASURED_FAST[0]), zone_kwargs=ZONE_KWARGS)
check("A4: the other arm (index 1) output is unchanged by the zone limit of arm 0", np.array_equal(right_free[:, 1], right_zone[:, 1]),
      f"right arm final joint 1 {right_zone[-1, 1, 0]:.5f} m (it moved)")

# ---- Part B: SurfaceExemption.limit_parts, no simulation (construction from safety_filter_neighbours_test.py) ----
rs = RobotShapes(load_robot_only_model(), ROOT / "data" / "safety_filter" / "robot_shapes.json")
st = RobotState(pedestal_m=0.155, q_left=(0.394, -0.257, 0.271, 2.201, -0.065, 0.477, 0.227), q_right=(-0.394, 0.257, -0.271, 2.201, 0.065, -0.477, -0.227))
placed = rs.place(st)
palm = next(p for p in placed if p.part == "palm" and p.arm == "left")
EYE = np.eye(3)
SD = 0.02                     # m: position sd of the estimated beaker (20 mm)
CUP_PICK = {"left": {"object": "cup", "primitive": "pick", "destination": None}}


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


beaker_near = beaker_at_gap(palm, 0.03, SD)     # 3 cm from the left palm: inside the zone (base + 3 sd = 7 cm)
beaker_far = beaker_at_gap(palm, 0.5, SD)       # 50 cm away: outside
held_in = shape_of("left_held", "capsule", (0.02, 0.05), np.asarray(beaker_near.centre, float), EYE, "left", "held")   # the held object on the beaker

ex_in = SurfaceExemption(lambda eid: None, speed_m_s=ZONE, neighbours=True)     # no world-model entry: the beaker is a neighbour, not a surface
ex_in.update(0.0, CUP_PICK, [beaker_near], placed, {})
check("B0 (precondition): inside the zone the left arm's limit is ZONE", ex_in.limit[0] == ZONE, str(ex_in.limit))
check("B1: inside the zone the palm's shape id is in limit_parts['left']", palm.id in ex_in.limit_parts["left"],
      f"palm id {palm.id!r}, limit_parts {sorted(ex_in.limit_parts['left'])}")
check("B1: inside the zone the right side's limit_parts is empty", ex_in.limit_parts["right"] == frozenset(), str(ex_in.limit_parts["right"]))

ex_held = SurfaceExemption(lambda eid: None, speed_m_s=ZONE, neighbours=True)
ex_held.update(0.0, CUP_PICK, [beaker_near], placed, {"left": held_in})
check("B4: the held object inside the zone: 'held' is in limit_parts['left']", "held" in ex_held.limit_parts["left"],
      f"limit_parts {sorted(ex_held.limit_parts['left'])}")

ex_far = SurfaceExemption(lambda eid: None, speed_m_s=ZONE, neighbours=True)
ex_far.update(0.0, CUP_PICK, [beaker_far], placed, {})
check("B2: far away (50 cm): limit_parts['left'] is empty and the left limit is inf",
      ex_far.limit_parts["left"] == frozenset() and bool(np.isinf(ex_far.limit[0])), f"limit {ex_far.limit}, limit_parts {sorted(ex_far.limit_parts['left'])}")

ex_in.update(0.02, CUP_PICK, [beaker_far], placed, {})      # the same step, the beaker has moved out of the zone
check("B3: after the zone is left: limit_parts['left'] is empty again", ex_in.limit_parts["left"] == frozenset(), str(sorted(ex_in.limit_parts["left"])))

if __name__ == "__main__":
    print(f"\n{sum(results)}/{len(results)} checks passed")
    sys.exit(1 if fails else 0)
