"""PERCEPTION the robot moves things (Step 2d-1, David, Dec 20; rows M946 accidental push, M947 held object). Pure numpy: no scene, no simulation.

The rules are src/perception/robot_moves.py, driven with SCRIPTED synthetic signals (pad positions, finger travel, gripper squeeze, camera
sightings). The fusion is the real one (src/perception/fusion.py). The PerceptionSource wiring is checked with injected finger and pad
readers and a stub world, so the held decision is shown to come from the finger evidence and not from the world model's held_by.

Checks:
  1. a finger pushes the beaker 6 cm (pad moves 6 cm while pressing, squeeze 5 N): the estimate moves 6 cm; sd >= 3 cm; 2 sd reaches back to
     the old spot; unsettled; the source locates it by depth while unsettled; a press that stops is not a settle;
  2. settling: a press does not count as resting; then, after a REAL grasp and a real pressure drop through RobotMoves.step (the drop clears the viewpoints
     itself, row M1003, and sets the real drop sd), the first look counts as new evidence, repeats from the same camera pose add nothing, and three
     resting looks within 1 cm settle it;
  3. grasp evidence (fingers stop at the object's width, squeezing, pad on the object) sets held after grasp_confirm_s; the plan step alone
     (a world that says the hand holds it, with the fingers open) does not; fingers closed on nothing do not; a pad away from the object does not;
  4. while held the estimate is pad + the grasp offset, with sd = slip_sd_m regardless of how far the hand travels; a camera look within
     slip_gate_sigma sd of the hand-predicted position does not move it; three disagreeing looks in a row (each beyond slip_gate_sigma sd) are a
     slip: no drop after the first and the second, a drop on the third (M1004), the estimate at the hand's last position plus the grasp offset (not at
     the sighting; M995, M1002);
  5. squeeze drops -> drop:pressure: not held, estimate at the hand's last position plus the grasp offset, sd = height above floor / reach_sd_n
     (widened), look_needed, unsettled;
  6. fingers close past the grasp width by more than past_width_m -> drop:past_width (a closing of less than past_width_m keeps the hold);
  7. fingers open past the grasp travel by release_open_m -> release: position from the hand at the release, look_needed, not unsettled,
     sd = slip_sd_m, no further following;
  8. the held decision does not read the world model (the stub world says held; the fingers say not): the source's held state is the RobotMoves state;
     the depth frame is asked while held (_needs_depth); no 'mujoco' import in src/perception/robot_moves.py;
  9. the config: ROBOT_MOVES_CFG has every key the rules read, and the held travel range is PICK_PLACE_CFG's (not a copy).

Run: python experiments/perception_robot_moves_test.py   (exit 0 = pass).
"""

import inspect
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import robot_moves as rm_mod  # noqa: E402
from src.perception import source as source_mod  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.perception.locator import known_height  # noqa: E402
from src.perception.robot_moves import DROP, GRASP, PUSH, RELEASE, SETTLED, RobotMoves  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.task_config import PERCEPTION_CFG, PICK_PLACE_CFG, ROBOT_MOVES_CFG  # noqa: E402

FAILS = []
BEAKER = "beaker"
DT = 0.01
BENCH_Z = 0.90
H_OBJ = known_height(BEAKER)                         # m: the beaker's catalogue height (0.10 m)
EST0 = np.array([0.30, 0.10, BENCH_Z])               # the beaker's base point before anything happens
CAM = np.array([0.30, -0.90, BENCH_Z + 0.80])
FWD = np.array([0.0, 1.0, -0.5]) / np.linalg.norm([0.0, 1.0, -0.5])
OPEN, GRIP = 0.044, 0.0368                           # m: finger travel open, and at the grasp (the beaker's 70 mm width)
SQUEEZE = 5.0                                        # N: a closing squeeze (the actuator force is negative while closing)
CLOSE_TARGET = 0.0                                   # m: the gripper target the pick routine sends while closing and holding (src/mpvi_modules.py:656, position 0.0)
SLIP_SD = float(ROBOT_MOVES_CFG["slip_sd_m"])


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def make_object(est=EST0, sd=0.01):
    """A confirmed beaker in a fresh fusion (the real fusion's own object maker), and its name."""
    fus = PerceptionFusion(PERCEPTION_CFG)
    o = fus._new_object(Sighting(BEAKER, np.asarray(est, float).copy(), sd, 0.0), 0.0, CAM, FWD)
    o.status = "confirmed"
    return fus, o.name


class Sim:
    """Drives RobotMoves one tick at a time on a clock of DT steps (times are rounded so the differences are exact)."""

    def __init__(self, rmv, name):
        self.rm, self.name, self.k = rmv, name, 0

    @property
    def t(self):
        return round(DT * self.k, 6)

    def go(self, pad, travel, force, n=1, seen=(), slip=(), side="left", target=None):
        """n ticks with one hand's signals (pad, travel, force[, target]); returns the events of the ticks (a list). target is the gripper target (m) the robot
        commands; None gives a signal without one (the code then decides by travel, squeeze and the 5 mm opening only)."""
        out = []
        for _ in range(n):
            self.k += 1
            pad_a = None if pad is None else np.asarray(pad, float)
            hands = {side: (pad_a, float(travel), float(force)) if target is None else (pad_a, float(travel), float(force), float(target))}
            out += self.rm.step(self.t, self.name, hands, seen, slip)
        return out


def sighting(pos, sd=0.005):
    """A claimed sighting item (Sighting, camera, forward) for the resting check."""
    return (Sighting(BEAKER, np.asarray(pos, float).copy(), sd, 0.002), CAM.copy(), FWD.copy())


def look_of(pos, sd=0.005):
    """One slip look as the live caller passes it (source._chain: (s.pos, float(s.sigma_m)) of a depth sighting). The sd is the test's own sighting() default, 0.005 m
    (the same value as slip_sd_m); the live sd is the depth locator's sigma of the frame, which no scripted tick has."""
    s = sighting(pos, sd)[0]
    return (s.pos, float(s.sigma_m))


def grasp(sim, pad, n_close=10):
    """Closes the fingers on the object at pad (open -> the grip width, stopped), squeezing. Returns the events. Grasp at tick n_close + 20."""
    ev = []
    for k in range(n_close):
        ev += sim.go(pad, max(GRIP, OPEN - 0.0008 * (k + 1)), -SQUEEZE, target=CLOSE_TARGET)
    ev += sim.go(pad, GRIP, -SQUEEZE, n=20, target=CLOSE_TARGET)
    return ev


def main():
    print("1. a finger pushes the beaker 6 cm")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    pad0 = np.array([EST0[0] - 0.040, EST0[1], BENCH_Z + 0.05])            # the pad touches the beaker's side (radius 3.5 cm + 1 cm margin)
    ev = sim.go(pad0, OPEN, -SQUEEZE, n=1)
    for k in range(1, 11):                                                  # 6 cm of travel in 10 ticks, pressing all the way
        ev += sim.go(pad0 + np.array([0.006 * k, 0.0, 0.0]), OPEN, -SQUEEZE, n=1)
    ev += sim.go(pad0 + np.array([0.06, 0.0, 0.0]), OPEN, -SQUEEZE, n=5)
    o = fus.objects[name]
    shift = float(o.estimate[0] - EST0[0])
    check("1. the press started a push, and the beaker is unsettled", PUSH in ev and o.unsettled, f"(events {ev})")
    check("1. the estimate moved 6 cm (x) with the pad", abs(shift - 0.06) < 1e-9, f"(shift {shift:.6f})")
    check("1. the estimate's y and z are unchanged by the push", np.allclose(o.estimate[1:], EST0[1:]), f"(estimate {o.estimate})")
    check("1. sd >= 3 cm (the widened sd: 6 cm / reach_sd_n = 3 cm)", o.sigma_m >= 0.03 - 1e-12, f"(sd {o.sigma_m:.4f})")
    check("1. 2 sd reaches back to the old spot", reach_back(o.sigma_m, shift) >= 0.0, f"(2 sd {2 * o.sigma_m:.4f}, shift {shift:.4f})")
    src = PerceptionSource(None, None, fus, pad_fn=lambda w, s: np.zeros(3), finger_fn=lambda w, s: None)
    check("1. the source locates an unsettled beaker by depth (its bench-plane use is off)", src._unsettled_label(BEAKER))
    check("1. the frames are asked for depth while the beaker is unsettled", src._needs_depth())
    sim.go(np.array([0.9, 0.9, 0.95]), OPEN, 0.0, n=1)                       # the hand has gone away: the press has ended
    ev = sim.go(np.array([0.9, 0.9, 0.95]), OPEN, 0.0, n=1)
    check("1. after the press ends, the object stays unsettled (no settle without sightings)", o.unsettled and SETTLED not in ev)

    print("2. settling: 3 resting sightings within 1 cm")
    fus, name = make_object(est=EST0 + np.array([0.06, 0.0, 0.0]), sd=0.03)
    rmv = RobotMoves(fus)
    fus.set_unsettled(name, True)
    sim = Sim(rmv, name)
    base = EST0 + np.array([0.06, 0.0, 0.0])
    ev = sim.go(base + np.array([-0.04, 0.0, 0.05]), OPEN, -SQUEEZE, n=3, seen=[sighting(base)] * 3)
    check("2. a press does not count as resting", fus.objects[name].unsettled and SETTLED not in ev, f"(events {ev})")

    # The settle after a real drop (rewritten 2026-12-24, David's Dec 24 decision; text of section 3.5 of docs/reports/20261224_0319_deleted_postplace_checks.md).
    # A real grasp and a real pressure drop go through RobotMoves.step: the drop's own code clears the viewpoints (row M1003) and widens the sd to the real drop sd
    # (height above floor / reach_sd_n; no test-only sd). The test never calls clear_viewpoints. The inverse-variance mean (section 3.5 assertion I) is left out:
    # with the real drop sd (0.575 m here) the look carries almost all the weight, so a mean could not be told from a replacement.
    fus, name = make_object(est=EST0, sd=0.01)
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    o = fus.objects[name]
    pad_g = np.array([EST0[0], EST0[1], BENCH_Z + 0.05])
    ev = grasp(sim, pad_g)
    offset = o.estimate - pad_g                                              # the grasp offset, read right after the grasp
    check("2. setup: a real grasp (GRASP event, held)", GRASP in ev and o.held, f"(events {ev})")
    p_last = pad_g + np.array([0.0, 0.0, 0.20])
    ev = sim.go(p_last, GRIP, 0.0, target=CLOSE_TARGET)                                           # the pressure drops: a real drop
    start, start_sd = o.estimate.copy(), float(o.sigma_m)
    check("2. A. the drop is drop:pressure", ev == [f"{DROP}:pressure"], f"(events {ev})")
    check("2. B. the drop cleared the object's viewpoints", len(o.viewpoints) == 0, f"(viewpoints {len(o.viewpoints)})")
    check("2. C. unsettled, look needed, reason drop:pressure", o.unsettled and o.look_needed and o.look_reason == "drop:pressure", f"(reason {o.look_reason})")
    check("2. D. the drop puts the beaker at the hand plus the grasp offset", np.allclose(start, p_last + offset, atol=1e-9), f"(start {np.round(start, 4)})")
    check("2. E. the drop's sd is max(slip_sd_m, hand height / reach_sd_n)", abs(start_sd - max(SLIP_SD, float(p_last[2]) / float(ROBOT_MOVES_CFG["reach_sd_n"]))) < 1e-12,
          f"(sd {start_sd:.4f})")
    base = EST0 + np.array([0.06, 0.0, 0.0])
    away = np.array([0.9, 0.9, 0.95])                                        # the hand has gone away: nothing presses
    ev = sim.go(away, OPEN, 0.0, n=1, seen=[sighting(base + [0.0, 0.002, 0.0])])
    ev += sim.go(away, OPEN, 0.0, n=1, seen=[sighting(base + [0.0, 0.05, 0.0])])
    ev += sim.go(away, OPEN, 0.0, n=1, seen=[sighting(base + [0.0, 0.05, 0.0])])
    check("2. F. two looks in a row are not enough; a far one restarts the run", o.unsettled and SETTLED not in ev, f"(events {ev})")
    ev = sim.go(away, OPEN, 0.0, n=1, seen=[sighting(base + [0.0, 0.05, 0.0])])
    check("2. G. the third resting look settles it", SETTLED in ev and not o.unsettled, f"(events {ev})")
    check("2. H. the first look after the drop moved the estimate (it counted as new evidence)", not np.allclose(o.estimate, start, atol=1e-9),
          f"(start {np.round(start, 4)}, estimate {np.round(o.estimate, 4)})")
    check("2. J. the repeats from the same camera pose added no evidence: one viewpoint", len(o.viewpoints) == 1, f"(viewpoints {len(o.viewpoints)})")

    print("3. grasp evidence sets held; the plan step alone does not")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    pad_g = np.array([EST0[0], EST0[1], BENCH_Z + 0.05])
    ev = sim.go(pad_g, OPEN, 0.0, n=30)                                      # the plan says "grasp" but the fingers are open: no evidence
    check("3. open fingers, pad on the beaker, no squeeze: not held", not rmv.is_held(name) and ev == [], f"(events {ev})")
    ev = sim.go(pad_g, OPEN, -SQUEEZE, n=30, target=CLOSE_TARGET)                                 # squeezing but not closed: the width test fails
    check("3. squeezing at open travel (not the width): not held", not rmv.is_held(name) and GRASP not in ev)
    rmv2 = RobotMoves(fus)
    sim2 = Sim(rmv2, name)
    ev = sim2.go(pad_g, 0.002, -SQUEEZE, n=30, target=CLOSE_TARGET)                               # fingers closed on nothing (2 mm, under the 3 mm range)
    check("3. fingers closed on nothing: not held", not rmv2.is_held(name) and GRASP not in ev, f"(events {ev})")
    rmv3 = RobotMoves(fus)
    sim3 = Sim(rmv3, name)
    far = pad_g + np.array([0.10, 0.0, 0.0])
    ev = grasp(sim3, far)                                                   # the width is right but the pad is 10 cm from the beaker
    check("3. the fingers stop at the width but the pad is not on the beaker: not held", not rmv3.is_held(name) and GRASP not in ev)
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    ev = []
    for k in range(10):                                                     # closing: the fingers still move, so no grasp yet
        ev += sim.go(pad_g, max(GRIP, OPEN - 0.0008 * (k + 1)), -SQUEEZE, target=CLOSE_TARGET)
    check("3. still closing: not held yet", not rmv.is_held(name) and GRASP not in ev)
    ev = sim.go(pad_g, GRIP, -SQUEEZE, n=9, target=CLOSE_TARGET)
    check("3. stopped for less than grasp_confirm_s: not held yet", not rmv.is_held(name) and GRASP not in ev)
    ev = sim.go(pad_g, GRIP, -SQUEEZE, n=1, target=CLOSE_TARGET)
    o = fus.objects[name]
    offset = None
    check("3. stopped for grasp_confirm_s with a squeeze: GRASP", GRASP in ev and rmv.is_held(name), f"(events {ev})")
    check("3. the fusion has the object held", o.held)
    offset = o.estimate - pad_g
    check("3. the grasp offset is the beaker minus the pad at the close", np.allclose(offset, EST0 - pad_g, atol=1e-12), f"(offset {np.round(offset, 4)})")
    check("3. a grasp of a resting beaker does not mark it unsettled (the closing does not move it)", not o.unsettled)
    check("3. the source asks for depth while the beaker is held", PerceptionSource(None, None, fus, pad_fn=lambda w, s: pad_g,
          finger_fn=lambda w, s: None)._needs_depth())

    print("4. held: follows the hand plus the offset, fixed slip sd; slip check only")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    grasp(sim, pad_g)
    o = fus.objects[name]
    off = o.estimate - pad_g
    sd_grasp = o.sigma_m
    travel_ok = True
    for k in range(40):                                                     # the hand moves 10 cm, the fingers hold
        p = pad_g + np.array([0.10 * (k + 1) / 40, 0.02 * (k + 1) / 40, 0.0])
        ev = sim.go(p, GRIP, -SQUEEZE, seen=(), slip=[look_of(p + off + np.array([0.01, 0.0, 0.0]))], target=CLOSE_TARGET)   # a look 1 cm from the hand (inside 3 sd of its own sd): fine
        travel_ok = travel_ok and not ev and np.allclose(o.estimate, p + off, atol=1e-12)
    check("4. the estimate is the pad plus the offset, every tick, looks within slip_gate_sigma sd do not move it", travel_ok,
          f"(estimate {np.round(o.estimate, 4)})")
    check("4. the held sd is the fixed slip value (5 mm) after 10 cm of travel", abs(o.sigma_m - SLIP_SD) < 1e-12 and abs(sd_grasp - SLIP_SD) < 1e-12,
          f"(sd {o.sigma_m:.5f}, at grasp {sd_grasp:.5f})")
    far_sight = o.estimate + np.array([0.10, 0.0, 0.0])
    p_slip = pad_g + np.array([0.10, 0.02, 0.0])
    ev1 = sim.go(p_slip, GRIP, -SQUEEZE, slip=[look_of(far_sight)], target=CLOSE_TARGET)                  # a look 10 cm (far beyond 3 sd) from the hand: the first disagreeing look
    ev2 = sim.go(p_slip, GRIP, -SQUEEZE, slip=[look_of(far_sight)], target=CLOSE_TARGET)                  # the second
    held_after_two = o.held
    ev3 = sim.go(p_slip, GRIP, -SQUEEZE, slip=[look_of(far_sight)], target=CLOSE_TARGET)                  # the third in a row
    check("4. three disagreeing looks in a row (beyond 3 sd) are a slip: no drop after the first and the second, DROP on the third",
          ev1 == [] and ev2 == [] and held_after_two and ev3 == [f"{DROP}:slip"] and not o.held, f"(events {ev1}, {ev2}, {ev3}, held after two {held_after_two})")
    check("4. after the slip the estimate is the hand's last position plus the grasp offset, not the sighting",
          np.allclose(o.estimate, p_slip + off, atol=1e-12) and not np.allclose(o.estimate, far_sight), f"(estimate {np.round(o.estimate, 4)})")
    check("4. the slip is a drop: look_needed and unsettled", o.look_needed and o.unsettled)

    print("5. the squeeze drops: pressure drop")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    grasp(sim, pad_g)
    o = fus.objects[name]
    off5 = o.estimate - pad_g                                                 # the grasp offset (read right after the grasp, row M995)
    p_last = pad_g + np.array([0.0, 0.0, 0.20])
    ev = sim.go(p_last, GRIP, 0.0, target=CLOSE_TARGET)
    z = float(p_last[2])
    check("5. drop:pressure at the first tick without squeeze", ev == [f"{DROP}:pressure"], f"(events {ev})")
    check("5. not held", not o.held and not rmv.is_held(name))
    check("5. estimate at the hand's last position plus the grasp offset", np.allclose(o.estimate, p_last + off5, atol=1e-12), f"(estimate {np.round(o.estimate, 4)})")
    check("5. sd widened so 2 sd reaches the floor: sd = height / reach_sd_n", abs(o.sigma_m - z / ROBOT_MOVES_CFG["reach_sd_n"]) < 1e-12,
          f"(sd {o.sigma_m:.4f}, z {z:.4f})")
    check("5. look_needed and unsettled", o.look_needed and o.unsettled)

    print("6. fingers close past the grasp width: drop")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    grasp(sim, pad_g)
    o = fus.objects[name]
    ev = sim.go(pad_g, GRIP - 0.002, -SQUEEZE, n=5, target=CLOSE_TARGET)                           # 2 mm past the width: under past_width_m (3 mm)
    check("6. 2 mm closer than the grasp: still held", ev == [] and o.held, f"(events {ev})")
    ev = sim.go(pad_g, GRIP - 0.0040, -SQUEEZE, target=CLOSE_TARGET)                              # 4 mm past: over 3 mm
    check("6. 4 mm closer than the grasp: drop:past_width", ev == [f"{DROP}:past_width"] and not o.held, f"(events {ev})")
    check("6. look_needed and unsettled after the past-width drop", o.look_needed and o.unsettled)

    print("7. the hand opens: release")
    fus, name = make_object()
    rmv = RobotMoves(fus)
    sim = Sim(rmv, name)
    grasp(sim, pad_g)
    o = fus.objects[name]
    off = o.estimate - pad_g                                                 # the grasp offset: the held object's estimate right after the grasp, minus the pad (row M995)
    p_rel = pad_g + np.array([0.15, -0.05, 0.10])
    ev = sim.go(p_rel, OPEN, +1.0)                                           # the opening push is positive: not a squeeze, and the fingers are open
    check("7. release (not a drop)", ev == [RELEASE], f"(events {ev})")
    check("7. not held; position from the hand at the release", not o.held and np.allclose(o.estimate, p_rel + off, atol=1e-12))
    check("7. look_needed set, not unsettled, sd = slip value", o.look_needed and not o.unsettled and abs(o.sigma_m - SLIP_SD) < 1e-12)
    ev = sim.go(p_rel + np.array([0.2, 0.0, 0.0]), OPEN, 0.0, n=5)
    check("7. after the release the hand's motion does not move it", ev == [] and np.allclose(o.estimate, p_rel + off, atol=1e-12))

    print("8. the source: the held decision is the finger evidence, not the world model")
    fus, name = make_object()
    fingers = {"travel": OPEN, "force": 0.0, "target": None}
    pads = {"p": pad_g.copy()}
    src = PerceptionSource(None, None, fus, pad_fn=lambda w, s: pads["p"].copy(),
                           finger_fn=lambda w, s: (fingers["travel"], fingers["force"]) if fingers["target"] is None
                           else (fingers["travel"], fingers["force"], fingers["target"]))

    class WorldSaysHeld:
        """A world whose held_by says the left hand holds the beaker (the plan's or the observation's claim)."""

        def held_by(self, side):
            return [SimpleNamespace(id=BEAKER)] if side == "left" else []

    wsays = WorldSaysHeld()
    t = 0.0
    for k in range(30):
        t = round(DT * (k + 1), 6)
        src._moves_tick(wsays, t, name, [], [])
    check("8. the world says held, the fingers open: not held", not src.moves.is_held(name) and not fus.objects[name].held)
    for k in range(10):
        fingers["travel"] = OPEN - 0.0008 * (k + 1)
        fingers["force"] = -SQUEEZE
        fingers["target"] = CLOSE_TARGET                                     # the pick routine commands the closed target while closing and holding
        t = round(DT * (31 + k), 6)
        src._moves_tick(wsays, t, name, [], [])
    for k in range(25):
        fingers["travel"] = GRIP
        t = round(DT * (41 + k), 6)
        src._moves_tick(wsays, t, name, [], [])
    check("8. the grasp evidence (fingers stopped, squeezing, pad on the beaker) sets held", src.moves.is_held(name) and fus.objects[name].held)
    check("8. the source asks for depth while held", src._needs_depth())
    pads["p"] = pad_g + np.array([0.05, 0.0, 0.0])
    t = round(DT * 70, 6)
    src._moves_tick(wsays, t, name, [], [])
    check("8. the held beaker follows the pad read by the source", np.allclose(fus.objects[name].estimate, pads["p"] + (EST0 - pad_g), atol=1e-12))
    src_mod_text = inspect.getsource(rm_mod)
    check("8. src/perception/robot_moves.py imports no simulator (no mujoco)", "mujoco" not in src_mod_text)
    check("8. the source reads the finger signals through the sensors door", "rs.joint_angle" in inspect.getsource(source_mod.PerceptionSource._finger_from_sensors)
          and "rs.actuator_effort" in inspect.getsource(source_mod.PerceptionSource._finger_from_sensors))

    print("9. config")
    keys = ["press_squeeze_N", "contact_margin_m", "hold_squeeze_N", "grasp_confirm_s", "slip_sd_m", "slip_check_m", "past_width_m",
            "release_open_m", "reach_sd_n", "settle_count", "settle_radius_m"]
    check("9. every key the rules read is in ROBOT_MOVES_CFG", all(k in ROBOT_MOVES_CFG for k in keys), f"(missing {[k for k in keys if k not in ROBOT_MOVES_CFG]})")
    check("9. the held travel range and stall speed are PICK_PLACE_CFG's (read, not copied)",
          rm_mod.RobotMoves(fus).pick is PICK_PLACE_CFG and "held_travel_range_m" in PICK_PLACE_CFG)

    print()
    if FAILS:
        print(f"FAIL ({len(FAILS)} failed): " + ", ".join(FAILS))
        return 1
    print("PASS (all checks)")
    return 0


def reach_back(sd, shift):
    """2 sd minus the shift: >= 0 when 2 sd reaches back to the old spot."""
    return 2.0 * sd - abs(shift)


if __name__ == "__main__":
    sys.exit(main())
