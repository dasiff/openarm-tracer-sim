"""PERCEPTION release, slip and support-surface rules (rows M996, A5, A9; David, Dec 21 evening and Dec 22). Pure: scripted signals and stub worlds, no simulation.

The rules are src/perception/robot_moves.py (pure RobotMoves, driven with scripted hand signals), src/perception/source.py (PerceptionSource
with stub hands and stub worlds, as perception_postplace_test does), src/perception/fusion.py, src/perception/look_result.py and
src/perception/visible_features.py. The helpers come from perception_robot_moves_test (the object maker and clock), perception_disagreement_log_test
(the camera, box and frame helpers) and perception_visible_features_test (the 4-edge fixture).

Checks:
  A1. the release puts the beaker at the hand plus the grasp offset, height included (no surface lookup); through the source, the plan's destination
      (set_place_destination) becomes the 'resting on' at the release and is then cleared, and a release without one gives None; only the string is stored.
  A3. with a pad frame: the squeeze component of the stored offset is 0; the vertical (pad height) component comes from the support height when one is
      given (and not from the located height), else from the located estimate; each is clipped to half the pad size; the grasp log keeps the parts;
      with no frame the offset is the old one (estimate minus pad). The pad sizes are the ones gripper_frame gives.
  A4. the release sd per direction with a pad frame (squeeze and vertical from grasp_centred_sd_m; along the fingers from the pick-up sd capped at the pad
      length); the beaker's sd is the largest of the three; with no frame the sd is slip_sd_m.
  A5. (a) a drop places the beaker at the hand plus the offset, sd max(slip sd, hand height / reach_sd_n); (b) the 'resting on' record is cleared by a
      MOVED look and by mark_moved_by_surface, and set again by a settle from the latest sighting's surface; (c) while the beaker is unsettled (after a drop
      or a push) the hotplate is not a known height: the world's 'hotplate' is not chosen, the settled beaker's is. (d), the depth rule, is not built.
  A6. the viewpoints are cleared at a grasp, a release, a push and a drop, and the first fusion look after a clear adds evidence (prec grows).
  A7. the sighting slip rule while held: one disagreeing look is only logged; an agreeing look resets the run; slip_looks_n disagreeing looks in a row
      are a slip; a look inside slip_gate_sigma sd is not a disagreement; ticks with no look keep the run; the hand-sensed drop is immediate.
  A8. visible_fix on the 4-edge fixture: the default covariance is the linear edge covariance (n_fits 0); shifted_box_covariance True gives n_fits 16.
  A9. rebuild_evidence and _resurface (stub locator, as the scratch check): a sighting on the old surface is located again on the new one, the estimate is
      the weighted mean and stats["resurfaced"] is 1; the same surface re-locates nothing; untagged (depth-path) evidence is never re-located.
  CONFIG. the PROVISIONAL values: grasp_centred_sd_m 0.001, slip_looks_n 3, slip_gate_sigma 3.0, shifted_box_covariance False; slip_check_m still there.

Run: python experiments/perception_release_slip_test.py   (exit 0 = pass).
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import perception_disagreement_log_test as dl  # noqa: E402  (the camera, box and frame helpers of the disagreement-log test)
import perception_robot_moves_test as rt  # noqa: E402  (the object maker, the clock and the constants of the robot-moves test)
import perception_visible_features_test as vt  # noqa: E402  (the 4-edge fixture of the visible-features test)
from src.gripper_geometry import gripper_frame  # noqa: E402
from src.perception import source as S  # noqa: E402
from src.perception.fusion import PerceptionFusion, Sighting  # noqa: E402
from src.perception.look_result import MOVED, apply_look  # noqa: E402
from src.perception.robot_moves import GRASP, PUSH, RELEASE, SETTLED  # noqa: E402
from src.perception.source import PerceptionSource  # noqa: E402
from src.perception.visible_features import edge_covariance, visible_fix  # noqa: E402
from src.task_config import PERCEPTION_CFG, ROBOT_MOVES_CFG  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

FAILS = []
BEAKER = "beaker"
SLIP = float(ROBOT_MOVES_CFG["slip_sd_m"])
GC = float(ROBOT_MOVES_CFG["grasp_centred_sd_m"])
REACH = float(ROBOT_MOVES_CFG["reach_sd_n"])
EST0 = rt.EST0                                       # the beaker's base point (0.30, 0.10, 0.90)
PAD_G = EST0 + np.array([0.0, 0.0, 0.05])            # the pad at the grasp: 5 cm above the base point (as the robot-moves test)
H = rt.H_OBJ                                         # m: the beaker's catalogue height (0.10 m)
PL, PH = 0.0124, 0.0237                              # m: the pad length and height gripper_frame gives for the left hand (checked in A3)


def check(name, cond, detail=""):
    """Prints one check; a failed check is recorded for the exit code."""
    print(f"  {'PASS' if cond else 'FAIL'}  {name}" + (f"   ({detail})" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def rot(e_c, e_t, e_a):
    """The pad rotation: columns are the squeeze (closing) axis, the pad-height axis and the along-the-fingers axis (world)."""
    return np.column_stack([np.asarray(e_c, float), np.asarray(e_t, float), np.asarray(e_a, float)])


R_BRIEF = rot((0, 1, 0), (-1, 0, 0), (0, 0, 1))      # the brief's columns: the pad height axis is horizontal, the along-the-fingers axis is vertical
R_VERT = rot((0, 1, 0), (0, 0, 1), (1, 0, 0))        # extra for the vertical checks: the pad height axis is world vertical (any orthonormal set is fine)
HALF_L, HALF_H = PL / 2.0, PH / 2.0


def frame_of(R):
    """The pad frame dict RobotMoves reads (row M996)."""
    return {"R": np.asarray(R, float), "pad_length_m": PL, "pad_height_m": PH}


def drive(sim, pad, travel, force, n=1, frame=None, seen=(), slip=(), support_z=None):
    """n ticks of the left hand's signals through RobotMoves (rt.Sim's clock). Returns (events, grasp logs of those ticks)."""
    ev, logs = [], []
    for _ in range(n):
        sim.k += 1
        pad_arr = None if pad is None else np.asarray(pad, float)
        hand = (pad_arr, float(travel), float(force)) if frame is None else (pad_arr, float(travel), float(force), None, frame)
        ev += sim.rm.step(sim.t, sim.name, {"left": hand}, seen, slip, support_z=support_z)
        if sim.rm.grasp_log is not None:
            logs.append(sim.rm.grasp_log)
    return ev, logs


def grasp(sim, pad, frame=None, support_z=None):
    """Closes the fingers on the object at pad (as rt.grasp), with the pad frame if given. Returns (events, grasp logs)."""
    ev, logs = [], []
    for k in range(10):
        e, lg = drive(sim, pad, max(rt.GRIP, rt.OPEN - 0.0008 * (k + 1)), -rt.SQUEEZE, frame=frame, support_z=support_z)
        ev += e
        logs += lg
    e, lg = drive(sim, pad, rt.GRIP, -rt.SQUEEZE, n=20, frame=frame, support_z=support_z)
    return ev + e, logs + lg


class Hand:
    """The left hand's signals for the source: the pad (None: not read), the finger travel and the squeeze (the right hand reads nothing)."""

    def __init__(self):
        self.pad, self.travel, self.force = None, rt.OPEN, 0.0


class Clock:
    """The simulator time the source is driven at (steps of rt.DT)."""

    def __init__(self):
        self.t = 0.0


def make_src(fus, hand):
    """A PerceptionSource whose pad and finger readers are the hand (no kinematics: no pad frame, as the stub tests)."""
    return PerceptionSource(None, None, fus, pad_fn=lambda w, s: None if hand.pad is None else np.asarray(hand.pad, float).copy(),
                            finger_fn=lambda w, s: (hand.travel, hand.force) if s == "left" else None)


def hand_tick(src, hand, clk, name, pad, travel, force, n=1, seen=()):
    """n ticks of the source's moves step with the hand's signals; returns the events (src.last_moves) of those ticks."""
    ev = []
    for _ in range(n):
        clk.t = round(clk.t + rt.DT, 6)
        hand.pad, hand.travel, hand.force = pad, travel, force
        src._moves_tick(None, clk.t, name, list(seen), [])
        ev += list(src.last_moves)
    return ev


def src_grasp(src, hand, clk, name, pad):
    """Closes on the object through the source (as grasp, the same signals). Returns the events."""
    ev = []
    for k in range(10):
        ev += hand_tick(src, hand, clk, name, pad, max(rt.GRIP, rt.OPEN - 0.0008 * (k + 1)), -rt.SQUEEZE)
    return ev + hand_tick(src, hand, clk, name, pad, rt.GRIP, -rt.SQUEEZE, n=20)


def look(fus, name, pos, sd=0.005):
    """One fusion update with one sighting at pos from the camera pose rt.CAM. Returns (increase of the object's prec, the claimed map)."""
    o = fus.objects[name]
    before = o.prec
    claimed = fus.update([Sighting(BEAKER, np.asarray(pos, float).copy(), sd, 0.002)], 1.0, rt.CAM, rt.FWD)
    return o.prec - before, claimed


# ---- A1 ----------------------------------------------------------------------------------------------------------------

def a1():
    print("A1. the release puts the beaker at the hand plus the grasp offset, height included; the destination is the 'resting on' (pure RobotMoves, then the source)")
    est_hi = np.array([0.30, 0.10, 1.40])
    pad_hi = np.array([0.30, 0.10, 1.45])                              # 5 cm above the base point: a height far from any plate or bench top
    fus, name = rt.make_object(est=est_hi, sd=0.01)
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    ev, _ = grasp(sim, pad_hi)
    check("A1 the grasp is made (pad 5 cm above the base point, no pad frame)", GRASP in ev, f"(events {ev})")
    off = fus.objects[name].estimate - pad_hi
    p_rel = np.array([0.45, -0.05, 1.60])
    ev, _ = drive(sim, p_rel, rt.OPEN, +1.0)
    o = fus.objects[name]
    check("A1 the release gives [RELEASE]", ev == [RELEASE], f"(events {ev})")
    check("A1 the released estimate is the hand at the release plus the grasp offset, z included (1e-12)",
          np.allclose(o.estimate, p_rel + off, atol=1e-12), f"(estimate {np.round(o.estimate, 6)}, want {np.round(p_rel + off, 6)})")
    check("A1 the height is the hand's height plus the offset's (1.55 m), not a surface height",
          abs(float(o.estimate[2]) - (float(p_rel[2]) + float(off[2]))) < 1e-12 and abs(float(o.estimate[2]) - 1.55) < 1e-9, f"(z {o.estimate[2]:.6f})")

    fus, name = rt.make_object(est=est_hi, sd=0.01)                   # through the source
    hand, clk = Hand(), Clock()
    src = make_src(fus, hand)
    o = fus.objects[name]
    src.set_place_destination("hotplate", "beaker")
    pad_s = est_hi + np.array([-0.04, 0.0, 0.05])
    ev = src_grasp(src, hand, clk, name, pad_s)
    check("A1 (source) the grasp is made", GRASP in ev, f"(events {ev})")
    check("A1 (source) the grasp clears the 'resting on' record", o.support is None, f"(support {o.support})")
    ev = hand_tick(src, hand, clk, name, p_rel, rt.OPEN, 1.0)
    check("A1 (source) the release gives [RELEASE]", ev == [RELEASE], f"(events {ev})")
    check("A1 (source) the release records the plan's destination as 'resting on': hotplate", o.support == "hotplate", f"(support {o.support})")
    check("A1 (source) the destination is consumed by the release", src._destination is None, f"(destination {src._destination})")
    world = WorldModel()                                               # the fixtures the export reads: the bench and the hotplate (as perception_switch_test.make_world)
    world.upsert(Entry("bench", "bench", (), "fixture", np.array([0.0, 0.0, 0.8]), None, {"top_z": 0.8, "top_z_known": True}, "map", 0.0))
    world.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.5, 0.0, 0.85]), None, {"height": 0.05}, "map", 0.0))
    src._export(world, clk.t)
    check("A1 (source) after set_place_destination('hotplate') and a real release, the exported beaker entry says supported_by hotplate (the record, not the height)",
          world.get(BEAKER).properties["supported_by"] == "hotplate", f"(supported_by {world.get(BEAKER).properties['supported_by']}, z {float(world.get(BEAKER).position[2]):.3f})")
    pad2 = o.estimate + np.array([-0.04, 0.0, 0.05])
    ev = src_grasp(src, hand, clk, name, pad2)
    check("A1 (source) a second grasp clears the record again", GRASP in ev and o.support is None, f"(events {ev}, support {o.support})")
    ev = hand_tick(src, hand, clk, name, p_rel + np.array([0.05, 0.0, 0.0]), rt.OPEN, 1.0)
    check("A1 (source) a second release with no destination gives 'resting on' None", RELEASE in ev and o.support is None, f"(events {ev}, support {o.support})")
    check("A1 only the string is stored: no height or size on the object",
          not (set(vars(o)) & {"support_z", "support_height", "support_size", "height", "size"}) and (o.support is None or isinstance(o.support, str)))


# ---- A3 ----------------------------------------------------------------------------------------------------------------

def a3():
    print("A3. with a pad frame: squeeze 0; vertical from the support height or the located estimate; along the fingers from the located estimate; clipped; the log")
    try:
        model = mujoco.MjModel.from_xml_path(str(ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml"))
        g = gripper_frame(model, "left")
    except (ValueError, OSError) as err:                                # the scene's meshes live in deps/ (a submodule): an empty checkout fails here
        g = None
        check("A3 gripper_frame can read the scene (its meshes are present under deps/)", False, f"({str(err).splitlines()[0]})")
    if g is not None:
        check("A3 gripper_frame gives the pad length 0.0124 m (1 mm)", abs(float(g["pad_length_m"]) - PL) < 1e-3, f"(pad length {g['pad_length_m']:.5f})")
        check("A3 gripper_frame gives the pad height 0.0237 m (1 mm)", abs(float(g["pad_height_m"]) - PH) < 1e-3, f"(pad height {g['pad_height_m']:.5f})")

    def stored(est, pad, R, support_z=None):
        """The grasp offset stored by a grasp of a beaker with base point est by a hand at pad (frame R, or None), and the grasp log."""
        fus, name = rt.make_object(est=np.asarray(est, float), sd=0.01)
        rmv = rt.RobotMoves(fus)
        sim = rt.Sim(rmv, name)
        ev, logs = grasp(sim, np.asarray(pad, float), frame=None if R is None else frame_of(R), support_z=support_z)
        if GRASP not in ev or not logs:
            return None, None
        return np.asarray(logs[0]["offset"], float), logs[0]

    e_c_b, e_t_b, e_a_b = R_BRIEF[:, 0], R_BRIEF[:, 1], R_BRIEF[:, 2]
    e_c_v, e_t_v, e_a_v = R_VERT[:, 0], R_VERT[:, 1], R_VERT[:, 2]
    up = np.array([0.0, 0.0, H / 2.0])

    # (i) the camera 3 cm off along the squeeze axis (y): the squeeze component of the stored offset is 0
    P = np.array([0.30, 0.10, 0.95])
    off, lg = stored([0.30, 0.13, 0.90], P, R_BRIEF)
    check("A3(i) the squeeze component of the stored offset is 0 with the camera 3 cm off along e_c", off is not None and abs(float(off @ e_c_b)) < 1e-12,
          f"(offset {off}, along e_c {None if off is None else float(off @ e_c_b):.6f})")

    # (ii) the support height given: the camera's height does not matter; the base point's height sets the offset
    P = np.array([0.30, 0.10, 0.955])
    off1, _ = stored([0.30, 0.10, 0.90], P, R_BRIEF, support_z=0.90)
    off2, _ = stored([0.30, 0.10, 0.92], P, R_BRIEF, support_z=0.90)
    check("A3(ii) with support_z, a camera 2 cm higher gives the same offset (1e-12)", off1 is not None and off2 is not None and np.allclose(off1, off2, atol=1e-12),
          f"(offsets {off1}, {off2})")
    check("A3(ii) with support_z the offset's height is support_z minus the pad height (-0.055 m)", off1 is not None and abs(float(off1[2]) + 0.055) < 1e-12,
          f"(offset z {None if off1 is None else float(off1[2]):.6f})")
    P_v = np.array([0.30, 0.10, 0.955])
    v1, _ = stored([0.30, 0.10, 0.90], P_v, R_VERT, support_z=0.90)
    v2, _ = stored([0.30, 0.10, 0.92], P_v, R_VERT, support_z=0.90)
    check("A3(ii, pad height vertical) with support_z, a camera 2 cm higher gives the same offset (1e-12)", v1 is not None and v2 is not None and np.allclose(v1, v2, atol=1e-12),
          f"(offsets {v1}, {v2})")
    check("A3(ii, pad height vertical) the vertical part is support_z + h/2 - pad z = -0.005 (unclipped)",
          v1 is not None and abs(float((v1 + up) @ e_t_v) + 0.005) < 1e-12, f"(vertical {None if v1 is None else float((v1 + up) @ e_t_v):.6f})")
    P_c = np.array([0.30, 0.10, 0.93])                                  # the support is 3 cm below the pad: 2 cm, clipped to half the pad height
    c1, lgc = stored([0.30, 0.10, 0.90], P_c, R_VERT, support_z=0.90)
    check("A3(ii, pad height vertical) the vertical part is clipped to +half the pad height (0.01185 m)",
          c1 is not None and abs(float((c1 + up) @ e_t_v) - HALF_H) < 1e-12 and abs(float(lgc["unclipped_d_t"]) - 0.02) < 1e-12,
          f"(vertical {None if c1 is None else float((c1 + up) @ e_t_v):.6f}, unclipped {None if lgc is None else lgc['unclipped_d_t']})")

    # (iii) no support height: the vertical part comes from the located estimate, clipped
    P = np.array([0.30, 0.10, 0.95])
    off3, lg3 = stored([0.34, 0.10, 0.90], P, R_BRIEF)                  # 4 cm off along the pad height axis (horizontal in R_BRIEF)
    check("A3(iii) with no support height the camera's 4 cm vertical offset is clipped to -half the pad height",
          off3 is not None and abs(float(off3 @ e_t_b) + HALF_H) < 1e-12 and abs(float(lg3["unclipped_d_t"]) + 0.04) < 1e-12,
          f"(vertical {None if off3 is None else float(off3 @ e_t_b):.6f}, unclipped {None if lg3 is None else lg3['unclipped_d_t']})")
    P_v = np.array([0.30, 0.10, 0.955])
    n1, _ = stored([0.30, 0.10, 0.90], P_v, R_VERT)                     # no support height; the camera right
    s1, _ = stored([0.30, 0.10, 0.90], P_v, R_VERT, support_z=0.90)
    check("A3(iii, pad height vertical) with the camera right, no support height gives the same offset as the support height",
          n1 is not None and s1 is not None and np.allclose(n1, s1, atol=1e-12), f"(offsets {n1}, {s1})")
    n2, _ = stored([0.30, 0.10, 0.92], P_v, R_VERT)                     # the camera 2 cm high: the vertical part 0.015, clipped
    check("A3(iii, pad height vertical) the camera's vertical 0.015 m is clipped to +half the pad height",
          n2 is not None and abs(float((n2 + up) @ e_t_v) - HALF_H) < 1e-12, f"(vertical {None if n2 is None else float((n2 + up) @ e_t_v):.6f})")

    # (iv) 5 cm along the fingers from the located estimate: clipped to half the pad length
    P = np.array([0.30, 0.10, 0.95])
    off4, lg4 = stored([0.30, 0.10, 0.95], P, R_BRIEF)                  # the centre is 5 cm along e_a (vertical in R_BRIEF)
    check("A3(iv) 5 cm along the fingers is clipped to +half the pad length (0.0062 m)",
          off4 is not None and abs(float((off4 + up) @ e_a_b) - HALF_L) < 1e-12, f"(along {None if off4 is None else float((off4 + up) @ e_a_b):.6f})")
    P_v = np.array([0.30, 0.10, 0.955])
    off5, _ = stored([0.34, 0.10, 0.955], P_v, R_VERT)                  # 4 cm along e_a (the grasp needs the pad on the beaker: 4.5 cm is the limit)
    check("A3(iv, pad height vertical) 4 cm along the fingers is clipped to +half the pad length",
          off5 is not None and abs(float((off5 + up) @ e_a_v) - HALF_L) < 1e-12, f"(along {None if off5 is None else float((off5 + up) @ e_a_v):.6f})")

    # (v) the grasp log keeps the parts
    check("A3(v) the grasp log holds the pad length, pad height and support height (None here)",
          lg4 is not None and abs(lg4["pad_length_m"] - PL) < 1e-12 and abs(lg4["pad_height_m"] - PH) < 1e-12 and lg4["support_z"] is None,
          f"(log {None if lg4 is None else {k: lg4[k] for k in ('pad_length_m', 'pad_height_m', 'support_z')}})")
    check("A3(v) the log keeps the unclipped values (along the fingers 0.05 m; the clipped one 0.0062 m)",
          lg4 is not None and abs(float(lg4["unclipped_d_a"]) - 0.05) < 1e-12 and abs(float(lg4["d_a"]) - HALF_L) < 1e-12,
          f"(unclipped {None if lg4 is None else lg4['unclipped_d_a']}, clipped {None if lg4 is None else lg4['d_a']})")
    _, lgs = stored([0.30, 0.10, 0.90], np.array([0.30, 0.10, 0.955]), R_BRIEF, support_z=0.90)
    check("A3(v) the log keeps the support height when one is given (0.90)", lgs is not None and abs(float(lgs["support_z"]) - 0.90) < 1e-12,
          f"(support_z {None if lgs is None else lgs['support_z']})")

    # (vi) no frame: the old offset, estimate minus pad
    P = np.array([0.30, 0.10, 0.95])
    off6, lg6 = stored([0.30, 0.13, 0.90], P, None)
    check("A3(vi) with no frame the offset is the object estimate minus the pad (the old rule)",
          off6 is not None and np.allclose(off6, np.array([0.30, 0.13, 0.90]) - P, atol=1e-12), f"(offset {off6})")


# ---- A4 ----------------------------------------------------------------------------------------------------------------

def a4():
    print("A4. the release sd per direction with a pad frame; the beaker's sd is the largest of the three (row M996)")

    def released(pick_sd, R):
        fus, name = rt.make_object(est=EST0, sd=pick_sd)
        rmv = rt.RobotMoves(fus)
        sim = rt.Sim(rmv, name)
        ev, _ = grasp(sim, PAD_G, frame=None if R is None else frame_of(R))
        ev2, _ = drive(sim, np.array([0.45, -0.05, 1.00]), rt.OPEN, +1.0)
        return fus.objects[name], rmv, ev + ev2

    o, rmv, ev = released(0.004, R_BRIEF)
    check("A4 (pick-up sd 4 mm) the grasp and the release happen", GRASP in ev and RELEASE in ev, f"(events {ev})")
    rs = rmv.release_sd or {}
    check("A4 release_sd has the three named keys", set(rs) == {"squeeze", "vertical", "along_fingers"}, f"(keys {sorted(rs)})")
    check("A4 squeeze and vertical are sqrt(grasp_centred_sd^2 + slip_sd^2) (0.0051 m)",
          abs(rs["squeeze"] - math.sqrt(GC ** 2 + SLIP ** 2)) < 1e-12 and abs(rs["vertical"] - math.sqrt(GC ** 2 + SLIP ** 2)) < 1e-12 and abs(rs["squeeze"] - 0.0051) < 1e-4,
          f"(squeeze {rs.get('squeeze')}, vertical {rs.get('vertical')})")
    want_along = math.sqrt(0.004 ** 2 + SLIP ** 2)
    check("A4 along the fingers, pick-up sd below the pad length: sqrt(4 mm^2 + slip^2)", abs(rs["along_fingers"] - want_along) < 1e-12,
          f"(along {rs.get('along_fingers')}, want {want_along})")
    check("A4 the beaker's sd after the release is the largest of the three", abs(o.sigma_m - max(rs.values())) < 1e-12, f"(sd {o.sigma_m:.6f})")

    o, rmv, ev = released(0.05, R_BRIEF)
    rs = rmv.release_sd or {}
    want_along = math.sqrt(PL ** 2 + SLIP ** 2)
    check("A4 along the fingers, pick-up sd 5 cm: capped at the pad length: sqrt(pad length^2 + slip^2)", abs(rs.get("along_fingers", -1) - want_along) < 1e-12,
          f"(along {rs.get('along_fingers')}, want {want_along})")
    check("A4 the beaker's sd after that release is the along-fingers value", abs(o.sigma_m - want_along) < 1e-12, f"(sd {o.sigma_m:.6f})")

    o, rmv, ev = released(0.004, None)
    check("A4 with no frame: the sd is slip_sd_m and release_sd is None", abs(o.sigma_m - SLIP) < 1e-12 and rmv.release_sd is None,
          f"(sd {o.sigma_m:.6f}, release_sd {rmv.release_sd})")


# ---- A5 ----------------------------------------------------------------------------------------------------------------

class World6:
    """What the chain reads from the world for the support rules: a hotplate whose footprint is centred at plate_xy with its top at plate_z, the bench
    top at dl.BENCH_Z, and the beaker entry's properties (None: no beaker entry). As perception_postplace_test's World6."""

    def __init__(self, plate_xy, plate_z, beaker_props=None):
        self.plate_xy, self.plate_z, self.beaker_props = plate_xy, plate_z, beaker_props

    def get(self, name):
        if name == "hotplate":
            return SimpleNamespace(position=np.array([self.plate_xy[0], self.plate_xy[1], 0.2]), properties={})
        if name == "bench":
            return SimpleNamespace(position=np.zeros(3), properties={"top_z": dl.BENCH_Z})
        if name == "beaker" and self.beaker_props is not None:
            return SimpleNamespace(properties=self.beaker_props)
        raise KeyError(name)

    def plate_top_z(self):
        return self.plate_z


def pose6(base_z, zc, ang):
    """The camera at horizontal distance dl.D_HORIZ and height zc, aimed at the box centre of a beaker standing at (0, 0, base_z)."""
    cam = np.array([dl.D_HORIZ * np.cos(ang), dl.D_HORIZ * np.sin(ang), zc])
    return cam, dl.look_at_pose(cam, np.array([0.0, 0.0, base_z + 0.5 * dl.H_BEAKER]))


def box6(cam, R, base_z):
    """The unoccluded box of a beaker standing at (0, 0, base_z), as the model expects it."""
    w, h = dl.expected_box_px(np.array([0.0, 0.0, base_z]), cam, R, dl.FOVY, dl.W, dl.HH, dl.H_BEAKER, dl.R_BEAKER)
    uc, vc = dl.project([0.0, 0.0, base_z + 0.5 * dl.H_BEAKER], cam, R)
    return (uc - w / 2.0, vc - h / 2.0, uc + w / 2.0, vc + h / 2.0)


def choice_of(src):
    """(rule, surface) of the last sighting's support-surface choice (None, None when there is none)."""
    d = src._diag_surface or {}
    return d.get("rule"), d.get("surface")


def a5():
    print("A5. a drop places the beaker at hand plus offset; the 'resting on' record; only map surfaces are known while unsettled")
    # (a) a squeeze loss
    fus, name = rt.make_object(est=EST0, sd=0.01)
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    grasp(sim, PAD_G)
    o = fus.objects[name]
    off = o.estimate - PAD_G
    p_last = PAD_G + np.array([0.05, -0.02, 0.20])
    ev, _ = drive(sim, p_last, rt.GRIP, 0.0)
    check("A5(a) a squeeze loss is drop:pressure", ev == ["drop:pressure"], f"(events {ev})")
    check("A5(a) the drop places the beaker at the hand plus the offset, not the bare hand", np.allclose(o.estimate, p_last + off, atol=1e-12),
          f"(estimate {np.round(o.estimate, 4)}, want {np.round(p_last + off, 4)})")
    want_sd = max(SLIP, float(p_last[2]) / REACH)
    check("A5(a) its sd is max(slip sd, hand height / reach_sd_n)", abs(o.sigma_m - want_sd) < 1e-12, f"(sd {o.sigma_m:.6f}, want {want_sd:.6f})")

    # (b) the 'resting on' record
    fus, name = rt.make_object(est=EST0, sd=0.01)
    o = fus.objects[name]
    o.support = "hotplate"
    moved = {"clear": True, "surface_bare": True, "object_present": False,
             "nearby_unknown_sighting": {"estimate": EST0 + np.array([0.05, 0.0, 0.0]), "sigma_m": 0.01, "name": None}}
    v = apply_look(fus, name, moved)
    check("A5(b) a MOVED look clears the 'resting on' record", v.kind == MOVED and o.support is None, f"(verdict {v.kind}, support {o.support})")

    fus, name = rt.make_object(est=EST0, sd=0.01)
    o = fus.objects[name]
    o.support = "hotplate"
    fus.mark_moved_by_surface(name)
    check("A5(b) mark_moved_by_surface clears it", o.support is None and o.moved_flag == "moved", f"(support {o.support}, flag {o.moved_flag})")

    fus, name = rt.make_object(est=EST0, sd=0.01)
    fus.set_unsettled(name, True)
    hand, clk = Hand(), Clock()
    src = make_src(fus, hand)
    o = fus.objects[name]
    src._diag_surface = {"surface": "hotplate", "rule": "world", "scores": {}, "old_rule_surface": "hotplate"}   # the latest sighting's surface
    ev = hand_tick(src, hand, clk, name, None, rt.OPEN, 0.0, n=3, seen=[rt.sighting(EST0)])
    check("A5(b) three resting looks settle the beaker (source event)", SETTLED in ev, f"(events {ev})")
    check("A5(b) the settle sets 'resting on' from the latest sighting's surface: hotplate", o.support == "hotplate", f"(support {o.support})")

    # (c) the unsettled beaker: the hotplate is not a known height (rules 2 to 4 use the map surfaces only)
    cfg6 = dict(dl.PERCEPTION_CFG, visible_features=False)
    plate_z = dl.BENCH_Z + 0.07
    zc = dl.BENCH_Z + 0.2
    cam, R = pose6(dl.BENCH_Z, zc, 0.3)
    box_c = box6(cam, R, dl.BENCH_Z)
    mid = np.array([0.0, 0.0, dl.BENCH_Z + 0.5 * dl.H_BEAKER])
    t_cross = (plate_z + 0.5 * dl.H_BEAKER - zc) / (mid[2] - zc)
    cross = cam + t_cross * (mid - cam)                                 # the plate's centre: the hotplate is a valid candidate (as postplace 6(c))
    world_hot = World6((float(cross[0]), float(cross[1])), plate_z, {"supported_by": "hotplate"})

    src = dl.make_source(cfg6)                                          # unsettled: a fused beaker on the bench, not yet seen resting
    src.fusion._new_object(Sighting(BEAKER, np.array([0.0, 0.0, dl.BENCH_Z]), 0.005, 0.002), 0.0, cam, -R[:, 2])
    src.fusion.set_unsettled(next(iter(src.fusion.objects)), True)
    src._sighting(world_hot, dl.detection(box_c), dl.frame(cam, R))
    rule, surf = choice_of(src)
    check("A5(c) unsettled, the world says hotplate: the world rule does not choose the hotplate", rule != "world" and surf != "hotplate",
          f"(rule {rule}, surface {surf})")
    check("A5(c) unsettled: the choice is a map surface (bench or floor)", surf in ("bench", "floor"), f"(rule {rule}, surface {surf})")

    src = dl.make_source(cfg6)                                          # settled: the same sighting, the world rule chooses the hotplate
    s = src._sighting(world_hot, dl.detection(box_c), dl.frame(cam, R))
    check("A5(c) settled, the world says hotplate: the world rule chooses the hotplate", choice_of(src) == ("world", "hotplate"), f"({choice_of(src)})")
    check("A5(c) settled: the height is the plate top (1e-6)", s is not None and abs(float(s.pos[2]) - plate_z) < 1e-6,
          f"(z {None if s is None else float(s.pos[2]):.6f})")
    print("  --  A5(d) the depth rule (rule 1 may still choose the hotplate while unsettled): NOT BUILT, needs a depth-image fixture")


# ---- A6 ----------------------------------------------------------------------------------------------------------------

def a6():
    print("A6. viewpoints are cleared at a grasp, a release, a push and a drop; the first look after a clear adds evidence")
    fus, name = rt.make_object(est=EST0, sd=0.01)
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    o = fus.objects[name]
    d0, _ = look(fus, name, EST0)
    check("A6 grasp: before it, a look from the used camera pose adds no evidence", abs(d0) < 1e-9 and len(o.viewpoints) == 1, f"(prec +{d0:.3g}, viewpoints {len(o.viewpoints)})")
    ev, _ = grasp(sim, PAD_G)
    check("A6 grasp: the grasp clears the viewpoints", GRASP in ev and len(o.viewpoints) == 0, f"(events {ev}, viewpoints {len(o.viewpoints)})")
    p_rel = np.array([0.45, -0.05, 1.00])
    ev, _ = drive(sim, p_rel, rt.OPEN, +1.0)
    check("A6 release: the release clears the viewpoints", RELEASE in ev and len(o.viewpoints) == 0, f"(events {ev}, viewpoints {len(o.viewpoints)})")
    d1, claimed = look(fus, name, o.estimate)
    check("A6 release: the first look after it counts (prec grows) and is claimed", d1 > 0 and claimed == {0: name}, f"(prec +{d1:.3g}, claimed {claimed})")
    d2, _ = look(fus, name, o.estimate)
    check("A6 release: a repeat from the same camera pose adds nothing", abs(d2) < 1e-9, f"(prec +{d2:.3g})")

    fus, name = rt.make_object(est=EST0, sd=0.01)
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    o = fus.objects[name]
    d0, _ = look(fus, name, EST0)
    check("A6 push: before it, a look adds no evidence", abs(d0) < 1e-9, f"(prec +{d0:.3g})")
    pad0 = EST0 + np.array([-0.040, 0.0, 0.05])
    ev, _ = drive(sim, pad0, rt.OPEN, -rt.SQUEEZE)
    for k in range(1, 11):
        e, _ = drive(sim, pad0 + np.array([0.006 * k, 0.0, 0.0]), rt.OPEN, -rt.SQUEEZE)
        ev += e
    e, _ = drive(sim, pad0 + np.array([0.06, 0.0, 0.0]), rt.OPEN, -rt.SQUEEZE, n=5)
    ev += e
    check("A6 push: a 6 cm press gives PUSH and clears the viewpoints", PUSH in ev and len(o.viewpoints) == 0, f"(events {ev}, viewpoints {len(o.viewpoints)})")
    d1, claimed = look(fus, name, o.estimate)
    check("A6 push: the first look after it counts (prec grows)", d1 > 0 and claimed == {0: name}, f"(prec +{d1:.3g}, claimed {claimed})")

    fus, name = rt.make_object(est=EST0, sd=0.01)
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    o = fus.objects[name]
    grasp(sim, PAD_G)
    p_last = PAD_G + np.array([0.05, -0.02, 0.20])
    ev, _ = drive(sim, p_last, rt.GRIP, 0.0)
    check("A6 drop: the drop clears the viewpoints", ev == ["drop:pressure"] and len(o.viewpoints) == 0, f"(events {ev}, viewpoints {len(o.viewpoints)})")
    d1, claimed = look(fus, name, o.estimate)
    check("A6 drop: the first look after it counts (prec grows)", d1 > 0 and claimed == {0: name}, f"(prec +{d1:.3g}, claimed {claimed})")


# ---- A7 ----------------------------------------------------------------------------------------------------------------

def a7():
    print("A7. sighting slip rule while held (row M996): one disagreeing look is logged; slip_looks_n in a row is a slip")
    far = EST0 + np.array([0.10, 0.0, 0.0])                             # 10 cm from the hand-predicted position: disagrees
    agree = EST0.copy()                                                 # the hand-predicted position itself (the pad plus the offset): agrees
    near = EST0 + np.array([0.02, 0.0, 0.0])                            # 2 cm with sd 1 cm: inside 3 sd (3 cm): agrees

    def held():
        fus, name = rt.make_object(est=EST0, sd=0.01)
        rmv = rt.RobotMoves(fus)
        sim = rt.Sim(rmv, name)
        grasp(sim, PAD_G)
        return fus, name, rmv, sim, fus.objects[name]

    def look_tick(sim, p=None, sg=0.01):
        return drive(sim, PAD_G, rt.GRIP, -rt.SQUEEZE, slip=() if p is None else [(p, sg)])[0]

    fus, name, rmv, sim, o = held()
    ev = look_tick(sim, far)
    check("A7 one disagreeing look: no drop, still held", ev == [] and rmv.is_held(name), f"(events {ev})")
    check("A7 one disagreeing look is logged as camera_disagrees", "camera_disagrees" in rmv.notes, f"(notes {rmv.notes})")

    fus, name, rmv, sim, o = held()
    per = [look_tick(sim, p) for p in (far, agree, far, far)]
    check("A7 disagree, agree, disagree, disagree: no drop (the agreeing look reset the run)", per == [[], [], [], []] and rmv.is_held(name), f"(events {per})")
    ev = look_tick(sim, far)
    check("A7 the next disagreeing look is the third in a row after the reset: drop:slip", ev == ["drop:slip"] and not o.held, f"(events {ev})")

    fus, name, rmv, sim, o = held()
    per = [look_tick(sim, far) for _ in range(3)]
    check("A7 slip_looks_n (3) disagreeing looks in a row: no drop on the first two, drop:slip on the third",
          per == [[], [], ["drop:slip"]] and not o.held, f"(events {per})")
    check("A7 the slip is a drop: look_needed and unsettled", o.look_needed and o.unsettled)

    fus, name, rmv, sim, o = held()
    ev = look_tick(sim, near)
    check("A7 a look 2 cm away with sd 1 cm is inside 3 sd: not a disagreement", ev == [] and "camera_disagrees" not in rmv.notes and rmv.is_held(name),
          f"(events {ev}, notes {rmv.notes})")

    fus, name, rmv, sim, o = held()
    per = [look_tick(sim, far), look_tick(sim, far)]
    per += [look_tick(sim) for _ in range(5)]                           # five ticks with no look
    per += [look_tick(sim, far)]
    check("A7 ticks with no look do not change the run: two looks, five ticks without, one more: drop:slip on that one",
          per[:2] == [[], []] and per[-1] == ["drop:slip"] and all(p == [] for p in per[2:-1]), f"(events {per})")

    fus, name, rmv, sim, o = held()
    ev, _ = drive(sim, PAD_G, rt.GRIP, 0.0, slip=())
    check("A7 the hand-sensed drop (squeeze lost) is immediate with no look: drop:pressure", ev == ["drop:pressure"], f"(events {ev})")


# ---- A8 ----------------------------------------------------------------------------------------------------------------

def a8():
    print("A8. visible_fix on the 4-edge fixture: the default covariance is the linear one; shifted_box_covariance True gives 16 extra fits")
    k_px = 1.5 * 54.0 / 60.0
    pair = np.zeros((4, 4))
    pair[0, 0] = pair[0, 2] = pair[2, 0] = pair[2, 2] = pair[1, 1] = pair[1, 3] = pair[3, 1] = pair[3, 3] = 1.0
    ec = (9.0 + 2.0) * k_px ** 2 * pair + 2.0 * k_px ** 2 * np.eye(4)
    ef = 9.0 * k_px ** 2 * pair
    sig_px, off_px = k_px * math.sqrt(11.0 + 1.0), 3.0 * k_px
    cam, R = vt.camera(0.9, 0.7, 0.9)
    tb = tuple(vt.true_box(cam, R))
    start = vt.centre_hit(tb, cam, R)[0][:2]
    raster = float(PERCEPTION_CFG["visible_feature_raster_px"])

    def fit(cfg):
        return visible_fix(tb, sig_px, off_px, cam, R, vt.FOVY, vt.W, vt.HH, vt.BENCH_Z, vt.H_BEAKER, vt.R_BEAKER, vt.COEF, start,
                           vt.TOL, 0.2, 3, cfg=cfg, edge_cov=ec, edge_cov_floor=ef)

    f0 = fit(PERCEPTION_CFG)
    check("A8 default: four edges used", f0 is not None and len(f0.edges) == 4, f"(edges {None if f0 is None else f0.edges})")
    check("A8 default: n_fits is 0 (the linear covariance)", f0 is not None and f0.n_fits == 0, f"(n_fits {None if f0 is None else f0.n_fits})")
    if f0 is not None:
        seen = np.array(tb, float)
        cam_t = (cam, R, vt.FOVY, float(vt.W), float(vt.HH))
        lin = edge_covariance(f0.pos[:2], (0, 1, 2, 3), seen, vt.BENCH_Z, cam_t, vt.H_BEAKER, vt.R_BEAKER, 1.0, ec, raster)
        want = lin + f0.bias_m ** 2 * np.outer(f0.los, f0.los)
        check("A8 default: the covariance is the linear edge covariance (plus the M710 term along the line of sight)",
              f0.cov is not None and np.allclose(f0.cov, want, atol=1e-12), f"(max diff {0 if f0.cov is None else float(np.max(np.abs(f0.cov - want))):.3g})")
    f1 = fit({**PERCEPTION_CFG, "shifted_box_covariance": True})
    check("A8 shifted_box_covariance True: n_fits is 16", f1 is not None and f1.n_fits == 16, f"(n_fits {None if f1 is None else f1.n_fits})")


# ---- A9 ----------------------------------------------------------------------------------------------------------------

def a9():
    print("A9. rebuild_evidence and _resurface: a sighting on the old surface is located again on the new one (row A9; stub locator)")
    cam1, f1 = np.array([0.0, -1.0, 1.0]), np.array([0.0, 1.0, -0.5])
    cam2, f2 = np.array([1.5, -1.0, 1.0]), np.array([-0.5, 1.0, -0.5])

    fus = PerceptionFusion(PERCEPTION_CFG)                              # rebuild with the same sightings reproduces the estimate, sd and prec
    s1, s2 = Sighting(BEAKER, np.array([0.30, 0.10, 0.80]), 0.02, 0.01), Sighting(BEAKER, np.array([0.31, 0.12, 0.80]), 0.03, 0.01)
    fus._new_object(s1, 0.0, cam1, f1)
    o = fus.objects["beaker_0"]
    fus._add_evidence(o, s2, cam2, f2)
    est0, sd0, prec0 = o.estimate.copy(), o.sigma_m, o.prec
    fus.rebuild_evidence("beaker_0", [s1, s2])
    check("A9 rebuild with the same sightings reproduces estimate, sd and prec", np.allclose(o.estimate, est0, atol=1e-12) and abs(o.sigma_m - sd0) < 1e-12
          and abs(o.prec - prec0) < 1e-9 * max(1.0, prec0), f"(estimate {o.estimate}, was {est0})")

    class Stub:
        """A world for _resurface: it is only passed through to the stub locator."""

    def make_src(calls):
        src = S.PerceptionSource.__new__(S.PerceptionSource)
        src.fusion = PerceptionFusion(PERCEPTION_CFG)
        src.stats = {"resurfaced": 0}
        src.last_prediction = "keep"
        src._diag_surface = {"surface": "keep"}
        src._sight_path, src._diag_fix, src._diag_pred = "keep", "keep", "keep"

        def fake_sighting(world, det, fr, forced_surface=None):
            calls.append((det, fr, forced_surface))
            new = Sighting(BEAKER, np.array([0.9, 0.9, 0.8]), 0.02, 0.01)            # the re-located sighting, on the new surface
            new.tag = {"det": det, "frame": fr, "surface": forced_surface}
            src._diag_surface = {"surface": "changed"}
            src._sight_path = "changed"
            return new

        src._sighting = fake_sighting
        return src

    def tagged(surface, det):
        s = Sighting(BEAKER, np.array([0.3, 0.1, 0.8]), 0.02, 0.01)
        s.tag = {"det": det, "frame": "F", "surface": surface}
        return s

    calls = []
    src = make_src(calls)
    old = tagged("hotplate", "D_old")
    src.fusion._new_object(old, 0.0, cam1, f1)
    o = src.fusion.objects["beaker_0"]
    now = tagged("bench", "D_now")
    src.fusion._add_evidence(o, now, cam2, f2)                          # this tick's claimed sighting, on the bench
    src._resurface(Stub(), [now], {0: "beaker_0"})
    check("A9 the older sighting (hotplate) is located again on the bench", len(calls) == 1 and calls[0][0] == "D_old" and calls[0][2] == "bench",
          f"(calls {[(c[0], c[2]) for c in calls]})")
    check("A9 the object's estimate is the weighted mean of the re-located and the new sighting (equal sd: (0.6, 0.5, 0.8))",
          np.allclose(o.estimate, [0.6, 0.5, 0.8], atol=1e-9), f"(estimate {o.estimate})")
    check("A9 stats['resurfaced'] is 1", src.stats["resurfaced"] == 1, f"(stats {src.stats})")
    check("A9 the logging fields are restored after the re-location", src._diag_surface == {"surface": "keep"} and src._sight_path == "keep" and src.last_prediction == "keep")
    calls.clear()
    src._resurface(Stub(), [now], {0: "beaker_0"})
    check("A9 the same surface again: nothing is re-located", len(calls) == 0 and src.stats["resurfaced"] == 1, f"(calls {len(calls)}, stats {src.stats})")

    calls2 = []
    src2 = make_src(calls2)
    src2.fusion._new_object(Sighting(BEAKER, np.array([0.3, 0.1, 0.8]), 0.02, 0.01), 0.0, cam1, f1)   # untagged: the depth path
    src2._resurface(Stub(), [now], {0: "beaker_0"})
    check("A9 untagged (depth-path) evidence is never re-located", len(calls2) == 0 and src2.stats["resurfaced"] == 0, f"(calls {len(calls2)})")


# ---- CONFIG ------------------------------------------------------------------------------------------------------------

def config():
    print("CONFIG. the PROVISIONAL values")
    check("CONFIG grasp_centred_sd_m is 0.001", ROBOT_MOVES_CFG["grasp_centred_sd_m"] == 0.001, f"({ROBOT_MOVES_CFG['grasp_centred_sd_m']})")
    check("CONFIG slip_looks_n is 3", ROBOT_MOVES_CFG["slip_looks_n"] == 3, f"({ROBOT_MOVES_CFG['slip_looks_n']})")
    check("CONFIG slip_gate_sigma is 3.0", ROBOT_MOVES_CFG["slip_gate_sigma"] == 3.0, f"({ROBOT_MOVES_CFG['slip_gate_sigma']})")
    check("CONFIG PERCEPTION_CFG shifted_box_covariance is False", PERCEPTION_CFG["shifted_box_covariance"] is False, f"({PERCEPTION_CFG['shifted_box_covariance']})")
    check("CONFIG slip_check_m is still in ROBOT_MOVES_CFG", "slip_check_m" in ROBOT_MOVES_CFG)


def main():
    for part in (a1, a3, a4, a5, a6, a7, a8, a9, config):
        part()
        print()
    if FAILS:
        print(f"FAIL ({len(FAILS)} failed): " + ", ".join(FAILS))
        return 1
    print("PASS (all checks)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
