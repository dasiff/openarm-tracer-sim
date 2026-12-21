"""Camera housing is not a known occluder (row M989 amended, David Dec 21; PROVISIONAL). Pure synthetic shapes, no MuJoCo model, no simulation.

  1. "the camera housing is not an occluder": known_occluders.drop_camera_shapes removes
     (i) a box named eagle_cam_body_box that contains the camera's optical centre,
     (ii) an unnamed box that contains the camera's optical centre,
     (iii) a sphere that contains the camera's optical centre,
     and keeps (iv) a box beside the camera and a sphere not containing it;
     (v) kept plus removed together equal the input in count.

Run: python experiments/perception_postplace_test.py   (exit 0 = pass).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import known_occluders as ko  # noqa: E402
from src.perception import clear_pixels as cp  # noqa: E402
from src.task_config import PERCEPTION_CFG  # noqa: E402

import perception_robot_moves_test as rt  # noqa: E402  (the grasp and push helpers, and the constants, of the robot-moves test)

FAILS = []
HOUSING = ("eagle_cam_body_box",)
CAM = np.array([0.0, 0.0, 0.0])


def check(name, cond, detail=""):
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def box(centre, half, geom="", R=None):
    return {"kind": "box", "centre": np.asarray(centre, float), "R": np.eye(3) if R is None else np.asarray(R, float),
            "half": np.asarray(half, float), "geom": geom}


def sphere(centre, r, geom=""):
    return {"kind": "sphere", "centre": np.asarray(centre, float), "r": float(r), "geom": geom}


def go_t(sim, pad, travel, force, target, n=1):
    """n ticks of one hand's signals with the gripper target: like rt.Sim.go, but the hand is the 4-tuple (pad, travel, force, target) (row M992).
    Returns the events of the ticks (a list)."""
    ev = []
    for _ in range(n):
        sim.k += 1
        hands = {"left": (None if pad is None else np.asarray(pad, float), float(travel), float(force), float(target))}
        ev += sim.rm.step(sim.t, sim.name, hands)
    return ev


def main():
    print("1. the camera housing is not an occluder")
    named_box = box([0.0, 0.0, 0.0], [0.05, 0.05, 0.05], geom="eagle_cam_body_box")
    unnamed_box = box([0.01, 0.0, 0.0], [0.05, 0.05, 0.05], geom="")
    cam_sphere = sphere([0.0, 0.01, 0.0], 0.05, geom="some_link")
    beside_box = box([0.5, 0.0, 0.0], [0.05, 0.05, 0.05], geom="arm_link")
    far_sphere = sphere([0.5, 0.0, 0.0], 0.05, geom="arm_link_sphere")
    shapes = [named_box, unnamed_box, cam_sphere, beside_box, far_sphere]

    kept, removed = ko.drop_camera_shapes(shapes, CAM, HOUSING)
    check("(i) a box named eagle_cam_body_box that contains the camera is removed", any(s is named_box for s in removed) and not any(s is named_box for s in kept), "")
    check("(ii) an unnamed box that contains the camera is removed", any(s is unnamed_box for s in removed) and not any(s is unnamed_box for s in kept), "")
    check("(iii) a sphere that contains the camera is removed", any(s is cam_sphere for s in removed) and not any(s is cam_sphere for s in kept), "")
    check("(iv) a box beside the camera is kept", any(s is beside_box for s in kept), "")
    check("(iv) a sphere not containing the camera is kept", any(s is far_sphere for s in kept), "")
    check("(v) kept plus removed equal the input in count", len(kept) + len(removed) == len(shapes), f"({len(kept)} + {len(removed)} vs {len(shapes)})")
    check("kept keeps the original order", [id(s) for s in kept] == [id(beside_box), id(far_sphere)], "")

    pad0 = np.array([rt.EST0[0] - 0.040, rt.EST0[1], rt.BENCH_Z + 0.05])              # the pad touches the beaker's side (as rt test 1)

    print("2. a release is recognised at the start of opening, from the gripper target (row M992)")
    fus, name = rt.make_object()
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    ev = []
    for k in range(10):                                                     # closing from open to the grip width, target 0.0 (closing on the object)
        ev += go_t(sim, pad0, max(rt.GRIP, rt.OPEN - 0.0008 * (k + 1)), -rt.SQUEEZE, 0.0)
    ev += go_t(sim, pad0, rt.GRIP, -rt.SQUEEZE, 0.0, n=20)
    check("2. closing on the beaker with the target at 0.0 gives GRASP", rt.GRASP in ev, f"(events {ev})")
    ev = go_t(sim, pad0, rt.GRIP, -rt.SQUEEZE, 0.0, n=5)
    check("2. five more ticks at the same values give no events", ev == [], f"(events {ev})")
    ev = go_t(sim, pad0, rt.GRIP, 0.0, rt.OPEN)                             # the squeeze fell and the target is open; the fingers have not moved
    o = fus.objects[name]
    check("2. the first tick with the target open gives exactly [RELEASE] (no drop)", ev == [rt.RELEASE], f"(events {ev})")
    check("2. the object is not held", not o.held and not rmv.is_held(name))
    check("2. estimate equal to the pad", np.allclose(o.estimate, pad0, atol=1e-12), f"(estimate {np.round(o.estimate, 4)})")
    check("2. sd equals slip_sd_m", abs(o.sigma_m - rt.ROBOT_MOVES_CFG["slip_sd_m"]) < 1e-12, f"(sd {o.sigma_m:.5f})")
    check("2. the notes say release_by_target", "release_by_target" in rmv.notes, f"(notes {rmv.notes})")
    check("2. the notes do not say finger_opening_5mm (the fingers have not moved 5 mm)", "finger_opening_5mm" not in rmv.notes, f"(notes {rmv.notes})")

    print("3. pressing with the target open is a push, not a grasp (row M992)")
    fus, name = rt.make_object()
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    ev = go_t(sim, pad0, rt.GRIP, -rt.SQUEEZE, rt.OPEN)                     # the pad touches the beaker's side; fingers at the grip width; target open
    for k in range(1, 11):                                                  # 6 cm of travel in 10 ticks (as rt test 1), then hold
        ev += go_t(sim, pad0 + np.array([0.006 * k, 0.0, 0.0]), rt.GRIP, -rt.SQUEEZE, rt.OPEN)
    ev += go_t(sim, pad0 + np.array([0.06, 0.0, 0.0]), rt.GRIP, -rt.SQUEEZE, rt.OPEN, n=29)
    check("3(a) the open target with a press gives PUSH", rt.PUSH in ev, f"(events {ev})")
    check("3(a) the open target with a press gives no GRASP", rt.GRASP not in ev, f"(events {ev})")

    fus, name = rt.make_object()
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    ev = go_t(sim, pad0, rt.GRIP, -rt.SQUEEZE, 0.0, n=40)                   # the same pad, stopped; target 0.0 (closing on the object)
    check("3(b) the closed target with a squeeze and stopped fingers gives GRASP", rt.GRASP in ev, f"(events {ev})")
    check("3(b) the closed target gives no PUSH", rt.PUSH not in ev, f"(events {ev})")

    print("4. after a drop, reseed keeps the hand-based estimate as its start (row M993)")
    fus, name = rt.make_object()
    fus.set_position(name, np.array([0.30, 0.10, 1.00]), 0.05)                 # the hand-based estimate, sd 5 cm
    o = fus.objects[name]
    o.viewpoints = [(rt.CAM + np.array([2.0, 0.0, 0.0]), rt.FWD.copy())]       # the earlier looks (before the pick) were from another camera pose
    items = [rt.sighting([0.31, 0.10, 1.00], 0.005) for _ in range(3)]        # three resting sightings, all from the same viewpoint
    fus.reseed(name, items)
    want_prec = 1.0 / 0.05 ** 2 + 1.0 / 0.005 ** 2
    check("4(a) prec is the hand-based precision plus one sighting's (the three same-viewpoint items count once)",
          abs(o.prec - want_prec) <= 1e-6 * want_prec, f"(prec {o.prec:.6g}, want {want_prec:.6g})")
    wmean = (0.30 / 0.0025 + 0.31 / 2.5e-5) / (1.0 / 0.0025 + 1.0 / 2.5e-5)
    check("4(a) estimate x is between 0.30 and 0.31", 0.30 <= o.estimate[0] <= 0.31, f"(x {o.estimate[0]:.6f})")
    check("4(a) estimate x is within 1 mm of the inverse-variance weighted mean", abs(o.estimate[0] - wmean) < 1e-3,
          f"(x {o.estimate[0]:.6f}, weighted mean {wmean:.6f})")
    check("4(a) the resting viewpoint was added once to the earlier one (2 viewpoints)", len(o.viewpoints) == 2, f"(viewpoints {len(o.viewpoints)})")

    fus, name = rt.make_object()                                                # (c) the rule is the normal one: a viewpoint already used counts once
    fus.set_position(name, np.array([0.30, 0.10, 1.00]), 0.05)
    o = fus.objects[name]                                                       # make_object's first viewpoint is the same camera pose as the items
    prec0 = o.prec
    fus.reseed(name, [rt.sighting([0.31, 0.10, 1.00], 0.005) for _ in range(3)])
    check("4(c) items from an already used viewpoint add no evidence (the same test as update)", abs(o.prec - prec0) < 1e-9, f"(prec {o.prec:.6g}, was {prec0:.6g})")

    fus, name = rt.make_object()
    fus.set_position(name, [0.30, 0.10, 1.00], 0.005)
    o = fus.objects[name]
    est0 = o.estimate.copy()
    fus.reseed(name, [rt.sighting([0.50, 0.10, 1.00], 0.005)])                 # 20 cm away: beyond 3 sd
    check("4(b) a sighting beyond 3 sd leaves the estimate unchanged", np.allclose(o.estimate, est0, atol=1e-12),
          f"(estimate {np.round(o.estimate, 4)})")
    check("4(b) it asks for a look for unknown_sighting", bool(o.look_needed) and o.look_reason == "unknown_sighting",
          f"(look {o.look_needed}, reason {o.look_reason})")

    print("5. depth only from pixels no known occluder covers (row M993)")
    cam0 = np.zeros(3)
    eye = np.eye(3)
    depth = np.ones((200, 200))
    box5 = (60, 60, 140, 140)
    central = 40 * 40
    none_mask = cp.occluder_mask([], cam0, eye, 60.0, 200, 200, 1.0)
    base = cp.clear_depth_samples(depth, box5, none_mask, 0.5)
    check("5(a) no shapes: the mask is all False", not none_mask.any(), f"(covered {int(none_mask.sum())})")
    check("5(a) no shapes: the central part gives 1600 samples", base.size == central, f"(samples {base.size})")

    small = [{"kind": "box", "centre": np.array([0.0, 0.0, -0.5]), "R": eye, "half": np.array([0.5, 0.5, 0.01]), "geom": ""}]
    m_small = cp.occluder_mask(small, cam0, eye, 60.0, 200, 200, 1.0)
    s_small = cp.clear_depth_samples(depth, box5, m_small, 0.5)
    check("5(b) an occluder in front covers some pixels", m_small.any(), f"(covered {int(m_small.sum())})")
    check("5(b) an occluder in front leaves fewer clear samples than the central part", s_small.size < base.size,
          f"(samples {s_small.size}, central {base.size})")
    big = [{"kind": "box", "centre": np.array([0.0, 0.0, -0.5]), "R": eye, "half": np.array([5.0, 5.0, 0.01]), "geom": ""}]
    m_big = cp.occluder_mask(big, cam0, eye, 60.0, 200, 200, 1.0)
    s_big = cp.clear_depth_samples(depth, box5, m_big, 0.5)
    check("5(b) a big occluder in front leaves exactly 0 clear samples", s_big.size == 0, f"(samples {s_big.size})")

    behind = [{"kind": "box", "centre": np.array([0.0, 0.0, -2.0]), "R": eye, "half": np.array([5.0, 5.0, 0.01]), "geom": ""}]
    m_behind = cp.occluder_mask(behind, cam0, eye, 60.0, 200, 200, 1.0)
    s_behind = cp.clear_depth_samples(depth, box5, m_behind, 0.5)
    check("5(c) a big occluder behind the reference covers nothing", not m_behind.any(), f"(covered {int(m_behind.sum())})")
    check("5(c) with it behind, the central part gives 1600 samples", s_behind.size == central, f"(samples {s_behind.size})")

    min_px = PERCEPTION_CFG["depth_min_clear_px"]
    check("5(d) depth_min_clear_px is 50", min_px == 50, f"(value {min_px})")
    check("5(d) a 10-pixel sample set is below depth_min_clear_px", np.ones(10).size < min_px, "")
    check("5(d) a 1600-pixel sample set is not below depth_min_clear_px", base.size >= min_px, "")

    print("6. the settled height comes from the support surface (row M994; pure, no simulator)")
    import perception_disagreement_log_test as dl  # noqa: E402  (the camera, box and frame helpers of the disagreement-log test)
    from types import SimpleNamespace  # noqa: E402
    from src.perception.fusion import Sighting  # noqa: E402

    class World6:
        """What the chain reads from the world: a hotplate whose footprint is centred at plate_xy with its top at plate_z, the bench top at
        dl.BENCH_Z, and the beaker entry's properties (None: the world has no beaker entry)."""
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
        """The unoccluded box of a beaker standing at (0, 0, base_z): the model's expected box, centred on the projection of its mid-height point."""
        w, h = dl.expected_box_px(np.array([0.0, 0.0, base_z]), cam, R, dl.FOVY, dl.W, dl.HH, dl.H_BEAKER, dl.R_BEAKER)
        uc, vc = dl.project([0.0, 0.0, base_z + 0.5 * dl.H_BEAKER], cam, R)
        return (uc - w / 2.0, vc - h / 2.0, uc + w / 2.0, vc + h / 2.0)

    def choice_of(src):
        """(rule, surface) of the last sighting's support-surface choice (None, None when there is none)."""
        d = src._diag_surface or {}
        return d.get("rule"), d.get("surface")

    cfg6 = dict(dl.PERCEPTION_CFG, visible_features=False)     # the box-centre path (the visible-feature fit has its own path name)
    plate_z6 = dl.BENCH_Z + 0.07                                # a plate 7 cm above the bench

    cam, R = pose6(plate_z6, plate_z6 + 0.9, 0.3)               # (a) a beaker standing on the plate, the world says so
    src = dl.make_source(cfg6)
    s = src._sighting(World6((0.0, 0.0), plate_z6, {"supported_by": "hotplate"}), dl.detection(box6(cam, R, plate_z6)), dl.frame(cam, R))
    check("6(a) the beaker on the plate is sighted", s is not None)
    check("6(a) its settled height is the plate top (1e-6)", s is not None and abs(float(s.pos[2]) - plate_z6) < 1e-6,
          f"(z {float(s.pos[2]):.6f})" if s is not None else "")
    check("6(a) the path is box_centre_plate", src._sight_path == "box_centre_plate", f"({src._sight_path})")
    check("6(a) the choice is the world model's: hotplate", choice_of(src) == ("world", "hotplate"), f"({choice_of(src)})")

    cam, R = pose6(dl.BENCH_Z, dl.BENCH_Z + 0.9, 0.3)           # (b) a beaker on the bench, the hotplate far away, the world says bench
    src = dl.make_source(cfg6)
    s = src._sighting(World6((3.0, 3.0), 0.2, {"supported_by": "bench"}), dl.detection(box6(cam, R, dl.BENCH_Z)), dl.frame(cam, R))
    check("6(b) the beaker on the bench is sighted", s is not None)
    check("6(b) its settled height is the bench top (1e-6)", s is not None and abs(float(s.pos[2]) - dl.BENCH_Z) < 1e-6,
          f"(z {float(s.pos[2]):.6f})" if s is not None else "")
    check("6(b) the path is box_centre_bench", src._sight_path == "box_centre_bench", f"({src._sight_path})")
    check("6(b) the choice is the world model's: bench", choice_of(src) == ("world", "bench"), f"({choice_of(src)})")

    # (c) the ambiguity: the beaker stands on the bench BEHIND the plate. The camera is low, so the ray to the raised plate plane (the plate top plus
    # half the beaker) crosses the beaker's own ray well in front of it; the plate's footprint is centred on that crossing, so the ray hits inside
    # it while the beaker's base lies outside it (both candidates are valid).
    zc3 = dl.BENCH_Z + 0.2
    cam, R = pose6(dl.BENCH_Z, zc3, 0.3)
    box_c = box6(cam, R, dl.BENCH_Z)
    mid = np.array([0.0, 0.0, dl.BENCH_Z + 0.5 * dl.H_BEAKER])
    t_cross = (plate_z6 + 0.5 * dl.H_BEAKER - zc3) / (mid[2] - zc3)
    cross = cam + t_cross * (mid - cam)
    src = dl.make_source(cfg6)
    s = src._sighting(World6((float(cross[0]), float(cross[1])), plate_z6, {"supported_by": "bench"}), dl.detection(box_c), dl.frame(cam, R))
    d = src._diag_surface
    check("6(c) the hotplate and the bench are both valid candidates (the ray hits the footprint; the base lies outside it)",
          set(d["scores"]) == {"hotplate", "bench", "floor"}, f"(valid {sorted(d['scores'])})")
    check("6(c) the old rule would put the beaker on the plate", d["old_rule_surface"] == "hotplate", f"(old {d['old_rule_surface']})")
    check("6(c) the world model's bench wins: settled height is the bench top (1e-6)", s is not None and abs(float(s.pos[2]) - dl.BENCH_Z) < 1e-6,
          f"(z {float(s.pos[2]):.6f})" if s is not None else "")
    check("6(c) the rule is world, the surface bench", choice_of(src) == ("world", "bench"), f"({choice_of(src)})")
    check("6(c) the path is box_centre_bench", src._sight_path == "box_centre_bench", f"({src._sight_path})")

    src = dl.make_source(cfg6)                                  # (d) the same, but the world has no supported_by: the agreement rule
    src.fusion._new_object(Sighting("beaker", np.array([0.0, 0.0, dl.BENCH_Z]), 0.005, 0.002), 0.0, cam, -R[:, 2])   # a fused beaker on the bench
    s = src._sighting(World6((float(cross[0]), float(cross[1])), plate_z6, {}), dl.detection(box_c), dl.frame(cam, R))
    check("6(d) with no supported_by and a fused beaker on the bench, the settled height is the bench top (1e-6)",
          s is not None and abs(float(s.pos[2]) - dl.BENCH_Z) < 1e-6, f"(z {float(s.pos[2]):.6f})" if s is not None else "")
    check("6(d) the rule is estimate, the surface bench", choice_of(src) == ("estimate", "bench"), f"({choice_of(src)})")
    check("6(d) the path is box_centre_bench", src._sight_path == "box_centre_bench", f"({src._sight_path})")

    print("7. the released position includes the grasp offset (row M995; pure RobotMoves, no source)")
    from src.task_config import ROBOT_MOVES_CFG  # noqa: E402  (the slip sd of the held and released beaker)

    fus, name = rt.make_object()
    rmv = rt.RobotMoves(fus)
    sim = rt.Sim(rmv, name)
    pad_side = np.array([rt.EST0[0] - 0.040, rt.EST0[1], rt.BENCH_Z + 0.05])     # the pad touches the beaker's side (as test 2)
    ev = []
    for k in range(10):                                                          # closing on the object, target 0.0 (as test 2)
        ev += go_t(sim, pad_side, max(rt.GRIP, rt.OPEN - 0.0008 * (k + 1)), -rt.SQUEEZE, 0.0)
    ev += go_t(sim, pad_side, rt.GRIP, -rt.SQUEEZE, 0.0, n=20)
    o = fus.objects[name]
    offset = rt.EST0 - pad_side                                                  # the grasp offset: the object's estimate minus the pad at the grasp
    check("7 the grasp is made", rt.GRASP in ev, f"(events {ev})")
    check("7 while held the estimate is the pad plus the grasp offset", np.max(np.abs(o.estimate - (pad_side + offset))) < 1e-9,
          f"(estimate {np.round(o.estimate, 4)})")
    pad_moved = pad_side + np.array([0.10, 0.0, 0.05])                           # the hand moves 10 cm in x and 5 cm in z while holding
    for k in range(1, 6):
        ev = go_t(sim, pad_side + (pad_moved - pad_side) * k / 5.0, rt.GRIP, -rt.SQUEEZE, 0.0)
        check(f"7 held tick {k}: no drop or release while the hand moves", ev == [], f"(events {ev})")
    ev = go_t(sim, pad_moved, rt.GRIP, 0.0, rt.OPEN)                             # the release tick: target open, squeeze gone
    expected = pad_moved + offset
    check("7 the release gives exactly [RELEASE]", ev == [rt.RELEASE], f"(events {ev})")
    check("7 the released estimate is the pad plus the grasp offset (1e-9)", np.max(np.abs(o.estimate - expected)) < 1e-9,
          f"(estimate {np.round(o.estimate, 6)}, want {np.round(expected, 6)})")
    check("7 the released estimate is not the pad", float(np.linalg.norm(o.estimate - pad_moved)) > 0.05,
          f"(distance from the pad {float(np.linalg.norm(o.estimate - pad_moved)):.4f} m)")
    check("7 the released sd equals slip_sd_m", abs(o.sigma_m - float(ROBOT_MOVES_CFG["slip_sd_m"])) < 1e-12, f"(sd {o.sigma_m:.5f})")
    check("7 the object is not held after the release", not o.held and not rmv.is_held(name))

    print("8. the released height equals the support surface (base point; the centre is half the height above; row M995)")
    plate_z8 = dl.BENCH_Z + 0.07                                                 # a plate 7 cm above the bench
    xy8 = (0.30, 0.10)
    src = dl.make_source(cfg6)
    o = src.fusion._new_object(Sighting("beaker", np.array([xy8[0], xy8[1], dl.BENCH_Z + 0.15]), 0.005, 0.002), 0.0, rt.CAM.copy(), rt.FWD.copy())
    o.status = "confirmed"
    sd0 = float(o.sigma_m)
    src._settle_release(World6(xy8, plate_z8), o.name)                           # (a) the hotplate is under the released place
    check("8(a) the released height is the plate top (1e-9)", abs(float(o.estimate[2]) - plate_z8) < 1e-9, f"(z {float(o.estimate[2]):.9f})")
    check("8(a) the released xy is unchanged", float(np.max(np.abs(o.estimate[:2] - np.array(xy8)))) < 1e-12, f"(xy {np.round(o.estimate[:2], 6)})")
    check("8(a) the released sd is unchanged", abs(o.sigma_m - sd0) < 1e-12, f"(sd {o.sigma_m:.6f}, was {sd0:.6f})")
    check("8(a) the support is hotplate", o.support == "hotplate", f"(support {o.support})")

    src = dl.make_source(cfg6)                                                   # (b) the hotplate far away: the bench top
    o = src.fusion._new_object(Sighting("beaker", np.array([xy8[0], xy8[1], dl.BENCH_Z + 0.15]), 0.005, 0.002), 0.0, rt.CAM.copy(), rt.FWD.copy())
    o.status = "confirmed"
    src._settle_release(World6((3.0, 3.0), plate_z8), o.name)
    check("8(b) the released height is the bench top (1e-9)", abs(float(o.estimate[2]) - dl.BENCH_Z) < 1e-9, f"(z {float(o.estimate[2]):.9f})")
    check("8(b) the support is bench", o.support == "bench", f"(support {o.support})")

    print("9. the resting-on record is updated at release (row M995)")

    class RecWorld:
        """What _settle_release and _export read and write: get, upsert, remove, plate_top_z and entries (none here). The upserted entries are kept in store."""
        def __init__(self, plate_xy, plate_z):
            self.plate_xy, self.plate_z, self.store = plate_xy, plate_z, {}

        def get(self, name):
            if name == "hotplate":
                return SimpleNamespace(position=np.array([self.plate_xy[0], self.plate_xy[1], 0.2]), properties={})
            if name == "bench":
                return SimpleNamespace(position=np.zeros(3), properties={"top_z": dl.BENCH_Z})
            if name in self.store:
                return self.store[name]
            raise KeyError(name)

        def upsert(self, e):
            self.store[e.id] = e

        def remove(self, name):
            self.store.pop(name, None)

        def plate_top_z(self):
            return self.plate_z

        def entries(self):
            return []

    rw = RecWorld(xy8, plate_z8)                                                 # the hotplate centred under the beaker
    src = dl.make_source(cfg6)
    o = src.fusion._new_object(Sighting("beaker", np.array([xy8[0], xy8[1], dl.BENCH_Z + 0.15]), 0.005, 0.002), 0.0, rt.CAM.copy(), rt.FWD.copy())
    o.status = "confirmed"
    src._settle_release(rw, o.name)
    src._export(rw, 0.0)
    rec = rw.store.get("beaker")
    check("9(a) the released beaker's support is hotplate", o.support == "hotplate", f"(support {o.support})")
    check("9(a) the BEAKER entry was written", rec is not None)
    check("9(a) the BEAKER entry says supported_by hotplate", rec is not None and rec.properties.get("supported_by") == "hotplate",
          f"(supported_by {None if rec is None else rec.properties.get('supported_by')})")
    o.support = None                                                             # (b) no release support: the derived record, from the height (the old behaviour)
    src.fusion.set_position(o.name, np.array([xy8[0], xy8[1], dl.BENCH_Z]), float(o.sigma_m))
    src._export(rw, 0.0)
    rec = rw.store.get("beaker")
    check("9(b) with support None and the beaker on the bench, the derived record says bench",
          rec is not None and rec.properties.get("supported_by") == "bench",
          f"(supported_by {None if rec is None else rec.properties.get('supported_by')})")

    print("PASS" if not FAILS else f"FAIL: {FAILS}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
