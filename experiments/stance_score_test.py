"""Unit tests for src/stance_score.py (design_plan.md section 19; rows M487-M501). Each term on a hand-made case with a known answer,
plus a search sanity check on a simple scene. Exits 0 on pass. Simulation-free.

Run: bash experiments/run_capped.sh <log> python experiments/stance_score_test.py
"""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from src import stance_score as S  # noqa: E402
from src.task_config import STANCE_SCORE_CFG as C  # noqa: E402

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(("PASS" if ok else "FAIL"), name, detail)


FLOOR = 0.3   # the old score floor level, used only to place the test distances (the score is no longer a hard fail; M511)


def test_reach():
    check("reach: centre scores 1 (cost 0)", abs(S.reach_score(C["reach_centre_m"]) - 1.0) < 1e-12)
    floor_d_out = C["reach_centre_m"] + C["reach_sigma_out_m"] * math.sqrt(-2 * math.log(FLOOR))
    check("reach: beyond the centre the score hits the floor at sigma_out", abs(S.reach_score(floor_d_out) - FLOOR) < 1e-9)
    floor_d_in = C["reach_centre_m"] - C["reach_sigma_in_m"] * math.sqrt(-2 * math.log(FLOOR))
    check("reach: inside the centre the score hits the floor at sigma_in", abs(S.reach_score(floor_d_in) - FLOOR) < 1e-9)
    # each side uses its own width (the widths are equal after M502, so a "narrower" check would not test the asymmetry)
    out_ok = abs(S.reach_score(C["reach_centre_m"] + 0.1) - math.exp(-0.5 * (0.1 / C["reach_sigma_out_m"]) ** 2)) < 1e-12
    in_ok = abs(S.reach_score(C["reach_centre_m"] - 0.1) - math.exp(-0.5 * (0.1 / C["reach_sigma_in_m"]) ** 2)) < 1e-12
    check("reach: each side uses its own sigma (outside sigma_out, inside sigma_in)", out_ok and in_ok)
    sh = np.zeros(3)
    scores, costs, fail = S.reach_terms(sh, [("far", np.array([0.9, 0.0, 0.0]))], None)
    check("reach: a target far away is a hard fail", fail is not None and "far" in fail, fail or "")


def test_elbow_circle():
    sh = np.zeros(3)
    H = np.array([0.4, 0.0, 0.0])
    E = S.elbow_circle(sh, H, 0.22, 0.32, n=12)
    ok = E is not None and E.shape == (12, 3)
    if ok:
        ok = (np.allclose(np.linalg.norm(E - sh, axis=1), 0.22, atol=1e-9)
              and np.allclose(np.linalg.norm(E - H, axis=1), 0.32, atol=1e-9))
    check("elbow: 12 positions, each at the arm lengths from shoulder and hand", ok)
    check("elbow: a hand beyond the arm's length has no circle", S.elbow_circle(sh, np.array([0.6, 0, 0]), 0.22, 0.32) is None)


def test_capsule_clearance():
    box = S.Box("b", (1.0, 0.0, 0.0), (0.1, 0.1, 0.1))
    c = S.capsule_clearance(np.zeros(3), np.array([0.5, 0, 0]), 0.05, [box])
    check("clearance: capsule 0.5 m from a box face at 0.9 m, radius 0.05 -> 0.35 m", abs(c - 0.35) < 0.005, f"{c:.4f}")
    check("clearance: no boxes is unbounded", S.capsule_clearance(np.zeros(3), np.ones(3), 0.05, []) == math.inf)


def test_clearance_cost():
    m, full = 0.01, 0.03
    check("cost: 0 at 3 cm or more", S.clearance_cost(0.03, m, full) == 0.0 and S.clearance_cost(0.10, m, full) == 0.0)
    check("cost: 0.5 at 2 cm", abs(S.clearance_cost(0.02, m, full) - 0.5) < 1e-12)
    check("cost: 1 at the margin (1 cm)", abs(S.clearance_cost(0.01, m, full) - 1.0) < 1e-12)
    check("cost: hard fail (None) below the margin", S.clearance_cost(0.005, m, full) is None)


def test_continuity():
    n = 12
    a = np.zeros(n, bool); a[0] = True
    b_touch = np.zeros(n, bool); b_touch[1] = True
    b_far = np.zeros(n, bool); b_far[6] = True
    b_wrap = np.zeros(n, bool); b_wrap[11] = True
    same = a.copy()
    check("continuity: overlapping stretches cost 0", S.continuity_cost([a, same]) == 0.0)
    check("continuity: touching stretches (one step apart) cost 0", S.continuity_cost([a, b_touch]) == 0.0)
    check("continuity: touching across the wrap (11 and 0) cost 0", S.continuity_cost([a, b_wrap]) == 0.0)
    check("continuity: disjoint stretches cost +1", S.continuity_cost([a, b_far]) == 1.0)


def test_middle_of_largest_range():
    clear = np.array([False, True, True, True, False, True, False])
    check("approach: middle of the largest clear run", S._middle_of_largest_clear_range(clear) == 2)
    clear2 = np.array([True, True, False, False, True, True, True, True])
    check("approach: a run that wraps round the circle is one run (middle index 7)", S._middle_of_largest_clear_range(clear2) == 7)
    check("approach: no clear angle gives None", S._middle_of_largest_clear_range(np.zeros(5, bool)) is None)


def test_load():
    sh = np.zeros(3)
    c = S.load_cost(sh, [("set_down", np.array([0.5, 0.0, 0.0]))], held_kg=0.25)
    check("load: 0.25 kg at 0.5 m horizontal is cost 1", abs(c - 1.0) < 1e-9, f"{c:.4f}")
    c2 = S.load_cost(sh, [("set_down", np.array([0.5, 0.0, 0.0]))], held_kg=0.5)
    check("load: twice the weight is cost 2", abs(c2 - 2.0) < 1e-9)


def test_ray_blocking():
    origin = np.zeros(3)
    target = np.array([[1.0, 0.0, 0.0]])
    blocked = S.ray_blocked(origin, target, [(np.array([0.5, 0, 0]), np.array([0.5, 0, 0]), 0.05)], [])
    check("camera: a capsule on the ray blocks it", bool(blocked[0]))
    off = S.ray_blocked(origin, target, [(np.array([0.5, 0.5, 0]), np.array([0.5, 0.5, 0]), 0.05)], [])
    check("camera: a capsule off the ray does not block it", not bool(off[0]))
    box = S.Box("wall", (0.5, 0.0, 0.0), (0.05, 0.2, 0.2))
    check("camera: a box on the ray blocks it", bool(S.ray_blocked(origin, target, [], [box])[0]))


def test_outline():
    box = S.Box("o", (0.0, 0.0, 0.5), (0.1, 0.05, 0.05))
    pts = S.outline_points(box, 20, 0.0)
    on_edge = np.all((np.abs(np.abs(pts[:, 0]) - 0.1) < 1e-9) | (np.abs(np.abs(pts[:, 1]) - 0.05) < 1e-9))
    check("camera: 20 outline points lie on the footprint's edge", pts.shape == (20, 3) and on_edge)


def scene_and_arm():
    # the bench front edge is at x = 0.45; the objects sit 0.35 m behind it (2026-12-09: bench top 0.96 m as in the pipeline; the beaker is 0.16 m above it so the 9.4 cm approach corridor clears the top)
    beaker = S.Box("beaker", (0.8, 0.0, 1.12), (0.035, 0.035, 0.05))
    hotplate = S.Box("hotplate", (0.8, -0.3, 0.985), (0.08, 0.08, 0.025))
    bench = S.Box("bench", (0.8, 0.0, 0.48), (0.35, 0.4, 0.48))   # a 0.7 m deep bench, top at 0.96 m (the pipeline's bench top), front edge at x = 0.45
    scene = S.Scene(beaker=beaker, hotplate=hotplate, bench=bench, others=())
    arm = S.ArmModel(shoulder_base=(0.0, 0.1535, 1.0028), upper_len=0.22, fore_len=0.32, arm_radius_upper=0.05, arm_radius_fore=0.05,
                     rest_segments=(), cam_base=(0.03, 0.10, 1.1), base_half=(0.2, 0.2))
    return scene, arm


def test_base_room():
    scene, arm = scene_and_arm()
    st = S.Stance(0.0, 0.0, 0.0, 0.0)
    obstacle = S.Box("leg", (0.0, 0.25, 0.0), (0.05, 0.05, 0.4))     # 0.20 m from the base centre; the footprint circle is 0.283 m
    msg = S.base_room(st, arm, [obstacle], 0.03, None)
    check("base room: a box within the margin of the footprint fails", msg is not None and "leg" in msg, str(msg))
    far = S.Box("far", (3.0, 3.0, 0.0), (0.05, 0.05, 0.4))
    check("base room: a far box passes", S.base_room(st, arm, [far], 0.03, None) is None)
    check("base room: a blocked path in fails", S.base_room(st, arm, [], 0.03, False) is not None)


def test_approach_corridors():
    scene, arm = scene_and_arm()
    corr = S.world_corridors(scene)
    check("approach: with the bench only, some pick angles are clear", corr["pick_choice"] is not None)
    blocker = S.Box("blocker", (0.8 + 0.2, 0.0, 1.12), (0.05, 0.1, 0.1))     # in front of the beaker on the +x side
    scene2 = S.Scene(beaker=scene.beaker, hotplate=scene.hotplate, bench=scene.bench, others=(blocker,))
    corr2 = S.world_corridors(scene2)
    ang = corr2["angles"][corr2["pick_choice"]] if corr2["pick_choice"] is not None else None
    check("approach: a blocker on one side picks the middle of the clear range (opposite it)",
          ang is not None and abs(((ang - 180.0 + 180.0) % 360.0) - 180.0) <= 20.0, f"angle {ang}")
    wall = S.Box("ring", (0.8, 0.0, 1.12), (0.25, 0.25, 0.1))           # covers the beaker's neighbourhood on every side
    scene3 = S.Scene(beaker=scene.beaker, hotplate=scene.hotplate, bench=scene.bench, others=(wall,))
    check("approach: no clear angle is a hard fail", S.world_corridors(scene3)["pick_choice"] is None)


def test_reach_is_soft_and_voxel_and_corridor():
    # M511: a low reach score is a cost, not a fail (only the measured max reach is a hard limit)
    sh = np.zeros(3)
    scores, costs, fail = S.reach_terms(sh, [("mid", np.array([0.6, 0.0, 0.0]))], None)
    check("reach soft: a target at 0.6 m scores below 0.3 but is not a hard fail", fail is None and scores[0] < FLOOR and costs[0] > 0, f"score {scores[0]:.3f}")
    # M513: approach bin of a motion direction (the torso forward axis is the base x axis, so it turns with the heading)
    check("voxel bin: motion along +x at heading 0 is bin 0", S.approach_bin((1.0, 0.0), 0.0) == 0)
    check("voxel bin: motion along +y at heading 0 is bin 3 (90 degrees)", S.approach_bin((0.0, 1.0), 0.0) == 3)
    check("voxel bin: motion along -x is bin 6", S.approach_bin((-1.0, 0.0), 0.0) == 6)
    check("voxel bin: at heading 90 degrees, world +y is the torso's forward (bin 0)", S.approach_bin((0.0, 1.0), math.pi / 2) == 0)
    # a 0.5 m cube of reachable voxels, 5 mm, origin at 0 (voxel centres at (i + 0.5) x 5 mm)
    reached = np.ones((100, 100, 100), bool)
    vmap = S.VoxelMap(reached=reached, origin=(0.0, 0.0, 0.0), voxel=0.005)
    p = np.array([0.2525, 0.2525, 0.2525])                       # the centre of voxel (50, 50, 50)
    check("voxel: all reachable within 2 cm -> share 0", S.voxel_unreachable_share(p, vmap, 0.02) == 0.0)
    bad = S.VoxelMap(reached=reached.copy(), origin=(0.0, 0.0, 0.0), voxel=0.005)
    bad.reached[51, 50, 50] = False                              # 5 mm away: within 2 cm
    check("voxel: one unreachable voxel within 2 cm fails (share > 0)", S.voxel_unreachable_share(p, bad, 0.02) > 0.0)
    far = S.VoxelMap(reached=reached.copy(), origin=(0.0, 0.0, 0.0), voxel=0.005)
    far.reached[55, 50, 50] = False                              # 2.5 cm away: outside 2 cm
    check("voxel: an unreachable voxel 2.5 cm away does not fail a 2 cm check", S.voxel_unreachable_share(p, far, 0.02) == 0.0)
    edge = S.voxel_unreachable_share(np.array([-0.01, 0.2525, 0.2525]), vmap, 0.02)
    check("voxel: a target with voxels outside the map is not reachable", edge > 0.0, f"share {edge:.2f}")
    maps = {k: vmap for k in range(12)}
    shoulder_w = np.zeros(3)
    st = S.Stance(0.0, 0.0, 0.0, 0.0)
    worst, vf = S.voxel_terms([("grasp", np.array([0.2525, 0.2525, 0.2525]))], shoulder_w, st, maps, 0)
    check("voxel: a reachable target has no voxel fail", vf is None and worst == 0.0)
    worst2, vf2 = S.voxel_terms([("grasp", np.array([0.2525, 0.2525, 0.2525]))], shoulder_w, st, {0: bad}, 0)
    check("voxel: the fail names the target and the bin", vf2 is not None and "grasp" in vf2 and "bin 0" in vf2, str(vf2))
    # M512: the corridor widens sideways and upward by the hand half-width and sigma, but only needs the margin (10 mm) toward the bench top
    bench = S.Box("bench", (0.8, 0.0, 0.48), (0.35, 0.4, 0.48))                          # top at 0.96 m
    beaker = S.Box("beaker", (0.8, 0.0, 1.0095), (0.035, 0.035, 0.05))                  # grasp at 1.012 m: 5.2 cm above the bench top
    hot = S.Box("hotplate", (0.8, -0.3, 0.985), (0.08, 0.08, 0.025))
    sc = S.Scene(beaker=beaker, hotplate=hot, bench=bench, others=())
    corr = S.world_corridors(sc)
    check("corridor: a grasp 5.2 cm above the bench top is clear from some angles (the bench top needs only 10 mm)",
          corr["pick_choice"] is not None, f"clear angles {int(corr['pick_clear'].sum())}")
    shelf = S.Box("shelf", (0.8, 0.0, 1.012 + 0.05 + 0.02), (0.2, 0.2, 0.02))            # bottom 5 cm above the grasp: the lift is blocked
    sc2 = S.Scene(beaker=beaker, hotplate=hot, bench=bench, others=(shelf,))
    corr2 = S.world_corridors(sc2)
    check("corridor: a shelf 5 cm above the grasp blocks the lift (sideways/upward needs hand + sigma + margin)", not corr2["pick_clear"].any())


def test_score_and_search():
    scene, arm = scene_and_arm()
    far = S.score_stance(scene, arm, S.Stance(-2.0, 0.0, 0.0, 0.1))
    check("score: a stance far from the objects is a hard fail", far["total"] is None and any("reach" in f for f in far["fails"]),
          "; ".join(far["fails"])[:120])
    spots = [(x, y) for x in np.arange(0.35, 0.501, 0.05) for y in np.arange(-0.4, 0.01, 0.05)]     # the beaker is at x = 0.8 (within the arm's reach band)
    res = S.search(scene, arm, spots, [math.radians(h) for h in (-20, -10, 0, 10, 20)], keep=60)
    check("search: returns feasible stances on a simple scene", len(res) > 0, f"{len(res)} feasible")
    if res:
        t = res[0]["terms"]
        check("search: best result has every term finite",
              all(t[k] is not None and math.isfinite(t[k]) for k in ("reach", "elbow", "continuity", "approach", "load", "camera")))
        check("search: results are sorted by total", all(res[i]["total"] <= res[i + 1]["total"] for i in range(len(res) - 1)))
    nb = S.rescore_neighbourhood(scene, arm, S.Stance(0.0, -0.2, 0.0, 0.1))
    check("rescore: the neighbourhood returns a best stance or none", nb is None or nb["total"] is not None)


def test_max_reach_and_approach_switch():
    # the measured maximum reach is a hard fail (2026-12-09, David); the approach rule can be switched off for the analysis only
    sh = np.zeros(3)
    beyond = np.array([C["arm_max_reach_m"] + 0.02, 0.0, 0.0])
    _s, _c, fail = S.reach_terms(sh, [("tool", beyond)], None)
    check("max reach: a target beyond arm_max_reach_m is a hard fail", fail is not None and "measured max reach" in fail, fail or "")
    within = np.array([C["arm_max_reach_m"] - 0.02, 0.0, 0.0])
    _s, _c, fail2 = S.reach_terms(sh, [("tool", within)], None)
    check("max reach: a target inside arm_max_reach_m has no max-reach fail", fail2 is None or "max reach" not in fail2, str(fail2))
    scene, arm = scene_and_arm()
    wall = S.Box("ring", (0.8, 0.0, 1.12), (0.25, 0.25, 0.1))           # no clear pick angle (as in test_approach_corridors)
    scene3 = S.Scene(beaker=scene.beaker, hotplate=scene.hotplate, bench=scene.bench, others=(wall,))
    st = S.Stance(0.35, -0.1, 0.0, 0.1)
    on = S.score_stance(scene3, arm, st, path_in_ok=True, approach_required=True)
    check("approach on: no clear pick angle is listed as a fail", any(f.startswith("approach: no clear") for f in on["fails"]),
          "; ".join(on["fails"])[:160])
    off = S.score_stance(scene3, arm, st, path_in_ok=True, approach_required=False)
    check("approach off: no approach fail and the approach term is 0", not any("approach" in f for f in off["fails"])
          and off["terms"]["approach"] == 0.0, f"fails {off['fails']} term {off['terms']['approach']}")


def main():
    test_reach()
    test_max_reach_and_approach_switch()
    test_reach_is_soft_and_voxel_and_corridor()
    test_elbow_circle()
    test_capsule_clearance()
    test_clearance_cost()
    test_continuity()
    test_middle_of_largest_range()
    test_load()
    test_ray_blocking()
    test_outline()
    test_base_room()
    test_approach_corridors()
    test_score_and_search()
    n_ok = sum(ok for _, ok in RESULTS)
    print(f"{n_ok} of {len(RESULTS)} checks pass")
    failed = [n for n, ok in RESULTS if not ok]
    if failed:
        print("FAILED:", "; ".join(failed))
        sys.exit(1)
    print("STANCE SCORE TESTS PASS")


if __name__ == "__main__":
    main()
