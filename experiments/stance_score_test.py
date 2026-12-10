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
ROOT_DATA = Path(__file__).resolve().parents[1] / "data" / "stance_score"


def check(name, ok, detail=""):
    RESULTS.append((name, bool(ok)))
    print(("PASS" if ok else "FAIL"), name, detail)


def test_reach():
    """v2 reach (M515, M517): no smooth score; hard max reach and hard over-extension on every target, no cost."""
    check("reach v2: the smooth reach score is gone from the module", not hasattr(S, "reach_score"))
    sh = np.zeros(3)
    R = C["arm_max_reach_m"]
    X = C["overext_frac"]
    dists, fail = S.reach_terms(sh, [("far", np.array([0.9, 0.0, 0.0]))])
    check("reach v2: a target beyond the max reach is a hard fail (max reach)", fail is not None and fail.startswith("reach:") and "far" in fail, fail or "")
    check("reach v2: the distances are returned from the shoulder", abs(dists[0] - 0.9) < 1e-12)
    d_in = np.array([X * R - 0.01, 0.0, 0.0])
    _d, f_in = S.reach_terms(sh, [("grasp", d_in)])
    check("over-extension: a target 1 cm inside X x max reach has no fail", f_in is None, str(f_in))
    d_out = np.array([X * R + 0.01, 0.0, 0.0])
    _d, f_out = S.reach_terms(sh, [("grasp", d_out)])
    check("over-extension: a target 1 cm beyond X x max reach is a hard fail", f_out is not None and f_out.startswith("overext:") and "grasp" in f_out, str(f_out))
    _d, f_lo = S.reach_terms(sh, [("grasp", np.array([0.5 * R, 0.0, 0.0]))], frac=0.5)
    check("over-extension: the limit is the argument when given (frac 0.5 fails at 0.5 max reach + 1 mm)",
          S.reach_terms(sh, [("grasp", np.array([0.5 * R + 0.001, 0.0, 0.0]))], frac=0.5)[1] is not None and f_lo is None)
    _d, f_place = S.reach_terms(sh, [("pre_grasp", np.array([0.1, 0.0, 0.0])), ("set_down", np.array([X * R + 0.02, 0.0, 0.0]))])
    check("over-extension applies to every target (the place target fails too)", f_place is not None and "set_down" in f_place, str(f_place))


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


def test_removed_terms():
    """v2 (M519): the continuity term and the elbow and corridor clearance costs are not part of the score; the total is camera + load."""
    check("v2: the continuity term is removed from the module", not hasattr(S, "continuity_cost"))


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


def test_view_model():
    """A horizontal test camera (looks along +x, +y is left in the image's x direction, +z up), same image size and field of view as the eagle camera."""
    cols = [np.array([0.0, -1.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([-1.0, 0.0, 0.0])]
    return {"fovy_deg": 67.67, "resolution": [640.0, 360.0], "near_depth_m": 0.05, "R_zero_heading": np.column_stack(cols)}


def test_score_and_search():
    scene, arm = scene_and_arm()
    far = S.score_stance(scene, arm, S.Stance(-2.0, 0.0, 0.0, 0.1))
    check("score: a stance far from the objects is a hard fail", far["total"] is None and any("reach" in f for f in far["fails"]),
          "; ".join(far["fails"])[:120])
    spots = [(x, y) for x in np.arange(0.35, 0.501, 0.05) for y in np.arange(-0.4, 0.01, 0.05)]     # the beaker is at x = 0.8 (within the arm's reach band)
    # the hand-made scene sits at the camera's height, so the real eagle camera (tilted 50 deg down, M530) would see none of it: this check uses a horizontal test camera
    spots = [(x, y) for x in np.arange(0.2, 0.351, 0.025) for y in np.arange(-0.35, -0.199, 0.025)]     # where the test camera sees the objects (checked 2026-12-09)
    res = S.search(scene, arm, spots, [math.radians(h) for h in (-20, -10, 0, 10)], ped_range=(0.0, 0.1), keep=10000, view_model=test_view_model())
    check("search: returns feasible stances on a simple scene", len(res) > 0, f"{len(res)} feasible")
    if res:
        t = res[0]["terms"]
        check("search: best result has the cost terms finite and total = camera + load (M519)",
              all(t[k] is not None and math.isfinite(t[k]) for k in ("overext", "load", "camera"))
              and abs(res[0]["total"] - (t["camera"] + t["load"])) < 1e-12)
        check("search: results are sorted by total", all(res[i]["total"] <= res[i + 1]["total"] for i in range(len(res) - 1)))
    nb = S.rescore_neighbourhood(scene, arm, S.Stance(0.0, -0.2, 0.0, 0.1))
    check("rescore: the neighbourhood returns a best stance or none", nb is None or nb["total"] is not None)


def test_v2_overextension_in_score():
    scene, arm = scene_and_arm()
    st = S.Stance(0.35, -0.1, 0.0, 0.1)
    all_out = S.score_stance(scene, arm, st, path_in_ok=True, overext_frac=0.0)
    check("v2 score: over-extension limit 0 rules out every stance (the limit applies to the stance's targets)",
          all_out["total"] is None and any(f.startswith("overext:") for f in all_out["fails"]), "; ".join(all_out["fails"])[:160])
    none_out = S.score_stance(scene, arm, st, path_in_ok=True, overext_frac=1.0)
    check("v2 score: over-extension limit 1 (the max reach) adds no over-extension fail", not any(f.startswith("overext:") for f in none_out["fails"]))


def test_camera_hard_limit():
    """Decision e (M524): the camera hard limit (camera_max_hidden) is part of score v2 again."""
    scene, arm = scene_and_arm()
    st = S.Stance(0.35, -0.1, 0.0, 0.1)
    saved = C["camera_max_hidden"]
    try:
        C["camera_max_hidden"] = -1.0
        r = S.score_stance(scene, arm, st, path_in_ok=True)
    finally:
        C["camera_max_hidden"] = saved
    check("camera hard: a share above camera_max_hidden is a hard fail", any(f.startswith("camera:") for f in r["fails"]) and r["total"] is None,
          "; ".join(r["fails"])[:120])
    check("camera hard: the limit is 40 % (decision e)", abs(C["camera_max_hidden"] - 0.40) < 1e-12)


def test_max_reach_and_approach_switch():
    # the measured maximum reach is a hard fail (2026-12-09, David); the approach rule can be switched off for the analysis only
    sh = np.zeros(3)
    beyond = np.array([C["arm_max_reach_m"] + 0.02, 0.0, 0.0])
    _d, fail = S.reach_terms(sh, [("tool", beyond)])
    check("max reach: a target beyond arm_max_reach_m is a hard fail", fail is not None and "measured max reach" in fail, fail or "")
    within = np.array([C["arm_max_reach_m"] - 0.02, 0.0, 0.0])
    _d, fail2 = S.reach_terms(sh, [("tool", within)])
    check("max reach: a target inside arm_max_reach_m has no max-reach fail (an over-extension fail may still apply)", fail2 is None or not fail2.startswith("reach:"), str(fail2))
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


def test_view_rule():
    """M530 (David 2026-12-09): the eagle view is a HARD rule: both objects' corners inside the image with view_min_margin (10 %) at the stance's pose.
    Analytic checks on the projection, the facing-away case through score_stance, and the recorded check against the MuJoCo projection."""
    import json
    from src.task_config import STANCE_REQUIREMENTS
    scene, arm = scene_and_arm()
    vm = S.load_view_model()
    st = S.Stance(0.0, 0.2, 0.7, 0.1)
    pos = S.camera_world(st, arm)
    c, s_ = math.cos(st.heading), math.sin(st.heading)
    R = np.array([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]]) @ vm["R_zero_heading"]
    mg = S.view_margins_analytic(st, arm, [pos - R[:, 2] * 1.0, pos + R[:, 2] * 1.0], vm)
    check("view: a point on the camera axis (1 m ahead) is at the image centre (margin 0.5)", abs(mg[0] - 0.5) < 1e-9, f"{mg[0]:.6f}")
    check("view: a point behind the camera has margin -1", abs(mg[1] + 1.0) < 1e-12, f"{mg[1]:.3f}")
    # facing away: the camera looks at +y, the objects are at y 0.7 and the base at y 1.2, so they are behind it
    away = S.Stance(0.0, 1.2, math.pi / 2, 0.1)
    worst, fv = S.view_terms(scene, arm, away, vm)
    check("view: facing away from the objects is a hard fail", fv is not None and fv.startswith("view:") and worst < STANCE_REQUIREMENTS["view_min_margin"], f"{worst:.3f}")
    r = S.score_stance(scene, arm, away, path_in_ok=True, approach_required=False)
    check("view: score_stance lists the view fail and gives no total", any(f.startswith("view:") for f in r["fails"]) and r["total"] is None,
          str([f for f in r["fails"] if f.startswith("view")]))
    check("view: the view term is reported in terms", r["terms"]["view"] is not None and abs(r["terms"]["view"] - worst) < 1e-9)
    rec = json.loads((ROOT_DATA / "view_model.json").read_text())["validation"]
    check("view: the analytic margins match the pipeline's projection (recorded check: max diff < 0.01, pass/fail agree 100 %)",
          rec["max_abs_margin_diff"] < 0.01 and rec["pass_fail_agree_share"] == 1.0, f"max {rec['max_abs_margin_diff']:.4f}, agree {rec['pass_fail_agree_share']}")


def test_place_proxy_run():
    """M533 (PROPOSED): the longest circular run of approach bins; a run of 12 when every bin passes; 0 when none does."""
    check("circ run: none of 12", S._circ_run([False] * 12) == 0)
    check("circ run: all of 12", S._circ_run([True] * 12) == 12)
    f = [False] * 12
    f[11], f[0], f[1] = True, True, True
    check("circ run: wraps 11-0-1", S._circ_run(f) == 3)
    f = [False] * 12
    f[2], f[3], f[7], f[8], f[9] = True, True, True, True, True
    check("circ run: longest of two runs", S._circ_run(f) == 3)


def main():
    test_reach()
    test_max_reach_and_approach_switch()
    test_v2_overextension_in_score()
    test_camera_hard_limit()
    test_reach_is_soft_and_voxel_and_corridor()
    test_elbow_circle()
    test_capsule_clearance()
    test_clearance_cost()
    test_removed_terms()
    test_middle_of_largest_range()
    test_load()
    test_ray_blocking()
    test_outline()
    test_base_room()
    test_approach_corridors()
    test_score_and_search()
    test_view_rule()
    test_place_proxy_run()
    n_ok = sum(ok for _, ok in RESULTS)
    print(f"{n_ok} of {len(RESULTS)} checks pass")
    failed = [n for n, ok in RESULTS if not ok]
    if failed:
        print("FAILED:", "; ".join(failed))
        sys.exit(1)
    print("STANCE SCORE TESTS PASS")


if __name__ == "__main__":
    main()
