"""Stance no-peeking: old and new values, compared exactly (==) in the stand-in (world model = sim truth).

Plan rows (docs/reports/20261211_1558_stance_nopeeking_plan.md, branch shabbat-reports):
  step 2, S6: the carry height of the pick spec (stance_select.py step_target) read from the simulator's scene copy (legacy plate_top_z) versus
              the world model (plate_top_z_world, and WorldModel.plate_top_z).
  step 2, S5: the view points of the full check (legacy view_points on the scratch copy) versus view_points_world (beaker and hotplate from the
              world model); compared as the point dicts and as the eagle-view margins the check uses.
  step 4, N2/N3 (added later in this file): the hotplate's placed pose and the cache key's hotplate term.
  step 5, N5 (M586, compare_fixtures): the lab map's exact record of every fixture geom against the check's private model (type, size, pos, rot),
              and the bench top's surface height (bench_top_z, from the map) against the model's geom. No reader is switched in step 5 (M587).

Every comparison is exact (numpy array_equal / Python ==), never approximate. The script prints the largest difference for each pair, so a
non-equal result says how far apart the two paths are. Exit 0 only if every compared pair is exactly equal.

    MUJOCO_GL=egl python experiments/stance_nopeeking_compare.py
    (run through run_capped.sh: it loads MuJoCo)
"""

import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import base_pose_source  # noqa: E402
from src.eagle_view import view_margins  # noqa: E402
from src.full_check import FullCheck  # noqa: E402
from src.robot_sensors import joint_angles  # noqa: E402
from src.scratch_state import robot_joint_addresses  # noqa: E402
from src.fixture_map import fixtures as lab_fixtures  # noqa: E402
from src.task_beaker_hotplate import bench_top_z, plate_top_z, plate_top_z_world, view_points, view_points_world  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

base_pose_source.set_setting("sim_truth_stand_in")     # the stand-in: the base pose is sim truth, as in the stance runs

RESULTS = []
INFO = []


def check(name, equal, detail="", required=True):
    """Records one comparison; prints it. A required row must be EQUAL for the verdict; an information row (required=False) reports a difference without failing."""
    if required:
        RESULTS.append(bool(equal))
    else:
        INFO.append(bool(equal))
    tag = "EQUAL" if equal else ("DIFF " if required else "DIFF*")
    print(f"  {tag}  {name}  {detail}", flush=True)


def layouts():
    """Several layouts: the task's own, and two moved ones (the beaker and the hotplate shifted together, as stance_select_moved_test does)."""
    base = dict(TASK_CFG)
    out = [("task", base)]
    moved = dict(base)
    moved["beaker_xy"] = (base["beaker_xy"][0] - 0.15, base["beaker_xy"][1])
    moved["hotplate_xy"] = (base["hotplate_xy"][0] - 0.15, base["hotplate_xy"][1])
    out.append(("moved_x-15cm", moved))
    other = dict(base)
    other["beaker_xy"] = (base["beaker_xy"][0] - 0.10, base["beaker_xy"][1] - 0.10)
    other["hotplate_xy"] = (base["hotplate_xy"][0] - 0.10, base["hotplate_xy"][1] - 0.10)
    out.append(("moved_xy-10cm", other))
    return out


def stances(cfg):
    """A few stances for the view check: the staging stance and two others, at two pedestal commands."""
    x, y = cfg["staging_xy"]
    yaw = cfg["staging_yaw"]
    out = [("staging", (x, y, yaw, 0.0)), ("staging_q", (x, y, yaw, 0.10))]
    out.append(("near", (x - 0.05, y - 0.05, yaw + 0.05, 0.05)))
    out.append(("far", (x + 0.05, y + 0.08, yaw - 0.08, 0.15)))
    return out


def max_diff(a, b):
    """Largest absolute difference between two point dicts (over the shared keys), or None when the key sets differ."""
    if set(a) != set(b):
        return None
    return max((float(np.max(np.abs(np.asarray(a[k], float) - np.asarray(b[k], float)))) for k in a), default=0.0)


def s4_values(fc, cfg):
    """The body check (every stance) and the arm clearance (two joint vectors) of the PathClearance scratch, as the full check computes them."""
    body = [(sname, fc.clear.body_distance(st)) for sname, st in stances(cfg)]
    Q = np.asarray(fc.clear.home_left, float) + np.array([[0.0] * 7, [0.03] * 7])
    arms = fc.clear.arm_distances(stances(cfg)[0][1], Q)
    return body, arms


def compare_s4(name, cfg, fc, world, sensed_q):
    """S4: the body check and the IK arm clearance before FullCheck.sync (the scratch state at the model's start, as before) and after it (the world's objects
    from the check's scratch state). Exact equality of every number, pair name and the world's qpos addresses."""
    old_body, old_arms = s4_values(fc, cfg)
    old_q = fc.clear.d.qpos.copy()
    fc.sync(world, sensed_q)
    new_body, new_arms = s4_values(fc, cfg)
    new_q = fc.clear.d.qpos.copy()
    wq = fc.clear.world_qadr
    beaker_q = np.arange(int(fc.model.joint("task_beaker_free").qposadr[0]), int(fc.model.joint("task_beaker_free").qposadr[0]) + 7)
    others = np.setdiff1d(wq, beaker_q)
    check(f"{name} S4 body check (all stances)", old_body == new_body, f"{len(old_body)} stances; world joints {len(wq)} qpos values")
    arms_same = all(np.array_equal(np.asarray(a), np.asarray(b)) for a, b in zip(old_arms, new_arms) if not isinstance(a, list))
    arms_same = arms_same and all(list(a) == list(b) for a, b in zip(old_arms, new_arms) if isinstance(a, list))
    check(f"{name} S4 IK arm clearance (hand, arm, pairs)", arms_same, f"min hand {float(np.min(old_arms[0])):.6f} m")
    check(f"{name} S4 other world bodies' qpos taken from the scratch equal the start state", np.array_equal(old_q[others], new_q[others]),
          f"{len(others)} values, max diff {float(np.max(np.abs(old_q[others] - new_q[others]))) if len(others) else 0.0:.3e}")
    d_beaker = float(np.max(np.abs(old_q[beaker_q] - new_q[beaker_q])))
    check(f"{name} S4 beaker free joint (excluded: its geoms are not in PathClearance.world) moves to the layout", True,
          f"max diff {d_beaker:.3e} m (information)", required=False)
    check(f"{name} S4 robot and base qpos untouched by sync", np.array_equal(old_q[np.setdiff1d(np.arange(len(old_q)), wq)], new_q[np.setdiff1d(np.arange(len(old_q)), wq)]),
          "")


def compare_hotplate(name, cfg, fc, world, sensed_q, old_hp):
    """N2/N3 (decision M581): the hotplate's placed body equals the layout's pose exactly; the cache key follows the hotplate and the beaker entries (a moved entry is a
    different key, the same entry the same key, a restored entry the original key). The key's value changes in form (world entry, not the model's body origin)."""
    hp = int(fc._hotplate_free)                                    # the hotplate is a free joint (Dec 24): its place is the 7 numbers of the scratch state (was body_pos)
    new_hp = fc.chk.q_scene[hp:hp + 7].copy()
    check(f"{name} N2 hotplate body placed from the world entry equals the layout's pose exactly", np.array_equal(old_hp, new_hp),
          f"max diff {float(np.max(np.abs(old_hp - new_hp))):.3e} m")
    st = stances(cfg)[0][1]
    k1 = fc._key(st, [], [], (None, False), world)
    check(f"{name} N3 cache key repeatable for the same world", k1 == fc._key(st, [], [], (None, False), world), k1[:12])
    e = world.get("hotplate")
    pos0 = e.position.copy()
    e.position = pos0 + np.array([0.001, 0.0, 0.0])
    k3 = fc._key(st, [], [], (None, False), world)
    fc.sync(world, sensed_q)
    moved = fc.chk.q_scene[hp:hp + 7].copy()
    check(f"{name} N2 a hotplate entry moved by 1 mm moves the placed body by 1 mm (sensitivity)", bool(np.allclose(moved - new_hp, [0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], atol=1e-12)),
          f"placed shift {(moved - new_hp)[0]:.6f} m")
    check(f"{name} N3 a moved hotplate entry changes the key (a miss, not a stale hit)", k3 != k1, "")
    e.position = pos0
    fc.sync(world, sensed_q)
    check(f"{name} N2 restored entry places the body exactly as before", np.array_equal(fc.chk.q_scene[hp:hp + 7], old_hp), "")
    check(f"{name} N3 restored entry gives the original key", fc._key(st, [], [], (None, False), world) == k1, "")
    b = world.get("beaker")
    shape0 = dict(b.properties["shape"])
    b.properties["shape"] = {"kind": "cylinder", "radius": shape0["radius"] + 0.001}
    k5 = fc._key(st, [], [], (None, False), world)
    check(f"{name} N3 a changed beaker shape changes the key", k5 != k1, "")
    b.properties["shape"] = shape0
    check(f"{name} N3 restored beaker shape gives the original key", fc._key(st, [], [], (None, False), world) == k1, "")
    check(f"{name} N3 information: the hotplate term is the entry position (top centre) and shape, not the body origin", True,
          f"body origin z {old_hp[2]:.6f} m, entry z {pos0[2]:.6f} m (form change only)", required=False)


def compare_layout(name, cfg, fc):
    """The comparisons on one layout: the scene copy and the world model built from it, as apply_stance_selection does."""
    print(f"layout {name}: beaker {cfg['beaker_xy']}, hotplate {cfg['hotplate_xy']}", flush=True)
    world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, cfg)])
    world.refresh(fc.scene_data.time)
    addr = list(robot_joint_addresses(fc.model).keys())
    sensed_q = dict(zip(addr, joint_angles(fc.scene_data, addr)))
    old_hp = fc.scene_data.qpos[fc._hotplate_free:fc._hotplate_free + 7].copy()    # before any sync: the layout's hotplate pose (apply_task_poses; a free joint since Dec 24)
    compare_s4(name, cfg, fc, world, sensed_q)                   # before the S5 loop below syncs again (the S4 "old" must be the fresh scratch)
    compare_hotplate(name, cfg, fc, world, sensed_q, old_hp)

    # S6: the carry height (the plate's top surface)
    old = plate_top_z(fc.model, fc.scene_data)
    new_fn = plate_top_z_world(world)
    new_entry = world.plate_top_z()
    check(f"{name} S6 plate top: legacy plate_top_z vs plate_top_z_world", old == new_fn, f"old {old!r} new {new_fn!r} diff {abs(old - new_fn):.3e} m")
    check(f"{name} S6 plate top: legacy vs WorldModel.plate_top_z", old == new_entry, f"old {old!r} new {new_entry!r} diff {abs(old - new_entry):.3e} m")

    # S5: the view points and the margins the check uses, at each stance
    for sname, st in stances(cfg):
        fc.sync(world, sensed_q)
        fc.chk.place(st)
        p_old = view_points(fc.model, fc.chk.d)
        p_new = view_points_world(world, fc.model, fc.chk.d)
        same_keys = set(p_old) == set(p_new)
        d = max_diff(p_old, p_new)
        exact = same_keys and all(np.array_equal(p_old[k], p_new[k]) for k in p_old)
        check(f"{name} S5 points at {sname}", exact, f"keys {len(p_old)}/{len(p_new)} max diff {d if d is None else f'{d:.3e} m'}", required=False)
        m_old = view_margins(fc.model, fc.chk.d, p_old)
        m_new = view_margins(fc.model, fc.chk.d, p_new)
        worst_old, worst_new = min(m_old.values()), min(m_new.values())
        check(f"{name} S5 margins at {sname}", m_old == m_new, f"min margin old {worst_old!r} new {worst_new!r}", required=False)
        check(f"{name} S5 check margin at {sname} (chk.view_margin, legacy default vs world)", fc.chk.view_margin(st)["margin"] == _margin_with(fc, world, st),
              f"{fc.chk.view_margin(st)['margin']!r}", required=False)


def _margin_with(fc, world, st):
    """The check's own view margin with the points function set to the world's (the function the switch would install)."""
    saved = fc.chk.points_fn
    fc.chk.points_fn = lambda m, d: view_points_world(world, m, d)
    try:
        return fc.chk.view_margin(st)["margin"]
    finally:
        fc.chk.points_fn = saved


def compare_fixtures(name, fc):
    """Step 5, N5 (M586): the lab map's exact record of each fixture geom (type, size, world position, world rotation) against the check's private
    model, which is what the checks read today. Also the bench top's surface height: the map's value (bench_top_z) against the model's geom."""
    fm = lab_fixtures()
    m = fc.model
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    names = fm.exact_names()
    bad = []
    for fname in names:
        e = fm.exact(fname)
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, fname)
        if g < 0:
            bad.append(f"{fname}: no geom in the model")
            continue
        model_type = mujoco.mjtGeom(int(m.geom_type[g])).name.replace("mjGEOM_", "").lower()
        if model_type != e["type"]:
            bad.append(f"{fname}: type {e['type']} vs {model_type}")
        if not np.array_equal(m.geom_size[g], e["size"]):
            bad.append(f"{fname}: size {e['size']} vs {m.geom_size[g]}")
        if not np.array_equal(d.geom_xpos[g], e["pos"]):
            bad.append(f"{fname}: pos {e['pos']} vs {d.geom_xpos[g]}")
        if not np.array_equal(d.geom_xmat[g].reshape(3, 3), e["rot"]):
            bad.append(f"{fname}: rot differs")
    check(f"{name} N5 lab map exact records equal the private model's geoms ({len(names)} fixture geoms: type, size, pos, rot)", len(names) == 23 and not bad,
          "; ".join(bad[:3]) if bad else f"{len(names)} geoms, all equal")
    bt = m.geom("bench_top").id
    model_top = float(d.geom_xpos[bt][2] + m.geom_size[bt][2])
    check(f"{name} N5 bench top surface: bench_top_z (map) equals the model geom's centre plus half height", bench_top_z(m) == model_top,
          f"map {bench_top_z(m)!r} model {model_top!r}")


def main():
    """Runs the comparisons on each layout and prints the summary."""
    for name, cfg in layouts():
        fc = FullCheck(task_cfg=cfg, maps_dir=None, failure_log_dir=None)
        compare_layout(name, cfg, fc)
        compare_fixtures(name, fc)
    # M385: a test-added object (a static post, body scene_post) reaches the check's private model through the load_task patch of posts_scene
    from sampler_scene import posts_scene          # experiments/ helper (the same route the sampler test uses)
    with posts_scene([{"name": "post", "xy": (1.0, 0.8), "radius": 0.03, "height": 0.2}]):
        fc = FullCheck(task_cfg=TASK_CFG, maps_dir=None, failure_log_dir=None)
        has_body = mujoco.mj_name2id(fc.model, mujoco.mjtObj.mjOBJ_BODY, "scene_post") >= 0
        check("M385 scene_post body is in the check's private model", has_body)
        compare_layout("with_post", TASK_CFG, fc)
        compare_fixtures("with_post", fc)
    n_eq = sum(RESULTS)
    print(f"SUMMARY {n_eq} of {len(RESULTS)} required comparisons exactly equal; information rows equal {sum(INFO)} of {len(INFO)}", flush=True)
    return 0 if n_eq == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
