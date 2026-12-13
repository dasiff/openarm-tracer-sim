"""Stance no-peeking: old and new values, compared exactly (==) in the stand-in (world model = sim truth).

Plan rows (docs/reports/20261211_1558_stance_nopeeking_plan.md, branch shabbat-reports):
  step 2, S6: the carry height of the pick spec (stance_select.py step_target) read from the simulator's scene copy (legacy plate_top_z) versus
              the world model (plate_top_z_world, and WorldModel.plate_top_z).
  step 2, S5: the view points of the full check (legacy view_points on the scratch copy) versus view_points_world (beaker and hotplate from the
              world model); compared as the point dicts and as the eagle-view margins the check uses.
  step 4, N2/N3 (added later in this file): the hotplate's placed pose and the cache key's hotplate term.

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
from src.task_beaker_hotplate import plate_top_z, plate_top_z_world, view_points, view_points_world  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

base_pose_source.set_setting("sim_truth_stand_in")     # the stand-in: the base pose is sim truth, as in the stance runs

RESULTS = []


def check(name, equal, detail=""):
    """Records one comparison; prints it."""
    RESULTS.append(bool(equal))
    print(f"  {'EQUAL' if equal else 'DIFF '}  {name}  {detail}", flush=True)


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
    check(f"{name} S4 body check (all stances)", old_body == new_body, f"{len(old_body)} stances; world joints {len(wq)} qpos values")
    arms_same = all(np.array_equal(np.asarray(a), np.asarray(b)) for a, b in zip(old_arms, new_arms) if not isinstance(a, list))
    arms_same = arms_same and all(list(a) == list(b) for a, b in zip(old_arms, new_arms) if isinstance(a, list))
    check(f"{name} S4 IK arm clearance (hand, arm, pairs)", arms_same, f"min hand {float(np.min(old_arms[0])):.6f} m")
    check(f"{name} S4 world qpos taken from the scratch equals the start state", np.array_equal(old_q[wq], new_q[wq]),
          f"max diff {float(np.max(np.abs(old_q[wq] - new_q[wq]))) if len(wq) else 0.0:.3e}")
    check(f"{name} S4 robot and base qpos untouched by sync", np.array_equal(old_q[np.setdiff1d(np.arange(len(old_q)), wq)], new_q[np.setdiff1d(np.arange(len(old_q)), wq)]),
          "")


def compare_layout(name, cfg, fc):
    """The comparisons on one layout: the scene copy and the world model built from it, as apply_stance_selection does."""
    print(f"layout {name}: beaker {cfg['beaker_xy']}, hotplate {cfg['hotplate_xy']}", flush=True)
    world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, cfg)])
    world.refresh(fc.scene_data.time)
    addr = list(robot_joint_addresses(fc.model).keys())
    sensed_q = dict(zip(addr, joint_angles(fc.scene_data, addr)))
    compare_s4(name, cfg, fc, world, sensed_q)                   # before the S5 loop below syncs again (the S4 "old" must be the fresh scratch)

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
        check(f"{name} S5 points at {sname}", exact, f"keys {len(p_old)}/{len(p_new)} max diff {d if d is None else f'{d:.3e} m'}")
        m_old = view_margins(fc.model, fc.chk.d, p_old)
        m_new = view_margins(fc.model, fc.chk.d, p_new)
        worst_old, worst_new = min(m_old.values()), min(m_new.values())
        check(f"{name} S5 margins at {sname}", m_old == m_new, f"min margin old {worst_old!r} new {worst_new!r}")
        check(f"{name} S5 check margin at {sname} (chk.view_margin, legacy default vs world)", fc.chk.view_margin(st)["margin"] == _margin_with(fc, world, st),
              f"{fc.chk.view_margin(st)['margin']!r}")


def _margin_with(fc, world, st):
    """The check's own view margin with the points function set to the world's (the function the switch would install)."""
    saved = fc.chk.points_fn
    fc.chk.points_fn = lambda m, d: view_points_world(world, m, d)
    try:
        return fc.chk.view_margin(st)["margin"]
    finally:
        fc.chk.points_fn = saved


def main():
    """Runs the comparisons on each layout and prints the summary."""
    for name, cfg in layouts():
        fc = FullCheck(task_cfg=cfg, maps_dir=None, failure_log_dir=None)
        compare_layout(name, cfg, fc)
    # M385: a test-added object (a static post, body scene_post) reaches the check's private model through the load_task patch of posts_scene
    from sampler_scene import posts_scene          # experiments/ helper (the same route the sampler test uses)
    with posts_scene([{"name": "post", "xy": (1.0, 0.8), "radius": 0.03, "height": 0.2}]):
        fc = FullCheck(task_cfg=TASK_CFG, maps_dir=None, failure_log_dir=None)
        has_body = mujoco.mj_name2id(fc.model, mujoco.mjtObj.mjOBJ_BODY, "scene_post") >= 0
        check("M385 scene_post body is in the check's private model", has_body)
        compare_layout("with_post", TASK_CFG, fc)
    n_eq = sum(RESULTS)
    print(f"SUMMARY {n_eq} of {len(RESULTS)} comparisons exactly equal", flush=True)
    return 0 if n_eq == len(RESULTS) else 1


if __name__ == "__main__":
    sys.exit(main())
