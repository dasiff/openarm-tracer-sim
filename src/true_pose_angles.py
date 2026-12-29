"""The stand-in's approach angles from the robot's TRUE pose (row M1084).

The scripted pick and place stands in for the arm policy, which has no localizer error. Its approach-angle lists are therefore checked again at the
robot's true base pose, with the same full check the stance selection used (src/full_check.py), instead of the lists checked at the planned stance.
STAND-IN, ORACLE reads: the true base pose is read from the simulator, and the check's scene reads the simulator's truth.

Contents:
    make_true_pose_angles.
"""

import gc
import json
import math
from types import SimpleNamespace

import numpy as np

from src import base_pose_source
from src import bench_stance as bs
from src.fixture_map import fixtures
from src.oracle import base_pose as true_base_pose            # ORACLE: the true base pose, the stand-in's only truth read here
from src.task_config import BENCH_STANCE_CFG


def make_true_pose_angles(model, data, tagged, task_cfg, maps_dir="data/reach_map", cfg=BENCH_STANCE_CFG, say=print):
    """Builds the approach-angle function checked at the true pose.

    Args:
        model (mujoco.MjModel): The live model (only to read the true base pose).
        data (mujoco.MjData): The live data (the true base pose is read from it at the first call).
        tagged (dict): The tagged plan after the stance selection (its segments carry "index").
        task_cfg (dict): The task configuration after the stance selection (staging_yaw, pedestal_q).
        maps_dir (str): The reach map folder, as stance_select.apply_stance_selection.
        cfg (dict): BENCH_STANCE_CFG.
        say (callable): Where log lines go.

    Returns:
        callable: angles(segment) -> list. The first call runs the full check once at the true stance for every manipulation step of the plan; every call returns that
        step's list (the planned stance's own list, segment["approach_angles"], when the check gives no list for the step; a line says so).
    """
    cache = {}

    def run_check():
        """Full check at the true stance: the angle lists by step index."""
        from src.full_check import FullCheck
        from src.robot_sensors import joint_angles
        from src.scratch_state import robot_joint_addresses
        from src.stance_select import _manip_steps, points_at_heading, step_target
        from src.usable_edges import attach, base_length, furniture_tops, usable_segments
        from src.nav_footprint import obstacles_from_model
        from src.world_model import SimGroundTruthSource, WorldModel
        x, y, yaw = true_base_pose(model, data)
        stance = (float(x), float(y), float(yaw), float(task_cfg["pedestal_q"]))
        previous_setting = base_pose_source.setting()
        base_pose_source.set_setting("sim_truth_stand_in")        # the check's own scene reads no localizer estimate (restored below)
        fc = None
        try:
            fc = FullCheck(maps={**bs.load_maps(maps_dir)}, task_cfg=task_cfg, maps_dir=maps_dir)
            world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, task_cfg)])      # the simulator's truth, as the oracle search source
            world.refresh(fc.scene_data.time)
            addr = list(robot_joint_addresses(fc.model).keys())
            sensed_q = dict(zip(addr, joint_angles(fc.scene_data, addr)))
            fc.sync(world, sensed_q)
            obstacles = obstacles_from_model(fc.model, fc.scene_data)
            tops = furniture_tops(obstacles)
            usable = usable_segments(tops, obstacles, base_length(fc.model, fc.scene_data))
            attach(world, tops, usable)
            plan_yaw = float(task_cfg["staging_yaw"])
            c, hs = fixtures().centre("bench_top"), fixtures().half("bench_top")
            n_face, _ = bs.bench_frame(plan_yaw)
            corners = np.array([[c[0] + sx * hs[0], c[1] + sy * hs[1]] for sx in (-1, 1) for sy in (-1, 1)])
            ctx = SimpleNamespace(model=fc.model, data=fc.scene_data, cfg=cfg, yaw=plan_yaw, near=float((corners @ n_face).min()))
            segs = tagged["segments"]
            steps = _manip_steps(tagged)
            targets = {i: step_target(ctx, world, segs[i], i, say) for i in steps}
            pts = [p for i in steps for p in targets[i]["points"]]
            res = fc.check(stance, points_at_heading(pts, stance[2]), world=world, robot_q=sensed_q)
            lists = {int(t["task"]): list(t["angles"]) for t in (res.get("task_angle_lists") or []) if t.get("task") is not None}
            say(f"[true-pose angles] true stance x {stance[0]:.4f} y {stance[1]:.4f} heading {math.degrees(stance[2]):.3f} deg, planned stance "
                f"x {task_cfg['staging_xy'][0]:.4f} y {task_cfg['staging_xy'][1]:.4f} heading {math.degrees(plan_yaw):.3f} deg; full check ok {bool(res.get('ok'))} {res.get('reason', '')}")
            return lists
        finally:
            base_pose_source.set_setting(previous_setting)
            del fc
            gc.collect()

    def angles(segment):
        """One manipulation step's approach-angle list, at the true pose."""
        from src.approach_angle import task_approach_angles
        if not cache.get("done"):
            cache["lists"] = run_check()
            cache["done"] = True
        i = int(segment["index"])
        planned = segment.get("approach_angles")
        got = cache["lists"].get(i)
        say("[true-pose angles] " + json.dumps({"step": i, "primitive": segment.get("primitive"), "planned_list": planned, "true_pose_list": got}))
        if got:
            return list(got)
        say(f"[true-pose angles] step {i}: the true-pose check gave no list; the planned stance's list is kept")
        return task_approach_angles(segment)

    return angles
