"""The FULL CHECK of a stance candidate, sped up (overnight queue 2026-10-22, stage 1; decisions-log M130 to M142; navigation proposal 12.7, design plan 3.4).

    fc = FullCheck(maps=maps)                                   # once per run: loads its own copy of the simulation and the renderers
    pts = task_points(fc.model, fc.scene_data, task_cfg)                  # the 12 points of the skill paths of the current scene (or the points of the next step)
    r = fc.check((x, y, heading, q), pts, objects=[...], world=world, robot_q=sensed_q)      # r["ok"], r["failed"], r["reason"], r["seconds"], r["ik"], ...

What it checks, in the order of the computed part order (src/check_order.py, row M640; GROUPS is the fallback, decided 2026-12-03, row M398; a normal run stops at the first failed part, row M642):
  1. the zombie pose clearance and the clearance to a beaker placed on the hotplate, at 3 pedestal heights (the middle, +2 cm, -2 cm: R2a), objects on the table included (R2i);
  2. the whole robot clear of the bench and the objects at the nominal stance and at each error stance (the body check);
  3. at each of the 3 heights: the targets inside the fixed eagle camera's view with the 10 % margin, then the pixel occlusion (anything that hides a target counts, R2i); the camera is fixed to the torso (M153), so it
     is the pedestal height that moves the view, which is why the three heights are checked. Both use only the stance and the heights from item 1, never the IK's random starts;
  4. the IK path check: the 12 points at the nominal stance and at each error on its own (x +-1 cm, y +-1 cm, heading +-1 degree, pedestal +-2 cm: 9 stances, R2b); a point stops at its first
     success (R2c); a point with a required approach direction uses that direction, a point without one tries the directions the reach maps say work there first; warm starts from the previous path
     point and from the nominal stance's solution, random starts only as the fallback (R2d); an elbow flip along a skill path is a failure; every solution must be collision-free against the robot
     itself and clear of the bench, the hotplate and every object, known or unknown (R2i); the whole robot must clear the bench and the objects at the stance;
  5. the place window: the hand turns at which every place stop is reached and collision-free (_place_window); it uses the random starts after the IK path check, so it stays after it.
The check works on the check's OWN copy of the model and on scratch data: the running simulation is only read (its object poses are copied in), never changed (R2f). The answer of a check is
remembered under a key made of everything it depends on (R2g).

Unknown objects on the table are given as dicts {"id", "outline": (N, 2) world xy, "height_range": (z_low, z_high)} (the shape the world model will hold, navigation proposal section 4); each
becomes a box (the bounding box of the outline) in one of `object_slots` spare geoms of the private model.

Contents:
    add_object_slots, task_points, PathClearance, FullCheck.
"""

import copy
import hashlib
import math
import os
import time

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from src import robot_specs
from src.arm_collision import ArmCollisionChecker, bench_geoms
from src.arm_kinematics import arm_chain, batch_fk, solve_ik
from src.grasp_rules import bin_center, joint_bounds, make_constraint, make_pose_constraint
from src.move_rules import arrival_bound, move_class, stop_tolerance   # the stop classes of the real run (M360), shared with the trial run
from src.gripper_geometry import grasp_cfg
from src.robot_helpers import arm_ids
from src.scratch_state import scratch_state
from src.stance_checks import StanceChecks
from src.stance_finder import robot_geometry
from src.task_beaker_hotplate import bench_top_z, load_task
from src.robot_specs import HEAD_CFG
from src.task_points import task_points  # noqa: F401  (moved to src/task_points.py; kept importable from here)
from src import stance_failure_log as sfl
from src.check_order import load_part_order
from src.task_config import BEAKER_BODY, BEAKER_CFG, BEAKER_ID, FULLCHECK_CFG, FULLCHECK_PART_CFG, HOTPLATE_ID, HOTPLATE_JOINT, PICK_PLACE_CFG, STAGING_CFG, STANCE_LOG_CFG, STANCE_REQUIREMENTS, TASK_CFG
from src.task_points import expand_pick_points

SIDE = "left"
SLOT_PARK = (0.0, 0.0, -5.0)
HAND_BODIES = ("openarm_left_hand", "openarm_left_right_finger", "openarm_left_left_finger")
# The check groups, in the order check() runs them, and the group that answers each failed-check name (M281: a failed check also gets every group run on its own).
# The fallback order (M398, 2026-12-03). The check runs the parts in the computed order (rows M640-M641, src/check_order.py); this order is used only when that file is missing or invalid.
GROUPS = ("clearance", "body", "view", "occlusion", "ik", "place")
GROUP_OF = {"home_clearance": "clearance", "placed_beaker": "clearance", "body": "body", "ik": "ik", "place_angle_window": "place", "view": "view", "occlusion": "occlusion"}


def add_object_slots(spec, n):
    """Adds n spare box geoms (names fc_slot_<i>) to the world body of a model spec: stand-ins for unknown objects, parked below the floor and invisible until used.

    Args:
        spec (mujoco.MjSpec): The model spec (a load_task hook).
        n (int): The number of slots.
    """
    for i in range(n):
        spec.worldbody.add_geom(name=f"fc_slot_{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01, 0.01, 0.01], pos=list(SLOT_PARK), rgba=[0.8, 0.3, 0.1, 0.0], contype=1, conaffinity=1)


def derived_check_seed(sampler_seed, candidate_number):
    """2026-12-02 (item 1a, David): the full check's random-start seed for one sampler candidate, derived from the run's sampler seed and the candidate's
    number (FULLCHECK_CFG["seed_from_sampler"]). The same sampler seed and candidate number give the same seed, whatever ran before."""
    return int(np.random.SeedSequence([int(sampler_seed), int(candidate_number)]).generate_state(1)[0])


class PathClearance:
    """How close the left arm's links (the hand and fingers apart) come to the furniture and the objects, for joint vectors at a stance; and the whole robot against them.

    The world geoms are every collidable geom that is not the robot, not the floor plane and not the beaker (the beaker is the target); the object slots are among them. Distances are
    mujoco.mj_geomDistance values (negative: penetration), looked up to `look` metres.
    """

    def __init__(self, model, base_z, look=0.1):
        self.model, self.base_z, self.look = model, float(base_z), float(look)
        m = model
        self.d = mujoco.MjData(m)
        root = m.body("base_link").id

        def under(b, r):
            while b > 0:
                if b == r:
                    return True
                b = int(m.body_parentid[b])
            return False
        col = [bool(m.geom_contype[g] or m.geom_conaffinity[g]) for g in range(m.ngeom)]
        bname = lambda g: m.body(int(m.geom_bodyid[g])).name
        beaker = m.body(BEAKER_BODY).id
        self.hand = [g for g in range(m.ngeom) if col[g] and bname(g) in HAND_BODIES]
        self.arm = [g for g in range(m.ngeom) if col[g] and bname(g).startswith("openarm_left_") and not bname(g).endswith("link0") and g not in self.hand]
        self.world = [g for g in range(m.ngeom) if col[g] and not under(int(m.geom_bodyid[g]), root) and not under(int(m.geom_bodyid[g]), beaker) and int(m.geom_type[g]) != int(mujoco.mjtGeom.mjGEOM_PLANE)]
        self.robot = [g for g in range(m.ngeom) if col[g] and under(int(m.geom_bodyid[g]), root)]
        self.qadr = arm_ids(m, SIDE)["qadr"]
        self.pedestal = [m.joint(jn).qposadr[0] for jn in robot_specs.PEDESTAL_SPECS["joints"]]
        self.ft = np.zeros(6)
        for sd, home in (("left", TASK_CFG["home_q_left"]), ("right", TASK_CFG["home_q_right"])):
            for a, v in zip(arm_ids(m, sd)["qadr"], home):
                self.d.qpos[a] = v
            for j in arm_ids(m, sd)["finger_jnt"]:
                self.d.qpos[m.jnt_qposadr[j]] = STAGING_CFG["finger_open"]
        self.home_left = [float(v) for v in TASK_CFG["home_q_left"]]      # body_distance puts the left arm back here (arm_distances leaves it at the last joint vector it was given)
        self.slot_geoms = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
        # S4 (no-peeking plan row S4): the qpos addresses of the bodies that are not the robot's (the base's free joint excluded): the world's objects. sync() takes them from the
        # check's scratch state; the robot's own joints and the base are set by place() and body_distance, as before.
        self.world_qadr = []
        for j in range(m.njnt):
            if under(int(m.jnt_bodyid[j]), root):
                continue
            a = int(m.jnt_qposadr[j])
            n = {int(mujoco.mjtJoint.mjJNT_FREE): 7, int(mujoco.mjtJoint.mjJNT_BALL): 4}.get(int(m.jnt_type[j]), 1)
            self.world_qadr += list(range(a, a + n))
        self.world_qadr = np.asarray(self.world_qadr, int)

    def sync(self, q):
        """Takes the world's objects (the free joints of the non-robot bodies: the beaker, loose furniture, test objects) from the check's scratch state q (the qpos of
        scratch_state.scratch_state, the same scratch the stance checks use; no simulator read). The robot's joints and the base are not taken.

        Args:
            q (numpy.ndarray): The scratch state's qpos (one value per model qpos).
        """
        self.d.qpos[self.world_qadr] = np.asarray(q, float)[self.world_qadr]

    def place(self, stance):
        d = self.d
        x, y, th, q = stance
        d.qpos[0:7] = [x, y, self.base_z, math.cos(th / 2), 0.0, 0.0, math.sin(th / 2)]
        for a in self.pedestal:
            d.qpos[a] = q
        d.qvel[:] = 0.0                       # 2026-12-02 (item 1b): a check starts from rest; no motion carried from an earlier check
        d.qacc[:] = 0.0
        d.qacc_warmstart[:] = 0.0

    def _min(self, groups, others, with_pair=False):
        m, d = self.model, self.d
        best, pair = self.look, ""
        for a in groups:
            for b in others:
                if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > best:
                    continue
                v = mujoco.mj_geomDistance(m, d, a, b, self.look, self.ft)
                if v < best:
                    best, pair = v, f"{m.geom(a).name} vs {m.geom(b).name}"
        return (best, pair) if with_pair else best

    def arm_distances(self, stance, Q):
        """For joint vectors Q (c, 7) at a stance: (hand_min (c,), arm_min (c,), hand_pair, arm_pair): the smallest distance of the hand and fingers, and of the other left arm links, to the world geoms."""
        self.place(stance)
        d, m = self.d, self.model
        hm, am = np.full(len(Q), self.look), np.full(len(Q), self.look)
        hp, ap = [""] * len(Q), [""] * len(Q)
        for i, q in enumerate(np.atleast_2d(Q)):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            hm[i], hp[i] = self._min(self.hand, self.world, True)
            am[i], ap[i] = self._min(self.arm, self.world, True)
        return hm, am, hp, ap

    def body_distance(self, stance):
        """The smallest distance of the whole robot (both arms at home, the camera box on the torso included) to the world geoms (bench, hotplate, objects) at a stance."""
        self.place(stance)
        d, m = self.d, self.model
        d.qpos[self.qadr] = self.home_left                    # P3 (M181): both arms at home as documented; arm_distances leaves the left arm at the last joint vector it tried
        mujoco.mj_kinematics(m, d)
        return self._min(self.robot, self.world, True)



def _wrap_deg(d):
    """A turn in degrees as -180 .. 180 (counter-clockwise positive)."""
    return d - 360 if d > 180 else d


def choose_place_window(passing_deg, step, need):
    """The place angle from which hand turns work (the pure part of FullCheck._place_window; decisions-log M183 and M184).

    The turns are `step` degrees apart all the way round (0 to 360 - step). A window is a run of consecutive working turns, and the circle is closed: 345, 350, 355, 0, 5 is ONE window.
    Rules: the widest window (most turns) wins; two equally wide windows: the one that comes first going up from 0 degrees, a window across 0 counting as the one at 0 (so it wins a tie);
    the chosen angle is the middle turn of the window listed from its first to its last turn: with an odd number of turns the exact middle, with an even number (the middle falls between two
    steps) the later of the two middle turns. The width is (turns - 1) * step, first turn to last; under `need` degrees there is no window.

    Args:
        passing_deg (iterable of int): The working turns, degrees, multiples of `step`, 0 to 360 - step.
        step (int): The spacing of the turns, degrees.
        need (float): The smallest width (degrees) of the chosen window.

    Returns:
        dict: "theta_deg" (chosen turn, -180..180, or None), "window_deg" ([first, last] or None), "width_deg", "passing_deg" (wrapped), "windows" (every run [first, last], wrapped), "reason" ("" or why none).
    """
    ps = set(int(d) % 360 for d in passing_deg)
    turns = list(range(0, 360, step))
    runs, cur = [], []
    for deg in turns:
        if deg in ps:
            cur.append(deg)
        elif cur:
            runs.append(cur)
            cur = []
    if cur:
        runs.append(cur)
    if len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == 360 - step:       # a window across 0 degrees
        runs[0] = runs[-1] + runs[0]
        runs.pop()
    out = {"theta_deg": None, "window_deg": None, "window_turns": [], "width_deg": 0, "passing_deg": [_wrap_deg(d) for d in turns if d in ps], "windows": [[_wrap_deg(r[0]), _wrap_deg(r[-1])] for r in runs], "reason": ""}
    if not runs:
        out["reason"] = "no place angle window: no hand turn works"
        return out
    best = max(runs, key=len)                          # max keeps the first of equals (see the tie rule above)
    out["window_deg"], out["width_deg"] = [_wrap_deg(best[0]), _wrap_deg(best[-1])], (len(best) - 1) * step
    out["window_turns"] = [_wrap_deg(d) for d in best]  # the window's turns, first to last (circular): the task's list (M299)
    if out["width_deg"] < need:
        out["reason"] = f"no place angle window: the widest window of working hand turns is {out['width_deg']} degrees ({out['window_deg'][0]} to {out['window_deg'][1]}), under the {need} degrees minimum"
        return out
    out["theta_deg"] = _wrap_deg(best[len(best) // 2])
    return out


def pose_ik_summary(log, limit):
    """The pose_ik_iterations report from FullCheck.pose_ik_log: the iterations the accepted start of each stop used (typical = median, 90th percentile, largest, and how many sit at `limit`), and
    how many batches had at least one start run to the limit (random starts often do; they are not accepted)."""
    acc = [e["accepted"] for e in log if e["accepted"] is not None]
    out = {"limit": limit, "stops_accepted": len(acc), "batches": len(log), "batches_not_accepted": len(log) - len(acc),
           "batches_with_a_start_at_limit": sum(1 for e in log if e["batch_at_limit"] > 0)}
    if acc:
        a = np.asarray(acc)
        out.update(typical=float(np.median(a)), p90=float(np.percentile(a, 90)), largest=int(a.max()), accepted_at_limit=int(np.sum(a >= limit)))
    return out


def _task_of(p):
    """The task a point belongs to: the pick step of a pick point (its pick_path spec), the step of a place point; None for a point of no task."""
    if p.get("pick_path") is not None:
        return p["pick_path"].get("task")
    return p.get("task")


def _ordered_tasks(points):
    """The distinct task ids of the points, in their order of first appearance (None is one task of its own)."""
    seen = []
    for p in points:
        t = _task_of(p)
        if t not in seen:
            seen.append(t)
    return seen



_PICK_PATH_STEP = {"over": "OVER", "standoff": "DOWN", "grasp": "IN", "lift": "UP", "back": "BACK"}   # task 4d5f item 5 (M392): the pick path's points and the move each ends


def _pick_point_bound(pt):
    """The position bound (m) of a pick path point's IK: its move class bound (src/move_rules.arrival_bound), or None for a point without a pick path name."""
    step = _PICK_PATH_STEP.get(pt.get("path"))
    return None if step is None else arrival_bound(move_class(step, "pick"), PICK_PLACE_CFG)


_PLACE_STEP = {"carry": "OVER", "setdown": "DOWN", "back": "BACK"}      # the place skill's stop paths (stance_select.py) and the step names of the real run


def _stop_class(pt):
    """The stop class (src/move_rules.move_class) of a skill point: the place's OVER, DOWN and BACK stops. Any other skill point is a transit stop."""
    if pt.get("pose") == "place" and pt.get("path") in _PLACE_STEP:
        return move_class(_PLACE_STEP[pt["path"]], "place")
    return "transit"


class FullCheck:
    """The full check of a stance candidate (see the module docstring).

    Attributes:
        sim (RobotSimulator): The check's own simulation (its model has the object slots).
        model (mujoco.MjModel): Its model (private: the slots, the arm collision checkers' copies and the renderers belong to the check).
        scene_data (mujoco.MjData): Its scene data (the objects placed).
        chk (StanceChecks): The clearance, view and occlusion checks on the private model (occluders "all").
        stats (dict): Counters of the last check: IK batches and starts, solves, cache hits.
        seconds (dict): Seconds spent per part in the last check.
    """

    def __init__(self, cfg=FULLCHECK_CFG, maps=None, task_cfg=TASK_CFG, say=print, maps_dir=None, failure_log_dir=STANCE_LOG_CFG["dir"], run_all_parts=None):
        """Loads the simulation (once), builds the checks.

        Args:
            cfg (dict): FULLCHECK_CFG. Defaults to it.
            maps (dict or None): {("left", bin): ReachMap} (src/reach_map.load_map), used to order the approach directions of a point without a required one. Defaults to None: ordered by the angle only.
            task_cfg (dict): TASK_CFG (the scene). Defaults to it.
            say (callable): Where progress lines go. Defaults to print.
            maps_dir (str or None): The folder the maps were read from, saved in each log record so a replay can load the same maps. Defaults to None.
            failure_log_dir (str or None): Where the stance check logs go (M281, STANCE_LOG_CFG). None writes nothing (the replay uses this). Defaults to the configured folder, if logging is on.
            run_all_parts (bool or None): Analysis mode (FULLCHECK_PART_CFG run_all_parts, row M642): every part runs. None: the configured value.
        """
        self.cfg, self.maps, self.say = cfg, maps or {}, say
        self.run_all_parts = FULLCHECK_PART_CFG["run_all_parts"] if run_all_parts is None else bool(run_all_parts)     # row M642
        # rows M640-M641: the computed order, else GROUPS. The COMPUTED line is printed in analysis mode or on request (EXACT_ORDER_PRINT=1), row M830.
        print_order = self.run_all_parts or os.environ.get("EXACT_ORDER_PRINT") == "1"
        self.part_order, self.part_order_source = load_part_order(FULLCHECK_PART_CFG["order_file"], GROUPS, say=say, print_computed=print_order)
        self.pose_ik_log = []                                  # one entry per IK batch of a skill stop (see _log_ik)
        t0 = time.perf_counter()
        self.sim = load_task(task_cfg, cameras=True, extra_hooks=[lambda spec: add_object_slots(spec, cfg["object_slots"])])
        self.model, self.scene_data = self.sim.model, self.sim.data
        m = self.model
        mujoco.mj_forward(m, self.scene_data)
        self.rg = robot_geometry(m)
        slots = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
        self.chk = StanceChecks(m, None, self.rg["base_z"], occluders="all", extra_geoms=slots)     # M425: the checks start from the world model, never from this copy's state
        self._world_cache = None                                 # the world model over this check's own scene (built on first use by _scene_world)
        self.task_cfg = task_cfg                                 # the scene's task configuration (the world model's source reads it)
        self.C = grasp_cfg(m, SIDE)
        self.chain = arm_chain(m, SIDE)
        self.pad = np.array(self.C["pad_center_in_tcp"])
        self.lo, self.hi = joint_bounds(m, SIDE, self.C)
        self.centres = np.array([bin_center(k, self.C) for k in range(self.C["n_bins"])])
        self.shoulder = np.asarray(self.rg["shoulder"][SIDE], float)
        Rpi = np.column_stack([self.C["closing_axis"], np.cross(self.C["approach_axis"], self.C["closing_axis"]), self.C["approach_axis"]])      # the pad frame in the tool frame (as MinkArm)
        _, Rh = batch_fk(self.chain, np.asarray(task_cfg["home_q_left"], float)[None], self.pad)
        z = np.array([1.0, 0.0, 0.0])                                    # the reference direction of the level skill hand (the torso frame's x); a pick now uses the approach bin the check passed (M275), not this direction
        hint = (Rh[0] @ Rpi)[:, 0]                                        # the closing axis of the pad at the zombie pose keeps the hand's roll, as pad_rotation's closing_hint
        x = hint - z * float(hint @ z)
        x[2] = 0.0
        x /= np.linalg.norm(x)
        self.R_skill = np.column_stack([x, np.cross(z, x), z]) @ Rpi.T     # the place hand's reference rotation in the torso frame (level, straight forward; a place turns it by theta, M183); pick points use their approach bin (M275)
        self.clear = PathClearance(m, self.rg["base_z"])
        self._slots = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("fc_slot")]
        self._checkers = {}
        self.rng = None                                             # no shared stream: each computed check builds its own from its seed (see check(), per-check seed)
        self.maps_dir = maps_dir
        self.failure_log_dir = failure_log_dir if STANCE_LOG_CFG["on"] else None      # M281: logs only, see _log_computed
        self.run_id = f"{os.getpid()}-{time.strftime('%Y%m%d%H%M%S')}"
        self.check_n = 0
        self._measure = {}                                          # the measured values of the last check's group (read by _log_computed)
        self.zombie_q = np.array(TASK_CFG[f"home_q_{SIDE}"], float)    # the arm's start pose (the zombie pose): where the robot's own solver starts a skill
        self.start_log = []                                         # one entry per solved stop (see _log_stop): how it was started, whether a random rescue was used
        self.cache = {}
        self.stats, self.seconds = {}, {}
        self.start_log = []
        self.load_seconds = time.perf_counter() - t0
        if self.failure_log_dir is not None:                        # the run header: the generator state at the start of this run (M281)
            self.commit, self.dirty = sfl.git_commit()
            self.checks_path = os.path.join(self.failure_log_dir, "checks.jsonl")
            self.failures_path = os.path.join(self.failure_log_dir, "failures.jsonl")
            sfl.append(self.checks_path, {"event": "run_start", "run": self.run_id, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "commit": self.commit, "dirty": self.dirty,
                                          "generator": "per check (each check's seed is on its own check_start line and record)", "maps_dir": self.maps_dir, "config": self._config_in_force()})
        self.objects = []
        self._beaker_free = m.joint("task_beaker_free").qposadr[0]
        self._hotplate_free = m.joint(HOTPLATE_JOINT).qposadr[0]      # the hotplate is a free body since Dec 24: its place is these 7 numbers of the scratch state

    # ------------------------------------------------------------------ scene
    def _scene_world(self):
        """The world model of this check's own scene, for a check that is given no world (M425).

        The world model's stand-in truth source (SimGroundTruthSource) reads this check's scene copy, which holds the scene file's object poses; the robot's
        joints are read as the stand-in sensors would give them. The check then builds its scratch state from the world model like any other (sync), so the
        render and the other checks never copy this copy's state.

        Returns:
            tuple: (WorldModel, {qpos address: joint angle}).
        """
        from src.world_model import SimGroundTruthSource, WorldModel
        from src.scratch_state import robot_joint_addresses
        from src.robot_sensors import joint_angles
        mujoco.mj_forward(self.model, self.scene_data)
        if self._world_cache is None:
            self._world_cache = WorldModel([SimGroundTruthSource(self.model, self.scene_data, self.task_cfg)])   # stance-time check: keeps simulator truth under the perception switch (Job 13 step 2)
        self._world_cache.refresh(self.scene_data.time)
        addrs = [int(a) for a in robot_joint_addresses(self.model)]
        q = dict(zip(addrs, (float(v) for v in joint_angles(self.scene_data, addrs))))      # through the sensors door (robot_sensors)
        return self._world_cache, q

    def sync(self, world, robot_q):
        """Builds the check's scene from the robot's sensed joints and the world model (base pose, object poses; src/scratch_state.py, a door).
        The live simulation is never read or copied (no-peeking rule, DECIDED 2026-12-02)."""
        q = np.asarray(scratch_state(self.model, world, robot_q).qpos, float)
        if q.shape != self.chk.q_scene.shape:
            raise ValueError("the scratch state has another size than the check's model")
        self._place_hotplate(world, q)                              # N2 (M581): the hotplate from its world entry, its geoms kept (before the state is copied: its place is qpos now)
        self.chk.q_scene = q.copy()
        self.clear.sync(q)                                          # S4: the body check and the IK arm clearance read the same world (their own robot pose is set by them)

    def _place_hotplate(self, world, q):
        """N2 (no-peeking plan rows S2, S3, S7, S14; decision M581): the hotplate is placed from its world-model entry at each sync, its geoms kept.

        The entry's position is the centre of the hotplate's top face (the site "hotplate_top", in the body's frame at the body origin). The hotplate is a
        free body (Dec 24, David), so its place is the 7 numbers of its free joint in the scratch state q (written in place), as the beaker's is; the entry's
        "quat" (unrotated when it has none) rotates the site offset. In the stand-in the entry is the simulator's own site, so the body lands where the layout put
        it (experiments/stance_nopeeking_compare.py checks it to the bit). With no hotplate entry the state keeps the model's reference pose.

        Args:
            world (WorldModel): The world model the check is given.
            q (numpy.ndarray): The scratch state's qpos; the hotplate's free joint is written in it.
        """
        try:
            entry = world.get(HOTPLATE_ID)
        except KeyError:
            return
        m = self.model
        offset = np.asarray(m.site_pos[m.site("hotplate_top").id], float)
        quat = np.asarray(entry.properties.get("quat", [1.0, 0.0, 0.0, 0.0]), float)
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, quat)
        a = int(self._hotplate_free)
        q[a:a + 3] = np.asarray(entry.position, float) - R.reshape(3, 3) @ offset
        q[a + 3:a + 7] = quat

    def set_objects(self, objects):
        """Puts the unknown objects of the table into the model's slots (the bounding box of each outline, its height range), parks the unused slots.

        Raises:
            ValueError: If there are more objects than slots.
        """
        m = self.model
        if len(objects) > len(self._slots):
            raise ValueError(f"{len(objects)} objects but only {len(self._slots)} slots (FULLCHECK_CFG['object_slots'])")
        for i, g in enumerate(self._slots):
            if i < len(objects):
                o = np.asarray(objects[i]["outline"], float)
                z0, z1 = objects[i]["height_range"]
                lo, hi = o.min(axis=0), o.max(axis=0)
                m.geom_pos[g] = [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2]
                m.geom_size[g] = [max((hi[0] - lo[0]) / 2, 1e-3), max((hi[1] - lo[1]) / 2, 1e-3), max((z1 - z0) / 2, 1e-3)]
                m.geom_rgba[g, 3] = 1.0
            else:
                m.geom_pos[g], m.geom_size[g], m.geom_rgba[g, 3] = SLOT_PARK, [0.01, 0.01, 0.01], 0.0
            m.geom_rbound[g] = float(np.linalg.norm(m.geom_size[g]))
        self.objects = list(objects)
        self.chk.extra_boxes = []                                   # the unknown objects as occluders of the ray test: a box from each outline and height range
        for o in self.objects:
            xy = np.asarray(o["outline"], float)
            z0, z1 = o["height_range"]
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            self.chk.extra_boxes.append({"kind": "box", "centre": np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2]),
                                         "R": np.eye(3), "half": np.array([(hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2, (z1 - z0) / 2])})

    def _key(self, stance, points, objects, approach_bin, world):
        h = hashlib.sha256()
        h.update(np.round(np.asarray(stance, float), 6).tobytes())
        for pt in points:
            h.update(np.round(np.asarray(pt["p"], float), 6).tobytes() + repr((pt.get("bin"), pt.get("path"), pt.get("arm"), pt.get("pose"), pt.get("pivot"))).encode())
        for o in objects:
            h.update(np.round(np.asarray(o["outline"], float), 6).tobytes() + np.round(np.asarray(o["height_range"], float), 6).tobytes() + str(o.get("id")).encode())
        h.update(repr(approach_bin).encode() + repr(sorted(self.cfg.items(), key=lambda kv: kv[0])).encode() + repr(sorted(STANCE_REQUIREMENTS.items())).encode() + repr(sorted(HEAD_CFG.items())).encode())      # the head's bracket and pivot are part of the answer (they set the view)
        h.update(np.round(self.chk.q_scene[self._beaker_free:self._beaker_free + 7], 6).tobytes())                    # the beaker's pose
        try:                                                                                  # N2/N3 (M581): the hotplate's world entry (position and shape), in place of the model's hotplate position
            e = world.get(HOTPLATE_ID)
            h.update(np.round(np.asarray(e.position, float), 6).tobytes() + repr(e.properties.get("shape")).encode() + repr(e.properties.get("catalog_geometry")).encode())
        except KeyError:
            pass
        try:                                                                                  # N3 (M581): the beaker's shape from its world entry
            b = world.get(BEAKER_ID)
            h.update(repr(b.properties.get("shape")).encode() + repr(b.properties.get("catalog_geometry")).encode())
        except KeyError:
            pass
        return h.hexdigest()

    # ------------------------------------------------------------------ IK
    def _checker(self, stance):
        """The arm's contact checker at a stance (x, y, yaw, pedestal command). With the bench in the check (FULLCHECK_CFG bench_in_contact_check, M273) the bench is
        placed for this stance's base pose and pedestal, so the checker is kept per stance; without it, per pedestal command as before."""
        if np.ndim(stance) == 0:                                  # a bare pedestal command (the old call, e.g. full_check_test): no stance, no bench
            stance = (0.0, 0.0, 0.0, float(stance))
            bench = False
        else:
            bench = self.cfg.get("bench_in_contact_check", False)
        q = float(stance[3])
        key = (round(float(stance[0]), 4), round(float(stance[1]), 4), round(float(stance[2]), 4), round(q, 4)) if bench else round(q, 4)
        if key not in self._checkers:
            while len(self._checkers) >= self.cfg["checkers_kept"]:
                self._checkers.pop(next(iter(self._checkers)))
            b = {"geoms": bench_geoms(self.model), "base_pose": (float(stance[0]), float(stance[1]), float(stance[2])), "pedestal_q": q} if bench else None
            self._checkers[key] = ArmCollisionChecker(self.model, SIDE, TASK_CFG["home_q_right"], finger_open=STAGING_CFG["finger_open"], pedestal_q=q, bench=b)
        else:
            self._checkers[key] = self._checkers.pop(key)
        return self._checkers[key]

    def to_torso(self, stance, P):
        x, y, th, q = stance
        c, s = math.cos(th), math.sin(th)
        dx, dy = P[:, 0] - x, P[:, 1] - y
        tz = self.rg["base_z"] + self.rg["torso_z0"] + self.rg["lift_factor"] * q
        return np.stack([c * dx + s * dy, -s * dx + c * dy, P[:, 2] - tz], axis=-1)

    def _bin_order(self, point, t, approach_bin):
        """The approach directions to try for a point, in order. A required direction (the point's own or `approach_bin`) is the only one; otherwise the reach maps' reachable directions first (by the angle to the shoulder-to-target direction), then the others."""
        req = point.get("bin") if point.get("bin") is not None else approach_bin
        if req is not None:
            return [int(req)]
        az = math.atan2(t[1] - self.shoulder[1], t[0] - self.shoulder[0])
        ang = np.abs((az - self.centres + math.pi) % (2 * math.pi) - math.pi)
        ordered = [int(k) for k in np.argsort(ang)]
        reach = []
        for k in ordered:
            rm = self.maps.get((SIDE, k))
            if rm is None:
                continue
            r = t - self.shoulder
            ix, iy, iz = (int(math.floor((r[j] - rm.origin[j]) / rm.cube)) for j in range(3))
            if 0 <= ix < rm.cubes.shape[0] and 0 <= iy < rm.cubes.shape[1] and 0 <= iz < rm.cubes.shape[2] and rm.cubes[ix, iy, iz]:
                reach.append(k)
        return reach + [k for k in ordered if k not in reach]

    def _admissible(self, stance, Q, prev, flip_ok_prev):
        """Which candidate joint vectors (c, 7) are usable: no collision of the arm with the robot, clear of the furniture and the objects, no elbow flip against `prev` (the previous point of the same path)."""
        cfg = self.cfg
        n = len(Q)
        ok = np.ones(n, bool)
        ok &= ~self._checker(stance).check(Q)
        if flip_ok_prev and prev is not None:
            ok &= np.max(np.abs(Q - prev), axis=1) <= cfg["ik_flip_rad"]
        idx = np.nonzero(ok)[0]
        if len(idx):
            hm, am, _, _ = self.clear.arm_distances(stance, Q[idx])
            good = (hm >= cfg["hand_clearance"]) & (am > cfg["arm_clearance"])
            ok[idx[~good]] = False
        return ok

    def _pose_target(self, stance, pt, t, theta):
        """The exact target of a skill point in the torso frame: (pad centre (3,), tool frame rotation (3, 3)). A "skill" point keeps the level hand at the reference rotation (no longer used for picks: M275); a "place" point has the hand
        turned by `theta` (radians, counter-clockwise seen from above) about the vertical axis through the beaker's centre (pt["pivot"], world xy), the pad centre turning with it."""
        R = self.R_skill
        if pt["pose"] == "place" and theta:
            c = self.to_torso(stance, np.array([[pt["pivot"][0], pt["pivot"][1], 0.0]]))[0]
            co, si = math.cos(theta), math.sin(theta)
            d = t[:2] - c[:2]
            t = np.array([c[0] + co * d[0] - si * d[1], c[1] + si * d[0] + co * d[1], t[2]])
            R = np.array([[co, -si, 0.0], [si, co, 0.0], [0.0, 0.0, 1.0]]) @ R
        return t, R

    def _log_stop(self, stance, pt, theta, starts, labels, ok, source, phase_ok, rescue, rescuable):
        """One entry of `start_log` per stop solved (M187): the stance, the stop (path, pose kind, point), the start tried ("zombie pose" or "previous point"), whether the stop passed and from which start,
        and `rescuable` (the stop FAILED from its start, but a random start could have reached it: a logged diagnostic only, it never changes the verdict). `rescue` and `forced_random` are always False now."""
        self.start_log.append({"stance": [round(float(v), 4) for v in stance], "theta_deg": None if pt.get("pose") != "place" else round(math.degrees(theta)), "path": pt.get("path"), "pose": pt.get("pose"),
                               "p": [round(float(v), 4) for v in pt["p"]], "tried_first": list(labels), "ok": bool(ok), "source": source, "rescue": bool(rescue), "forced_random": bool(ok and source == "random" and not starts),
                               "rescuable": rescuable})

    def _log_ik(self, pt, phase, iters, accepted):
        """One batch of the exact-pose IK of a skill stop, for the pose_ik_iterations report: the iterations each start used (`iters`; the limit means it did not converge) and those of the accepted
        start (None: no start of the batch was accepted)."""
        self.pose_ik_log.append({"path": pt.get("path"), "phase": phase, "starts": int(len(iters)), "batch_max": int(np.max(iters)), "batch_at_limit": int(np.sum(iters >= self.cfg["pose_ik_iterations"])), "accepted": accepted})

    def _solve_pose_point(self, stance, pt, t, theta, prev, warm):
        """The IK of one skill point at the skill's own pose (no turn or tilt allowance): reached within the stop bound of the point's move class (src/move_rules.arrival_bound, the
        real run's stop tolerances, M360; PICK_PLACE_CFG tol_rad) and admissible (no collision, clear of the furniture and the objects, no elbow flip against `prev`). Returns (joint vector, None, source) or None."""
        C, cfg = self.C, self.cfg
        tp, R = self._pose_target(stance, pt, t, theta)
        # M187 (decided by David, Oct 26): as the robot's own solver, the first stop of each path starts from the zombie pose, later stops from the previous stop's answer, and no other start decides: a stop
        # that fails from there FAILS. Random restarts still run, but only as a logged diagnostic ("rescuable": failed, but another arm shape could reach it). `warm` (the nominal stance's answer) is not used.
        starts, labels = ([prev], ["previous point"]) if prev is not None else ([self.zombie_q], ["zombie pose"])
        tol_m, tol_rad = arrival_bound(_stop_class(pt), PICK_PLACE_CFG), PICK_PLACE_CFG["tol_rad"]
        for phase in ("warm", "random"):
            if phase == "warm":
                if not starts:
                    continue
                Q0 = np.array(starts)
            else:
                Q0 = self.rng.uniform(self.lo, self.hi, (cfg["ik_seeds"], 7))
            t0 = time.perf_counter()
            Q, _, iters = solve_ik(self.chain, Q0, self.lo, self.hi, make_pose_constraint(np.repeat(tp[None, :], len(Q0), axis=0), R), self.pad, cfg["pose_ik_iterations"], C["ik_damping"], C["ik_max_step"])
            p, Rf = batch_fk(self.chain, Q, self.pad)
            err = np.linalg.norm(p - tp, axis=1)
            ang = np.linalg.norm(Rotation.from_matrix(R[None] @ Rf.transpose(0, 2, 1)).as_rotvec(), axis=1)
            good = (err <= tol_m) & (ang <= tol_rad)
            self.stats["ik_batches"] = self.stats.get("ik_batches", 0) + 1
            self.stats["ik_starts"] = self.stats.get("ik_starts", 0) + len(Q0)
            self.stats["ik_iterations"] = self.stats.get("ik_iterations", 0) + int(np.sum(iters))
            self.seconds["ik_solve"] = self.seconds.get("ik_solve", 0.0) + time.perf_counter() - t0
            cand = np.nonzero(good)[0]
            if not len(cand):
                self._log_ik(pt, phase, iters, None)
                continue
            t0 = time.perf_counter()
            adm = self._admissible(stance, Q[cand], prev, True)
            self.seconds["ik_admissible"] = self.seconds.get("ik_admissible", 0.0) + time.perf_counter() - t0
            if adm.any():
                j = cand[int(np.argmax(adm))]
                self._log_ik(pt, phase, iters, int(iters[j]))
                src = labels[j] if phase == "warm" and j < len(labels) else "random"
                if phase == "random":                                  # diagnostic only: another arm shape could reach it, but the robot would not get there from here
                    self._log_stop(stance, pt, theta, starts, labels, False, None, False, False, True)
                    return None
                self._log_stop(stance, pt, theta, starts, labels, True, src, True, False, None)
                return Q[j], None, src
        self._log_stop(stance, pt, theta, starts, labels, False, None, False, False, False)
        return None

    def _solve_stance(self, stance, points, approach_bin, warm=None, theta=0.0):
        """The IK path check at one stance: for every point in order a joint solution (first success), or the first point that fails. Returns a dict.

        A point with "pose" "skill" or "place" is solved at the skill's own pose (`_solve_pose_point`; a "place" point with the hand turned by `theta` radians); any other point as a grasp in any bin."""
        C, cfg = self.C, self.cfg
        if not len(points):                                    # nothing to solve (a place-only run: its place points are tested by the hand turns); a crash here was a latent bug (2026-11-06)
            return {"ok": True, "failed_point": None, "bins": [], "sources": [], "tried_bins": 0, "solution": np.zeros((0, 7))}
        P = np.array([pt["p"] for pt in points], float)
        T = self.to_torso(stance, P)
        sol = np.full((len(points), 7), np.nan)
        info = {"ok": True, "failed_point": None, "bins": [], "sources": [], "tried_bins": 0}
        for i, pt in enumerate(points):
            prev = sol[i - 1] if i > 0 and points[i - 1].get("path") == pt.get("path") and not np.isnan(sol[i - 1]).any() else None
            found = None
            # task 4d5f item 3 (M386) and item 5 (M392): the pick path points' position tolerance is the move class bound of their step (src/move_rules.py):
            # over, lift and back are open-air moves (15 mm), standoff (the DOWN move's end) and grasp (the IN move's end) are precise (5 mm). The
            # global ik_pos_tol (0.5 mm, a voxel tolerance) stays for reach maps and for points without a pick path name.
            bound = _pick_point_bound(pt)
            Cpt = {**C, "ik_pos_tol": bound} if bound is not None else C
            if pt.get("pose") in ("skill", "place"):
                found = self._solve_pose_point(stance, pt, T[i], theta, prev, None if warm is None else warm[i])
                if found is None:
                    info.update(ok=False, failed_point=i, failed_path=pt.get("path"))
                    break
                sol[i] = found[0]
                info["bins"].append(None); info["sources"].append(found[2])
                continue
            for k in self._bin_order(pt, T[i], approach_bin):
                info["tried_bins"] += 1
                starts, labels = [], []
                if warm is not None and not np.isnan(warm[i]).any():
                    starts.append(warm[i]); labels.append("nominal")
                if prev is not None:
                    starts.append(prev); labels.append("previous point")
                for phase in ("warm", "random"):
                    if phase == "warm":
                        if not starts:
                            continue
                        Q0 = np.array(starts)
                    else:
                        Q0 = self.rng.uniform(self.lo, self.hi, (cfg["ik_seeds"], 7))
                    t0 = time.perf_counter()
                    Q, good, iters = solve_ik(self.chain, Q0, self.lo, self.hi, make_constraint(np.repeat(T[i][None, :], len(Q0), axis=0), k, Cpt), self.pad,
                                              C["ik_max_iter"], C["ik_damping"], C["ik_max_step"])
                    self.stats["ik_batches"] = self.stats.get("ik_batches", 0) + 1
                    self.stats["ik_starts"] = self.stats.get("ik_starts", 0) + len(Q0)
                    self.stats["ik_iterations"] = self.stats.get("ik_iterations", 0) + int(np.sum(iters))
                    self.seconds["ik_solve"] = self.seconds.get("ik_solve", 0.0) + time.perf_counter() - t0
                    cand = np.nonzero(good)[0]
                    if not len(cand):
                        continue
                    t0 = time.perf_counter()
                    adm = self._admissible(stance, Q[cand], prev, True)
                    self.seconds["ik_admissible"] = self.seconds.get("ik_admissible", 0.0) + time.perf_counter() - t0
                    if adm.any():
                        j = cand[int(np.argmax(adm))]
                        found = (Q[j], k, labels[j] if phase == "warm" and j < len(labels) else "random")
                        break
                if found:
                    break
            if found is None:
                info.update(ok=False, failed_point=i, failed_path=pt.get("path"))
                break
            sol[i] = found[0]
            info["bins"].append(found[1]); info["sources"].append(found[2])
        info["solution"] = sol
        return info

    def _error_stances(self, stance):
        e, (x, y, th, q) = self.cfg["error_budget"], stance
        dh = math.radians(e["heading_deg"])
        out = [("nominal", (x, y, th, q))]
        out += [(f"x{sg:+d}", (x + sg * e["x"], y, th, q)) for sg in (1, -1)]
        out += [(f"y{sg:+d}", (x, y + sg * e["y"], th, q)) for sg in (1, -1)]
        out += [(f"heading{sg:+d}", (x, y, th + sg * dh, q)) for sg in (1, -1)]
        out += [(f"pedestal{sg:+d}", (x, y, th, float(np.clip(q + sg * e["pedestal"], 0.0, robot_specs.PEDESTAL_SPECS["range"][1])))) for sg in (1, -1)]
        return out

    def _place_window(self, stances, place_pts):
        """The hand turns at which the whole place works (Part 5, M183): for each turn theta of `place_turn_step_deg` steps all the way round (0 to 355 degrees, counter-clockwise seen from above), every place
        stop (the carry stop over the destination, the lowering stops, the back-off) is reached within the episode's own waypoint tolerance and admissible (the collision tests) at the nominal stance and at
        each error stance. The working window is a run of consecutive working turns (around the circle); the widest is chosen and the middle turn of it.

        Args:
            stances (list of tuple): [(name, (x, y, th, q))]: the nominal stance first, then each error stance (`_error_stances`).
            place_pts (list of dict): The "place" points in the skill's order.

        Returns:
            dict: "theta_deg" (the chosen turn or None), "window_deg" ([first, last] of the chosen window), "width_deg", "passing_deg" (every working turn), "windows" (every run [first, last]),
            "failed_stop" (per failing turn at the nominal stance: the path name of the first stop that failed, or the error stance that failed), "reason" (when no window is wide enough).
        """
        cfg = self.cfg
        step, need = cfg["place_turn_step_deg"], cfg["place_turn_min_window_deg"]
        passing, failed_at, warm = [], {}, None
        for deg in range(0, 360, step):
            th = math.radians(deg)
            ok, nominal_sol = True, None
            for name, s in stances:
                info = self._solve_stance(s, place_pts, None, warm if name == "nominal" else nominal_sol, theta=th)
                if not info["ok"]:
                    failed_at[deg] = (name, info.get("failed_path"))
                    ok = False
                    break
                if name == "nominal":
                    nominal_sol = info["solution"]
            if ok:
                passing.append(deg)
                warm = nominal_sol
        out = choose_place_window(passing, step, need)
        out["failed_stop"] = {_wrap_deg(d): v for d, v in failed_at.items()}
        if not out["windows"]:
            counts = {}
            for _, (nm, pth) in failed_at.items():
                counts[(nm, pth)] = counts.get((nm, pth), 0) + 1
            top = sorted(counts.items(), key=lambda kv: -kv[1])[:2]
            out["reason"] = "no place angle window: no hand turn reaches every place stop within the tolerance and passes the collision tests (most common failure: " + "; ".join(f"stance '{k[0]}' stop '{k[1]}' at {v} turns" for k, v in top) + ")"
        return out

    def place_theta_at(self, stance, place_pts):
        """The place angle search at one stance (what the robot does when no stance selection chose an angle: navigation off, the reference stance): the same `_place_window` over the nominal stance and
        the error stances, on the "place" points only. Returns the `_place_window` dict ("theta_deg" None and "reason" when there is no window)."""
        return self._place_window(self._error_stances(tuple(stance)), place_pts)

    # ------------------------------------------------------------------ logs (M281)
    def _config_in_force(self):
        """The settings a check's answer depends on, saved with each log run (the replay compares them with the current ones)."""
        return {"FULLCHECK_CFG": self.cfg, "STANCE_REQUIREMENTS": STANCE_REQUIREMENTS, "PICK_PLACE_CFG": {"tol_m": PICK_PLACE_CFG["tol_m"], "tol_rad": PICK_PLACE_CFG["tol_rad"]},
                "STANCE_LOG_CFG": STANCE_LOG_CFG, "TASK_CFG_home": {"home_q_left": TASK_CFG["home_q_left"], "home_q_right": TASK_CFG["home_q_right"]}}

    def _snapshot(self):
        """What a check reads at its start: the generator's state, the simulation's whole data (copied, so the restore is exact) and the check's scene copy of the object poses."""
        d = mujoco.MjData(self.model)
        mujoco.mj_copyData(d, self.model, self.scene_data)
        return {"rng": copy.deepcopy(self.rng.bit_generator.state), "data": d, "q_scene": self.chk.q_scene.copy(), "start_log": list(self.start_log), "pose_ik_log": list(self.pose_ik_log)}

    def _restore(self, snap):
        """Puts back a `_snapshot` (the generator, the simulation's data, the object poses, the logs of the stops and IK batches). The log lists are restored in place, entries and all."""
        self.rng.bit_generator.state = copy.deepcopy(snap["rng"])
        mujoco.mj_copyData(self.scene_data, self.model, snap["data"])
        self.chk.q_scene = snap["q_scene"].copy()
        self.start_log[:] = snap["start_log"]
        self.pose_ik_log[:] = snap["pose_ik_log"]

    def _log_computed(self, stance, points, objects, approach_bin, all_angles, key, res, start, group_rng=None):
        """The log lines of one computed check (M281, STANCE_LOG_CFG). Every computed check gets a line in checks.jsonl: its input, the generator state before it, and its answer.
        A failed check also gets a line in failures.jsonl: every check group run on its own from the same start (`independent`), and the measured value against its limit.
        Only reads and writes files. The state is put back afterwards and the answer is already cached and returned, so nothing here changes a result."""
        self.check_n += 1
        end = self._snapshot()
        x, y, th, q0 = stance
        heights = [float(np.clip(q0 + off, 0.0, robot_specs.PEDESTAL_SPECS["range"][1])) for off in self.cfg["height_offsets"]]
        beaker_free, hotplate_free = self._beaker_free, self._hotplate_free
        rec = {"id": f"{self.run_id}-{self.check_n}", "run": self.run_id, "n": self.check_n, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "commit": self.commit, "dirty": self.dirty,
               "stance": {"x": x, "y": y, "heading_deg": math.degrees(th), "pedestal": q0}, "stance_raw": [x, y, th, q0], "arm": SIDE,
               "tasks": _ordered_tasks(points), "approach_bin": approach_bin, "all_angles": all_angles,
               "points": points, "objects": list(objects), "pedestal_heights": heights,
               "object_positions": {"beaker_free_joint_q": start["q_scene"][beaker_free:beaker_free + 7], "hotplate_free_joint_q": start["q_scene"][hotplate_free:hotplate_free + 7]},
               "seed": res["seed"], "generator_state_before": start["rng"], "scene_before": {"qpos": start["data"].qpos, "qvel": start["data"].qvel, "q_scene": start["q_scene"]},
               "seconds": res.get("seconds"),
               "maps_dir": self.maps_dir, "cache_key": key[:12], "result": {"ok": res["ok"], "failed": res["failed"], "reason": res["reason"]},
               "approach_angles_passing": res.get("task_angle_lists", []), "config": self._config_in_force()}
        # M400 (2026-12-03): the generator state at the start of each group the whole check reached, and what each reached group measured, so that a group replayed
        # alone can start from the same generator state and be compared with the whole check's own answers (experiments/stance_failure_replay.py --analysis).
        rec["group_generator_state_before"] = sfl.jsonable(group_rng or {})
        rec["group_measured"] = {g: sfl.jsonable(self._measure[g]) for g in GROUPS if g in self._measure}
        rec["place_window"] = sfl.jsonable(res.get("place"))
        if STANCE_LOG_CFG["full_state"]:                             # M282: the whole simulation state at the start (see stance_failure_log.save_sim_state)
            rec["scene_before"]["sim_state"] = sfl.save_sim_state(self.model, start["data"])
        sfl.append(self.checks_path, rec)
        if res["ok"]:
            return
        groups = {}
        if STANCE_LOG_CFG["independent_checks"]:
            saved_stats, saved_seconds = self.stats, self.seconds
            for g in GROUPS:
                self._restore(start)
                # a group the whole check did not reach has no saved generator state: it starts from the seed (as before M400)
                r = self.check(stance, points, objects, approach_bin=approach_bin, all_angles=all_angles, only=g, seed=res["seed"], rng_state=(group_rng or {}).get(g))
                groups[g] = {"ok": r["ok"], "failed": r["failed"], "reason": r["reason"], "measured": self._measure.get(g), "seconds": r.get("seconds")}
            self.stats, self.seconds = saved_stats, saved_seconds
            self._restore(end)
        first = GROUP_OF.get(res["failed"][0]) if res["failed"] else None
        rec["first_failed_group"] = first
        rec["independent"] = groups
        rec["independent_matches_check"] = None if first is None or first not in groups else (groups[first]["failed"] == res["failed"] and groups[first]["reason"] == res["reason"])
        sfl.append(self.failures_path, rec)

    # ------------------------------------------------------------------ the check
    def check(self, stance, points, objects=(), world=None, robot_q=None, approach_bin=None, use_cache=True, all_angles=False, only=None, seed=None, rng_state=None):
        """The full check of a stance candidate.

        The parts (GROUPS: clearance, body, view, occlusion, ik, place) run in the order self.part_order (the computed order of src/check_order.py, row M640;
        GROUPS when the file is missing). A normal check stops at its first failed part: the parts after it do not run (row M642). With self.run_all_parts
        (analysis mode, FULLCHECK_PART_CFG) every part runs, the answer also lists each part's own result ("parts"), and no cache is read or written.

        Args:
            stance (tuple): (x, y, heading, pedestal command): the middle pedestal height of the candidate.
            points (list of dict): The task points (task_points()).
            objects (list of dict): The unknown objects on the table (see the module docstring). Defaults to none.
            world (WorldModel or None): The world model: the base pose and the object poses of the scene to check (the scene is built from it with robot_q, see sync). Defaults to None: the check's own scene.
            robot_q (dict or None): {qpos address: sensed angle} of the robot's own joints (src/robot_sensors.joint_angles). Used only with world. Defaults to None (the home joints of the scene file).
            approach_bin (int or None): A required approach direction for every point that has none of its own. Defaults to None.
            use_cache (bool): Reuse the answer if nothing it depends on has changed. Defaults to True.
            all_angles (bool): Part of the cache key (the caller's choice of the angles). Defaults to False.
            only (str or None): None runs the whole check (it stops at its first failing item, and is cached and logged). A group name ("clearance", "body", "ik", "place", "view", "occlusion")
                runs that one check alone: every item of the group is evaluated, with no cache and no log (the diagnostic that `_log_computed` runs after a failure, M281).
            seed (int or None): The seed of this check's random starts (M283). None: a computed check takes FULLCHECK_CFG seed_pin if set, else FULLCHECK_CFG check_seed (M545; was the clock).
                A group run (only) must be given the seed of its check. A replay gives the saved seed.
            rng_state (dict or None): M400. A generator state (bit_generator.state) to start from instead of the seed's start: a group run replayed from the state the whole
                check had when that group began (the record's group_generator_state_before). None: the generator starts from the seed.

        Returns:
            dict: "ok", "failed" (names), "reason", "heights" (per height: the clearances, the view margin and the occlusion numbers), "ik" (per error stance: ok, the failed point, sources), "seconds"
            (per part), "stats" (IK counters), "cached" (bool), "key" (the first 12 hex digits); "parts" (analysis mode only: each part's ok, failed and reason).
        """
        t_all = time.perf_counter()
        points_all = points                  # the caller's points, all of them (the place points are split off below; the log keeps the whole list)
        if world is None:
            world, robot_q = self._scene_world()          # M425: no world given: this check's own scene, through the world model (stand-in truth)
        self.sync(world, robot_q or {})
        self.set_objects(list(objects))
        key = self._key(stance, points, objects, (approach_bin, all_angles), world)
        analysis = self.run_all_parts and only is None           # analysis mode (row M642): every part runs; no cache
        if only is None and use_cache and not analysis and key in self.cache:
            r = dict(self.cache[key])
            r.update(cached=True, seconds={"total": round(time.perf_counter() - t_all, 4)})
            return r
        cfg, chk = self.cfg, self.chk
        if seed is None:                                          # M283, M545: this computed check's seed, the pin if set, else the one fixed check_seed (no longer the clock); its random starts use only this fresh generator
            seed = cfg["seed_pin"] if cfg["seed_pin"] is not None else cfg["check_seed"]
        self.rng = np.random.default_rng(seed)
        if rng_state is not None:                                 # M400: a group run replayed from the state the whole check had at that group's start
            self.rng.bit_generator.state = copy.deepcopy(rng_state)
        if only is None and self.failure_log_dir is not None:       # the seed is written before the check runs, so a crash still leaves it (the record id is the one _log_computed will write)
            sfl.append(self.checks_path, {"event": "check_start", "record_id": f"{self.run_id}-{self.check_n + 1}", "seed": seed, "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                                          "stance_raw": [float(v) for v in stance]})
        self.stats, self.seconds = {}, {}
        self._measure = {}
        self._part_results = {}
        start = self._snapshot() if only is None and self.failure_log_dir is not None else None
        early = only is None and not analysis      # a normal whole check stops at its first failed part; a single group runs every item (the diagnostic); analysis runs every part
        x, y, th, q0 = stance
        heights = [float(np.clip(q0 + off, 0.0, robot_specs.PEDESTAL_SPECS["range"][1])) for off in cfg["height_offsets"]]
        row_keys = ("q", "home_clearance_mm", "home_pair", "placed_beaker_mm", "view_margin", "beaker_hidden", "hotplate_hidden", "arm_frac")     # the order of a height's row in the answer
        res = {"ok": False, "failed": [], "reason": "", "heights": [{"q": h} for h in heights], "ik": [], "cached": False, "key": key[:12], "stance": [float(v) for v in stance], "seed": seed}
        group_rng = {}                       # M400: the generator state at the start of each group of a whole check (logging only; a group run keeps it empty)

        def mark(name):
            if only is None:
                group_rng[name] = copy.deepcopy(self.rng.bit_generator.state)

        def finish(failed, reason):
            res.update(ok=not failed, failed=failed, reason=reason, stats=dict(self.stats))
            self.seconds["total"] = time.perf_counter() - t_all
            res["seconds"] = {k: round(v, 3) for k, v in self.seconds.items()}
            res["heights"] = [{k: row[k] for k in row_keys if k in row} for row in res["heights"]]
            if analysis:
                res["parts"] = {p: self._part_results[p] for p in self.part_order if p in self._part_results}
            if only is None and not analysis:
                self.cache[key] = res
            if start is not None:
                self._log_computed(stance, points_all, objects, approach_bin, all_angles, key, res, start, {g: group_rng[g] for g in GROUPS if g in group_rng})
            return res

        def timed(name, fn, *a, **k):
            t0 = time.perf_counter()
            out = fn(*a, **k)
            self.seconds[name] = self.seconds.get(name, 0.0) + time.perf_counter() - t0
            return out
        # The parts share these. Each one appends its failures to `fails` (in a normal check it returns at its first failing item, so it has at most one).
        stances = self._error_stances((x, y, th, q0))
        place_pts = [pt for pt in points if pt.get("pose") == "place"]
        points = [pt for pt in points if pt.get("pose") != "place"]      # the place points are tested over the hand turns (the place part, P3 part 5, M183)
        bins = [approach_bin] if approach_bin is not None else list(range(self.C["n_bins"]))
        task_lists = []                      # M279: the approach angles that pass each task (the pick tasks from the ik part, the place tasks from the place part)
        pick_tasks = _ordered_tasks(points)
        place_tasks = _ordered_tasks(place_pts)
        fails = []

        def part_clearance():
            # 1. clearances at the heights: the arms at home, and a beaker placed on the hotplate
            mark("clearance")
            meas = []
            for h, row in zip(heights, res["heights"]):
                st = (x, y, th, h)
                hc = timed("clearance", chk.home_clearance, st)
                pb = timed("clearance", chk.beaker_on_hotplate_clearance, st)
                row.update(home_clearance_mm=1000 * hc["arms"], home_pair=hc["arms_pair"], placed_beaker_mm=None if pb is None else 1000 * pb)
                meas.append({"q": h, "home_clearance_mm": row["home_clearance_mm"], "home_pair": hc["arms_pair"], "limit_mm": 1000 * STANCE_REQUIREMENTS["home_min_clearance"],
                             "placed_beaker_mm": row["placed_beaker_mm"], "placed_limit_mm": 1000 * STANCE_REQUIREMENTS["placed_beaker_min_clearance"]})
                if hc["arms"] < STANCE_REQUIREMENTS["home_min_clearance"]:
                    fails.append((["home_clearance"], f"at pedestal {h:.3f} the arms at home are {1000 * hc['arms']:.0f} mm from {hc['arms_pair']} (the limit is {1000 * STANCE_REQUIREMENTS['home_min_clearance']:.0f} mm)"))
                    if early:
                        return
                if pb is not None and pb < STANCE_REQUIREMENTS["placed_beaker_min_clearance"]:
                    fails.append((["placed_beaker"], f"at pedestal {h:.3f} the arms at home are {1000 * pb:.0f} mm from a beaker placed on the hotplate"))
                    if early:
                        return
            self._measure["clearance"] = meas

        def part_body():
            # 2. the whole robot clear of the bench and the objects, at the nominal stance and at each error stance
            mark("body")
            meas = []
            for name, s in stances:
                bd, pair = timed("body", self.clear.body_distance, s)
                meas.append({"stance": name, "body_m": bd, "pair": pair, "limit_m": cfg["body_clearance"]})
                if bd <= cfg["body_clearance"]:
                    res["ik"].append({"stance": name, "ok": False, "failed_point": None})
                    fails.append((["body"], f"at the stance '{name}' the robot touches {pair}"))
                    if early:
                        return
            self._measure["body"] = meas

        def part_view():
            # 3. the fixed view, then the occlusion, at each height (M398, 2026-12-03). Both use only the stance and the heights (no random draws, no IK)
            mark("view")
            vmeas = []
            for h, row in zip(heights, res["heights"]):
                st = (x, y, th, h)
                vm = timed("view", chk.view_margin, st)
                row["view_margin"] = vm["margin"]
                vmeas.append({"q": h, "margin": vm["margin"], "limit": STANCE_REQUIREMENTS["view_min_margin"], "limit_what": vm["limit"]})
                if vm["margin"] < STANCE_REQUIREMENTS["view_min_margin"]:
                    fails.append((["view"], f"at pedestal {h:.3f} {vm['limit']} is {100 * vm['margin']:.1f} % from the nearest edge of the eagle image (limit {100 * STANCE_REQUIREMENTS['view_min_margin']:.0f} %)"))
                    if early:
                        return
            self._measure["view"] = vmeas

        def part_occlusion():
            mark("occlusion")
            omeas = []
            for h, row in zip(heights, res["heights"]):
                st = (x, y, th, h)
                oc = timed("occlusion", chk.occlusion, st)
                row.update(beaker_hidden=oc["beaker_hidden_frac"], hotplate_hidden=oc["hotplate_hidden_frac"], arm_frac=oc["arm_frac"])
                lim = STANCE_REQUIREMENTS["occlusion_max_hidden"]
                omeas.append({"q": h, "beaker_hidden": oc["beaker_hidden_frac"], "limit_beaker": lim[BEAKER_ID], "hotplate_hidden": oc["hotplate_hidden_frac"], "limit_hotplate": lim[HOTPLATE_ID]})
                if oc["beaker_hidden_frac"] > lim[BEAKER_ID] or oc["hotplate_hidden_frac"] > lim[HOTPLATE_ID]:
                    fails.append((["occlusion"], f"at pedestal {h:.3f} something hides {100 * oc['beaker_hidden_frac']:.1f} % of the beaker and {100 * oc['hotplate_hidden_frac']:.1f} % of the hotplate in the eagle image"))
                    if early:
                        return
            self._measure["occlusion"] = omeas

        def part_ik():
            # 4. M279 (David, 2026-11-08): each task is solved on its own. A pick task (one pick step) is tried along every approach angle (the bins, or the one given); its
            # list is the bins that pass its whole path at every error stance (the nominal stance first; a later stance starts from the nominal solution, as before).
            # The stance passes only if every task has at least one passing angle (approach_angle.combine_task_lists). The lists go to the stance selection and to execution.
            mark("ik")
            ik_meas = {}
            for t in pick_tasks:
                pts_t = [p for p in points if _task_of(p) == t]
                passing, first_rows, furthest = [], None, None
                ik_meas[t] = {"bins_tried": bins, "fails_by_bin": {}}
                for k in bins:
                    as_k = expand_pick_points(pts_t, th, k)          # the pick path of this task for this approach angle, from the stance's own heading (task_points, shared with plan_pick)
                    rows, nominal, fail = [], None, None
                    for name, s in stances:
                        info = timed("ik", self._solve_stance, s, as_k, k, None if nominal is None else nominal["solution"])
                        rows.append({"stance": name, "ok": info["ok"], "failed_point": info["failed_point"], "tried_bins": info["tried_bins"],
                                     "sources": {kk: info["sources"].count(kk) for kk in set(info["sources"])}, "bin": k, "task": t})
                        if not info["ok"]:
                            fail = (name, info["failed_point"])
                            break
                        if nominal is None:
                            nominal = info
                    if fail is None:
                        passing.append(int(k))
                        if first_rows is None:
                            first_rows = rows
                        continue
                    ik_meas[t]["fails_by_bin"][int(k)] = {"stance": fail[0], "point": fail[1], "path": as_k[fail[1]].get("path"), "p": as_k[fail[1]]["p"]}
                    if furthest is None or fail[1] > furthest[2][1]:
                        furthest = (k, rows, fail, as_k)
                ik_meas[t]["passing_bins"] = passing
                task_lists.append({"task": t, "kind": "pick", "angles": passing})
                if passing:
                    res["ik"].extend(first_rows)
                else:
                    k, rows, fail, as_k = furthest
                    res["ik"].extend(rows)
                    name, i_pt = fail
                    pt = as_k[i_pt]
                    res["task_angle_lists"] = task_lists
                    fails.append((["ik"], f"task {t} (pick): at the stance '{name}' point {i_pt} ({pt.get('path')}, {np.round(pt['p'], 3).tolist()}) has no collision-free solution in any approach direction (furthest: bin {k}); the stance needs every task to pass"))
                    if early:
                        return
            self._measure["ik"] = ik_meas

        def part_place():
            # 5. the place tasks: the hand turns (M183), after the IK path check: they share its random starts
            mark("place")
            place_wins = {}
            meas = {}
            for t in place_tasks:
                pp = [pt for pt in place_pts if _task_of(pt) == t]
                win = timed("place_window", self._place_window, stances, pp)
                place_wins[t] = win
                task_lists.append({"task": t, "kind": "place", "angles": [float(d) for d in win["window_turns"]]})      # M299: the chosen window's turns; the robot takes the middle one (approach_angle.choose_place_angle)
                meas[t] = {"width_deg": win["width_deg"], "limit_deg": cfg["place_turn_min_window_deg"], "passing_deg": win["passing_deg"], "failed_stop": win["failed_stop"]}
                if win["theta_deg"] is None:
                    res["task_angle_lists"] = task_lists
                    res["place"] = win
                    fails.append((["place_angle_window"], f"task {t} (place): {win['reason']}"))
                    if early:
                        return
            self._measure["place"] = meas
            res["task_angle_lists"] = task_lists
            if place_tasks:
                res["place"] = place_wins[place_tasks[0]]

        parts = {"clearance": part_clearance, "body": part_body, "view": part_view, "occlusion": part_occlusion, "ik": part_ik, "place": part_place}
        for name in self.part_order:                              # the computed order (row M640), or GROUPS
            if only is not None and name != only:
                continue
            n0 = len(fails)
            parts[name]()
            if analysis:
                new = fails[n0:]
                self._part_results[name] = {"ok": not new, "failed": list(new[0][0]) if new else [], "reason": new[0][1] if new else ""}
            if len(fails) > n0 and early:                         # a normal check stops at its first failed part (row M642)
                return finish(*fails[0])
        if fails:
            return finish(*fails[0])
        return finish([], "")
