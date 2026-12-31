"""The modules the orchestrator runs (src/orchestrator.py), each behind its own small interface so that any of them can be swapped.

    world = make_sim_world_model(model, data)                         # the knowledge base of src/world_model.py, filled from the simulator's ground truth (perception later)
    nav   = make_scripted_navigation(model, data, world)             # the existing scripted staging
    manip = make_scripted_manipulation(model, data, world, "left", home_q)   # scripted pick and place with mink through a few waypoints
    check = make_oracle_checker(model, data, world, manip["pad_pose"])        # sim ground truth (the VLM comes later)

World model: src/world_model.WorldModel. The modules read it only through object_pose(id) -> {"position": bottom centre (3,), "axis": the up axis (3,)} (a fixture's position is its top
centre), bench_top_z(), object_height(id) and stance(target). Which objects a manipulation segment acts on comes from the grounder (src/grounding.py): the segment handed to start() has
"grounded": {"manipulated": entry id, "destination": entry id (place only)}.

Navigation and manipulation modules share the protocol of a stage, plus a segment start and events:
    start(segment)  begin the segment (the orchestrator calls it once per attempt, on the tick the attempt starts). A manipulation segment comes with its grounded ids and, as in the paper
                    (E4), with "group_description" (the concatenated descriptions of its manipulation group: what a VLA reads as its task text) and "group_completion_criteria" (the final
                    segment's criterion). The scripted skill ignores both (it is driven by the primitive and the objects) and only keeps the text for its report.
    recover()       optional, manipulation only: begin the recovery of a failed step, the failing arm back to its zombie pose (design plan 8 D4 item 2); then step/done/error as for a segment. The
                    other arm is not commanded.
    step(obs)       -> the commands of this tick (a command, a list, or None)
    done()          -> bool, the segment's motion is finished
    error()         -> str or None, a failure message (the orchestrator stops the plan and reports it)
    phase()         -> str, what the module is doing now (shown in the viewer's status row)
    events()        -> list of events since the last call: "gripper_closed" (commanded closed, the fingers at rest for a short window, stopped short of fully closed: something between
                       them) and "gripper_opened" (manipulation only: commanded open, the fingers at rest at the open position; thresholds in PICK_PLACE_CFG: stall_speed_m_s, stall_dwell_s,
                       held_travel_range_m, open_reached_margin_m)
    observe(obs), resume(), report()   optional, as for a stage of src/sequential_policy.py

Completion checker: check(segment, event, obs, decides=False) -> {"passed": bool, "reason": str, "details": dict}, called after every gripper event; `decides` says whether the verdict decides (the segment's
last manipulation step at the event that ends its primitive) or is only logged. The oracle ignores it; the VLM checker (src/mpvi_vlm.py) calls the VLM only when it is true.

Scripted pick and place (PICK_PLACE_CFG, MINK_CFG in src/task_config.py): the pad centre goes through the waypoints of design plan 3.3 with the hand level. A pick approaches along the
approach bin the full check passed for the stance (M275, David 2026-11-08; the bin is 30 deg steps from the robot's forward direction); a place approaches along the robot's forward direction. PICK: OVER (at the clearance height, a standoff back from the beaker), DOWN (to the grasp height), IN (the pad centre on the beaker's axis), CLOSE (8 N), UP
(the carry height, the beaker held). PLACE: OVER (the hotplate, at that height), DOWN (the beaker's bottom just above the plate), OPEN, BACK (a standoff out, the fingers clear of the
beaker), HOME (the pad centre to the home pose's, then the joints). The simulator's gravity compensation does not carry the beaker's weight, so the arm sags under it: a simple
trim is NOT in this module: it is a control-loop layer (src/sag_layer.py, applied to the manipulation source's commands at src/control_loop.py sag_correct; PICK_PLACE_CFG sag_* are its gains). This module only plans the waypoints. A waypoint ends when the measured pad centre is within tolerance and the arm is settled; a timeout or a mink
failure ends the plan with the reason.
"""

import logging
import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

import mink

from src import held_mass_ramp as hmr
from src import perception_source                              # the object source switch (row M549); the pick gap log reads it (row M930)
from src.perception.log import pick_gap_row                    # row M930: the logging-only estimate-against-truth row of a pick plan
from src.gravity_ff import ArmGravityFeedforward
from src.task_points import approach_unit, pick_waypoints
from src import robot_sensors as rs                              # the no-peeking rule, door 1: the robot's own sensors
from src.scratch_state import SensedKinematics                  # the routine's kinematics: sensed joints and the world model's base, in a scratch copy
from src.oracle import beaker_position, hotplate_top_position, make_oracle_checker        # ORACLE: the completion checker (moved to src/oracle.py, DECIDED 2026-12-02); re-exported here
from src.approach_angle import ApproachAngleError, choose_approach_angle, choose_place_angle, place_approach_xy, task_approach_angles
from src.mink_arm import MinkArm, pad_rotation
from src.move_rules import move_class                         # the stop class of a move (M360), shared with the trial run and the full check
from src.rate_limit import min_jerk
from src.sag_layer import PLAN_TRACE            # logging only: the step label and the planned pad pose of this tick (the sag layer's trace)
from src.robot_helpers import arm_ids
from src.staging_source import make_staging_source
from src.open_catch import stall_done
from src.task_config import SCRIPT_RELEASE_FEEDBACK_CFG                    # M365 (2026-12-01): the place's release feedback switch
from src.task_config import BEAKER_CFG, BEAKER_ID, BENCH_ID, GRIP_FORCE_TABLE, HOTPLATE_ID, MINK_CFG, PICK_PLACE_CFG, ROUTINE_CFG, STAGING_CFG, SUCCESS_CFG, TASK_CFG
from src.weight_estimate import live_held_weight
from src.world_model import SimGroundTruthSource, WorldModel, robot_base_pose      # robot_base_pose: the sim truth base (M863)
from src.backout_clearance import footprints_of, lagged_route_clearance, plan_backout, route_clearance      # row M1098 (David, Dec 30): the back-out of a failed place lowering with the beaker held; row M1103: the route is also checked along the joint-space chords the lagging arm can take
from src.safety_filter.config import MARGINS, MARGIN_SD_FACTOR                      # row M1103: the usual safety margin of a held object for EVERY object (held_world_margin_m + MARGIN_SD_FACTOR x the object's position sd, the hotplate included)
from src.robot_specs import PEDESTAL_SPECS                                          # row M1103: the pedestal's range and actuator name
from src.safety_filter.world import WorldModelAdapter, WorldObject                  # row M1098: the world model's objects as boxes and cylinders (the filter's own view)

log = logging.getLogger(__name__)                        # DEBUG only: no handler is set in this project, so these lines print nothing and every stdout and CSV stays byte-identical

TRACE = {}                                              # logging only (freeze experiment part 2): per arm side, the last tick's label, reference pad position (before the trim), pad error, correction and freeze flag
NUMERIC_TOLERANCE_M = 1e-9              # metres: a rounding allowance on heights, not a design value (the route checks already used 1e-9)
BACKOUT_SEARCH_MAX_ITERATIONS = 50      # PROVISIONAL (row M1103): a loop guard on the search for the pedestal raise, not a physical value; the search normally ends in 2 or 3 passes


# ----------------------------------------------------------------------------------------------------------
# World model
# ----------------------------------------------------------------------------------------------------------
def make_sim_world_model(model, data, task_cfg=TASK_CFG, beaker_cfg=BEAKER_CFG):
    """The world model filled from the simulator (moved to src/world_model.make_sim_world_model; this name stays for the callers)."""
    from src.world_model import make_sim_world_model as _make
    return _make(model, data, task_cfg, beaker_cfg)


# ----------------------------------------------------------------------------------------------------------
# Navigation: the existing scripted staging
# ----------------------------------------------------------------------------------------------------------
def make_scripted_navigation(model, data, world, task_cfg=TASK_CFG, staging_cfg=STAGING_CFG):
    """Wraps the scripted staging (src/staging_source.py) as the navigation module.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): The live state.
        world (WorldModel): The world model; its stance() resolves the segment's target (an unknown target ends the plan).
        task_cfg (dict): TASK_CFG. Defaults to it.
        staging_cfg (dict): STAGING_CFG. Defaults to it.

    Returns:
        dict: The module (see the module docstring); "stage" is the staging stage itself.
    """
    stage = make_staging_source(model, data, task_cfg, staging_cfg, world=world)   # clearances on a scratch state from the sensed joints and this world model
    S = {"error": None}

    def start(segment):
        """Resolves the segment's target through the world model (a phrase such as "the beaker" gives the bench's stance); the staging itself always goes to the test task's stance, so
        any other stance ends the plan. A second navigation segment to the same stance finds the staging already done and ends at once."""
        try:
            S["stance"] = world.stance(segment["target"])
            if S["stance"] != {"xy": task_cfg["staging_xy"], "yaw": task_cfg["staging_yaw"], "pedestal_q": task_cfg["pedestal_q"]}:
                S["error"] = f"navigation: the scripted staging reaches only the test task's stance, not the one of {segment['target']!r}"
        except KeyError as e:
            S["error"] = f"navigation: {e.args[0]}"

    return {"name": "scripted staging", "stage": stage, "start": start, "step": stage["step"], "done": stage["done"],
            "error": lambda: S["error"] or stage["error"](), "phase": stage["phase"], "events": lambda: [], "observe": stage["observe"],
            "resume": stage["resume"], "report": stage["report"]}


# ----------------------------------------------------------------------------------------------------------
# Manipulation: scripted pick and place with mink
# ----------------------------------------------------------------------------------------------------------
def move_duration(arm, data, p0, R0, target, R, speed, cfg, name="move"):
    """The duration of one waypoint move (the scripted rule, M112, M194, M200's limit; shared with the mock policy, M261).

    The longest of the distance at the move's speed, the turn at the turn speed, and the minimum move time. With joint_limited_duration, at
    least min_jerk_peak_factor times the arc of the farthest-travelling joint at the solver's speed limit, from a dry run (arm.joint_arc; it
    changes no state). Args: arm (MinkArm), data (the state for the dry run), p0 and R0 (the pad pose at the start), target and R (the goal),
    speed (m/s), cfg (PICK_PLACE_CFG), name (for the message of a dry run without a solution).

    Returns:
        tuple: (T, dry): the duration in seconds; dry is (arc, end) when the dry run ran (arc: the largest joint arc, end: the largest joint
        change from the command now, radians), else None. A dry run with no solution gives (0, 0) and prints why.
    """
    dist = float(np.linalg.norm(target - p0))
    ang = float(np.linalg.norm(Rotation.from_matrix(R0.T @ R).as_rotvec()))
    T = max(cfg["min_move_s"], dist / speed, ang / cfg["turn_rad_s"])
    if not cfg["joint_limited_duration"]:
        return T, None
    us = np.linspace(0.0, 1.0, cfg["arc_points"] + 1)
    sl = Slerp([0.0, 1.0], Rotation.from_matrix([R0, R]))
    try:
        arc, end = arm.joint_arc(data, p0 + np.outer(us, target - p0), sl(us).as_matrix())
        dry = (float(arc.max()), float(end.max()))
    except mink.NoSolutionFound as e:
        print(f"[manipulation] {name}: the dry run found no solution ({e})")
        dry = (0.0, 0.0)                                   # the move itself reports the failure, with its own message
    T = max(T, cfg["min_jerk_peak_factor"] * dry[0] / arm.cfg["max_joint_speed"])
    return T, dry


def joints_duration(q0, home_q, cfg):
    """The duration of the move to the HOME joints: the largest joint move at 0.3 rad/s, at least the minimum move time (shared with the mock policy, M261)."""
    return max(cfg["min_move_s"], float(np.max(np.abs(home_q - q0))) / 0.3)


def place_back_waypoints(down, a, cfg):
    """The LIFT and BACK waypoints after the release (Phase H fix 1, SF-87). LIFT goes straight up from the release point (down) by
    cfg["back_lift_m"]; BACK retreats from there along the approach direction a (its xy, cfg["retreat_m"]) at the lifted height. The palm never
    goes below the release height during BACK: the retreat is level above it. Returns (lift, back) as arrays."""
    lift = np.asarray(down, float).copy()
    lift[2] += float(cfg["back_lift_m"])
    back = lift.copy()
    back[:2] -= np.asarray(a, float)[:2] * float(cfg["retreat_m"])
    return lift, back


def stepped_elapsed(S, t, dt_tick):
    """2026-12-01 (M366): the time in which a scripted step has actually been stepped. S holds t0 (the step's start), clock_last (the time of its
    last stepped tick) and paused (the time so far not counted). A gap between two stepped ticks longer than half a tick is a pause and is added to
    paused. Returns (t - t0) minus paused. Updates S."""
    gap = t - S["clock_last"] - dt_tick
    if gap > 0.5 * dt_tick:
        S["paused"] += gap
    S["clock_last"] = t
    return (t - S["t0"]) - S["paused"]


def settle_check(qvel_max, t, still, speed_limit, dwell):
    """The joint settle test the script's waypoints use: the joints have been slower than speed_limit (rad/s) for dwell (s).
    Returns (done, still), where still is the time the joints first went slow (None while they are not). Moved here from src/weigh_helper.py (M258; that helper is removed, M369)."""
    if qvel_max < speed_limit:
        if still is None:
            still = t
        return t - still >= dwell, still
    return False, None


def release_feedback(arm, kd):
    """M365 (David, 2026-12-01): at the place's release, the routine's own arm command becomes the arm's MEASURED joint angles, so every later
    command starts from the real arm position (not from a command the arm never reached). Returns the new command (7,), radians.
    kd is the routine's scratch state of the sensed joints (sense() in make_scripted_manipulation)."""
    arm.reset(kd)
    return arm.q_cmd.copy()


def make_scripted_manipulation(model, data, world, side, home_q, task_cfg=TASK_CFG, cfg=PICK_PLACE_CFG, mink_cfg=MINK_CFG, force=None, carry_ref="hotplate", angles_fn=None):
    """Builds the manipulation module: the pick and place primitives of one arm.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): The live state.
        world (WorldModel): The world model (object poses are read through it).
        side (str): The arm, "left" or "right".
        home_q (array-like): The arm's home pose (7 radians).
        task_cfg (dict): TASK_CFG, for the open finger travel. Defaults to it.
        cfg (dict): PICK_PLACE_CFG. Defaults to it.
        mink_cfg (dict): MINK_CFG. Defaults to it.
        force (float or None): The grip force per finger, newtons; None means the grip force table's value for the glass beaker. Defaults to None.
        carry_ref (str): The world-model id whose surface sets the carry height of a pick (the surface the next place goes to; LATER: take it from the plan's next place step).
            Defaults to "hotplate".
        angles_fn (callable or None): segment -> approach-angle list checked at the true pose (src/true_pose_angles.py); None keeps task_approach_angles(segment).
            Defaults to None.

    Returns:
        dict: The module (see the module docstring), plus "pad_pose"() -> (position, rotation) of the pad centre from the measured joints and "arm" (the MinkArm).
    """
    ids = arm_ids(model, side)
    act_ids = ids["act"]                                     # the arm's 7 position actuators (start() has its own local "ids")
    kin = SensedKinematics(model, world, base_fn=lambda: robot_base_pose(model, data))     # the routine's kinematics: sensed joints + the sim's TRUE base (row M863), in a scratch copy (never the live state)

    def sense():
        """The routine's scratch state now: this moment's sensed joints (src/robot_sensors) and the base from the world model; kinematics computed."""
        kin.refresh({a: v for a, v in zip(kin.robot_qadr, rs.joint_angles(data, kin.robot_qadr))})
        return kin.data

    arm = MinkArm(model, sense(), side, home_q, mink_cfg)
    open_g = task_cfg.get("finger_open", 0.044)
    force = GRIP_FORCE_TABLE["glass_beaker"] if force is None else force
    f1 = ids["finger_jnt"][0]
    fq, fv = int(model.jnt_qposadr[f1]), int(model.jnt_dofadr[f1])
    ped_actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, PEDESTAL_SPECS["actuator_name"])
    ped_joint = int(model.actuator_trnid[ped_actuator, 0])
    ped_qadr, ped_vadr = int(model.jnt_qposadr[ped_joint]), int(model.jnt_dofadr[ped_joint])     # the pedestal lift's joint (row M1103): its position and its speed address
    home_q = np.asarray(home_q, float)
    gff_arm = ArmGravityFeedforward.from_model(model, sides=(side,))    # the arm's own gravity torque, for the landing cue's live load

    S = {"steps": [], "i": 0, "t0": None, "error": None, "events": [], "started": False, "phase": "IDLE", "still": None, "grip": open_g, "ctx": {}, "ramp_k": 10 ** 9, "v_last": np.zeros(7),
         "reattempts_left": int(ROUTINE_CFG["reattempt_max"]), "reattempt_log": [], "seg": None, "resume_segment": None, "pick_gaps": []}

    def home_pad_pose(raise_m=0.0):
        """The pad centre pose with the arm at its home joints (on a scratch copy of the state), the pedestal raised by raise_m metres (row M1103; 0 = as it is now)."""
        d2 = mujoco.MjData(model)
        d2.qpos[:] = sense().qpos
        d2.qpos[arm.qadr] = home_q
        d2.qpos[ped_qadr] += raise_m
        mujoco.mj_kinematics(model, d2)
        return arm.pad_pose(d2)

    def commanded_pad_pose():
        """The pad centre pose with the arm at its last commanded joints (arm.q_cmd), on a scratch copy of the state."""
        d2 = mujoco.MjData(model)
        d2.qpos[:] = sense().qpos
        d2.qpos[arm.qadr] = arm.q_cmd
        mujoco.mj_kinematics(model, d2)
        return arm.pad_pose(d2)

    def forward():
        """The robot's forward direction in the world (horizontal unit vector), from the world model's base heading (STAND-IN: sim truth until the localizer exists)."""
        yaw = robot_base_pose(model, data).yaw           # the sim's true heading (row M863)
        return np.array([math.cos(yaw), math.sin(yaw), 0.0])

    def pick_bin_index():
        """The approach angle index of the pick: the one choice from this task's list (approach_angle.choose_approach_angle, the first passing angle; M279).
        The name pick_bin_index is kept (an existing identifier; see the report). The list was checked at start(); no forward fallback."""
        return int(choose_approach_angle(S["ctx"]["approach_angles"]))

    def pick_approach():
        """The horizontal approach direction of a pick: the robot's forward turned to the approach bin the full check passed for this stance (M275; bin k is centred k * 30 deg
        from the forward axis towards the left, grasp_rules.bin_center). No straight-forward default: a pick without its bin fails."""
        f = forward()
        ux, uy = approach_unit(math.atan2(f[1], f[0]), pick_bin_index())       # the one definition (task_points.approach_unit)
        return np.array([ux, uy, 0.0])

    def fail(msg, retry=True):
        """A failure inside the routine. VLA-like (DECIDED 2026-12-02, design plan 8 D4 item 2 as amended): the routine re-attempts the same primitive itself while its
        re-attempts last (ROUTINE_CFG reattempt_max): the failing arm goes back to its zombie pose (recover), then the primitive is planned again from the world as it is
        now. When nothing is left to try, the routine gives up: S["error"] starts with "gave up" and the orchestrator marks the step failed and advances. A planning
        failure (retry=False) gives up at once: no re-attempt would change it."""
        prim = S["ctx"].get("primitive")
        if retry and S["started"] and S["seg"] is not None and prim in ("pick", "place") and S["reattempts_left"] > 0:
            S["reattempts_left"] -= 1
            S["reattempt_log"].append({"primitive": prim, "reason": msg, "time": round(float(S["t0"] or 0.0), 3)})
            print(f"[manipulation] {prim}: {msg}: the routine re-attempts it ({S['reattempts_left']} re-attempt(s) left)")
            S["resume_segment"] = S["seg"]
            S["error"] = None
            recover()                                           # the failing arm back to its zombie pose; then step() plans the primitive again
            return
        S["error"] = f"gave up: {msg}"
        print(f"[manipulation] FAILED, the routine gives up: {msg}")

    def check_failed(reason):
        """The orchestrator reports that the completion check failed at a gripper event of this routine: the routine re-attempts it (as fail) or gives up."""
        fail(f"completion check failed: {reason}")

    def dropped(reason):
        """The orchestrator's drop monitor reports that the object left the grip during this routine's pick (a sensed rule: the finger travel). The routine re-attempts the
        pick as a failed check does: the arm goes to its zombie pose, then the pick is planned again from the world as it is now (a re-pick, row M862)."""
        fail(f"the object was dropped: {reason}")

    def move(name, target, speed, R):
        return {"kind": "move", "name": name, "target": np.asarray(target, float), "speed": speed, "R": R}

    def obj_pose(obj):
        """The manipulated object's pose for the routine: the sim's TRUE beaker (row M861, David 2026-12-15). The routine stands in for the VLA, which is not engineered
        here, so its grasp and place target come from truth; the robot's perception estimate is used only for the stance and navigation. Other objects: the world model."""
        if obj == "beaker":
            return {"position": beaker_position(model, data), "axis": world.object_pose(obj)["axis"]}
        return world.object_pose(obj)

    def plate_top_true():
        """The hotplate's true top height (m): the stand-in's place and carry target (ORACLE, like obj_pose; not the world model's hotplate entry)."""
        return float(hotplate_top_position(model, data)[2])

    def plan_pick(obj):
        """The waypoints of a pick from the grounded object's pose now."""
        b = obj_pose(obj)["position"]
        k = pick_bin_index()                                 # M275: the approach angle the full check passed for this stance
        _, R0 = arm.pad_pose(sense())
        frac = cfg["grasp_height_frac"]
        height = world.object_height(obj)
        hg = b[2] + frac * height
        f = forward()
        # the one pick path (task_points.pick_waypoints, shared with the stance check): the robot's own heading and the approach angle k; the heights from the scene model
        W = pick_waypoints(b[:2], hg, height, world.bench_top_z(), plate_top_true(), math.atan2(f[1], f[0]), k, cfg)
        a = np.array([W["approach"][0], W["approach"][1], 0.0])
        R = pad_rotation(a, R0[:, 0])
        if perception_source.setting() == perception_source.PERCEPTION:        # row M930: the pick gap log (logging only): the world model's estimate against the true beaker, at this pick plan
            true = beaker_position(model, data) if obj == BEAKER_ID else None    # ORACLE: the chart only; the pick itself aims at the same truth (M861), unchanged
            S["pick_gaps"].append(pick_gap_row(float(data.time), obj, world.object_pose(obj)["position"], true, perception_source.setting()))
        S["ctx"]["z_rise_ref"] = float(b[2])
        steps = [move("OVER", list(W["over"]), cfg["speed_m_s"], R), move("DOWN", list(W["standoff"]), cfg["slow_speed_m_s"], R),
                 move("IN", [b[0], b[1], hg], cfg["slow_speed_m_s"], R), {"kind": "close", "name": "CLOSE"}, move("UP", list(W["lift"]), cfg["slow_speed_m_s"], R)]
        if S["ctx"].get("end_at_zombie"):                    # M074 (bench rectangle selection): the next step is a navigation step that moves, so the arm goes home holding the beaker, as the recovery
            back = np.array(W["back"], float)
            hp_pose, hR = home_pad_pose()
            steps += [move("BACK", back, cfg["slow_speed_m_s"], R), move("HOME", hp_pose, cfg["speed_m_s"], hR), {"kind": "joints", "name": "HOME"}]
        return steps

    def plan_place(obj, dest):
        """The waypoints of a place from where the arm and the held object are now."""
        b = obj_pose(obj)["position"]
        hp = hotplate_top_position(model, data) if dest == HOTPLATE_ID else world.object_pose(dest)["position"]   # the stand-in aims at the TRUE hotplate (David, Dec 28); other destinations: the world model
        p, R0 = arm.pad_pose(sense())
        a = forward()
        R = pad_rotation(a, R0[:, 0])
        off = p - b                                          # the pad centre relative to the beaker's bottom centre in the hand (measured now)
        th = math.radians(float(choose_place_angle(S["ctx"]["approach_angles"])))      # M279, M299: this place's own approach angle, the middle of the window the check chose
        log.debug("plan_place: %s -> %s, hand turn th = %.2f deg", obj, dest, math.degrees(th))
        # M183/M184: th is the hand turn the stance selection chose or searched for this place (radians, counter-clockwise seen from above)
        co, si = math.cos(th), math.sin(th)
        Rz = np.array([[co, -si, 0.0], [si, co, 0.0], [0.0, 0.0, 1.0]])
        R = Rz @ R                                           # the hand stays level and turns about the vertical axis through the beaker's centre: the beaker stays upright (the carry move turns it smoothly from the grasp angle)
        off = Rz @ off                                       # the pad centre turns round the beaker's axis with the hand
        a = place_approach_xy(a, th)                         # so does the approach direction (the back-off goes out along it); the same function recovery uses (M279)
        over = np.array([hp[0] + off[0], hp[1] + off[1], p[2]])
        down = np.array([hp[0] + off[0], hp[1] + off[1], hp[2] + off[2] + cfg["setdown_gap_m"]])
        lift, back = place_back_waypoints(down, a, cfg)      # Phase H fix 1 (SF-87): lift straight up first, then retreat level above the release
        hp_pose, hR = home_pad_pose()
        return [move("OVER", over, cfg["speed_m_s"], R), move("DOWN", down, cfg["slow_speed_m_s"], R), {"kind": "open", "name": "OPEN", "reset_arm": True},
                move("LIFT", lift, cfg["slow_speed_m_s"], R), move("BACK", back, cfg["slow_speed_m_s"], R), move("HOME", hp_pose, cfg["speed_m_s"], hR),
                {"kind": "joints", "name": "HOME"}]

    def start(segment):
        """Plans the segment's primitive from the world as it is now: the step's own start (the orchestrator calls it once per step; the routine's re-attempts call _begin)."""
        S["reattempts_left"] = int(ROUTINE_CFG["reattempt_max"])
        S["reattempt_log"] = []
        _begin(segment)

    def _begin(segment):
        """Plans the segment's primitive from the world as it is now (the start, and each re-attempt of the same step)."""
        prim = segment["primitive"]
        S["seg"] = segment
        S.update(i=0, t0=None, error=None, events=[], started=True, still=None)
        S["ctx"]["primitive"] = prim
        S["ctx"]["task_text"] = {"group_description": segment.get("group_description"), "group_completion_criteria": segment.get("group_completion_criteria")}
        ids = segment.get("grounded") or {}
        S["ctx"]["obj"] = ids.get("manipulated")
        S["ctx"]["target"] = S["ctx"]["obj"] if prim in ("pick", "place") else None     # task 4d5f item 1 (M384): the hand's target object (the filter exempts the hand from it) until the release
        S["ctx"]["end_at_zombie"] = bool(segment.get("end_at_zombie"))
        S["ctx"]["approach_angles"] = None
        if prim in ("pick", "place"):                         # M279: the task's list from the stance check. Missing or empty: this step fails with its reason and does not run
            try:
                # M1084 (David, Dec 28): the stand-in's angles from the true pose
                S["ctx"]["approach_angles"] = angles_fn(segment) if angles_fn is not None else task_approach_angles(segment)
            except ApproachAngleError as e:
                fail(f"{prim}: approach angles {e.reason}: {e}", retry=False)
                return
        if cfg["restart_from_commanded"]:                     # M195: the new skill continues from the ctrl that was applied on the previous tick, not from the measured joints (which lose the servo's holding offset under the beaker)
            arm.q_cmd = np.asarray(rs.commanded(data)[act_ids], float).copy()     # the robot's own last command
        else:
            S["q_prev"] = arm.q_cmd.copy() if cfg["skill_start_ramp"] else None      # M195: the command of the last tick, from which the ramp of the first tick of this skill starts
            arm.reset(sense())
        S["v_last"] = np.zeros(7)
        if prim == "pick":                                    # M222: a pick starts with nothing in the hand: the mass ramps to 0 through the ramp module, no abrupt clear
            hmr.set_target(model, side, 0.0, rs.clock(data), S.get("tick", -1))
        try:
            if S["ctx"]["obj"] is None:
                raise ValueError("the segment has no grounded object")
            S["steps"] = plan_pick(S["ctx"]["obj"]) if prim == "pick" else plan_place(S["ctx"]["obj"], ids["destination"]) if prim == "place" else None
        except Exception as e:                                # noqa: BLE001 - any planning failure ends the plan with its message
            fail(f"{prim}: planning failed: {type(e).__name__}: {e}", retry=False)
            return
        if S["steps"] is None:
            fail(f"unknown primitive {prim!r}", retry=False)
        S["phase"] = S["steps"][0]["name"] if S["steps"] else "IDLE"
        print(f"[manipulation] {prim}: " + " -> ".join(s["name"] for s in S["steps"]))

    def landing_update(st, t, u, p_ref):
        """2026-11-30 (David, M357; second cue M360): the place's DOWN move ends when the beaker has LANDED (the surface carries its weight).
        Two cues, from signals a real arm has (joint angles and motor torques only; no simulation contact force):
          load cue: the live held load (live_held_weight) has dropped to (1 - cfg["landing_drop_frac"]) of the weighed load, as a mean over cfg["landing_dwell_s"];
          blocked cue (during the creep only): the measured hand has stopped (vertical speed below cfg["landing_block_speed_m_s"]) while the commanded hand is more
            than cfg["landing_block_gap_m"] below it, for cfg["landing_block_dwell_s"]. The blocked cue counts only while the beaker's bottom is within cfg["recovery_contact_margin_m"] of the plate top (beaker_on_place_surface()).
        Landed = either cue. The first cue to fire is logged. Until landing the hand creeps below the target at cfg["place_creep_m_s"], up to cfg["place_floor_m"] below it;
        at the floor (the measured hand there) without landing the step fails (no open). Landing holds the measured hand. Returns (p_ref, landed, problem)."""
        L = S.get("land")
        if L is None or L["i"] != S["i"]:
            w0 = float(hmr.mass_at(model, side, t)) * 9.81                       # the weighed load: the held-mass ramp's value at the start of the place (the reading of the pick)
            L = S["land"] = {"i": S["i"], "w0": w0, "win": [], "landed": False, "t_end": None, "t_landed": None, "prev": None, "blk_since": None,
                             "t_load": None, "t_block": None, "cue": None}
            print(f"[manipulation] place DOWN starts: the weighed load is {w0:.2f} N; landing = the load drops {100 * cfg['landing_drop_frac']:.0f}% for {cfg['landing_dwell_s']} s, or the hand is blocked (creep)")
        no_weight = L["w0"] < 0.05          # M369 (2026-12-01): no weight at the pick: the load cue cannot fire; the blocked cue still judges the landing (no failure here)
        if no_weight and not L.get("noted"):
            L["noted"] = True
            print("[manipulation] place DOWN: no weight at the pick (M369): the load cue is off; the blocked cue judges the landing")
        w = live_held_weight(model, sense(), gff_arm, side, rs.all_actuator_efforts(data))
        L["w"] = w
        win = [(tt, ww) for tt, ww in L.get("win", []) + [(t, w)] if t - tt <= cfg["landing_dwell_s"] + 0.02]   # the last landing_dwell_s of live loads (a window mean: the measured torque is noisy)
        L["win"] = win
        mean_w = float(np.mean([ww for _, ww in win]))
        full = t - win[0][0] >= cfg["landing_dwell_s"] - 0.01        # the window covers the dwell (a tick is about 7 ms)
        load_fire = (not no_weight) and cfg["landing_load_cue"] and full and mean_w <= (1.0 - cfg["landing_drop_frac"]) * L["w0"]
        if load_fire and L["t_load"] is None:
            L["t_load"] = t
        pm = np.asarray(arm.pad_pose(sense())[0], float)               # the measured pad (the hand's position from the measured joints)
        pz = float(pm[2])
        prev = L["prev"]
        vz = (pz - prev[1]) / (t - prev[0]) if prev is not None and t > prev[0] else 0.0
        L["prev"] = (t, pz)
        if u >= 1.0:
            if L["t_end"] is None:
                L["t_end"] = t
            creep = min(cfg["place_floor_m"], cfg["place_creep_m_s"] * (t - L["t_end"]))
            p_ref = np.asarray(st["target"], float) - np.array([0.0, 0.0, creep])
        cmd_z = float(p_ref[2])
        # 2026-12-29 (David, the Nov 30 rule: the place's DOWN ends only when the surface takes the beaker's weight): a stopped hand counts as landed only when the beaker touches the place surface; a hand held back by the safety filter in the air is not a landing (the step then runs to its floor or timeout, and the recovery retracts without opening)
        blocked_now = u >= 1.0 and abs(vz) < cfg["landing_block_speed_m_s"] and (pz - cmd_z) > cfg["landing_block_gap_m"] and beaker_on_place_surface()
        L["blk_since"] = (L["blk_since"] if L["blk_since"] is not None else t) if blocked_now else None
        block_fire = cfg["landing_blocked_cue"] and L["blk_since"] is not None and t - L["blk_since"] >= cfg["landing_block_dwell_s"] - 0.01
        if block_fire and L["t_block"] is None:
            L["t_block"] = t
        if load_fire or block_fire:
            cue = "load" if load_fire and not block_fire else ("blocked" if block_fire and not load_fire else ("load" if (L["t_load"] or t) <= (L["t_block"] or t) else "blocked"))
            L["landed"], L["t_landed"], L["cue"] = True, t, cue
            if cfg["landing_ramp_out_s"] != cfg["held_mass_ramp_s"]:                    # 2026-11-30 (item 4): the ramp-out that starts at landing takes landing_ramp_out_s (the open catch then finds the same target and changes nothing)
                hmr.set_target(model, side, 0.0, t, S.get("tick", -1), dur=cfg["landing_ramp_out_s"])
            print(f"[manipulation] place DOWN: LANDED at t={t:.2f} s, first cue: {cue} (load cue at {L['t_load']}, blocked cue at {L['t_block']}); "
                  f"live load {w:.2f} N (weighed {L['w0']:.2f} N); hand z {pz:.4f} m, target z {float(st['target'][2]):.4f} m; the hand holds here, then the gripper opens")
            return pm, True, None
        if u >= 1.0 and creep >= cfg["place_floor_m"] - 1e-9 and pz <= float(st["target"][2]) - cfg["place_floor_m"] + 0.003:
            # the floor counts as reached only when the MEASURED hand is there (a beaker resting on the plate can stop the hand above it)
            return p_ref, False, (f"place DOWN: the floor ({1000 * cfg['place_floor_m']:.0f} mm below the target) reached without landing "
                                  f"(the live load {w:.2f} N, weighed {L['w0']:.2f} N)")
        return p_ref, False, None

    def beaker_on_place_surface():
        """2026-11-30 (David approved the behaviour): the beaker's bottom is within cfg["recovery_contact_margin_m"] of the hotplate's top face. Sim ground truth through the
        world model (the beaker's pose and the plate height from the scene); on the real arm the same test uses the perceived beaker height and the plate height from the scene model. The plate height is the simulator's true one (the stand-in's, ORACLE)."""
        obj = S["ctx"].get("obj")
        if obj is None:
            return False
        bottom = float(obj_pose(obj)["position"][2])                 # the beaker's body origin is its base
        return bottom <= plate_top_true() + cfg["recovery_contact_margin_m"]

    def backout_geometry(p, held_entry):
        """The held beaker's numbers for the route checks (row M1098): the pad's grip height on it, the radius of the disc it sweeps around the hand's xy, and every object it could meet as footprints.

        Args:
            p (numpy.ndarray): The pad centre now, (3,), metres.
            held_entry (Entry): The world model's entry of the held beaker.

        Returns:
            tuple: ((grip_offset, swept_radius, feet), "") or (None, why) when the beaker has no catalogue geometry.
        """
        try:
            radius = float(held_entry.properties["catalog_geometry"]["size"][0])
        except (KeyError, TypeError):
            return None, f"the held {held_entry.id} has no catalogue geometry in the world model (radius unknown), so the route home cannot be checked"
        beaker_xy = np.asarray(obj_pose(held_entry.id)["position"], float)[:2]
        swept_radius = radius + float(np.linalg.norm(beaker_xy - p[:2]))        # the disc the beaker sweeps around the hand's xy, whatever the hand's turn
        grip_offset = float(cfg["grasp_height_frac"]) * world.object_height(held_entry.id)    # the pad centre's height above the beaker's bottom
        objects = [o for o in WorldModelAdapter(world).objects() if o.id != held_entry.id]
        bench = world.get(BENCH_ID)                                              # the bench top: a box from its outline, from the floor to its top
        outline = np.asarray(bench.outline, float)
        lo, hi = outline.min(axis=0), outline.max(axis=0)
        top = float(bench.properties["top_z"])
        objects.append(WorldObject(id="bench", shape="box", size=(float((hi[0] - lo[0]) / 2), float((hi[1] - lo[1]) / 2), top / 2), centre=(float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2), top / 2),
                                   rot=(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)))
        return (grip_offset, swept_radius, footprints_of(objects)), ""

    def plan_backout_route(p, R0, a, R, hp_pose, hR, held_entry):
        """Plans the back-out of a failed place lowering with the beaker still held (rows M1098 and M1103).

        The full margin (held_world_margin_m + MARGIN_SD_FACTOR x the object's position sd) holds for EVERY object, the hotplate included. If the home pose is too low for it, the pedestal
        is raised straight up by the computed amount first (the hand and the home pose rise with it), up to the top of the pedestal's range. The hand then goes straight up until the bottom of
        the held beaker is above everything it passes over, retreats level, and goes home. The whole route is checked at that height: the straight route, the arm's reach (a dry run of the
        IK that also gives the joint solutions), and every joint-space chord between two poses of one segment (the arm that lags its command moves in a straight line in joint space, so this
        bounds the path it can really take). A chord that comes too close raises the pedestal further by the shortfall and the check runs again. Uses only the beaker's catalogue height, the
        pad's grip height on it and the world model's objects.

        Args:
            p (numpy.ndarray): The pad centre now, (3,), metres.
            R0 (numpy.ndarray): The pad rotation now, (3, 3).
            a (numpy.ndarray): The place's approach direction (x, y, 0), the retreat goes out along it.
            R (numpy.ndarray): The pad rotation of the BACK waypoint, (3, 3).
            hp_pose (numpy.ndarray): The home pad centre now, (3,) (not used; the home pose is recomputed for each pedestal height).
            hR (numpy.ndarray): The home pad rotation, (3, 3).
            held_entry (Entry): The world model's entry of the held beaker.

        Returns:
            tuple: (plan, why, lift_z). plan is None when no pedestal height within the range passes (why says why), else a dict with "up_steps" (list of steps, empty when no lift is needed),
            "back" (the BACK waypoint), "home" (the home pad centre at the planned height), "z_up" (the lift height), "clearance" (the smallest clearance on the straight route after the lift,
            metres), "lagged_clearance" and "lagged_object" (the smallest clearance over all joint-space chords, metres, and the object), "binding" (the object that sets the lift), "raise_m"
            (the pedestal raise, metres; 0.0 when none is needed) and "pedestal_target" (the pedestal command for the raise, metres; None when raise_m is 0). lift_z is the height the hand
            would have to lift straight up to without a pedestal raise (None when the geometry is missing); the caller uses it when plan is None.
        """
        geometry, why = backout_geometry(p, held_entry)
        if geometry is None:
            return None, why, None
        grip_offset, swept_radius, feet = geometry
        n = int(cfg["arc_points"])
        back_xy = p[:2] - a[:2] * cfg["retreat_m"]
        margin, factor = MARGINS["held_world_margin_m"], MARGIN_SD_FACTOR          # surface margin None: the same full margin for every object, the hotplate included (row M1103)
        pedestal_now = float(sense().qpos[ped_qadr])
        room_m = float(PEDESTAL_SPECS["range"][1]) - pedestal_now - STAGING_CFG["pedestal_tol"]     # how far the pedestal can still go up (the command goes the tolerance above the planned raise)
        raise_m, lift_z = 0.0, None
        for iteration in range(BACKOUT_SEARCH_MAX_ITERATIONS):
            start = p + np.array([0.0, 0.0, raise_m])
            home_pose, _ = home_pad_pose(raise_m)
            route = plan_backout(start, back_xy, home_pose, grip_offset, swept_radius, feet, margin, None, factor, n)
            if iteration == 0:
                lift_z = float(route["z_up"])                                   # the lift this route needs with no raise, for the lift-in-place fallback
            if not route["ok"]:
                raise_m += float(route["home_shortfall_m"]) + NUMERIC_TOLERANCE_M
                if raise_m > room_m:
                    return None, f"{route['reason']}; raising the pedestal enough would take it {1e3 * (raise_m - max(room_m, 0.0)):.1f} mm past the top of its range", lift_z
                continue
            pts = route["route"]
            clearance, nearest = route_clearance(pts[1:], grip_offset, swept_radius, feet, margin, None, factor, n)      # the route after the lift: the lift's own start is inside the margin by definition
            if clearance < -NUMERIC_TOLERANCE_M:
                return None, f"the route home would pass {1e3 * -clearance:.1f} mm inside the clearance over {nearest}", lift_z
            us = np.linspace(0.0, 1.0, n + 1)
            positions = np.vstack([pts[0] + np.outer(us, pts[1] - pts[0]), pts[1] + np.outer(us, pts[2] - pts[1]), pts[2] + np.outer(us, pts[3] - pts[2])])
            rotations = np.concatenate([np.repeat(R0[None], n + 1, axis=0), Slerp([0.0, 1.0], Rotation.from_matrix([R0, R]))(us).as_matrix(), Slerp([0.0, 1.0], Rotation.from_matrix([R, hR]))(us).as_matrix()])
            raised = mujoco.MjData(model)                                           # a scratch state with the pedestal raised by the planned amount
            raised.qpos[:] = sense().qpos
            raised.qpos[ped_qadr] += raise_m
            mujoco.mj_kinematics(model, raised)
            errors, joints = arm.path_reach_errors(raised, positions, rotations, return_joints=True)      # dry run: how far the arm ends from every pose of the route, and its joints there
            if float(errors[:, 0].max()) > cfg["tol_m"] or float(errors[:, 1].max()) > cfg["tol_rad"]:
                return None, (f"the arm cannot reach every pose of the route home with the pedestal raised {1e3 * raise_m:.1f} mm (largest position error {1e3 * float(errors[:, 0].max()):.1f} mm, "
                              f"turn error {math.degrees(float(errors[:, 1].max())):.1f} deg)"), lift_z
            chord_state = mujoco.MjData(model)

            def pad_of(joint_vector):
                """The pad centre (3,) with the arm at these joints, pedestal as planned (scratch)."""
                chord_state.qpos[:] = raised.qpos
                chord_state.qpos[arm.qadr] = joint_vector
                mujoco.mj_kinematics(model, chord_state)
                return arm.pad_pose(chord_state)[0]

            lagged = lagged_route_clearance([joints[n + 1:2 * (n + 1)], joints[2 * (n + 1):]], pad_of, grip_offset, swept_radius, feet, margin, None, factor, n)      # the retreat and the way home (the lift's own segment starts inside the margin)
            if lagged["unchecked_chords"] > 0:
                return None, f"{lagged['unchecked_chords']} joint-space chord(s) of the route home could not be checked (no IK solution)", lift_z
            if lagged["clearance_m"] < -NUMERIC_TOLERANCE_M:
                raise_m += -lagged["clearance_m"] + NUMERIC_TOLERANCE_M
                if raise_m > room_m:
                    return None, (f"a lagging arm could pass {1e3 * -lagged['clearance_m']:.1f} mm inside the clearance over {lagged['object_id']}; raising the pedestal enough would take it past the top of its range"), lift_z
                continue
            up_steps = [move("UP", pts[1], cfg["slow_speed_m_s"], R0)] if pts[1][2] > start[2] else []
            return {"up_steps": up_steps, "back": pts[2], "home": pts[3], "z_up": float(pts[1][2]), "clearance": clearance, "lagged_clearance": lagged["clearance_m"],
                    "lagged_object": lagged["object_id"], "binding": route["binding"], "raise_m": raise_m,
                    "pedestal_target": None if raise_m <= 0.0 else pedestal_now + raise_m + STAGING_CFG["pedestal_tol"]}, "", lift_z
        return None, f"no pedestal height passed the route checks in {BACKOUT_SEARCH_MAX_ITERATIONS} passes", lift_z

    def lift_in_place_steps(p, R0, lift_z):
        """The steps that lift the hand straight up where it is, when no pedestal height passes the route checks (row M1103).

        Args:
            p (numpy.ndarray): The pad centre now, (3,), metres.
            R0 (numpy.ndarray): The pad rotation now, (3, 3).
            lift_z (float or None): The height the route needs the hand to lift to, metres.

        Returns:
            list: One UP step, or an empty list when no lift is needed or the arm cannot reach the lifted pose along the straight line up.
        """
        if lift_z is None or lift_z <= float(p[2]) + NUMERIC_TOLERANCE_M:
            return []
        n = int(cfg["arc_points"])
        up = np.array([p[0], p[1], lift_z], float)
        positions = p + np.outer(np.linspace(0.0, 1.0, n + 1), up - p)
        errors = arm.path_reach_errors(data, positions, np.repeat(R0[None], n + 1, axis=0))
        if float(errors[:, 0].max()) > cfg["tol_m"] or float(errors[:, 1].max()) > cfg["tol_rad"]:
            return []
        return [move("UP", up, cfg["slow_speed_m_s"], R0)]

    def recover():
        """Begins the recovery of a failed step: the failing arm goes back to its zombie pose (the home pose), nothing else moves (the other arm is not commanded).

        The fingers are opened first when the world model says this hand holds nothing (a hand that holds something keeps its grip); then the pad centre backs off along the robot's forward
        direction by the retreat distance, goes to the zombie pose's pad centre, and the joints go to the zombie pose.
        """
        failed_prim = S["ctx"].get("primitive")              # captured before this recovery overwrites the primitive (M279)
        # 2026-12-29 (David): a failed or timed-out place DOWN: the height where that DOWN started (read before S.update resets the step index); None for any other failure
        failed_down_z = None
        if failed_prim == "place" and S["i"] < len(S["steps"]) and S["steps"][S["i"]]["name"] == "DOWN":
            failed_step = S["steps"][S["i"]]
            if "p0" in failed_step:
                failed_down_z = float(failed_step["p0"][2])            # the pad's height when this DOWN began
            elif S["i"] >= 1 and S["steps"][S["i"] - 1].get("kind") == "move":
                failed_down_z = float(S["steps"][S["i"] - 1]["target"][2])   # DOWN never started: the height of the move before it (the place's OVER)
        S.update(i=0, t0=None, error=None, events=[], started=True, still=None)
        S["ctx"]["primitive"] = "recover"
        arm.reset(sense())
        S["v_last"] = np.zeros(7)
        p, R0 = arm.pad_pose(sense())
        if failed_prim == "pick" and S["ctx"].get("obj") is not None and not S["ctx"].get("approach_angles"):
            fail("recovery of the pick: approach angles missing or empty: the pick's list was not given (no forward fallback)", retry=False)
            return
        if failed_prim == "pick" and S["ctx"].get("obj") is not None:
            # a failed pick backs out to the pick's own BACK point (task_points.pick_waypoints, the same point the check tests), along the pick's approach angle
            ob = obj_pose(S["ctx"]["obj"])["position"]
            hg = ob[2] + cfg["grasp_height_frac"] * world.object_height(S["ctx"]["obj"])
            f = forward()
            W = pick_waypoints(ob[:2], hg, world.object_height(S["ctx"]["obj"]), world.bench_top_z(), plate_top_true(), math.atan2(f[1], f[0]), pick_bin_index(), cfg)
            a = np.array([W["approach"][0], W["approach"][1], 0.0])
            R = pad_rotation(a, R0[:, 0])
            back = np.array(W["back"], float)
        else:
            if failed_prim == "place":                       # M279: a failed place backs out along the place's own approach angle (the same direction plan_place uses)
                try:
                    th = math.radians(float(choose_approach_angle(S["ctx"]["approach_angles"])))
                except (ApproachAngleError, TypeError) as e:
                    fail(f"recovery of the place: approach angles missing or empty: {e}", retry=False)
                    return
                a = place_approach_xy(forward(), th)
            else:
                a = forward()                                # any other step with no list backs out along the forward direction (no pick or place angle to use)
            R = pad_rotation(a, R0[:, 0])
            back = p.copy()
            back[:2] -= a[:2] * cfg["retreat_m"]
        hp_pose, hR = home_pad_pose()
        held = world.held_by(side)
        on_surface = failed_prim == "place" and held and beaker_on_place_surface()
        if on_surface:
            print("[manipulation] recover: the beaker rests on the hotplate: the gripper opens first, then the retract")
        # the hand keeps its grip when it holds the beaker in the air (as before); a beaker resting on the place surface is released first (2026-11-30)
        steps = [] if (held and not on_surface) else [{"kind": "open", "name": "OPEN", "reset_arm": bool(on_surface)}]     # 2026-12-01 (M365 amended): an open that releases a beaker resting on the surface resets the arm command too
        up_steps = []
        raise_steps = []
        if failed_down_z is not None and held and not on_surface:
            # David, 2026-12-30 (rows M1098 and M1103; replaces the Dec 29 rule below for a beaker still in the air): after a failed or timed-out place DOWN with the beaker still held, the full margin holds for every object; if home is too low for it the pedestal is raised straight up first; the whole route is checked at that height with the arm's lag included; if no pedestal height passes, the hand lifts straight up where it is (when it can), holds, and the failure is reported
            plan, why, lift_z = plan_backout_route(p, R0, a, R, hp_pose, hR, held[0])
            if plan is None:
                up_steps = lift_in_place_steps(p, R0, lift_z)
                report = (f"recovery of the place: the beaker cannot be backed out clear of the objects below it at any pedestal height: {why}; the hand "
                          + ("lifts straight up where it is and " if up_steps else "stays where it is and ") + "keeps holding")
                S["steps"] = steps + up_steps + [{"kind": "hold_report", "name": "HOLD", "message": report}]
                S["phase"] = S["steps"][0]["name"]
                print(f"[manipulation] recover (no route home): " + " -> ".join(s["name"] for s in S["steps"]))
                return
            up_steps = plan["up_steps"]
            back = plan["back"]
            hp_pose = plan["home"]                                    # the home pose at the planned pedestal height
            if plan["pedestal_target"] is not None:
                raise_steps = [{"kind": "pedestal", "name": "RAISE", "height": float(plan["pedestal_target"])}]
            print(f"[manipulation] recover: the place DOWN failed with the beaker held: "
                  + (f"the pedestal rises {1e3 * plan['raise_m']:.1f} mm (command {plan['pedestal_target']:.4f} m), then " if raise_steps else "")
                  + f"the hand goes {'straight up to z=%.3f m' % plan['z_up'] if up_steps else 'level (no lift needed)'}; the straight route home keeps {1e3 * plan['clearance']:.1f} mm of clearance, "
                  f"every joint-space chord keeps {1e3 * plan['lagged_clearance']:.1f} mm (over {plan['lagged_object']}; lift set by {plan['binding']})")
        elif failed_down_z is not None and held:
            # David, 2026-12-29 (unchanged, now only for a beaker that rests on the surface and was opened first): the hand goes STRAIGHT UP (same x and y, the hand's own orientation) back to the height where DOWN started, before any other move
            up = np.array([p[0], p[1], failed_down_z], float)
            up_steps = [move("UP", up, cfg["slow_speed_m_s"], R0)]
            back = up.copy()
            back[:2] -= a[:2] * cfg["retreat_m"]                    # the BACK point is now measured from the point above (same retreat distance and direction as before)
            print(f"[manipulation] recover: the place DOWN failed with the beaker held: the hand goes straight up to z={failed_down_z:.3f} m first")
        S["steps"] = steps + raise_steps + up_steps + [move("BACK", back, cfg["slow_speed_m_s"], R), move("HOME", hp_pose, cfg["speed_m_s"], hR), {"kind": "joints", "name": "HOME"}]
        S["phase"] = S["steps"][0]["name"]
        print(f"[manipulation] recover (zombie pose): " + " -> ".join(s["name"] for s in S["steps"]))

    def command(grip=None):
        """The arms command: the joint command, and the gripper's (kept every tick: a plain travel would reset the force limit)."""
        g = S["grip"] if grip is None else grip
        cmd = {"mode": "arms", "arm_targets": {side: [float(v) for v in arm.q_cmd]}, "gripper": {side: g}}
        if S["ctx"].get("target") is not None and S["started"] and S["error"] is None:      # task 4d5f item 1 (M384)
            cmd["target_object"] = {side: str(S["ctx"]["target"])}
        if S["ctx"].get("primitive") in ("pick", "place") and S["ctx"].get("obj") is not None and S["started"] and S["error"] is None:
            # M1068 (David Dec 28): the pick or place this hand is in, from the plan step (the grounded object and destination), for the filter's surface exemption; it starts with the step
            cmd["exempt_context"] = {side: {"object": str(S["ctx"]["obj"]), "primitive": str(S["ctx"]["primitive"]),
                                            "destination": None if not (S.get("seg") or {}).get("grounded", {}).get("destination") else str(S["seg"]["grounded"]["destination"])}}
        if isinstance(g, dict) and S["ctx"].get("obj") is not None:      # Phase C step 7: a grasp names the object it grips (the filter's identity; the holding verdict is the grasp signal)
            cmd["held_object"] = {side: str(S["ctx"]["obj"])}
        return cmd

    def settled(t, dwell):
        """True once the arm's joints have been slower than the settle speed for `dwell` seconds (the shared test, M258)."""
        done, S["still"] = settle_check(float(np.max(np.abs(rs.joint_velocities(data, arm.vadr)))), t, S["still"], cfg["settle_speed_rad_s"], dwell)
        return done

    def step_inner(obs):
        """One tick of the current waypoint (before the phase-start velocity ramp of step())."""
        if not S["started"] or S["error"] or S["i"] >= len(S["steps"]):
            return None
        t = obs["time"]
        st = S["steps"][S["i"]]
        S["phase"] = st["name"]
        TRACE[side] = {"tick": obs["tick"], "label": f"{S['ctx'].get('primitive')}: {st['name']}", "ref": None, "err": None, "frozen": hmr.is_load_changing(model, side, t),
                       "ramp": (None if hmr.RAMP.get(id(model), {}).get(side) is None else dict(hmr.RAMP[id(model)][side])), "grip": S.get("grip"), "meas": None, "rot_err_deg": None}
        PLAN_TRACE[side] = {"label": TRACE[side]["label"], "p": None, "R": None}                 # logging only (M263)
        if S["t0"] is None:
            S["t0"], S["still"] = t, None
            S["clock_last"], S["paused"] = t, 0.0          # 2026-12-01 (item 2): the step's own clock: time in which it is not stepped does not count against its deadlines
            if st["kind"] == "open" and st.get("reset_arm") and SCRIPT_RELEASE_FEEDBACK_CFG["enabled"]:      # M365 (amended 2026-12-01): the place's open and the recovery's open on a surface: the routine's command = the measured joints
                q_new = release_feedback(arm, sense())
                S["ramp_k"] = 10 ** 9          # no phase-start ramp for this snap: the next command is the measured joints exactly
                print(f"[manipulation] release feedback (M365): the routine's command set to the measured joints at t={t:.2f} s ({len(q_new)} joints)")
            if st["kind"] == "move":
                if cfg["restart_from_commanded"]:                   # M195: the reference starts where the command is (its pad pose), not at the measured pad pose
                    p0, R0 = commanded_pad_pose()
                else:
                    p0, R0 = arm.pad_pose(sense())
                T, dry = move_duration(arm, sense(), p0, R0, st["target"], st["R"], st["speed"], cfg, st["name"])
                if dry is not None:
                    st["arc"], st["end"] = dry
                st.update(p0=p0, slerp=Slerp([0.0, 1.0], Rotation.from_matrix([R0, st["R"]])), T=T)
                if S.get("blend_v") is not None:                   # M200: a blended handover: the position starts at the pad's speed from the last move
                    st["v0"], S["blend_v"] = S["blend_v"], None
            elif st["kind"] == "joints":
                st["q0"] = arm.q_cmd.copy()
                st["T"] = joints_duration(st["q0"], home_q, cfg)
            elif st["kind"] == "pedestal":
                st["T"] = abs(float(st["height"]) - float(obs["pedestal_height"])) / STAGING_CFG["pedestal_speed"]       # the time the lift needs at its own jog speed (the timeout below uses it)
            print(f"[manipulation] {st['name']} ({st['kind']}) at t={t:.2f} s" + (f", {st['T']:.1f} s planned" + (f" (joint arc {st['arc']:.2f} rad, endpoint {st['end']:.2f} rad)" if "arc" in st else "") if "T" in st else ""))
        el = t - S["t0"]
        el_active = stepped_elapsed(S, t, obs["timestep"] * obs["steps_per_frame"])      # the time the step has actually been stepped (the deadlines use this; M366)
        kind = st["kind"]
        advance = False
        if kind == "move":
            u = min(el / st["T"], 1.0)
            s = min_jerk(u)
            if "v0" in st:                                             # M200: a blended handover: the position is a cubic from the pad's speed at the handover to rest at the waypoint
                p_ref = st["p0"] + st["v0"] * st["T"] * (u - 2 * u * u + u ** 3) + (st["target"] - st["p0"]) * (3 * u * u - 2 * u ** 3)
            else:
                p_ref = st["p0"] + (st["target"] - st["p0"]) * s
            is_landing_down = st["name"] == "DOWN" and S["ctx"].get("primitive") == "place"
            landed_now = False
            if is_landing_down:                                          # 2026-11-30 (M357): the place's DOWN ends at landing; below the target it creeps to the floor
                p_ref, landed_now, problem = landing_update(st, t, u, p_ref)
                if problem:
                    fail(problem)
                    return None
            R_ref = st["slerp"](s).as_matrix()
            TRACE[side]["ref"] = p_ref.copy()
            PLAN_TRACE[side].update(p=p_ref.copy(), R=R_ref.copy())                             # logging only (M263)
            p_now, R_now = arm.pad_pose(sense())                       # the measured pad pose: what the arm really does under the beaker's weight
            dt = obs["timestep"] * obs["steps_per_frame"]
            TRACE[side]["meas"] = p_now.copy()
            # logging only: the same tick read from the live simulator and from the scratch state, to find which one differs
            _scr = sense()
            _free = next(int(model.jnt_qposadr[j]) for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
            TRACE[side]["live_pad"] = arm.pad_pose(data)[0].copy()
            TRACE[side]["live_tcp"] = np.array(data.xpos[arm.tcp], float).copy()
            TRACE[side]["scratch_tcp"] = np.array(rs.link_pose(_scr, arm.tcp)[0], float).copy()
            TRACE[side]["live_base"] = np.array(data.qpos[_free:_free + 3], float).copy()
            TRACE[side]["scratch_base"] = np.array(_scr.qpos[_free:_free + 3], float).copy()
            TRACE[side]["rot_err_deg"] = float(np.degrees(np.linalg.norm(Rotation.from_matrix(R_ref @ R_now.T).as_rotvec())))
            try:
                arm.clock = rs.clock(data)                         # logging only: the time of this step (for RESEED_LOG)
                arm.step(sense(), p_ref, R_ref)                    # the sag correction is a layer in the control loop now (M262, src/sag_layer.py)
                TRACE[side]["ik_err"] = arm.last_residual.copy()   # logging only: the IK's frame error this tick (mink_arm.py)
                TRACE[side]["ik_pad"] = arm.last_ik_pad.copy()     # logging only: the pad centre the IK's own model gives for the command it sent this tick
                TRACE[side]["ik_tcp"] = arm.last_ik_tcp.copy()     # logging only: the TCP the IK's own model gives for that command
                TRACE[side]["q_pre"] = arm.last_q_pre.copy()       # logging only: the IK's command this step starts from (7)
                TRACE[side]["q_post"] = arm.last_q_post.copy()     # logging only: the command this step produced (7)
                TRACE[side]["sensed_q"] = np.asarray(rs.joint_angles(data, arm.qadr), float).copy()     # logging only: the measured joints (live, 7)
                TRACE[side]["ctrl_q"] = np.asarray(rs.commanded(data), float)[arm.qadr].copy()          # logging only: the actuator control (7; includes the gravity offset)
            except mink.NoSolutionFound:
                fail(f"{st['name']}: mink found no solution (joint limits or collision avoidance leave no motion)")
                return None
            p, R = arm.pad_pose(sense())
            err = float(np.linalg.norm(p - st["target"]))
            TRACE[side]["err"] = err
            ang = float(np.linalg.norm(Rotation.from_matrix(R.T @ st["R"]).as_rotvec()))
            prev = S.get("pad_prev")
            v_pad = (p - prev[1]) / (t - prev[0]) if prev is not None and t > prev[0] else np.zeros(3)      # M200: the pad's speed now (m/s)
            S["pad_prev"] = (t, p.copy())
            nxt = S["steps"][S["i"] + 1] if S["i"] + 1 < len(S["steps"]) else None
            if is_landing_down:
                if landed_now:
                    advance = True                                     # 2026-11-30 (M357): the place's DOWN ends at landing (the surface carries the weight); the open follows
                elif el > cfg["timeout_factor"] * st["T"] + cfg["timeout_extra_s"]:
                    fail(f"{st['name']}: no landing within {el:.1f} s (the hand stopped at {1000 * err:.1f} mm from the target): place failed, no open")
                    return None
            elif u >= 1.0 and cfg["blend_radius_m"] > 0 and err < cfg["blend_radius_m"] and nxt is not None and nxt["kind"] == "move":
                advance = True                                         # M200: within the blend radius the next move starts now, at the current pad speed (no stop, no ramp)
                S["blend_v"], S["blend_handover"] = v_pad, True
            elif u >= 1.0 and err < cfg["tol_m"] and ang < cfg["tol_rad"] and settled(t, cfg["settle_dwell_s"]):   # every other move uses tol_m (the place's DOWN has its own landing rule, above)
                advance = True
            elif el > cfg["timeout_factor"] * st["T"] + cfg["timeout_extra_s"]:
                fail(f"{st['name']}: not reached after {el:.1f} s: {1000 * err:.1f} mm and {math.degrees(ang):.1f} deg from the waypoint")
                return None
            if not advance:                                            # 2026-11-30 (M358, replaced by M360): the hand (from the MEASURED joints) has stopped (speed below hand_stall_speed_m_s)
                cls = move_class(st["name"], S["ctx"].get("primitive"))   # 'place_down' | 'pick' | 'transit' (src/move_rules.py, M360)
                if float(np.linalg.norm(v_pad)) < cfg["hand_stall_speed_m_s"]:
                    if S.get("stopped") is None or S["stopped"][0] != S["i"]:
                        S["stopped"] = (S["i"], t)
                else:
                    S["stopped"] = None
                if S.get("stopped") is not None and S["stopped"][0] == S["i"]:
                    stopped_for = t - S["stopped"][1]
                    tol = None if cls == "place_down" else (cfg["stop_tol_pick_m"] if cls == "pick" else cfg["stop_tol_transit_m"])
                    if tol is not None and stopped_for >= cfg["stop_dwell_s"] and u >= 1.0 and err <= tol and ang < cfg["tol_rad"]:
                        advance = True                                 # stopped short, but within the move's stop tolerance: accepted (logged with its distance)
                        print(f"[manipulation] {st['name']} ({cls}): stopped {1000 * err:.1f} mm short of its waypoint, within the {1000 * tol:.0f} mm stop tolerance: accepted")
                        S.setdefault("stop_events", []).append({"t": round(t, 3), "segment": S["i"], "name": st["name"], "class": cls, "distance_mm": round(1000 * err, 2), "tolerance_mm": round(1000 * tol, 1)})
                    elif stopped_for >= cfg["hand_stall_dwell_s"]:
                        fail(f"STALL: {st['name']} ({cls}): the hand has stopped for {stopped_for:.1f} s, {1000 * err:.1f} mm from its waypoint"
                             + (f", outside the {1000 * tol:.0f} mm stop tolerance" if tol is not None else ", before a landing (the load has not dropped)") + "; the recovery runs")
                        return None
            out = command()
        elif kind == "joints":
            u = min(el / st["T"], 1.0)
            arm.q_cmd = st["q0"] + (home_q - st["q0"]) * min_jerk(u)
            err = float(np.max(np.abs(sense().qpos[arm.qadr] - home_q)))
            if u >= 1.0 and err < 0.02 and settled(t, cfg["settle_dwell_s"]):
                advance = True
            elif el > cfg["timeout_factor"] * st["T"] + cfg["timeout_extra_s"]:
                fail(f"{st['name']}: the arm did not settle at home after {el:.1f} s (largest joint error {err:.3f} rad)")
                return None
            out = command()
        elif kind == "pedestal":
            # row M1103: the pedestal rises to the commanded height at the lift's own jog speed (STAGING_CFG pedestal_speed), the way the staging's PEDESTAL phase does it; the step ends when the pedestal is there and still
            target = float(st["height"])
            applied, height = float(obs["applied"]["pedestal"]), float(obs["pedestal_height"])
            step_m = STAGING_CFG["pedestal_speed"] * obs["timestep"] * obs["steps_per_frame"]
            out = {"mode": "pedestal", "height": applied + max(-step_m, min(step_m, target - applied))}
            at_rest, S["still"] = settle_check(abs(rs.joint_velocity(data, ped_vadr)), t, S["still"], STAGING_CFG["pedestal_settle_vel"], STAGING_CFG["pedestal_settle_s"])
            if abs(height - target) < STAGING_CFG["pedestal_tol"] and abs(applied - target) < 1e-9 and at_rest:
                advance = True
            elif el_active > cfg["timeout_factor"] * st["T"] + cfg["timeout_extra_s"]:
                fail(f"{st['name']}: the pedestal did not reach {target:.3f} m after {el:.1f} s (it is at {height:.3f} m)", retry=False)
                return None
        elif kind == "hold_report":
            # row M1103: no route home passes the checks: the arm holds where it is (the loop keeps its last targets) and the failure is reported; the routine gives up
            fail(st["message"], retry=False)
            return None
        elif kind in ("close", "open"):
            closing = kind == "close"
            # The open is a plain command (M253, David Nov 4): the held-mass ramp-out and the hold are the control loop's job
            # (src/open_catch.py), which catches this open when the hand is holding. Nothing about the ramp is set here.
            S["grip"] = {"position": 0.0, "max_force": float(force)} if closing else open_g
            out = command()
            travel, speed = rs.joint_angle(data, fq), abs(rs.joint_velocity(data, fv))     # sensed finger travel and speed
            done_stalled, S["still"] = stall_done(travel, speed, S["still"], t, closing, cfg, open_g)     # the open event needs the open position reached (design plan 8 D4), not only fingers at rest
            if el >= cfg["close_min_s"] and done_stalled:
                if closing:
                    lo, hi = cfg["held_travel_range_m"]
                    if travel < lo:
                        fail(f"CLOSE: empty grasp, the fingers closed to {1000 * travel:.1f} mm travel with nothing between them")
                        return None
                    if travel > hi:
                        fail(f"CLOSE: the gripper did not close (finger travel {1000 * travel:.1f} mm)")
                        return None
                    S["ctx"]["z_at_close"] = float(obj_pose(S["ctx"]["obj"])["position"][2])
                S["events"].append("gripper_closed" if closing else "gripper_opened")
                advance = True
            elif el_active > (cfg["close_timeout_s"] if closing else cfg["open_timeout_s"]):
                fail(f"{st['name']}: the gripper did not stop within {el_active:.1f} s"
                     + (f" (not counting {S['paused']:.1f} s of pause)" if S["paused"] > 0 else ""))
                return None
        if advance:
            if st["kind"] == "open":                              # task 4d5f item 1 (M384): the release ends the target: the object is an ordinary obstacle again
                S["ctx"]["target"] = None
            S["i"], S["t0"], S["still"] = S["i"] + 1, None, None
        return out

    def step(obs):
        """One tick: step_inner, then the phase-start ramp (M195): in the first N ticks of every phase (and of a skill, from the last command, see start()) the speed of each arm joint is
        capped by the minimum-jerk envelope max_joint_speed * min_jerk(t / phase_start_ramp_s), t = time since the phase start at the end of this tick, so the commanded velocity and
        acceleration start from zero and the solver's first solution of a new phase cannot jump the command. Not applied mid-phase; a cap that does not bind changes nothing, so it is
        simply left on for the N ticks. N = ceil(phase_start_ramp_s / dt); 0 s turns the ramp off."""
        dt = obs["timestep"] * obs["steps_per_frame"]                              # the control tick length (s)
        S["tick"] = obs["tick"]                                                     # the tick number, for the ramp's messages (M219)
        # holding: the robot's own finger rule (obs["holding"], from src/holding.py through the control loop), never contacts: the world model's held_by follows it
        world.set_held(side, S["ctx"].get("obj") if (obs.get("holding") or {}).get(side) else None)
        if S.get("resume_segment") is not None and S["i"] >= len(S["steps"]) and S["error"] is None:
            _begin(S.pop("resume_segment"))                        # the re-attempt: the same primitive, planned again from the world as it is now (fail() put the recovery in front)
        q_before = arm.q_cmd.copy()
        if S.get("q_prev") is not None:                            # first tick after arm.reset at a skill start: the ramp runs from the last command, so the snap to the measured joints is spread over the ramp
            q_before, S["q_prev"] = S["q_prev"], None
        if S["started"] and S["error"] is None and S["i"] < len(S["steps"]) and S["t0"] is None:
            S["ramp_k"] = math.ceil(round(cfg["phase_start_ramp_s"] / dt, 6)) if S.pop("blend_handover", False) else 0      # a new phase starts on this tick; M200: a blended handover starts at the current speed, so no ramp
        out = step_inner(obs)
        if out is None:
            return None
        v = (arm.q_cmd - q_before) / dt
        n_ramp = math.ceil(round(cfg["phase_start_ramp_s"] / dt, 6))
        if S["ramp_k"] < n_ramp:
            # M198: the solver's own joint speed is faded in along the minimum-jerk curve (a blend, not a cap): commanded speed = s(u) * solver speed, s = min_jerk(u), u = time since the phase start / phase_start_ramp_s.
            # Speed and acceleration start at zero and s = 1 at the end, so the handover to the solver has no jump. The hard joint speed limit still applies.
            s = min_jerk((S["ramp_k"] + 1) * dt / cfg["phase_start_ramp_s"])
            v_cap = np.clip(v * s, -MINK_CFG["max_joint_speed"], MINK_CFG["max_joint_speed"])
            if np.any(v_cap != v):
                arm.q_cmd = q_before + v_cap * dt
                v = v_cap
                out = command()
        S["ramp_k"] += 1
        S["v_last"] = v
        return out

    def done():
        # not done while a re-attempt is waiting (fail() set resume_segment): the re-attempt starts in the next step(), so the recovery's end is not the step's end (row M860)
        return S["started"] and S["error"] is None and S["i"] >= len(S["steps"]) and S.get("resume_segment") is None

    def end_report():
        """What the skill that just ended left behind, for the log (not part of any check): after a place the arm's return to home; nothing for a pick (it ends holding at the carry height)."""
        if S["ctx"].get("primitive") != "place":
            return None
        err = float(np.max(np.abs(sense().qpos[arm.qadr] - home_q)))
        return {"primitive": "place", "at_home": bool(err < 0.02), "max_joint_error_rad": err}

    def pop_events():
        ev, S["events"] = S["events"], []
        return ev

    def weigh_resume(side_, data):
        """M369 (2026-12-01): the loop's weighing pause ends. The routine's own command becomes the arm's measured joints (the M365 mechanism, release_feedback), with no phase-start ramp, so the next command starts from the real arm."""
        if side_ != side:
            return
        release_feedback(arm, sense())
        S["ramp_k"] = 10 ** 9
        print(f"[manipulation] weighing pause ended (M369): the routine's command set to the measured joints at t={rs.clock(data):.2f} s")

    return {"name": "scripted manipulation", "start": start, "step": step, "done": done, "plan": lambda: S["steps"], "error": lambda: S["error"], "phase": lambda: S["phase"], "events": pop_events,
            "check_failed": check_failed, "dropped": dropped, "reattempts": lambda: list(S["reattempt_log"]),
            "resume": lambda: None, "weigh_resume": weigh_resume, "report": lambda: {"steps_done": S["i"], "error": S["error"], "task_text": S["ctx"].get("task_text"), "lift_rise_m": S["ctx"].get("lift_rise_m")}, "end_report": end_report, "recover": recover, "side": side, "pad_pose": lambda: arm.pad_pose(sense()), "arm": arm, "state": S}


