"""Scripted staging source: brings the robot from the spawn state to HANDOFF for the beaker-on-hotplate task.

HANDOFF is the moment the staging has finished (phase DONE) and the arm stage of the task policy takes over the arms.

A placeholder for a future planner: simple, and every task-specific number comes from src/task_config.py (TASK_CFG poses, STAGING_CFG
speeds, ramps and tolerances), none from this file. Units are metres (m), radians (rad), seconds (s) and newtons (N) unless a name says
otherwise (_deg degrees, _mm millimetres, _s seconds).

    source = make_staging_source(model, data, task_cfg=TASK_CFG, cfg=STAGING_CFG)
    source["step"](obs) -> commands          (the task policy, src/task_policy.py, calls it every tick until the stage is done; obs is
                                              the observation dictionary the control loop builds every tick)
    source["state"]     phase, done, error, phases {name: {start, end}}, arrival, corrections, first_turn_deg, final_turn_deg,
                        planned_final_turn_deg, reapproaches
    source["observe"](obs)   its own measurements, called by the task policy on every tick it runs (during staging and after the handoff): base
                             drift per phase, the smallest base-to-bench clearance during DRIVE, the base pose at HANDOFF
    source["report"]()       the staging part of the episode summary (phase durations, arrival, pose corrections, drift, clearance, the pose
                             error at HANDOFF, turn angles)
    source["resume"]()       called after an operator had control and hands it back (see resume() inside make_staging_source)
    source["restore_step"](obs, t, dt)   put back the pedestal an operator moved, after a hand-back
    The source is also a stage of src/sequential_policy.py: it has "done", "error", "phase" and "restore" (the restore step, or None when
    nothing is pending), "failure_outcome" ("STAGING_FAILED") and "report_top_level".

Rule (David, 2026-10-19): the arms stay at home (the "zombie pose") at all times except during manipulation. So the arms go to home FIRST, at the spawn in open space, before any
driving, and the robot then drives (the forearms are part of its footprint) and creeps in under the bench with the arms at home. The clearances of the arms and the base to everything
in the scene are watched every few ticks while the arms move and while the robot drives, and the base lean is checked while it drives with the arms out.

Phases, in order (one subsystem moves at a time; the eagle camera is fixed to the torso, M153, so nothing about it moves):
  ARMS               at the spawn: both arms move (minimum jerk, arms_move_s, straight in joint space) from where they are to the home pose (home_targets(): TASK_CFG home_q_left /
                     home_q_right plus the optional random variation), the grippers opening on the way. Before the first move the whole straight path is checked against the scene on
                     a scratch copy of the state: if any part of an arm would come closer than arms_open_space_min_clearance to anything (the spawn must be open space) the stage fails
                     (state["error"]) without moving; the same minimum is watched every few ticks during the move. The targets go through src/rate_limit.py from the arms' applied
                     targets (arm_max_speed), so after an operator has moved an arm and handed back it glides back to the path instead of jumping. The move at the old staging pose
                     (8 cm from the bench) stayed >= 54 mm from the bench top; at the new one under the open bench it would sweep the fingers through it (-95 mm), hence this order.
  PEDESTAL           the pedestal command ramps to task_cfg["pedestal_q"] (the arms are at home and ride with the torso; the spawn is open space).
  DRIVE              (arms at home) turn in place toward the goal (the approach spot staging_approach_xy(task_cfg), or the staging pose if there is none), drive straight, turn to the
                     staging yaw, with the world model's base pose (the localizer's estimate in localizer mode, the sim-truth stand-in otherwise). Speeds ramp gently (STAGING_CFG). The straight leg follows the line from where it started to the goal (heading plus
                     cross-track correction, so it stays accurate right up to the goal; steering at the bearing to the goal is ill-conditioned near it). Arrival = within drive_pos_tol
                     and drive_yaw_tol with the base at rest for drive_settle_s; the tolerances are never loosened. After drive_max_reapproach corrective re-approaches (or on the timeout)
                     state["error"] is set and the source stops commanding; the runner ends the episode as STAGING_FAILED. Every few ticks the clearance of the base and of the arms
                     (forearms and hands included: they are in the footprint) to every obstacle is measured; below correction_arms_min_base_clearance / _min_arm_clearance the stage fails.
                     The base lean (the tilt of base_link) is checked every tick: above drive_max_lean_deg the stage fails. In localizer mode the lean is
                     the simulated tilt sensor's reading (src/tilt_sensor.py, NAV-16); in sim-truth mode it is the world model's true tilt.
  CREEP_IN           only when task_cfg["staging_approach_back_m"] is set: from the approach spot straight along the heading to the staging pose under the open bench, at creep speed, arms at home,
                     with the same clearance and lean checks every tick; the clearances are also sampled about every creep_in_trace_mm of travel (state["corrections"] record "trace").
                     The base may travel at most creep_in_max_pos; the sideways error must stay within drive_pos_tol and the final pose within the tolerance.
  DONE               entered when CREEP_IN (or DRIVE when there is no approach spot) has arrived; state["done"] = True. The source stops commanding.
Phase end = the target reached, with the moving joints below the settle velocity for the settle time. Every phase has a timeout in
STAGING_CFG (arms_timeout, pedestal_timeout, drive_timeout, creep_in_timeout) that does not count the time an operator had
control. state["final_turn_deg"] is the in-place turn done at the end of DRIVE; state["planned_final_turn_deg"] is what the straight approach from the spawn
implies. state["corrections"] holds the CREEP_IN record: the pose error before and after, its duration, the smallest clearances and the trace.

Localizer mode (navigation stage 6, NAV-10; only when NAV_CFG base_pose_source is "localizer"): the robot's own localizer (src/localizer_runtime.py)
gives the base pose the drive and the checks use. The order is ARMS, PEDESTAL, START, DRIVE, CREEP_IN, DONE. START: the arms are at home and the base
turns in place from the remembered start (the stored parked pose) until the procedure is confident (the turn stops there); then the base stops and
is at rest for the dwell time, and DRIVE starts from the estimate. If the robot is lost again while DRIVE or CREEP_IN, the phase becomes RELOCATE:
the base stops, the full self-orientation runs from the new pose, and the interrupted phase resumes with its controller reset from the new pose
(the relocation time does not count against that phase's timeout). The clearance watch is not run during RELOCATE (the pose is not known then).
The navigation follower (NAV_CFG follow) runs in localizer mode too (N7, NAV-15): its route is planned from the estimate, and it is reset at the START
handover and after each relocation. N7 (NAV-15): no forward move before confidence, except the lidar-checked creep to clear space (NAV-40, allow_creep_while_lost True in the build).
START and RELOCATE turn in place, or creep only while the raw scan shows clear space ahead; the retry drive is off (SELF_ORIENTATION_SPECS
allow_forward_before_confident False). Before the drive (or the creep) resumes, the base is at
rest and the estimate's spreads are inside the confidence belt (LOCALIZER_SPECS drive_confident_pos_sd_m / drive_confident_heading_sd_rad); outside it the
stage stops with "not confident at handover" and the base does not drive.
"""

import math

import mujoco
import numpy as np

from src import base_pose_source
from src import robot_specs
from src import robot_sensors as rs                                  # door 1: the robot's own joints (sensors)
from src.localization_map import loose_furniture_bodies
from src.localizer_runtime import FAILED, STOPPING, TRACKING
from src.rate_limit import min_jerk, rate_limit
from src.scratch_state import robot_joint_addresses, scratch_state
from src.tilt_sensor import lean_trips                              # N3 (NAV-16): the lean limit test (the tilt sensor's reading in localizer mode)
from src.task_beaker_hotplate import arm_ids, home_targets, wrap
from src.task_config import NAV_CFG, STAGING_CFG, TASK_CFG
from src.world_model import make_sim_world_model


def _slew(cur, target, up, down, dt):
    """Moves a speed one step toward its target with separate acceleration and deceleration limits.

    The change is limited to up*dt when speeding up (|target| > |cur| and the same sign, or cur is 0) and to down*dt otherwise
    (slowing down or reversing).

    Args:
        cur (float): The current speed.
        target (float): The speed to approach.
        up (float): The largest rate of increase of the speed's magnitude, in speed units per second.
        down (float): The largest rate of decrease of the speed's magnitude (also used when reversing), in speed units per second.
        dt (float): The time step in seconds.

    Returns:
        float: The new speed, at most up*dt or down*dt away from `cur` and never beyond `target`.
    """
    speeding = abs(target) > abs(cur) and (cur == 0 or target * cur > 0)
    lim = (up if speeding else down) * dt
    return cur + max(-lim, min(lim, target - cur))


RESTORE_ON_RESUME = True      # tests set these False for the control runs [row M127 PENDING David: no decision recorded]
COMPENSATE_PAUSES = True  # True: the staging's timeouts do not count the time an operator had control [row M127 PENDING David: no decision recorded]


def _start_from_applied(S, obs):
    """Snap-back safety for the base: starts a controller from the Twist the loop applied last tick.

    The controllers slew from the Twist (linear speed in metres per second, yaw rate in radians per second) that the loop APPLIED
    last tick, not from their own memory of it. Normally they are the same numbers; after an operator has had control (the base was
    brought to rest, the controller was paused) the memory is stale and would make the first command a step to the old speed.
    Overwrites S["twist"].

    Args:
        S (dict): A controller's state dict; its "twist" entry is replaced.
        obs (dict): The observation; obs["applied"]["twist"] is the (linear, angular) Twist the loop applied.
    """
    S["twist"] = tuple(float(v) for v in obs["applied"]["twist"])


def _pose_controller(cfg, goal, max_lin, max_ang, tol_pos, tol_yaw, real_pos_tol, real_yaw_tol, max_reapproach):
    """Makes a go-to-pose controller: turn in place toward the goal, drive straight along the line to it, turn to the goal yaw.

    The legs are "TURN1" (turn toward the goal), "DRIVE" (straight line with cross-track correction), "TURN2" (turn to the goal yaw)
    and "SETTLE" (wait at rest; start again if the base drifted out of the aim). The pose must be within tol_pos / tol_yaw (the aim)
    with the base at rest for drive_settle_s; after max_reapproach corrective re-approaches a pose that is not within the aim but is
    within real_pos_tol / real_yaw_tol still counts as arrived; one that is not within those is a failure.

    Args:
        cfg (dict): The staging configuration (STAGING_CFG); uses drive_ang_decel, drive_creep_ang, drive_turn_first_tol,
            drive_lin_decel, drive_creep_lin, drive_cross_track_gain, drive_steer_max, drive_steer_gain, drive_settle_s,
            drive_lin_accel and drive_ang_accel.
        goal (tuple): The goal pose (x, y, yaw) of the base in the world frame, in metres, metres and radians.
        max_lin (float): The largest forward speed, in metres per second.
        max_ang (float): The largest yaw rate, in radians per second.
        tol_pos (float): The aimed position tolerance, in metres.
        tol_yaw (float): The aimed yaw tolerance, in radians.
        real_pos_tol (float): The position tolerance that still counts as arrived after the re-approaches ran out, in metres.
        real_yaw_tol (float): The yaw tolerance that still counts as arrived after the re-approaches ran out, in radians.
        max_reapproach (int): The number of corrective re-approaches allowed before the controller accepts or fails.

    Returns:
        dict: "reset" (callable): reset(x, y, yaw) starts a new approach from the given base pose (metres, metres, radians).
            "step" (callable): step(obs, t, dt) -> (commands, status). `commands` is a list holding one base command
                {"mode": "base", "twist": (linear metres per second, angular radians per second)}, or [] when the status is "failed"; `status` is "running",
                "arrived" or "failed" (S["fail"] says why).
            "S" (dict): The controller state: "leg" (str, "TURN1", "DRIVE", "TURN2" or "SETTLE"), "twist" (the last Twist), "ok_since"
                (time the pose first held within the aim at rest, or None), "reapproach" (int, re-approaches so far), "line"
                ((x, y, heading) where the straight leg started, or None), "first_turn" (degrees turned toward the goal at the
                start, or None), "final_turn" (degrees of the in-place turn at the goal, or None), "fail" (message or None) and
                "aim_missed" (bool, True if it arrived within the real tolerance but not the aim).
    """
    gx, gy, gyaw = goal
    S = {"leg": "TURN1", "twist": (0.0, 0.0), "ok_since": None, "reapproach": 0, "line": None, "first_turn": None, "final_turn": None,
         "fail": None, "aim_missed": False}

    def reset(x, y, yaw):
        """Starts a new approach: clears the state and picks the first leg.

        The first leg is "TURN1" if the base is at least tol_pos from the goal, else "TURN2". Changes S in the enclosing scope.

        Args:
            x (float): The base x position in the world frame, in metres.
            y (float): The base y position in the world frame, in metres.
            yaw (float): The base yaw in radians. Not used.
        """
        S.update(leg="TURN1" if math.hypot(gx - x, gy - y) >= tol_pos else "TURN2", twist=(0.0, 0.0), ok_since=None, reapproach=0,
                 line=None, first_turn=None, final_turn=None, fail=None, aim_missed=False)

    def turn_rate(err, tol_leg):
        """Gives the yaw rate for turning in place toward a heading error, slowing down as the error shrinks.

        The size is sqrt(2 * drive_ang_decel * (|err| - 0.3 * tol_leg)), at most max_ang and at least min(drive_creep_ang, max_ang).

        Args:
            err (float): The heading error to remove, in radians; its sign gives the turn direction.
            tol_leg (float): The tolerance of this turn, in radians.

        Returns:
            float: The commanded yaw rate in radians per second, with the sign of `err`.
        """
        w = math.sqrt(2 * cfg["drive_ang_decel"] * max(abs(err) - 0.3 * tol_leg, 0.0))
        return math.copysign(max(min(w, max_ang), min(cfg["drive_creep_ang"], max_ang)), err)

    def step(obs, t, dt):
        """Runs one control tick of the go-to-pose controller.

        Reads obs["base_pose"] and obs["applied"]["twist"]; changes S in the enclosing scope (leg, twist, the settle clock, the
        re-approach count, the recorded turns, the failure message). It moves from "TURN1" to "DRIVE" when the heading error is below
        drive_turn_first_tol; the straight leg steers at the line from its start to the goal (cross-track gain, steering limit), turns
        again if the heading is more than 20 degrees off the line while farther than 0.3 m, and stops when within tol_pos or past the
        goal; "TURN2" turns to the goal yaw; "SETTLE" waits at rest for drive_settle_s, re-approaching if the base drifted out of the aim.

        Args:
            obs (dict): The observation; uses "base_pose" ((x, y, yaw), metres and radians) and "applied" ("twist").
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            tuple: (commands, status). `commands` is a list with one {"mode": "base", "twist": (linear, angular)} command, or an
            empty list when the status is "failed". `status` is "running", "arrived" or "failed".
        """
        _start_from_applied(S, obs)
        x, y, yaw = obs["base_pose"]
        dist = math.hypot(gx - x, gy - y)
        bearing = math.atan2(gy - y, gx - x)
        leg = S["leg"]
        lin_t = ang_t = 0.0
        if leg == "TURN1":
            if dist < tol_pos:
                leg = "TURN2"
            else:
                err = wrap(bearing - yaw)
                if S["first_turn"] is None:
                    S["first_turn"] = math.degrees(err)
                if abs(err) < cfg["drive_turn_first_tol"]:
                    leg = "DRIVE"
                    S["line"] = (x, y, bearing)                  # the straight leg follows this line to the goal
                else:
                    ang_t = turn_rate(err, cfg["drive_turn_first_tol"])
        if leg == "DRIVE":
            sx, sy, lh = S["line"]
            ux, uy = math.cos(lh), math.sin(lh)
            along_rem = (gx - x) * ux + (gy - y) * uy            # distance left along the line
            lateral = -(x - sx) * uy + (y - sy) * ux             # left of the line is positive
            if dist < tol_pos:
                leg = "TURN2"
            elif along_rem < 0.0:                                # went past the goal without arriving: stop, SETTLE will re-approach
                leg = "TURN2"
            else:
                v = math.sqrt(2 * cfg["drive_lin_decel"] * max(dist - 0.3 * tol_pos, 0.0))
                lin_t = max(min(v, max_lin), min(cfg["drive_creep_lin"], max_lin))
                # heading plus cross-track correction (Stanley): aim at the line, a little further along it the further off it we are
                want = lh - math.atan2(cfg["drive_cross_track_gain"] * lateral, max(S["twist"][0], 0.1))
                err = wrap(want - yaw)
                ang_t = max(-cfg["drive_steer_max"], min(cfg["drive_steer_max"], cfg["drive_steer_gain"] * err))
                if abs(wrap(lh - yaw)) > math.radians(20) and dist > 0.3:     # knocked far off course: turn again
                    leg = "TURN1"
                    lin_t = ang_t = 0.0
        if leg == "TURN2":
            err = wrap(gyaw - yaw)
            if S["final_turn"] is None:
                S["final_turn"] = math.degrees(err)              # the in-place turn at the goal
            if abs(err) < tol_yaw:
                leg = "SETTLE"
            else:
                ang_t = turn_rate(err, tol_yaw)
        if leg == "SETTLE":
            lin, ang = S["twist"]
            yaw_err = abs(wrap(gyaw - yaw))
            at_rest = abs(lin) < 1e-9 and abs(ang) < 1e-9
            in_tol = dist < tol_pos and yaw_err < tol_yaw
            if not in_tol and at_rest:                           # drifted out after stopping: re-approach, or give up
                S["reapproach"] += 1
                S["ok_since"] = None
                if S["reapproach"] > max_reapproach:
                    if dist < real_pos_tol and yaw_err < real_yaw_tol:
                        S["aim_missed"] = True                   # not within the tighter aim, but within the tolerance: accepted
                        S["leg"] = leg
                        return [{"mode": "base", "twist": (0.0, 0.0)}], "arrived"
                    S["fail"] = (f"the base is not within {real_pos_tol * 100:.0f} cm / {math.degrees(real_yaw_tol):.0f} deg of the staging "
                                 f"pose after {max_reapproach} corrective re-approaches (now {dist * 1000:.1f} mm, {math.degrees(yaw_err):.2f} deg)")
                    return [], "failed"
                S["final_turn"] = None
                leg = "TURN1" if dist >= tol_pos else "TURN2"
            elif in_tol and at_rest:
                if S["ok_since"] is None:
                    S["ok_since"] = t
                if t - S["ok_since"] >= cfg["drive_settle_s"]:
                    S["leg"] = leg
                    return [{"mode": "base", "twist": (0.0, 0.0)}], "arrived"
        S["leg"] = leg
        lin, ang = S["twist"]
        lin = _slew(lin, lin_t, cfg["drive_lin_accel"], cfg["drive_lin_decel"], dt)
        ang = _slew(ang, ang_t, cfg["drive_ang_accel"], cfg["drive_ang_decel"], dt)
        S["twist"] = (lin, ang)
        return [{"mode": "base", "twist": (lin, ang)}], "running"

    return {"reset": reset, "step": step, "S": S}


def _creep_controller(cfg, goal, tol_pos, tol_yaw, real_pos_tol, real_yaw_tol, max_pos, max_yaw, nav_cfg=None):
    """Makes the creep-speed base controller for the arms-out final approach (staging phase CREEP_IN).

    The stages are "CHECK", "BACK" (at most once: back off when the sideways error at the start is above creep_handover_lateral_max_mm, to get room for the S), "YAW" (a creep-speed
    yaw turn in place when the yaw error is above tol_yaw), "MOVE" (creep-speed straight move, with a gentle S when nav_cfg is given) and "SETTLE" (at rest, the final check).

    The gentle S (NAV-63): at the start of MOVE the sideways error e0 and the along distance d0 are fixed. The base then follows the line
    e(u) = e0 (1 - smoothstep(u)) with u the progress along d0, so its heading offset from the goal heading is about e0 6 u (1 - u) / d0 (peak 1.5 e0 / d0, capped at
    creep_s_max_deg) and it ends straight on the goal line with the goal heading. A feedback on the error to that line (creep_s_k_lat) and the steer gain give the yaw rate.
    Without nav_cfg the MOVE steers only to the goal heading (the old creep, no sideways correction).

    Args:
        cfg (dict): The staging configuration (STAGING_CFG); uses drive_creep_ang, drive_creep_lin, drive_settle_s, drive_lin_accel,
            drive_lin_decel, drive_ang_accel and drive_ang_decel.
        goal (tuple): The goal pose (x, y, yaw) of the base in the world frame, in metres, metres and radians.
        tol_pos (float): The aimed along-heading position tolerance, in metres.
        tol_yaw (float): The aimed yaw tolerance, in radians.
        real_pos_tol (float): The position tolerance at the end and the largest sideways error at the start, in metres.
        real_yaw_tol (float): The yaw tolerance at the end, in radians.
        max_pos (float): The largest along-heading error that may be corrected, in metres.
        max_yaw (float): The largest yaw error that may be corrected, in radians (during the S: plus creep_s_max_deg).
        nav_cfg (dict or None): NAV_CFG (the S, the back-off). None: no sideways correction and no back-off (the old creep).

    Returns:
        dict: "step" (callable): step(obs, t, dt) -> (commands, status), the same two-item result as the step of _pose_controller
            ("running", "arrived" or "failed").
            "S" (dict): The controller state: "stage" (str), "twist" (the last Twist), "ok_since" (time the pose first held at rest,
                or None), "fail" (message or None; says why it failed), "backoffs" (count), "plan" ((d0, e0) of the S, or None),
                "s_max_deg" (largest heading offset from the goal heading during the S, degrees) and "lateral_start_mm" (the sideways error at the first CHECK, mm).
    """
    gx, gy, gyaw = goal
    S = {"stage": "CHECK", "twist": (0.0, 0.0), "ok_since": None, "fail": None, "backoffs": 0, "plan": None, "s_max_deg": 0.0, "lateral_start_mm": None, "back_target": None}
    s_max = math.radians(nav_cfg["creep_s_max_deg"]) if nav_cfg is not None else 0.0

    def errors(obs):
        """Gives the base pose error to the goal in the base's own frame.

        Args:
            obs (dict): The observation; uses obs["base_pose"] ((x, y, yaw), metres and radians).

        Returns:
            tuple: (along, lateral, yaw_err) in metres, metres and radians. along is positive when the goal is ahead of the base,
            lateral is positive when the goal is to the base's left, and yaw_err is the goal yaw minus the base yaw wrapped to
            (-pi, pi].
        """
        x, y, yaw = obs["base_pose"]
        ex, ey = gx - x, gy - y
        return ex * math.cos(yaw) + ey * math.sin(yaw), -ex * math.sin(yaw) + ey * math.cos(yaw), wrap(gyaw - yaw)   # along, lateral (left +), yaw

    def step(obs, t, dt):
        """Runs one control tick of the creep-speed correction.

        Reads obs["base_pose"] and obs["applied"]["twist"]; changes S in the enclosing scope. In "CHECK" it fails if the along error is above max_pos, the yaw error
        above max_yaw, the sideways error above real_pos_tol, or the sideways error cannot be taken by the S within creep_s_max_deg; it goes to "BACK" first when the sideways error is
        above creep_handover_lateral_max_mm (once). "BACK" drives back at the creep speed until the along error has grown by creep_backoff_m. "YAW" turns at the creep rate until the
        yaw error is below tol_yaw; "MOVE" drives at the creep speed until the along error is below tol_pos (steering on the S); "SETTLE" waits at rest for drive_settle_s and fails if the
        final error is outside real_pos_tol / real_yaw_tol.

        Args:
            obs (dict): The observation; uses "base_pose" ((x, y, yaw), metres and radians) and "applied" ("twist").
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            tuple: (commands, status). `commands` is a list with one {"mode": "base", "twist": (linear, angular)} command, or an
            empty list when the status is "failed". `status` is "running", "arrived" or "failed".
        """
        _start_from_applied(S, obs)
        along, lateral, yaw_err = errors(obs)
        if S["stage"] == "CHECK":
            if S["lateral_start_mm"] is None:
                S["lateral_start_mm"] = 1000 * lateral
            if abs(along) > max_pos or abs(yaw_err) > max_yaw or abs(lateral) > real_pos_tol:
                S["fail"] = (f"the correction with the arm extended would be too large or sideways (along {along * 1000:+.1f} mm, sideways {lateral * 1000:+.1f} mm, "
                             f"yaw {math.degrees(yaw_err):+.2f} deg; allowed along {max_pos * 1000:.0f} mm, sideways {real_pos_tol * 1000:.0f} mm, yaw {math.degrees(max_yaw):.1f} deg)")
                return [], "failed"
            if nav_cfg is not None and abs(lateral) > nav_cfg["creep_handover_lateral_max_mm"] / 1000 and S["backoffs"] < nav_cfg["creep_backoff_max"]:
                S["backoffs"] += 1                                          # NAV-64: a sideways error at the hand-over above the limit: back off first, then the S has room
                S["back_target"] = along + nav_cfg["creep_backoff_m"]
                S["stage"] = "BACK"
            elif nav_cfg is not None and along > 1e-3 and 1.5 * abs(lateral) / along > s_max:
                S["fail"] = (f"the sideways error {lateral * 1000:+.1f} mm cannot be taken by the gentle S over {along * 1000:.0f} mm within {nav_cfg['creep_s_max_deg']:.1f} deg of heading")
                return [], "failed"
            else:
                S["stage"] = "YAW"
        elif S["stage"] == "BACK":
            if along >= S["back_target"]:
                S["stage"] = "CHECK"                                        # back at the new distance: check the sideways error again (the back-off is used up)
                return step(obs, t, dt)
        elif abs(yaw_err) > max_yaw + (s_max if S["plan"] is not None else 0.0):   # a kick or drift during the creep: the arms are out, a big turn would sweep them
            S["fail"] = f"the yaw error with the arms out grew to {math.degrees(yaw_err):+.2f} deg (allowed {math.degrees(max_yaw):.1f} deg)"
            return [], "failed"
        lin_t = ang_t = 0.0
        if S["stage"] == "BACK":
            lin_t = -cfg["drive_creep_lin"]                                 # straight back at the creep speed (no steer: the heading is the goal's)
        if S["stage"] == "YAW":
            if abs(yaw_err) < tol_yaw:
                S["stage"] = "MOVE"
            else:
                ang_t = math.copysign(cfg["drive_creep_ang"], yaw_err)
        if S["stage"] == "MOVE":
            bx, by = obs["base_pose"][0], obs["base_pose"][1]
            d_goal = (gx - bx) * math.cos(gyaw) + (gy - by) * math.sin(gyaw)          # the distance to the goal along the GOAL heading (the S's frame; the base-frame along differs by the heading offset times the lateral)
            e_line = -(bx - gx) * math.sin(gyaw) + (by - gy) * math.cos(gyaw)         # the base's offset to the left of the goal line (m), in the goal frame
            if S["plan"] is None:
                S["plan"] = (max(d_goal, 1e-3), e_line)                     # the S starts here: the distance d0 and the offset e0 (left +) of the goal line
            if abs(along) < tol_pos:
                S["stage"] = "SETTLE"
            else:
                lin_t = math.copysign(cfg["drive_creep_lin"], along)
                if nav_cfg is not None and along > 0:                       # NAV-63: the gentle S (forward)
                    d0, e0 = S["plan"]
                    u = min(max(1.0 - d_goal / d0, 0.0), 1.0)               # progress along the S, 0 at the start, 1 at the goal line
                    smooth_u = 3.0 * u * u - 2.0 * u ** 3
                    e_ref = e0 * (1.0 - smooth_u)
                    o_ff = -e0 * 6.0 * u * (1.0 - u) / d0                   # the S's heading offset from the goal heading (rad)
                    e_left = e_line
                    o = wrap(yaw_err * -1.0)                                # the base's heading offset from the goal heading (rad)
                    fade = min(1.0, (1.0 - u) / nav_cfg["creep_s_fade_frac"])   # the lateral feedback fades out over the last part of the S: a few mm left at the end must not turn into a heading error there
                    o_des = max(-s_max, min(s_max, o_ff - fade * nav_cfg["creep_s_k_lat"] * (e_left - e_ref)))
                    S["s_max_deg"] = max(S["s_max_deg"], abs(math.degrees(o)))
                    dofds = -e0 * 6.0 * (1.0 - 2.0 * u) / (d0 * d0)         # the S's heading rate per metre (the feed-forward: the yaw loop alone lags the S by about 1 s of travel)
                    ang_t = lin_t * dofds + nav_cfg["creep_s_steer_gain"] * (o_des - o)
                    ang_t = max(-cfg["drive_creep_ang"], min(cfg["drive_creep_ang"], ang_t))
                elif abs(yaw_err) > tol_yaw:                                # steer while creeping: a yaw error that appears on the way is turned away at the creep rate
                    ang_t = math.copysign(cfg["drive_creep_ang"], yaw_err)
        if S["stage"] == "SETTLE":
            lin, ang = S["twist"]
            if abs(lin) < 1e-9 and abs(ang) < 1e-9:
                pos_err = math.hypot(gx - obs["base_pose"][0], gy - obs["base_pose"][1])
                if pos_err < real_pos_tol and abs(yaw_err) < real_yaw_tol:
                    if S["ok_since"] is None:
                        S["ok_since"] = t
                    if t - S["ok_since"] >= cfg["drive_settle_s"]:
                        return [{"mode": "base", "twist": (0.0, 0.0)}], "arrived"
                else:
                    S["fail"] = f"after the creep correction the base is still {pos_err * 1000:.1f} mm / {math.degrees(abs(yaw_err)):.2f} deg off"
                    return [], "failed"
        lin, ang = S["twist"]
        lin = _slew(lin, lin_t, cfg["drive_lin_accel"], cfg["drive_lin_decel"], dt)
        ang = _slew(ang, ang_t, cfg["drive_ang_accel"], cfg["drive_ang_decel"], dt)
        S["twist"] = (lin, ang)
        return [{"mode": "base", "twist": (lin, ang)}], "running"

    return {"step": step, "S": S}


def staging_approach_xy(task_cfg=TASK_CFG):
    """Gives the approach spot of the staging: the staging pose moved back along its heading by task_cfg["staging_approach_back_m"].

    DRIVE (arms at home) ends there and CREEP_IN covers the last stretch to the staging pose at creep speed.

    Args:
        task_cfg (dict): The task configuration; uses "staging_xy", "staging_yaw" and "staging_approach_back_m" (None or missing: no creep-in).

    Returns:
        tuple or None: (x, y) in metres, or None when there is no creep-in.
    """
    back = task_cfg.get("staging_approach_back_m")
    if not back:
        return None
    gx, gy = task_cfg["staging_xy"]
    return (gx - back * math.cos(task_cfg["staging_yaw"]), gy - back * math.sin(task_cfg["staging_yaw"]))


def make_staging_source(model, data, task_cfg=TASK_CFG, cfg=STAGING_CFG, nav_cfg=NAV_CFG, world=None):
    """Makes the staging source: it drives the robot from the spawn state to the HANDOFF state, phase by phase.

    The phases are ARMS, PEDESTAL, DRIVE, (CREEP_IN,) and DONE (see the module docstring). The source keeps
    its internal bookkeeping in three dicts of the enclosing scope: `state` (public, below), `P` (phase machinery: "entered", "still_since"
    (time the settle condition first held), "u" (ARMS time fraction), "path" (ARMS joint-space
    waypoints), "last_arm" (the last arm targets sent), "corr" (the record of the running correction), "lim_grip" (rate-limit the gripper
    after a hand-back), "paused" (seconds an operator had control), "last_t" (time of the previous step), "restore" (a restore after a
    hand-back is pending)) and `M` (measurements for observe() and report()).

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live simulation data. Read only for the robot's own joints (src/robot_sensors); every distance and lean is
            measured on a scratch state built from those joints and the world model (never on data itself).
        world (WorldModel or None): The world model, kept refreshed by its owner (it gives the base pose and the loose furniture). None builds
            the simulator-fed world model (STAND-IN, src/world_model.make_sim_world_model) and refreshes it before each measurement.
        task_cfg (dict): The task configuration (src/task_config.py); uses "staging_xy" and "staging_yaw" (the goal base pose,
            metres and radians), "spawn_xy" (metres), "pedestal_q" (metres), "home_q_left" and "home_q_right" (joint angles in radians) and the
            optional "home_variation_rad" and "home_variation_seed" (see home_targets()).
            Defaults to TASK_CFG.
        cfg (dict): The staging configuration (STAGING_CFG): the speeds, ramps, tolerances, settle values and timeouts of the phases.
            Defaults to STAGING_CFG.
        nav_cfg (dict): NAV_CFG. With nav_cfg["follow"] True the DRIVE phase plans a route with the navigation core and drives it with the follower (src/nav_follower.py), then today's go-to-pose controller
            settles the arrival; False (the default) is today's scripted DRIVE, unchanged. Defaults to NAV_CFG.

    Returns:
        dict: The source, with the keys:
            "name" (str): "staging".
            "step" (callable): step(obs) -> list of commands, for one control tick. Returns [] once the stage is done or has an
                error. A command is {"mode": "base", "twist": (linear metres per second, angular radians per second)}, {"mode": "pedestal", "height": metres},
                {"mode": "arms", "arm_targets": {side: 7 joint angles in radians}, "gripper": {side: finger opening in metres}}.
            "state" (dict): The public state: "phase" (str), "done" (bool), "error" (str or None; a failure message, which the runner
                turns into STAGING_FAILED), "phases" ({name: {"start", "end", "p0", "paused_s"}}: start and end simulation times in
                seconds, p0 the operator time before the phase and paused_s the operator time within it), "arrival" (None, or
                {"pos_err" (metres), "yaw_err_deg", "ok" (bool)} at the end of DRIVE), "first_turn_deg" and "final_turn_deg" (degrees
                turned at the start and end of DRIVE), "planned_final_turn_deg" (the final turn the straight line from the spawn
                implies), "reapproaches" (int) and "corrections" (list of records {"phase", "needed" (bool), "before", "after" (pose error dicts, see pose_err),
                "duration_s", "status" (str), "next" (the phase that follows), "min_base_clearance_mm", "min_arm_clearance_mm"}).
            "observe" (callable): observe(obs) -> None; records the base drift per phase and the clearance during DRIVE.
            "report" (callable): report() -> dict, the staging part of the episode summary.
            "resume" (callable): resume() -> None; called when an operator hands control back.
            "restore_step" (callable): restore_step(obs, t, dt) -> (commands, finished); see restore_step() below.
            "done" (callable): done() -> bool; True once the phase is DONE.
            "error" (callable): error() -> str | None; the failure message, if any.
            "phase" (callable): phase() -> str; the current phase, "DONE" once finished.
            "restore" (callable): restore(obs) -> None | (commands, finished); None unless a restore after a hand-back is pending.
            "failure_outcome" (str): "STAGING_FAILED", the episode outcome when this stage fails.
            "report_top_level" (bool): True; the keys of report() go to the top level of the episode summary.
    """
    sides = ("left", "right")
    arm_idx = {sd: arm_ids(model, sd) for sd in sides}
    home = home_targets(model, task_cfg)          # the home pose of both arms, with the random variation (if configured) drawn once here
    ped_vadr = int(model.joint(robot_specs.PEDESTAL_SPECS["joints"][0]).dofadr[0])
    gx, gy = task_cfg["staging_xy"]
    gyaw = task_cfg["staging_yaw"]
    goal = (gx, gy, gyaw)                         # the staging pose (where the hand-off happens)
    approach = staging_approach_xy(task_cfg)
    two_step = approach is not None
    px, py = approach if two_step else (gx, gy)                                 # the approach spot: DRIVE (arms at home) goes here, CREEP_IN then goes to the staging pose
    goal0 = (px, py, gyaw)
    after_drive = "CREEP_IN" if two_step else "DONE"
    spawn = task_cfg["spawn_xy"]
    planned_heading = math.atan2(py - spawn[1], px - spawn[0])
    state = {"phase": "ARMS", "done": False, "error": None, "phases": {}, "arrival": None, "final_turn_deg": None,
             "planned_final_turn_deg": math.degrees(wrap(gyaw - planned_heading)), "first_turn_deg": None, "reapproaches": 0,
             "corrections": [], "home_q": {sd: [float(v) for v in home[sd]] for sd in sides}, "arms_path_clearance_mm": None}
    P = {"entered": False, "still_since": None, "u": 0.0, "last_arm": None, "path": None,
         "corr": None, "lim_grip": False, "paused": 0.0, "last_t": None, "restore": False,
         "resume": None, "reloc_t0": None}
    pos_tol, yaw_tol = cfg["drive_pos_tol"], cfg["drive_yaw_tol"]
    frac = cfg["correction_aim_frac"]
    drive_ctl = _pose_controller(cfg, goal0, cfg["drive_max_lin_vel"], cfg["drive_max_ang_vel"], pos_tol, yaw_tol, pos_tol, yaw_tol,
                                 cfg["drive_max_reapproach"])
    creep_ctl = _creep_controller(cfg, goal, frac * pos_tol, frac * yaw_tol, pos_tol, yaw_tol, cfg["creep_in_max_pos"], cfg["correction_arms_max_yaw"], nav_cfg)
    loc_rt = base_pose_source.localizer_runtime()   # navigation stage 6 (NAV-10): the robot's own localizer when base_pose_source is "localizer"; None for the stand-in
    tilt = None if loc_rt is None else getattr(loc_rt, "tilt", None)   # N3 (NAV-16): the localizer's simulated IMU (localizer mode); None for the stand-in or a belief
    FIRST_DRIVE = "DRIVE" if loc_rt is None else "START"   # the phase after PEDESTAL
    drive_ctl["started"] = False
    nav = {"ctl": None, "build_s": 0.0}

    def nav_build():
        """Builds the navigation grid (the robot's footprint at the drive pedestal height with the arms at home; the obstacles are the lab map's fixtures and the world model's furniture, NAV-14) and the route follower. Imports lazily."""
        import time
        from src.fixture_map import fixtures
        from src.nav_footprint import planner_obstacles, robot_footprint
        from src.nav_follower import route_controller
        from src.nav_grid import NavGrid
        from src.nav_smooth import FineRaster, plan_route
        t0 = time.time()
        sn = scene_now()                                            # also refreshes the world model (the loose furniture entries are current)
        fp = robot_footprint(model, sn, task_cfg["pedestal_q"])
        obstacles = planner_obstacles(fixtures(), world, nav_cfg)   # NAV-14 (N2): was obstacles_from_model(model, sn), the scene's static geoms
        xs = np.concatenate([np.asarray(o["outline"])[:, 0] for o in obstacles])
        ys = np.concatenate([np.asarray(o["outline"])[:, 1] for o in obstacles])
        bounds = (math.floor(xs.min()) - 0.5, math.ceil(xs.max()) + 0.5, math.floor(ys.min()) - 0.5, math.ceil(ys.max()) + 0.5)
        grid = NavGrid(fp["polygon"], nav_cfg, bounds, fp["h_top"])
        grid.rebuild(obstacles)
        fine = FineRaster(obstacles, grid.origin, (bounds[1] - bounds[0], bounds[3] - bounds[2]), fp["polygon"], grid.blocks_floor)

        def clearance_at(x, y):
            ix, iy = grid.cell_of((x, y))
            ix, iy = min(max(ix, 0), grid.shape[1] - 1), min(max(iy, 0), grid.shape[0] - 1)
            return float(grid.dist[iy, ix] - grid.r_in)
        nav["ctl"] = route_controller(nav_cfg, lambda x, y, yaw: plan_route(grid, fine, (x, y, yaw), goal0, nav_cfg), drive_ctl, clearance_at, max_ang=nav_cfg["rotate_to_heading_angular_vel"])
        nav["build_s"] = time.time() - t0
        nav["footprint"] = {"r_in": fp["r_in"], "r_out": fp["r_out"], "h_top": fp["h_top"]}

    # Clearances to everything in the scene: the fixed scene (the walls, the bench, the hotplate; MAP fixtures, the scene file's poses) and the loose furniture (WORLD
    # MODEL entries, placed from the world model); the robot's own geoms, and the objects (the beaker) that are not loose furniture, are left out as before. Measured on a
    # scratch state (scene_now), watched while the arms move and while the robot drives. Pairs farther apart than the look-up distance are skipped by their bounding spheres.
    own_world = world is None
    if own_world:
        world = make_sim_world_model(model, data, task_cfg)          # STAND-IN: exact sim truth until perception / the localizer exists
    robot_qadr = list(robot_joint_addresses(model).keys())
    loose_bodies = set(loose_furniture_bodies(model))
    root_id = model.body("base_link").id
    base_names = ["base_link", "right_link", "left_Link", "right_front_link", "right_rear_link", "left_front_link", "left_rear_link"]

    def _under_root(b):
        while b > 0:
            if b == root_id:
                return True
            b = int(model.body_parentid[b])
        return False

    def _free_body(b):
        r = int(model.body_rootid[b])
        return r > 0 and model.body_jntnum[r] > 0 and int(model.jnt_type[model.body_jntadr[r]]) == int(mujoco.mjtJoint.mjJNT_FREE)

    def scene_now():
        """The scratch state now: the robot's own joints as the sensors read them (src/robot_sensors), the base pose and the loose furniture from the world
        model, the fixed scene at the model's poses (MAP). Kinematics computed. The live state is never measured. Rebuilt on each call."""
        world.refresh(float(rs.clock(data)))                        # the loose furniture settles after the world model was built: its entries are read again here (STAND-IN sources)
        q = dict(zip(robot_qadr, rs.joint_angles(data, robot_qadr)))
        return scratch_state(model, world, q)

    base_geoms = [g for g in range(model.ngeom) if model.body(int(model.geom_bodyid[g])).name in base_names]
    arm_geoms = [g for g in range(model.ngeom) if model.geom_group[g] == 3 and model.body(int(model.geom_bodyid[g])).name.startswith("openarm_")
                 and not model.body(int(model.geom_bodyid[g])).name.endswith("link0")]            # both arms
    world_geoms = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g]) and int(model.geom_type[g]) != int(mujoco.mjtGeom.mjGEOM_PLANE)
                   and not _under_root(int(model.geom_bodyid[g])) and (not _free_body(int(model.geom_bodyid[g])) or int(model.geom_bodyid[g]) in loose_bodies)]
    bench_geoms = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) == model.body("bench").id]
    ft = np.zeros(6)
    look = 1.0
    W = {"base": None, "arm": None, "tick": 0, "min_base": {}, "min_arm": {}}
    lean_max = {}

    def clearances(d_=None):
        """Measures how close the base and the arms are to anything in the scene.

        Args:
            d_ (mujoco.MjData or None): The data to measure in (forward kinematics done). Defaults to None: the scratch state of scene_now().

        Returns:
            tuple: (base, arm) smallest distances in metres between the base geoms and the world geoms, and between the arms' geoms (both arms, collision group 3, without link0, so
            the forearms and hands are included) and the world geoms. A negative value means penetration; distances are looked up to 1.0 m (so 1.0 means nothing within 1 m).
        """
        d_ = scene_now() if d_ is None else d_

        # metres: the vectorised pruning bound below can differ from the scalar one only by rounding (about 1e-15 m), so a pair within this distance
        # of the best so far is decided by the original scalar test, and the result is the same as before. Implementation detail, not a decided value.
        PRUNE_EPS = 1e-9

        def nearest(A):
            best = look
            if not A or not world_geoms:
                return best
            Pa, Pw = d_.geom_xpos[A], d_.geom_xpos[world_geoms]       # copies of the same rows the original loop read one pair at a time
            ra, rw = model.geom_rbound[A], model.geom_rbound[world_geoms]
            # the pruning bound of every pair at once (centre distance minus both bounding radii), in the same order as the loops below
            lb = (np.linalg.norm(Pa[:, None, :] - Pw[None, :, :], axis=2) - ra[:, None] - rw[None, :]).tolist()
            for i, a in enumerate(A):
                row = lb[i]
                for j, b in enumerate(world_geoms):
                    v = row[j]
                    if v > best + PRUNE_EPS:            # clearly beyond the best so far: the original test skips it too
                        continue
                    if v >= best - PRUNE_EPS and np.linalg.norm(Pa[i] - Pw[j]) - ra[i] - rw[j] > best:
                        continue                         # too close to call: the original scalar test decides
                    best = min(best, mujoco.mj_geomDistance(model, d_, a, b, look, ft))
            return best
        return nearest(base_geoms), nearest(arm_geoms)

    def watch(phase):
        """Measures the clearances (every cfg["watch_every_ticks"] ticks, else the last values stay) and keeps their minima per phase in W.

        Args:
            phase (str): The current phase.

        Returns:
            tuple: (base, arm) clearances in metres, from the latest measurement.
        """
        if W["base"] is None or W["tick"] % cfg["watch_every_ticks"] == 0:
            W["base"], W["arm"] = clearances()
            W["min_base"][phase] = min(W["min_base"].get(phase, 9.0), W["base"])
            W["min_arm"][phase] = min(W["min_arm"].get(phase, 9.0), W["arm"])
        W["tick"] += 1
        return W["base"], W["arm"]

    TILT = {"deg": None}   # N3 (NAV-16): this tick's reading of the simulated IMU in localizer mode (set in step())

    def lean_deg():
        """The tilt of base_link from the vertical, in degrees. Sim-truth mode: the world model's base quaternion (the true tilt). Localizer mode: this
        tick's reading of the simulated IMU (src/tilt_sensor.py, N3, NAV-16), since the world model's quaternion is the level estimate there.

        Raises:
            RuntimeError: In localizer mode when the localizer has no tilt sensor (the check cannot run; there is no silent level fallback).
        """
        if loc_rt is not None:
            if tilt is None:
                raise RuntimeError("localizer mode: the localizer has no tilt sensor (N3, NAV-16), so the lean check cannot run")
            return TILT["deg"]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.asarray(world.base_pose().quat, float))
        return math.degrees(math.acos(max(-1.0, min(1.0, float(R[8])))))

    def close_phase(t):
        """Ends the current phase's record: stores its end time and the operator time inside it.

        Does nothing if the phase has no record. Changes state["phases"][phase] ("end", "paused_s") in the enclosing scope.

        Args:
            t (float): The simulation time in seconds.
        """
        rec = state["phases"].get(state["phase"])
        if rec is not None:
            rec["end"], rec["paused_s"] = t, P["paused"] - rec["p0"]

    def elapsed(t):
        """Gives the time spent in the current phase, not counting the time an operator had control.

        The operator time is left out so that a phase does not time out because of it.

        Args:
            t (float): The simulation time in seconds.

        Returns:
            float: Seconds in the current phase.
        """
        rec = state["phases"][state["phase"]]
        return t - rec["start"] - (P["paused"] - rec["p0"])

    def enter(name, t):
        """Ends the current phase and starts another.

        Closes the current phase, sets state["phase"], opens its record in state["phases"] and clears P["still_since"].

        Args:
            name (str): The phase to enter.
            t (float): The simulation time in seconds.
        """
        close_phase(t)
        state["phase"] = name
        state["phases"][name] = {"start": t, "end": None, "p0": P["paused"]}
        P.update(still_since=None)
        if loc_rt is not None:
            print(f"  [phase] t={t:.2f} enter {name}", flush=True)   # localizer mode: the phase log line (the run logs show the handover order)

    def finish_stage(t):
        """Ends the staging: enters DONE and sets state["done"] (the handoff)."""
        enter("DONE", t)
        state["done"] = True

    def still_for(t, ok, dwell):
        """Tells whether a condition has held for a given time.

        Uses and changes P["still_since"] in the enclosing scope: it is cleared when `ok` is false and set to `t` when `ok` first
        becomes true.

        Args:
            t (float): The simulation time in seconds.
            ok (bool): Whether the condition holds now.
            dwell (float): How long it must have held, in seconds.

        Returns:
            bool: True once `ok` has held for `dwell` seconds.
        """
        if not ok:
            P["still_since"] = None
            return False
        if P["still_since"] is None:
            P["still_since"] = t
        return t - P["still_since"] >= dwell

    def fail(t, msg):
        """Records a staging failure and ends the current phase's record.

        Args:
            t (float): The simulation time in seconds.
            msg (str): The failure message, stored in state["error"].
        """
        state["error"] = msg
        close_phase(t)

    def pose_err(obs):
        """Gives the base pose error to the staging pose, in the staging pose's frame.

        Args:
            obs (dict): The observation; uses obs["base_pose"] ((x, y, yaw), metres and radians).

        Returns:
            dict: "pos_mm" (distance to the staging position, millimetres), "yaw_deg" (base yaw minus staging yaw, wrapped, degrees),
            "along_mm" (positive when the base is short of the staging pose, i.e. farther from the bench) and "lateral_mm" (positive
            when the staging pose is to the base's left); both in millimetres along and across the staging heading.
        """
        x, y, yaw = obs["base_pose"]
        tx, ty = (gx, gy) if state["phase"] in ("CREEP_IN", "DONE") else (px, py)        # before CREEP_IN the goal is the arms-first spot (the staging pose when there is none)
        ex, ey = tx - x, ty - y
        # along > 0: the base is short of the staging pose (farther from the bench); lateral > 0: the staging pose is to the base's left
        return {"pos_mm": 1000 * math.hypot(ex, ey), "yaw_deg": math.degrees(wrap(yaw - gyaw)),
                "along_mm": 1000 * (ex * math.cos(gyaw) + ey * math.sin(gyaw)), "lateral_mm": 1000 * (-ex * math.sin(gyaw) + ey * math.cos(gyaw))}

    # ------------------------------------------------------------------ DRIVE
    def drive(obs, t, dt):
        """Runs the DRIVE phase: go to the staging pose with the go-to-pose controller.

        Resets the controller on the first call, copies its turn and re-approach records into `state`, and on arrival stores
        state["arrival"] and enters CREEP_IN (DONE when there is no arms-first spot); on failure stores state["arrival"] (with "ok" False) and sets state["error"].

        Args:
            obs (dict): The observation; uses "base_pose" and "applied".
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            list: The base command from the controller (empty when it failed).
        """
        ctl = drive_ctl
        if nav_cfg["follow"]:
            if nav["ctl"] is None:
                nav_build()
                nav["ctl"]["reset"](*obs["base_pose"])
            ctl = nav["ctl"]
        elif not drive_ctl["started"]:
            drive_ctl["started"] = True
            drive_ctl["reset"](*obs["base_pose"])
        cmds, status = ctl["step"](obs, t, dt)
        S = ctl["S"]
        if nav_cfg["follow"]:
            state["nav"] = {"routes": S["routes"], "replans": S["replans"], "cross_track_max_mm": S["cross_track_max"] * 1000, "plan_seconds": S["plan_seconds"], "build_seconds": nav["build_s"],
                            "footprint": nav.get("footprint"), "trace": S["trace"], "fail_kind": S["fail_kind"], "max_curvature_used": S.get("max_curvature_used", 0.0)}
        state["first_turn_deg"], state["final_turn_deg"], state["reapproaches"] = S["first_turn"], S["final_turn"], S["reapproach"]
        from src import oracle                                  # ORACLE (nav plan T4/T5): the true value beside the believed one, logs only, never a decision
        if status == "failed":
            state["arrival"] = {"pos_err": math.hypot(px - obs["base_pose"][0], py - obs["base_pose"][1]),
                                "yaw_err_deg": abs(math.degrees(wrap(gyaw - obs["base_pose"][2]))), "ok": False}
            xt, yt, yawt = oracle.base_pose(model, data)        # ORACLE: the true pose, against the same target (px, py, gyaw) as the believed value above
            state["arrival_true"] = {"pos_err": math.hypot(px - xt, py - yt), "yaw_err_deg": abs(math.degrees(wrap(gyaw - yawt)))}
            fail(t, "DRIVE: " + S["fail"])
        elif status == "arrived":
            e = pose_err(obs)
            state["arrival"] = {"pos_err": e["pos_mm"] / 1000, "yaw_err_deg": abs(e["yaw_deg"]), "ok": True}
            e_t = pose_err({"base_pose": oracle.base_pose(model, data)})   # ORACLE: the true pose, through the same pose_err() target as the believed value above
            state["arrival_true"] = {"pos_err": e_t["pos_mm"] / 1000, "yaw_err_deg": abs(e_t["yaw_deg"])}
            finish_stage(t) if after_drive == "DONE" else enter(after_drive, t)
        return cmds

    # ------------------------------------------------------------------ PEDESTAL
    def pedestal(obs, t, dt):
        """Runs the PEDESTAL phase: ramp the pedestal command to task_cfg["pedestal_q"] and wait until it has settled.

        The command moves at most pedestal_speed * dt per tick from the applied height. When the pedestal is within pedestal_tol of the
        target, the applied command is at the target and the pedestal joint speed has been below pedestal_settle_vel for pedestal_settle_s,
        it enters DRIVE.

        Args:
            obs (dict): The observation; uses "pedestal_height" and "applied" ("pedestal"), both in metres, and "joint_velocities".
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            list: [{"mode": "pedestal", "height": metres}], or [] when the command is at the target or the phase ended.
        """
        target = task_cfg["pedestal_q"]
        applied = obs["applied"]["pedestal"]
        if abs(obs["pedestal_height"] - target) < cfg["pedestal_tol"] and abs(applied - target) < 1e-9 and \
                still_for(t, abs(obs["joint_velocities"][ped_vadr]) < cfg["pedestal_settle_vel"], cfg["pedestal_settle_s"]):
            enter(FIRST_DRIVE, t)
            return []
        if abs(applied - target) < 1e-9:
            return []
        step = cfg["pedestal_speed"] * dt
        return [{"mode": "pedestal", "height": applied + max(-step, min(step, target - applied))}]

    # ------------------------------------------------------------------ CREEP_IN
    def creep_in(obs, t, dt):
        """Runs the CREEP_IN phase: with the arms at home, creep straight along the heading from the approach spot to the staging pose.

        On the first call it opens a record in state["corrections"] (phase "CREEP_IN", the pose error to the staging pose before). The clearance and lean checks of step() run every tick
        before this; here the clearances are kept (minimum in the record) and a sample of (along-heading distance still to go, base clearance, arm clearance) is appended to rec["trace"] about
        every creep_in_trace_mm of travel. The creep controller (goal: the staging pose) does the rest; on arrival the pose error after is stored and the stage is DONE.

        Args:
            obs (dict): The observation; uses "base_pose" and "applied".
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            list: The base command of the creep controller, or [] after a failure.
        """
        rec = P["corr"]
        if rec is None or rec["phase"] != "CREEP_IN":
            e = pose_err(obs)
            rec = {"phase": "CREEP_IN", "needed": True, "before": e, "after": e, "duration_s": 0.0, "status": "running", "next": "DONE",
                   "min_base_clearance_mm": None, "min_arm_clearance_mm": None, "trace": [], "_last_along": None}
            state["corrections"].append(rec)
            P["corr"] = rec
        rec["duration_s"] = elapsed(t)
        bc, ac = W["base"], W["arm"]
        rec["min_base_clearance_mm"] = 1000 * bc if rec["min_base_clearance_mm"] is None else min(rec["min_base_clearance_mm"], 1000 * bc)
        rec["min_arm_clearance_mm"] = 1000 * ac if rec["min_arm_clearance_mm"] is None else min(rec["min_arm_clearance_mm"], 1000 * ac)
        along = pose_err(obs)["along_mm"]
        if rec["_last_along"] is None or rec["_last_along"] - along >= cfg["creep_in_trace_mm"]:
            rec["trace"].append({"along_to_go_mm": along, "base_clearance_mm": 1000 * bc, "arm_clearance_mm": 1000 * ac, "lean_deg": lean_deg(), "t": t})
            rec["_last_along"] = along
        cmds, status = creep_ctl["step"](obs, t, dt)
        CS = creep_ctl["S"]
        rec["sideways"] = {"start_mm": CS["lateral_start_mm"], "backoffs": CS["backoffs"], "s_max_deg": CS["s_max_deg"], "plan": CS["plan"]}   # NAV-63/64: the S and the hand-over check
        if status == "failed":
            rec["status"] = "failed"
            rec["after"] = pose_err(obs)
            fail(t, f"CREEP_IN: {CS['fail']}")
            return []
        if status == "arrived":
            rec["after"] = pose_err(obs)
            rec["status"] = "done" + (" (within the tolerance, not the aim)" if CS.get("aim_missed") else "")
            rec.pop("_last_along", None)
            finish_stage(t)
        return cmds

    # ------------------------------------------------------------------ START and RELOCATE (navigation stage 6, NAV-10; localizer mode only)
    def stop_cmd():
        """The base command that stops the base."""
        return {"mode": "base", "twist": (0.0, 0.0)}

    def twist_of(cmd):
        """The base twist of a procedure command: ("turn", rad/s) -> (0, w); ("drive", m/s) -> (v, 0); ("stop", 0) -> (0, 0)."""
        kind, value = cmd
        if kind == "turn":
            return (0.0, float(value))
        if kind == "drive":
            return (float(value), 0.0)
        return (0.0, 0.0)

    def reset_drive(obs):
        """Resets the DRIVE controller from the pose the robot now estimates (N7, NAV-15): with NAV_CFG follow the route follower plans its route again from
        here; otherwise the go-to-pose controller restarts. Called at the START handover and after a relocation (the first call of drive() does the same
        in the sim-truth runs, where START never runs)."""
        if nav_cfg["follow"]:
            if nav["ctl"] is None:
                nav_build()
            nav["ctl"]["reset"](*obs["base_pose"])
        else:
            drive_ctl["reset"](*obs["base_pose"])
        drive_ctl["started"] = True

    def belt_ok(t, where):
        """N7 (NAV-15): at the handover, at rest, the estimate's spreads must be inside the confidence belt before any forward move. Stores the belt in
        state["handover_belt"]. Outside it the stage fails with a reported reason ("not confident at handover") and the base does not drive.

        Args:
            t (float): The simulation time in seconds.
            where (str): "START" or "RELOCATE", for the message.

        Returns:
            bool: True when the belt holds.
        """
        belt = loc_rt.handover_belt()
        state["handover_belt"] = belt
        if belt["ok"]:
            return True
        fail(t, f"{where}: not confident at handover (position spread {100 * belt['pos_sd_m']:.1f} cm, limit {100 * belt['limit_pos_sd_m']:.1f} cm; "
                f"heading spread {math.degrees(belt['heading_sd_rad']):.2f} deg, limit {math.degrees(belt['limit_heading_sd_rad']):.2f} deg): the base does not drive")
        return False

    def start_turn(obs, t, dt):
        """Runs the START phase: the robot's own procedure from the remembered start (the arms are at home). The base turns as the procedure asks until
        it hands over; then it stops, and once it is at rest and inside the confidence belt, DRIVE starts from the estimate (its route planned from it)."""
        loc_rt.begin()
        if loc_rt.phase == FAILED:
            fail(t, f"START: the self-orientation stopped: {loc_rt.fail_reason}")
            return [stop_cmd()]
        if loc_rt.phase == TRACKING:
            if loc_rt.at_rest() and belt_ok(t, "START"):
                reset_drive(obs)
                enter("DRIVE", t)                                      # the estimate is handed over, the base is at rest and inside the belt: drive on it (was FIRST_DRIVE, which re-entered START every tick)
            return [stop_cmd()]
        return [{"mode": "base", "twist": twist_of(loc_rt.command())}]

    def relocate(obs, t, dt):
        """Runs the RELOCATE phase: lost again while DRIVE or CREEP_IN. The base stops, then the full self-orientation runs from the new pose (the
        runtime does both). When it hands over, the interrupted phase resumes with its controller reset from the new pose, so the robot continues to
        the same target; the time spent here is not counted against that phase's timeout."""
        if loc_rt.phase == FAILED:
            fail(t, f"RELOCATE: the self-orientation stopped: {loc_rt.fail_reason}")
            return [stop_cmd()]
        if t - P["reloc_t0"] > cfg["relocate_timeout"]:
            fail(t, f"RELOCATE timed out after {cfg['relocate_timeout']:.0f} s")
            return [stop_cmd()]
        if loc_rt.phase == TRACKING:
            if not (loc_rt.at_rest() and belt_ok(t, "RELOCATE")):
                return [stop_cmd()]                                     # N7 (NAV-15): the interrupted phase resumes only at rest and inside the belt
            resume_to = P["resume"]
            P["paused"] += t - P["reloc_t0"]
            P["still_since"] = None
            state["phase"] = resume_to
            if resume_to == "DRIVE":
                reset_drive(obs)                                        # the route is planned again from the new estimate (N7, NAV-15)
            else:
                creep_ctl["S"].update(stage="CHECK", ok_since=None, fail=None, twist=(0.0, 0.0))
            return [stop_cmd()]
        return [{"mode": "base", "twist": twist_of(loc_rt.command())}]

    # ------------------------------------------------------------------ ARMS
    def path_clearance(path):
        """Gives the smallest clearance of the arms (and the base) to anything in the scene along the straight ARMS move, computed on a scratch state (sensed joints, world model base and loose furniture; scene_now).

        Args:
            path (dict): {side: (start joints, home joints)}.

        Returns:
            float: The smallest arm-to-obstacle distance in metres over 21 samples of the minimum-jerk move (the fingers opening on the way); the base is checked once at its pose
            and its clearance enters the minimum too.
        """
        sc = scene_now()
        worst = 9.0
        for u in np.linspace(0.0, 1.0, 21):
            sm = float(min_jerk(u))
            for sd in sides:
                start, goal_q = path[sd]
                for a, v in zip(arm_idx[sd]["qadr"], start + sm * (goal_q - start)):
                    sc.qpos[a] = v
                for j in arm_idx[sd]["finger_jnt"]:
                    sc.qpos[model.jnt_qposadr[j]] = cfg["finger_open"] * sm
            mujoco.mj_kinematics(model, sc)
            bc, ac = clearances(sc)
            worst = min(worst, ac, bc)
        return worst

    def arms(obs, t, dt):
        """Runs the ARMS phase: move both arms to the home pose with minimum jerk, opening the grippers.

        On the first call it stores, for each arm, the path from the arm's applied targets to its home pose (straight in joint space). The time
        fraction P["u"] advances by dt / arms_move_s per tick, but only if the last command was applied. The targets go through rate_limit()
        (arm_max_speed) from the applied targets, and after a hand-back (P["lim_grip"]) the gripper targets are rate-limited (gripper_max_speed) until
        they are back on the path. When the time fraction has reached 1, every joint of both arms is within arms_tol of the home pose and the
        joints have been slower than arms_settle_vel for arms_settle_s, it enters PEDESTAL. On the first call the whole path is checked against the scene (path_clearance): too close to an
        obstacle anywhere means the stage fails before the arms move.

        Args:
            obs (dict): The observation; uses "applied" ("arm_targets", "gripper"), "joint_angles" and "joint_velocities".
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            list: [{"mode": "arms", "arm_targets": {side: 7 joint angles in radians}, "gripper": {side: finger opening in metres}}] (both sides),
            or [] when the phase ended or failed.
        """
        applied = {sd: np.array(obs["applied"]["arm_targets"][sd]) for sd in sides}
        if P["path"] is None:
            P["path"] = {sd: (applied[sd].copy(), home[sd]) for sd in sides}
            worst = path_clearance(P["path"])
            state["arms_path_clearance_mm"] = 1000 * worst
            if worst < cfg["arms_open_space_min_clearance"]:
                fail(t, f"ARMS: not enough free space here to raise the arms: the move would pass {worst * 1000:.0f} mm from an obstacle (minimum "
                        f"{cfg['arms_open_space_min_clearance'] * 1000:.0f} mm); nothing was moved")
                return []
        q_now = {sd: np.array([obs["joint_angles"][a] for a in arm_idx[sd]["qadr"]]) for sd in sides}
        qd = max(abs(obs["joint_velocities"][v]) for sd in sides for v in arm_idx[sd]["vadr"])
        at_home = max(np.abs(q_now[sd] - home[sd]).max() for sd in sides) < cfg["arms_tol"]
        if P["u"] >= 1.0 and at_home and still_for(t, qd < cfg["arms_settle_vel"], cfg["arms_settle_s"]):
            enter("PEDESTAL", t)
            return []
        applied_all = np.concatenate([applied[sd] for sd in sides])
        if P["last_arm"] is None or np.allclose(applied_all, P["last_arm"], atol=1e-12):      # advance only when the last command was applied
            P["u"] = min(1.0, P["u"] + dt / cfg["arms_move_s"])
        s = min_jerk(P["u"])
        # Snap-back safety: the targets start from the arms' CURRENT applied targets and move at most arm_max_speed. Normally the goal is within
        # reach and is returned exactly as before; after the operator has moved an arm (the policy was paused) it glides back to the path.
        targets = {}
        for sd in sides:
            start, goal = P["path"][sd]
            targets[sd] = rate_limit(applied[sd], start + s * (goal - start), cfg["arm_max_speed"], dt)
        P["last_arm"] = np.concatenate([targets[sd] for sd in sides])
        g = float(cfg["finger_open"] * s)
        grip, still_limited = {}, False
        for sd in sides:
            grip[sd] = g
            if P["lim_grip"]:              # after a hand-back: from the applied gripper target, at most gripper_max_speed, until it is back on the path
                g_lim = float(rate_limit([obs["applied"]["gripper"][sd]], [g], cfg["gripper_max_speed"], dt)[0])
                still_limited = still_limited or g_lim != g
                grip[sd] = g_lim
        if P["lim_grip"]:
            P["lim_grip"] = still_limited
        return [{"mode": "arms", "arm_targets": {sd: [float(v) for v in targets[sd]] for sd in sides}, "gripper": grip}]

    phases = {"ARMS": (arms, "arms_timeout"), "PEDESTAL": (pedestal, "pedestal_timeout"), "DRIVE": (drive, "drive_timeout"),
              "CREEP_IN": (creep_in, "creep_in_timeout")}
    if loc_rt is not None:
        phases["START"] = (start_turn, "start_timeout")
        phases["RELOCATE"] = (relocate, "relocate_timeout")

    def step(obs):
        """Runs one control tick of the staging source.

        Does nothing once the stage is done or has failed. Otherwise: it detects that an operator had control (the source was not stepped
        for more than 1.5 ticks) and adds that time to P["paused"] (if COMPENSATE_PAUSES) and clears the settle clocks; runs the restore
        step first if a restore after a hand-back is pending; on the first call opens the ARMS record; fails the stage if the phase timeout (cfg key per phase, operator time
        excluded) has passed; and runs the current phase function.

        Args:
            obs (dict): The loop's observation; uses "time" and "timestep" (seconds), "steps_per_frame" and whatever the phases read.

        Returns:
            list: The commands for this tick (see the "step" entry of the returned dict of make_staging_source()); empty if none.
        """
        if state["done"] or state["error"]:
            return []
        t = obs["time"]
        dt = obs["timestep"] * obs["steps_per_frame"]
        if P["last_t"] is not None and t - P["last_t"] > 1.5 * dt:          # not stepped for a while: an operator had control
            P["paused"] += (t - P["last_t"] - dt) if COMPENSATE_PAUSES else 0.0
            P["still_since"] = None
            for c in (drive_ctl, creep_ctl):
                c["S"]["ok_since"] = None
        P["last_t"] = t
        if loc_rt is not None:
            loc_rt.step(t)                     # the robot's own localizer: its odometry, its scans and its procedure, once per tick (NAV-10)
            if tilt is not None:
                TILT["deg"] = tilt.read(data)  # N3 (NAV-16): the simulated IMU's lean reading, once per tick (the lean checks below and the creep trace use it)
        if P["restore"]:
            cmds, finished = restore_step(obs, t, dt)
            if not finished:
                return cmds
        if not P["entered"]:
            P["entered"] = True
            state["phases"]["ARMS"] = {"start": t, "end": None, "p0": 0.0}
        phase = state["phase"]
        if loc_rt is not None and phase in ("DRIVE", "CREEP_IN") and loc_rt.phase == STOPPING:
            P["resume"], P["reloc_t0"] = phase, t          # lost again while driving or creeping (NAV-10): stop, relocate, then resume
            phase = state["phase"] = "RELOCATE"
        fn, timeout_key = phases[phase]
        if phase != "RELOCATE" and elapsed(t) > cfg[timeout_key]:
            fail(t, f"{phase} timed out after {cfg[timeout_key]:.0f} s")
            return []
        lean = lean_deg()                                                       # checks with the arms out: the lean while driving, the clearances while the arms move or the robot drives
        lean_max[phase] = max(lean_max.get(phase, 0.0), lean)
        if phase in ("START", "DRIVE", "CREEP_IN") and lean_trips(lean, cfg["drive_max_lean_deg"]):
            fail(t, f"{phase}: the base leans {lean:.2f} deg with the arms out (limit {cfg['drive_max_lean_deg']:.1f} deg)")
            return []
        if phase in ("ARMS", "START", "DRIVE", "CREEP_IN") and (loc_rt is None or phase == "ARMS" or loc_rt.pose_known()):
            bc, ac = watch(phase)
            min_ac = cfg["arms_open_space_min_clearance"] if phase == "ARMS" else cfg["correction_arms_min_arm_clearance"]
            if bc < cfg["correction_arms_min_base_clearance"] or ac < min_ac:
                fail(t, f"{phase}: clearance too small (base {bc * 1000:.1f} mm, arms {ac * 1000:.1f} mm; minimums "
                        f"{cfg['correction_arms_min_base_clearance'] * 1000:.0f} / {min_ac * 1000:.0f} mm)")
                return []
        return fn(obs, t, dt)

    # ------------------------------------------------------------------ measurements and report
    M = {"phase": None, "phase_base": {}, "drift": {}, "min_clearance": None, "handoff_base": None, "min_clearance_true": None, "handoff_true": None}

    def observe(obs):
        """Records the staging measurements for the report: base drift per phase and the clearance during DRIVE.

        Drift is the base's distance and yaw change from where the phase started, for every phase except DRIVE and CREEP_IN
        (it also keeps the net value at the latest call). During DRIVE it keeps the smallest base-to-bench distance. The base pose
        when the stage became done is kept as the handoff pose. Changes M in the enclosing scope.

        Args:
            obs (dict): The observation; uses "base_pose" ((x, y, yaw), metres and radians).
        """
        x, y, yaw = obs["base_pose"]
        phase = "DONE" if state["done"] else state["phase"]
        if phase != M["phase"]:                                  # drift is measured against the pose the phase started from
            M["phase"] = phase
            M["phase_base"][phase] = (x, y, yaw)
            M["drift"].setdefault(phase, {"max_pos": 0.0, "max_yaw": 0.0})
        from src import oracle                                   # ORACLE (nav plan T4/T5): the true value beside the believed one, logs only, never a decision
        if state["done"] and M["handoff_base"] is None:
            M["handoff_base"] = (x, y, yaw)
            M["handoff_true"] = oracle.base_pose(model, data)    # ORACLE: the true pose at the handoff, for the report
        if phase not in ("DRIVE", "CREEP_IN"):
            x0, y0, yaw0 = M["phase_base"][phase]
            d = M["drift"][phase]
            d["max_pos"] = max(d["max_pos"], math.hypot(x - x0, y - y0))
            d["max_yaw"] = max(d["max_yaw"], abs(wrap(yaw - yaw0)))
            d["net_pos"], d["net_yaw"] = math.hypot(x - x0, y - y0), wrap(yaw - yaw0)
        elif phase == "DRIVE":
            sn = scene_now()
            c = min(mujoco.mj_geomDistance(model, sn, a, b, 2.0, ft) for a in base_geoms for b in bench_geoms)
            M["min_clearance"] = c if M["min_clearance"] is None else min(M["min_clearance"], c)
            ct = min(oracle.geom_gap(model, data, a, b, 2.0, ft) for a in base_geoms for b in bench_geoms)   # ORACLE: the same clearance on the true pose (live data)
            M["min_clearance_true"] = ct if M["min_clearance_true"] is None else min(M["min_clearance_true"], ct)

    def report():
        """Builds the staging part of the episode summary.

        Returns:
            dict: "staging_error" (str or None), "phase_durations_s" ({phase: seconds without operator time, or None if the phase has
            not ended}, DONE left out), "phase_times" ({phase: [start, end]} simulation times in seconds), "arrival_at_end_of_drive"
            ({"pos_err_mm", "yaw_err_deg", "ok"} or None), "base_pose_error_at_handoff" ({"pos_err_mm", "yaw_err_deg", "along_mm",
            "lateral_mm"} or None, with the signs of pose_err()), "first_turn_deg", "final_in_place_turn_deg",
            "planned_final_turn_deg", "drive_reapproaches" (int), "pose_corrections" (the state["corrections"] records),
            "base_drift" ({phase: {"max_pos_mm", "max_yaw_deg", "net_pos_mm", "net_yaw_deg"}}, DRIVE and CREEP_IN left
            out), "min_base_to_bench_clearance_during_drive_mm" (float or None), and "home_pose_rad"
            ({"left": 7 joint angles, "right": 7 joint angles}: the home pose commanded, with the random variation if it is on). The keys ..._ORACLE_true: the same measures from the simulator's true pose (src/oracle.py, logs only; in sim-truth mode they equal the believed ones; nav plan T4/T5).
        """
        phases_ = state["phases"]
        dur = {k: (v["end"] - v["start"] - v.get("paused_s", 0.0)) if v["end"] is not None else None for k, v in phases_.items() if k != "DONE"}
        final = None
        if M["handoff_base"] is not None:
            ex, ey = gx - M["handoff_base"][0], gy - M["handoff_base"][1]
            final = {"pos_err_mm": 1000 * math.hypot(ex, ey), "yaw_err_deg": math.degrees(wrap(M["handoff_base"][2] - gyaw)),
                     "along_mm": 1000 * (ex * math.cos(gyaw) + ey * math.sin(gyaw)),          # > 0: short of the staging pose, farther from the bench
                     "lateral_mm": 1000 * (-ex * math.sin(gyaw) + ey * math.cos(gyaw))}       # > 0: the staging pose is to the base's left
        drift = {k: {"max_pos_mm": 1000 * v["max_pos"], "max_yaw_deg": math.degrees(v["max_yaw"]),
                     "net_pos_mm": 1000 * v.get("net_pos", 0.0), "net_yaw_deg": math.degrees(v.get("net_yaw", 0.0))}
                 for k, v in M["drift"].items() if k not in ("DRIVE", "CREEP_IN")}
        # ORACLE (nav plan T4/T5): the same measures from the true pose, logs only, never a decision
        final_true = None
        if M["handoff_true"] is not None:
            tx_, ty_ = gx - M["handoff_true"][0], gy - M["handoff_true"][1]
            final_true = {"pos_err_mm": 1000 * math.hypot(tx_, ty_), "yaw_err_deg": math.degrees(wrap(M["handoff_true"][2] - gyaw)),
                          "along_mm": 1000 * (tx_ * math.cos(gyaw) + ty_ * math.sin(gyaw)),
                          "lateral_mm": 1000 * (-tx_ * math.sin(gyaw) + ty_ * math.cos(gyaw))}
        arr_t = state.get("arrival_true")
        arr = state["arrival"]
        return {
            "staging_error": state["error"], "phase_durations_s": dur, "phase_times": {k: [v["start"], v["end"]] for k, v in phases_.items()},
            "arrival_at_end_of_drive": ({"pos_err_mm": 1000 * arr["pos_err"], "yaw_err_deg": arr["yaw_err_deg"], "ok": arr["ok"]} if arr else None),
            "base_pose_error_at_handoff": final, "first_turn_deg": state["first_turn_deg"], "final_in_place_turn_deg": state["final_turn_deg"],
            "planned_final_turn_deg": state["planned_final_turn_deg"], "drive_reapproaches": state["reapproaches"],
            "pose_corrections": state["corrections"], "base_drift": drift,
            "min_base_to_bench_clearance_during_drive_mm": None if M["min_clearance"] is None else 1000 * M["min_clearance"],
            # ORACLE (nav plan T4/T5): the same three measures from the true pose, logs only
            "arrival_at_end_of_drive_ORACLE_true": ({"pos_err_mm": 1000 * arr_t["pos_err"], "yaw_err_deg": arr_t["yaw_err_deg"]} if arr_t else None),
            "base_pose_error_at_handoff_ORACLE_true": final_true,
            "min_base_to_bench_clearance_during_drive_ORACLE_true_mm": None if M["min_clearance_true"] is None else 1000 * M["min_clearance_true"],
            "arms_path_clearance_mm": state["arms_path_clearance_mm"],
            "min_base_to_obstacle_clearance_mm_by_phase": {k: 1000 * v for k, v in W["min_base"].items()},
            "min_arm_to_obstacle_clearance_mm_by_phase": {k: 1000 * v for k, v in W["min_arm"].items()},
            "max_base_lean_deg_by_phase": dict(lean_max),
            "home_pose_rad": state["home_q"],
            "localizer": (None if loc_rt is None else {"seed": loc_rt.seed, "procedures": loc_rt.procedures, "relocations": loc_rt.relocations,
                                                       "events": loc_rt.events, "fail_reason": loc_rt.fail_reason,
                                                       "handover_belt": state.get("handover_belt")}),   # N7 (NAV-15): the last belt check (None: no handover at rest yet)
            **({"nav": state["nav"]} if "nav" in state else {})}      # only with NAV_CFG["follow"]: the routes, replans, cross-track error and planning time of the DRIVE

    # ------------------------------------------------------------------ restoring what the operator moved
    AFTER_PEDESTAL = ("START", "DRIVE", "CREEP_IN", "RELOCATE", "DONE")

    def restore_step(obs, t, dt):
        """After a hand-back, puts back what this stage still needs and an operator may have moved, smoothly and one thing at a time.

        pedestal: once the PEDESTAL phase is over it must be at the staging height; it is re-ramped from the applied height at
        pedestal_speed and waited for until settled. When it is back it clears P["restore"].

        Args:
            obs (dict): The observation; uses "applied" ("pedestal"), "pedestal_height", "joint_angles" and "joint_velocities".
            t (float): The simulation time in seconds.
            dt (float): The control tick length in seconds.

        Returns:
            tuple: (commands, finished). `commands` is a list of pedestal commands (see make_staging_source()), possibly empty;
            `finished` is True when nothing is left to restore.
        """
        phase = "DONE" if state["done"] else state["phase"]
        if phase in AFTER_PEDESTAL:
            target = task_cfg["pedestal_q"]
            applied = obs["applied"]["pedestal"]
            if abs(applied - target) > 1e-9:
                step = cfg["pedestal_speed"] * dt
                return [{"mode": "pedestal", "height": applied + max(-step, min(step, target - applied))}], False
            if abs(obs["pedestal_height"] - target) >= cfg["pedestal_tol"] or \
                    not still_for(t, abs(obs["joint_velocities"][ped_vadr]) < cfg["pedestal_settle_vel"], cfg["pedestal_settle_s"]):
                return [], False
        P["restore"] = False
        return [], True

    def resume():
        """Prepares the source for the control loop handing control back after an operator had it.

        Every subsystem restarts from where the operator left it: the base (the controllers slew from the applied Twist, always), the
        arm (always rate-limited from the applied targets), the pedestal (its phase ramps from the applied height) need nothing here; the gripper is rate-limited from the applied target until it is back on the path. It sets
        P["lim_grip"], sets P["restore"] (unless RESTORE_ON_RESUME is False) and clears P["still_since"].
        """
        P["lim_grip"] = True
        P["restore"] = True if RESTORE_ON_RESUME else False
        P["still_since"] = None

    def restore(obs):
        """Runs the restore step if one is pending after a hand-back; returns None otherwise (the sequential-policy form of restore_step)."""
        if not P["restore"]:
            return None
        return restore_step(obs, obs["time"], obs["timestep"] * obs["steps_per_frame"])

    return {"name": "staging", "step": step, "state": state, "observe": observe, "report": report, "resume": resume, "restore_step": restore_step,
            "done": lambda: state["done"], "error": lambda: state["error"], "phase": lambda: "DONE" if state["done"] else state["phase"],
            "restore": restore, "failure_outcome": "STAGING_FAILED", "report_top_level": True}
