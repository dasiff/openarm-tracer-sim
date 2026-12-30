"""The control loop, moved out of experiments/combined_controller.py so any code can import and run it.

    from src.control_loop import run_loop
    run_loop(model, data, sources, cfg, viewer=None, logger=None)

`cfg` is the configuration dict (the defaults are in LOOP_CFG below) and `obs` is the observation dict handed to the sources on every tick.

It separates "who decides" from "how it is executed". Sources (keyboard, teleop, a policy, later a scripted sequence or
a vision-language-action (VLA) model) are dicts with step(obs) -> command(s); the loop validates the commands (src/commands.py), applies them to
the robot's targets and executes them: arms, grippers and the pedestal are MuJoCo position actuators tracking the
loop's targets on every physics step, the base is driven from a Twist, a forward speed and a yaw rate (src/base_control.py).

Each iteration ("tick", cfg["source_hz"] = 150 hertz (Hz) = 5 physics steps at 750 Hz):
  1. build the observation (observation(), which has the keys of RobotSimulator.get_observation() except the tracked bodies, plus tick, base
     pose, pedestal height, the applied targets and the
     latest camera frames; the frames are re-rendered at 30 Hz, one camera per render tick unless
     cfg["camera_roundrobin"] is off, and reused in between)
  2. hotkeys (F2 = router switch, F5 = trajectory logging); call every source; keep the commands the router routes to
     that source; validate them
  3. apply them: at once, or, with cfg["exclusive"], one subsystem at a time with the hold rule
  4. step physics 5 times, writing the position targets (data.ctrl) and the base velocity before every step, and rendering a camera every
     cam_every (25) steps (every 5th tick, 30 Hz). The arm and finger targets between two commands follow cfg["target_mode"], see below.
  5. logging, then viewer["frame"](info) if there is a viewer. The window is redrawn at cfg["viewer_draw_hz"] (30 Hz: every
     5th tick); on the other ticks the viewer only polls keys and paces. Physics and control run at the full rate.

Target modes (cfg["target_mode"], models the real arm controller, which is not chosen yet): the arm joint and gripper targets are position
commands that a source gives at its own rate. "interpolate" (default) moves the ctrl linearly, once per physics step, from its value when a
command arrives to the new target over the source's command period (1 / the source's "hz", at least one tick), so the target is reached when
the source's next command is due; a new command before that restarts the ramp from the current ctrl value. It adds up to one source period of
delay (33 ms at 30 Hz, 6.7 ms at 150 Hz). "hold" keeps each target unchanged until the next one arrives. A source may have "hz" (a number, or a
function returning the rate of the commands it is giving now); without it the source's period is one tick. A source that gives commands at less
than the tick rate gives them only on its due ticks (see src/sequential_policy.py). The pedestal is not interpolated (it
ramps itself at its own speed limit). obs["applied"]["arm_targets"] holds the arm targets the sources commanded, before the sag trim, the
bridge and the safety filter (SF-119); the arms receive the corrected targets through the hold (the final targets).

The command bridge (cfg["command_bridge"], src/task_config.COMMAND_BRIDGE_CFG, design plan section 1, row M193), on by default: the real arms' command limits on the 14 arm joints. The arm
targets that sources give are not applied directly: the bridge keeps the latest target per arm and, at its own rate (50 Hz: every 3rd tick), (1) suspends commands while any arm joint's
command is more than max_tracking_error_rad from its measured position (the command stays where it is until the arm has caught up), (2) clamps each target into its joint buffer (SF-125),
then (3) moves the command toward the accepted target by ONE uniform shrink (stage 3, David d0bc 2026-11-24, src/bridge_shrink.py): the factor is the smaller of max_target_step_rad / peak and
max_joint_velocity_rad_s / rate_hz / peak, peak being the largest per-joint move of either arm at this update, applied to every joint's move on both arms. No target is rejected and no joint is
clipped on its own; a move inside the limits passes unchanged. The command is then ramped over the 3 ticks by the "interpolate" target mode. Grippers and the pedestal are not touched.
Every suspension (and its end) is logged in the returned "bridge_log" ({tick, time, status, kind, side, joint, value, limit, count}; an event that repeats the previous one is merged into it and counted);
every shrunk update is logged in the returned "bridge_shrink" ({tick, time, factor, rule (speed or step), arm, joint, peak_move_rad}).

Controller mode (cfg["mode"], cfg["auto_source"]): "teleop" is the router exactly as configured (keyboard, webcam teleop, a policy on some
fields: what the manual / teleop / policy launcher modes have always been). With cfg["auto_source"] naming a task-policy source there is
also "auto": that one source owns every field and is stepped; while the mode is "teleop" it is not stepped (paused where it is). Switches:
the hotkeys (cause "operator_key"; take_over acts only in auto mode; hand_back calls the source's resume(), which continues its current stage;
hand_back and abort act only while the operator has control) and the source's
{"mode": "request_teleop", "reason": ...} command (cause "policy_request"; the tick's other commands are dropped). On every switch the
exclusivity state is cleared, the base is brought to a stop at cfg["base_stop_*_decel"] (base commands wait until it is at rest), the arms /
grippers / pedestal hold their targets, and the switch is logged: {tick, time, from, to, cause, reason, stage} in the returned "mode_log".
obs["mode"] and obs["policy"] (the auto source's status(), if it has one) are available to hooks and sources. After a policy request obs["operator"]
= {"requested", "responded"} says whether the operator has done anything (pressed any key) since. The viewer is given a banner ("OPERATOR NEEDED:
<reason>" until the operator responds, then "OPERATOR CONTROL: <hand-back key> = hand back to policy, <abort key> = abort episode") and an alert
counter that rings the alert sound once per request.

Router: cfg["routes"] maps each field to the source that owns it. Fields: "base", "pedestal", "arms.left", "arms.right",
"gripper.left", "gripper.right". A value is a source name or a tuple of names (several sources may command the
field; later ones in the sources dict win a tick). By default everything is the keyboard. The F2 hotkey (teleop runs) moves both
"arms.*" fields between "keyboard" and "teleop" at run time (calling the teleop source's enable / disable); a policy
source owns the fields of its auto groups for the whole run. Sources that are not routed still get step() called (the
teleop source keeps its camera preview fresh).

Exclusivity (cfg["exclusive"], OFF by default so the keyboard, teleop and policy modes behave exactly as before): with
it on, a tick applies at most one subsystem's command. A command for a different subsystem than the active one is
held while the active one moves, then applied (newest replaces an older waiting one; each hold is logged with its
duration). While holding, a moving base is brought to a stop at cfg["base_stop_*_decel"]. "Settled" thresholds are
cfg["settle_*"] (provisional).

Supervisor hook (used by src/episode_runner.py; unset = no effect): cfg["on_tick"](obs, loop) is called every tick right after
the observation is built and before the sources step. It may add keys to `obs` (every source then sees them), change routes at run time (loop["routes"] is the live router table), end the run with loop["stop"](reason), and render
one camera frame with loop["render"](camera_name) (works headless: an offscreen Embedded-System Graphics Library (EGL) context is created on first use).
It may return a short status string, shown in the viewer's head-up display (HUD). cfg["spawn_yaw"] sets the base's yaw at spawn (None = the one in
the model's Extensible Markup Language (XML) file); it is applied only when cfg["spawn_pos"] is also set.

Cameras. Two separate rigs, so what the operator sees can be cheap while what a policy sees stays full quality:
  * the policy cameras (cfg["cameras"], "camera_hz", "camera_shadows"; shadows on, 30 Hz round robin by default) fill obs["cameras"];
  * the operator insets (cfg["inset_cameras"], only with a viewer): a second rig with shadows off, rendered at cfg["inset_res"],
    one camera per render, each camera updating at cfg["inset_hz"]. It feeds only the viewer's insets.
A viewer run that does not need the policy cameras sets cfg["cameras"] = False; loop["render"](name) still gives full-quality frames on demand.

Recording and replay: cfg["record_run"] = DIR writes, for every tick, the ctrl vector (the actuator control inputs) and the world base velocity the physics received,
plus state hashes (src/run_record.py). cfg["replay"] (src/replay.py) runs the same setup and the same physics step with those inputs
instead of sources, calling its hooks at the end of the settle, after every physics step and after every tick.

Headless: viewer=None runs without a window. Cameras then render through an offscreen context (set MUJOCO_GL=egl before
importing mujoco on a machine without a display) or are skipped with cfg["cameras"] = False.
"""

import csv
import math
import time

import mujoco
import numpy as np

from src import held_mass_ramp as hmr
from src import robot_specs
from src.bridge_override import force_to_target
from src.bridge_clamp import buffer_limits, clamp_to_buffer      # SF-122 stage 1: the bridge's joint-buffer clamp
from src.base_control import apply_base_velocity, find_base_dof, simulated_drive_velocity
from src import robot_sensors as rs                              # the no-peeking rule, door 1: the robot's own sensors (joints, efforts, clock)
from src import command_channel                                  # the one command channel: targets and base velocity (task aa62 Part 3)
from src import episode_start                                    # SIMULATOR TOOLS: the episode's spawn and rest writes (task aa62 Part 3)
from src.world_model import BaseTruthSource, WorldModel          # door 2: the base pose comes from the world model (the localizer's estimate in localizer mode, NAV-10/11; the sim-truth stand-in otherwise)
from src.scratch_state import SensedKinematics, robot_joint_addresses   # the robot's kinematics from sensed joints and the world model's base (scratch copy)
from src.cameras import CameraRig
from src.head import HeadController, PAN_ACT, TILT_ACT     # the torso camera's pan and tilt servos (bracket and head, PROVISIONAL)
from src.commands import validate_command
from src.run_record import RunRecorder
from src.held_load_valid import HeldLoadValidity                    # M362 (2026-12-01): the record flag, from the measured joint angles smoothed over 0.1 s (recording only)
from src.weight_estimate import live_held_weight                  # 2026-11-30: the live hanging load (logged in the run record; the landing rule uses it in the manipulation module)
from src.task_config import COMMAND_BRIDGE_CFG
from src.holding import HoldDetector                          # M253: the holding verdict, the same rule as the signal trace
from src.bridge_shrink import apply_shrink, shrink_factor     # stage 3 (David d0bc 2026-11-24): the bridge's one uniform shrink
from src.open_catch import OpenCatch, SourceGate                # M253: catches an open while holding; gates the sources (always on)
from src.lift_weigh import LiftWeigh                              # M369 (2026-12-01): the weighing at the controller's own lift, pausing its source (replaces the lift-off weighing of M258)
from src.sag_layer import SAG_TRACE, SagLayer, correct_command
from src.task_config import LIFT_WEIGH_CFG, PICK_PLACE_CFG          # M369: the weighing's values (LIFT_WEIGH_CFG); PICK_PLACE_CFG for the rest
from src.task_config import RELEASE_RELAX_CFG                    # M364 (2026-12-01): the relax-at-release switch
from src.task_config import OPEN_CATCH_CFG                       # M367 / M364 amendment (2026-12-01): the open threshold and the open-catch deadline
from src.release_relax import ReleaseRelax                      # M364: the relax rule (src/release_relax.py)
from src.task_config import CHUNK_CFG
from src.elbow_guard import ElbowGuard                        # M269: the elbow height guard, clamps the arm targets (ctrl_block)

# Servo control signal logging for diagnostic extraction (Task 3): stores per-tick tau_cmd and tau_ff
# Populated during run, read by extraction script via module introspection
SERVO_LOG = {"tick": -1, "tau_cmd": None, "tau_ff": None}

# Bridge accepted targets per arm at the last bridge update, for diagnostic extraction (None until that arm has an accepted target).
# "limited_L"/"limited_R" (SF-119, logging only): the bridge's own command per arm after its rate limit, i.e. what it sends on to the arm. It already
# includes the sag trim, since the trim acts on the source's command before the bridge.
BRIDGE_ACCEPTED_LOG = {"tick": -1, "accepted_L": None, "accepted_R": None, "limited_L": None, "limited_R": None}
# SF-122 stage 1 (logging only): per arm and joint, how many times the bridge clamped a source's target into its joint buffer (bridge_take). The
# command is not clamped: it follows the target at the bridge's speed and step rules. Reset at the start of each run_loop.
BRIDGE_CLAMP = {"target": {"left": np.zeros(7, int), "right": np.zeros(7, int)}, "updates": {"left": np.zeros(7, int), "right": np.zeros(7, int)}}
BRIDGE_SHRINK = {"updates": 0, "min_factor": 1.0, "rule": {"speed": 0, "step": 0}, "arm": {"left": 0, "right": 0}}   # stage 3: the shrink counts of the run (updates shrunk, smallest factor, binding rule, arm)   # "target": source commands clamped (per command); "updates": bridge updates that used a clamped target (per joint)
RELAX_LOG = {"active": {}, "events": []}    # M364 (logging only): per side, whether the relax is on at this tick; events (tick, side, reason) when a relax starts or ends
# Logging only (read by experiments/pick_contact_debug.py): BRIDGE_TAKE holds (time, side, the source's target, the target after the buffer clamp) per arm
# target the bridge takes; BRIDGE_TRACE holds (time, side, the bridge's target, its command before this update, the shrink factor, the binding rule)
BRIDGE_TAKE, BRIDGE_TRACE = [], []
# Logging only (read by experiments/pick_contact_debug.py): each arm target as it passes the stages between a source and the sag layer:
# (time, side, stage, source name, the 7 targets, whether the relax is active for that side). Stages: "source", "relax", "safety".
CMD_CHAIN = []
BRIDGE_TIME = []    # SF-122 timing (logging only): seconds spent in each bridge call (bridge_take per arms command, bridge_update per update)

LOOP_CFG = {
    "source_hz": 150.0,            # command / viewer tick; the physics rate must be a whole multiple (5 steps at 750 Hz) [row M121 PENDING David: no decision recorded]
    "command_bridge": None,        # None: no bridge. A dict overrides entries of task_config.COMMAND_BRIDGE_CFG ({"enabled": True} turns the real arms' command limits on, see "The command bridge" below) [row M193]
    "target_mode": "interpolate",  # arm and gripper targets between commands: "interpolate" (ramp over the source's period) or "hold" [row M121: "interpolate" is the working default, DECIDED FOR NOW by David (2026-11-29), to be revisited when the real arm's controller is chosen; a switch to "hold" means re-recording demonstrations made before it]
    "camera_hz": None,             # None = robot_specs.CAMERA_HZ (30) [row M121 PENDING David: no decision recorded]
    "camera_roundrobin": True,     # one camera per render tick (a virtual-machine performance setting); False renders all each tick [row M121 PENDING David: no decision recorded]
    "camera_shadows": True,  # True: the policy cameras draw shadows (slower, closer to a real camera) [row M121 PENDING David: no decision recorded]
    "cameras": True,               # policy cameras. False: no policy rig (pure physics run, or a viewer run that only needs the insets) [row M121 PENDING David: no decision recorded]
    "viewer_draw_hz": 30,          # window redraw rate; the tick is quantised to a whole number of ticks per redraw (5 -> 30 Hz) [row M121 PENDING David: no decision recorded]
    "inset_cameras": True,         # operator insets from their own cheap rig (used only when there is a viewer) [row M121 PENDING David: no decision recorded]
    "inset_hz": 1.0,               # update rate of EACH inset camera (they take turns: 3 x this many renders per second) [row M121 PENDING David: no decision recorded]
    "inset_res": (320, 240),       # inset render size (the viewer draws them at most this big) [row M121 PENDING David: no decision recorded]
    "inset_shadows": False,  # False: the operator insets draw no shadows (cheaper) [row M121 PENDING David: no decision recorded]
    "spawn_pos": None,             # [x, y, z] for the base free joint, or None for the XML default [row M121 PENDING David: no decision recorded]
    "warmup_s": 1.0,               # settle durations in seconds, converted to steps from the physics rate [row M121 PENDING David: no decision recorded]
    "resettle_s": 0.4,  # s: after the warm-up the drooped pose is captured and held this long [row M121 PENDING David: no decision recorded]
    "routes": {},                  # overrides of DEFAULT_ROUTES [row M121 PENDING David: no decision recorded]
    "claimed_ids": (),             # actuators owned by auto groups: not held at the captured rest pose (as before) [row M121 PENDING David: no decision recorded]
    "hotkeys": {},                 # key codes (or tuples of codes) by name: "toggle_route" (F2), "toggle_log" (F5), "quit" (Esc), and with an [row M121 PENDING David: no decision recorded]
                                   # auto source "take_over", "hand_back", "abort"; a missing name or None = no such key
    "held": None,                  # held(key code) -> bool, from the launcher; None = no keys [row M121 PENDING David: no decision recorded]
    "tick_ref": None,              # a one-element list the loop keeps equal to the tick number (for key injection) [row M121 PENDING David: no decision recorded]
    "exclusive": False,  # False: only one subsystem moves at a time is OFF by default (the episode runner turns it on) [row M121 PENDING David: no decision recorded]
    # "settled" thresholds (measured velocities below the limit for the dwell time), provisional
    "settle_base_lin": 0.01, "settle_base_ang": 0.02, "settle_base_dwell": 0.1,  # [row M121 PENDING David: no decision recorded]
    "settle_ped_speed": 0.004, "settle_ped_dwell": 0.2,  # m/s and s: the pedestal counts as settled when slower than the speed for the dwell time [row M121 PENDING David: no decision recorded]
    "settle_arm_speed": 0.02, "settle_finger_speed": 0.002, "settle_arm_dwell": 0.2,  # rad/s, m/s and s: the arms (fingers) count as settled when slower than the speeds for the dwell time [row M121 PENDING David: no decision recorded]
    "base_stop_lin_decel": 1.875,  # m/s^2, bringing the base to rest during a hold (= the keyboard's SPACE ramp rate) [row M121 PENDING David: no decision recorded]
    "base_stop_ang_decel": 2.5,    # rad/s^2 [row M121 PENDING David: no decision recorded]
    # test / benchmark hooks
    "bench_frames": 0,             # run this many ticks (after 0.16 s of warm-up ticks), print timings, then stop [row M121 PENDING David: no decision recorded]
    "bench_log": None,             # comma-separated values (CSV) path: base pose, pedestal height, arm joints, fingers every 75 physics steps [row M121 PENDING David: no decision recorded]
    "preview": False,              # teleop: the operator preview inset is shown [row M121 PENDING David: no decision recorded]
    "on_tick": None,               # supervisor hook, see above [row M121 PENDING David: no decision recorded]
    "on_spawned": None,            # callable(): called once right after the robot's spawn writes (before the settle). The episode runner enables the perception camera here (row M942). None: no call
    "spawn_yaw": None,             # rad, base yaw at spawn (None = leave the XML's); used only when spawn_pos is set [row M121 PENDING David: no decision recorded]
    "mode": "teleop",              # who is in charge at the start: "teleop" (the router as configured) or "auto" (see auto_source) [row M121 PENDING David: no decision recorded]
    "auto_source": None,           # name of the task-policy source. With it the loop has an "auto" mode in which that source owns every router field; [row M121 PENDING David: no decision recorded]
                                   # the hotkeys "take_over" (F9: auto -> teleop), "hand_back" (Enter: teleop -> auto) and "abort" (ends the run;
                                   # only while teleop) and the source's request_teleop command switch between the modes
    "record_run": None,            # directory: record the run's physics inputs and verification hashes (src/run_record.py) [row M121 PENDING David: no decision recorded]
    "record_meta": None,           # dict stored in the recording's meta.json: {"model": recipe to rebuild the model, ...} [row M121 PENDING David: no decision recorded]
    "safety_filter_mode": "on",    # "on" (default since 2026-12-02, decision M379: the robot gets the filtered command), "off" (no import, no call, nothing recorded), "shadow" (filter runs and is recorded, the robot gets the raw command); src/safety_filter_plugin.py [rows SF-59, M379]
    "safety_filter_run_name": None,    # name of the plug-in's recording data/safety_filter/plugin_runs/<name>.npz (None: a time stamp) [row SF-63]
    "safety_filter_max_minutes": None, "safety_filter_max_ticks": None,   # clean stop after this much wall-clock time / this many filter calls (None: the SAFETY_FILTER_PLUGIN_CFG value) [row SF-64]
    "replay": None,                # src/replay.py: {"ctrl", "basevel", "on_start", "on_step", "on_tick_end"}: no sources, inputs from a recording [row M121 PENDING David: no decision recorded]
}

ROUTE_KEYS = ("base", "pedestal", "arms.left", "arms.right", "gripper.left", "gripper.right")
DEFAULT_ROUTES = {k: "keyboard" for k in ROUTE_KEYS}


def observation(model, data):
    """Builds the basic observation of the physics state (the logger and the policies read it).

    It has the same keys as RobotSimulator.get_observation() in src/simulator.py, except the entries for tracked bodies.

    Args:
        model (mujoco.MjModel): The compiled MuJoCo model. Not used; it is accepted so the call matches the simulator's.
        data (mujoco.MjData): Simulation state to copy from.

    Returns:
        dict: The observation, with the keys
            "time": simulation time in seconds.
            "joint_angles": the robot's joint positions (radians, or metres for slide joints) at their qpos addresses; the base and object entries are 0 (not sensed).
            "joint_velocities": the robot's joint velocities (radians or metres per second) at their dof addresses; others 0.
            "joint_torques": copy of `data.actuator_force`, the force each actuator actually applied (newton metres for rotary joints, newtons
            for slides and the pedestal lift).
            "ctrl": copy of `data.ctrl`, what was commanded (target angles or heights for position actuators, wheel torque commands for the motors).
    """
    radr = robot_joint_addresses(model)                  # the robot's own joints (arms, fingers, pedestal); the base and the objects are not sensed here
    qadr, dadr = list(radr.keys()), list(radr.values())
    q = np.zeros(model.nq)
    qd = np.zeros(model.nv)
    q[qadr] = rs.joint_angles(data, qadr)                # sensed: encoder positions (the base and object entries stay 0: not sensed; the base pose is in obs["base_pose"], from the world model)
    qd[dadr] = rs.joint_velocities(data, dadr)           # sensed: velocities
    return {
        "time": rs.clock(data),
        "joint_angles": q,
        "joint_velocities": qd,
        # actual actuator force (N m for rotary joints, N for slides and the pedestal lift), as
        # the servo applied it: a sensed effort; "ctrl" is what was commanded (own commands)
        "joint_torques": rs.all_actuator_efforts(data),
        "ctrl": rs.commanded(data),
    }


def _headless_context(model):
    """Creates an offscreen OpenGL context for rendering without a window.

    Args:
        model (mujoco.MjModel): The compiled MuJoCo model. The context size is its offscreen buffer size
            (`model.vis.global_.offwidth` by `offheight`).

    Returns:
        tuple: (gl, context), where gl (mujoco.GLContext) is made current and must be kept alive and freed by the caller, and context
        (mujoco.MjrContext) is the MuJoCo rendering context to hand to the camera rigs.
    """
    gl = mujoco.GLContext(model.vis.global_.offwidth, model.vis.global_.offheight)
    gl.make_current()
    return gl, mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_150)


def _filter_by_route(cmd, name, routes):
    """Keeps only the part of a command that a source owns according to the router.

    The loop calls it for base, pedestal, arms and idle commands.

    Args:
        cmd (dict): A command with a "mode" key (not "request_teleop"; see src/commands.py for the format).
        name (str): Name of the source that produced the command.
        routes (dict): Router table mapping each field ("base", "pedestal", "arms.left", "arms.right", "gripper.left", "gripper.right")
            to a source name or a tuple of source names.

    Returns:
        dict or None: `cmd` itself for an idle command, or for a base or pedestal command whose field the source owns; for an arms
        command a new dict with only the arm_targets and gripper entries of the sides the source owns; None if the source owns nothing
        of the command.
    """
    mode = cmd["mode"]
    owns = lambda field: name in ((routes.get(field),) if not isinstance(routes.get(field), tuple) else routes[field])
    if mode == "idle":
        return cmd
    if mode in ("base", "pedestal"):
        return cmd if owns(mode) else None
    at = {sd: q for sd, q in cmd.get("arm_targets", {}).items() if owns(f"arms.{sd}")}
    gr = {sd: g for sd, g in cmd.get("gripper", {}).items() if owns(f"gripper.{sd}")}
    ho = {sd: n for sd, n in cmd.get("held_object", {}).items() if owns(f"gripper.{sd}")}     # Phase C step 7: the grasp's object name goes with the gripper
    tg = {sd: n for sd, n in cmd.get("target_object", {}).items() if owns(f"arms.{sd}")}     # task 4d5f item 1 (M384): the hand's target object goes with the arm
    ec = {sd: v for sd, v in cmd.get("exempt_context", {}).items() if owns(f"arms.{sd}")}     # M1068: the pick or place the hand is in goes with the arm
    if not at and not gr:
        return None
    out = {"mode": "arms"}
    if at:
        out["arm_targets"] = at
    if gr:
        out["gripper"] = gr
    if ho:
        out["held_object"] = ho
    if tg:
        out["target_object"] = tg
    if ec:
        out["exempt_context"] = ec
    return out


def run_loop(model, data, sources, cfg, viewer=None, logger=None):
    """Runs the simulation: settles the robot, then loops over ticks until a stop condition, then cleans up.

    Each tick builds the observation, steps every source, validates and applies their commands, advances the physics by one tick and updates
    the viewer. The module docstring describes the tick, the router, the controller modes, exclusivity and the supervisor hook in full.
    An exception raised inside the tick loop is printed with its traceback and ends the loop; the cleanup still runs and the result is returned.

    The observation `obs` that sources and the "on_tick" hook receive holds the keys of `observation()` and also:
    "tick" (int, tick number), "timestep" (float, physics step in seconds), "steps_per_frame" (int, physics steps per tick),
    "base_pose" ((x, y, yaw) of the base in metres and radians), "pedestal_height" (float, metres), "applied" (dict of the loop's current
    targets: "twist", "gripper_force", "pedestal", "arm_targets", "gripper", "mode"), "cameras" (dict of camera
    name to image, or None without policy cameras), "render" (the hook API's render(camera_name): one frame of a camera from the current state, on demand; a source that needs an image at one tick, such as a completion check, calls it), "mode" ("teleop" or "auto"), "operator" ({"requested", "responded"}), and "policy"
    (the auto source's status(), only if it has one).

    Args:
        model (mujoco.MjModel): The compiled MuJoCo model, with the arm, finger and pedestal position actuators and the wheel motors.
            Its finger actuators' force range is rewritten by the loop (gripper force limit).
        data (mujoco.MjData): Simulation state. It is modified: the base is spawned and settled, then stepped.
        sources (dict): Maps a source name to a source dict. A source dict has the callable "step" (obs -> a command dict, a list of them, or
            None) and may have "start" (called once after the settle), "cleanup" (called at the end, unless "started" is present and false),
            "name" (used in messages), "hz" (the rate of its commands: a number, or a callable returning it; default the tick rate, see
            the module docstring's target modes), "state" (the keyboard source's `["state"]["drive"]` and the teleop source's `["state"]["preview_frame"]` are
            read for the viewer), and for the teleop source "status", "enable" and "disable" callables, and for the auto source "status" and
            "resume" callables.
        cfg (dict): Settings that override the defaults in LOOP_CFG. See the comments there for each key.
        viewer (dict or None): The window, as built by `make_glfw_viewer` in src/glfw_viewer.py. The loop uses the keys "key_down",
            "context", "frame" (called once per tick with an info dict), "finish", "close" and "timers". Defaults to None (headless run).
        logger (object or None): Trajectory logger with `record(obs)`, a `trajectory` list and `save()`. It records only while logging is
            switched on with the toggle_log hotkey. Defaults to None.

    Returns:
        dict: Summary of the run, with the keys
            "frames": number of ticks run (int).
            "hold_log": list of dicts, one per completed exclusivity hold, each with "t_start", "t_end", "duration" (seconds),
            "waiting" (mode of the held command), "blocked_by" (the active subsystem it waited for) and "applied" (True).
            "routes": the router table at the end of the run (dict of field to source name or tuple of names).
            "stopped_by": reason given to loop["stop"] by the hook or "aborted_by_operator", or None if the run ended otherwise (window
            closed, Esc, benchmark frames reached, replay finished).
            "bridge_log": list of the command bridge's rejections and suspensions (empty if the bridge is off), each {"tick", "time", "status" (the episode phase text), "kind", "side", "joint", "value", "limit", "count" (how many times in a row, merged), "last_tick"}.
            "mode_log": list of mode switch records, each {"tick", "time", "from", "to", "cause", "reason", "stage"}.

    Raises:
        ValueError: If the physics rate is not a whole multiple of the camera rate or of cfg["source_hz"], if cfg["mode"] is not "teleop"
            or "auto", if cfg["target_mode"] is not "interpolate" or "hold", or if cfg["auto_source"] is not one of the sources.
        RuntimeError: If an actuator the loop needs (the wheel motors, the arm, finger and pedestal actuators) is not in the model.
    """
    cfg = {**LOOP_CFG, **cfg}
    routes = {**DEFAULT_ROUTES, **cfg["routes"]}
    held = cfg["held"] or (viewer["key_down"] if viewer else (lambda code: False))
    hk = cfg["hotkeys"]
    tick_ref = cfg["tick_ref"]
    pc = time.perf_counter

    # --- Multi-rate schedule (all derived from the model timestep) ---
    physics_hz = 1.0 / model.opt.timestep

    def _every(hz, what):
        """Converts a rate to a number of physics steps.

        Args:
            hz (float): Rate in hertz. The physics rate (`physics_hz` of the enclosing function) must be a whole multiple of it.
            what (str): Name of the rate, used in the error message.

        Returns:
            int: Number of physics steps per period of `hz`.

        Raises:
            ValueError: If the physics rate is not an integer multiple of `hz`.
        """
        n = physics_hz / hz
        if abs(n - round(n)) > 1e-6:
            raise ValueError(f"physics {physics_hz:.1f} Hz is not an integer "
                             f"multiple of {what} {hz} Hz")
        return int(round(n))

    camera_hz = cfg["camera_hz"] or robot_specs.CAMERA_HZ
    cam_every = _every(camera_hz, "camera")
    steps_per_frame = _every(cfg["source_hz"], "source")
    tick_dt = steps_per_frame * model.opt.timestep
    if cfg["target_mode"] not in ("interpolate", "hold"):
        raise ValueError(f"cfg['target_mode'] must be 'interpolate' or 'hold', not {cfg['target_mode']!r}")
    interpolate = cfg["target_mode"] == "interpolate"
    warmup_steps = round(cfg["warmup_s"] * physics_hz)
    resettle_steps = round(cfg["resettle_s"] * physics_hz)
    print(f"Rates: physics {physics_hz:.0f} Hz (arm/finger servos every step) | cameras every {cam_every} steps "
          f"({physics_hz / cam_every:.0f} Hz, "
          f"{'one camera per tick' if cfg['camera_roundrobin'] else 'all cameras per tick'}) "
          f"| commands/viewer {steps_per_frame} steps/frame "
          f"(~{physics_hz / steps_per_frame:.0f} Hz)")
    print("  routes: " + ", ".join(f"{k}->{v}" for k, v in routes.items()))

    # --- Actuators ---
    def aid(name):
        """Looks up an actuator by name.

        Args:
            name (str): Actuator name in the model.

        Returns:
            int: The actuator's index.

        Raises:
            RuntimeError: If the model has no actuator of that name.
        """
        a = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        if a < 0:
            raise RuntimeError(f"Actuator '{name}' not in model.")
        return a

    wheel_ids = [aid("left_motor"), aid("right_motor")]
    # The torso camera's pan and tilt servos (src/head.py): claimed by the head controller, which holds them at the working pose unless commanded.
    head = HeadController()
    head_act_ids = [aid(PAN_ACT), aid(TILT_ACT)]
    claimed = set(wheel_ids) | set(cfg["claimed_ids"]) | set(head_act_ids)
    # Unclaimed actuators hold their settled position so the robot
    # doesn't collapse.  This is not "auto" — it's just gravity
    # compensation for joints nobody is actively controlling.
    unclaimed_ids = sorted(set(range(model.nu)) - claimed)

    base_dof = find_base_dof(model)
    if base_dof is not None:
        print(f"  Free joint '{model.joint(int(model.dof_jntid[base_dof])).name}' "
              f"dof_adr={base_dof} (velocity drive target)")
    else:
        print("  WARNING: no free joint found — velocity drive disabled")

    # Arms, fingers and the pedestal lift are MuJoCo position actuators (ctrl = target
    # angle / height); only the wheel motors are torque actuators and they get ctrl 0 (the base is
    # velocity-driven). A masked-out position actuator therefore holds its last hold target, since
    # ctrl 0 would mean "go to angle 0", not "limp".
    is_pos = model.actuator_biastype == mujoco.mjtBias.mjBIAS_AFFINE

    sides = ("left", "right")
    arm_act = {s: [aid(f"{s}_joint{i}_ctrl") for i in range(1, 8)] for s in sides}
    fing_act = {s: [aid(f"{s}_gripper_ctrl")] for s in sides}      # one actuator per hand: it drives both fingers (finger 2 follows finger 1)
    jr = lambda a: model.jnt_range[model.actuator_trnid[a, 0]]
    vadr = lambda a: int(model.jnt_dofadr[model.actuator_trnid[a, 0]])
    arm_vadr = {s: [vadr(a) for a in arm_act[s]] for s in sides}
    fing_vadr = [vadr(a) for s in sides for a in fing_act[s]]
    from src.gravity_ff import ArmGravityFeedforward, clear_held_mass, held_mass
    gff = ArmGravityFeedforward(model, arm_act, fing_act, sides)          # M185: the arm's gravity torque as a feedforward on the targets
    base_world = WorldModel([BaseTruthSource(model, data)])              # door 2: the base pose (the localizer's estimate in localizer mode, NAV-10/11; the sim-truth stand-in otherwise)
    kin = SensedKinematics(model, base_world)                            # the robot's kinematics: sensed joints + the world model's base, in a scratch copy (never the live state)
    def base_now():
        """The base pose now, from the world model (refreshed from the live state at the call)."""
        base_world.refresh(rs.clock(data))
        return base_world.base_pose()
    kin_dadr = list(robot_joint_addresses(model).values())             # the robot's joints' dof addresses (sensed velocities)
    def sense_kin():
        """Refreshes the kinematic scratch from this moment's sensed joints and the world model's base; returns the scratch (kin.data).
        The scratch also carries the robot's own commands (ctrl, read back by the robot) and its sensed joint velocities, because the sag layer
        and the finger rule read those from the state they are handed (the scratch's ctrl and qvel would otherwise stay zero)."""
        base_world.refresh(rs.clock(data))
        kin.refresh({a: v for a, v in zip(kin.robot_qadr, rs.joint_angles(data, kin.robot_qadr))})
        command_channel.set_targets(kin.data, rs.commanded(data))     # the scratch copy of the commands (the channel writes it too)
        kin.data.qvel[kin_dadr] = rs.joint_velocities(data, kin_dadr); kin.data.time = rs.clock(data)   # FIX of the place-drop bug of commit e0f4e3b3 (2026-12-04): gff.torques reads the held-mass ramp at data.time; the scratch's clock stayed 0, so the ramp read its start value (0 in the carry, full weight from landing on, never fading). The scratch now carries the robot's clock. Nothing else reads it.
        return kin.data
    clear_held_mass(model)                                                # M196: no held-object compensation left over from an earlier run
    ped_aid = aid(robot_specs.PEDESTAL_SPECS["actuator_name"])
    ped_lo, ped_hi = model.actuator_ctrlrange[ped_aid]
    ped_vadr = vadr(ped_aid)
    ped_qadr = int(model.jnt_qposadr[model.actuator_trnid[ped_aid, 0]])
    limits = {"gripper_force_ceiling": float(robot_specs.ARM_ACTUATOR_SPECS["fingers"]["force_limit"]), "arm": {s: (np.array([jr(a)[0] for a in arm_act[s]]), np.array([jr(a)[1] for a in arm_act[s]])) for s in sides},
              "gripper": tuple(jr(fing_act["left"][0])), "pedestal": (float(ped_lo), float(ped_hi))}
    # SF-125 (David 2026-11-24): the arm targets are not clipped to the hard joint limits here. The sources must see exactly the targets they sent
    # (applied()), and joint range is limited in one place, the command bridge's buffer clamp (bridge_take). Other limits (pedestal, gripper) as before.
    limits_src = {k: v for k, v in limits.items() if k != "arm"}

    base_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base_body_id < 0:
        base_body_id = 1

    # --- Spawn and settle ---
    if cfg["spawn_pos"] is not None:
        episode_start.set_qpos(data, slice(0, 3), cfg["spawn_pos"])                 # SIMULATOR TOOLS: the episode's start pose (task aa62 Part 3)
        if cfg["spawn_yaw"] is not None:
            episode_start.set_qpos(data, slice(3, 7), [math.cos(cfg["spawn_yaw"] / 2), 0.0, 0.0, math.sin(cfg["spawn_yaw"] / 2)])
        mujoco.mj_forward(model, data)
    if cfg.get("on_spawned") is not None:                                           # row M942: the spawn event (the robot is now where the episode starts)
        cfg["on_spawned"]()

    print("Settling physics ...")
    # Hold the unclaimed position actuators at home (zero; the pedestal at its default target) during warmup so the joints settle under
    # proportional-derivative (PD) control instead of drooping limp and then oscillating when the
    # main loop starts.
    hold_qpos_targets = np.zeros(model.nu)
    hold_qpos_targets[ped_aid] = robot_specs.PEDESTAL_SPECS["target_height"]
    for i in range(warmup_steps):
        # Only apply hold targets for unclaimed position actuators; zero the rest
        for a in range(model.nu):
            command_channel.set_target(data, a, hold_qpos_targets[a] if (a in unclaimed_ids and is_pos[a]) else 0.0)
        gff.apply(command_channel.live_targets(data), sense_kin())
        mujoco.mj_step(model, data)
    print(f"Settled at z={base_now().z:.4f}")

    # Capture the natural resting pose after warmup — arms hanging down
    # under gravity.  Zero velocities so they're still, then re-settle
    # briefly with proportional-derivative (PD) holding at this pose.  The PD doesn't need to fight
    # gravity (it's already at equilibrium) — it just resists disturbances
    # when the base moves.
    hold_qpos_targets = np.zeros(model.nu)
    for a in unclaimed_ids:
        qadr = model.jnt_qposadr[model.actuator_trnid[a, 0]]
        hold_qpos_targets[a] = rs.joint_angle(data, qadr)  # actual drooped angle (a sensed encoder position)
        if model.actuator_ctrllimited[a]:       # the settled angle can sit a hair outside a soft joint limit (e.g. -3e-5 rad on a joint whose limit is 0 at the lower real gains); a
            hold_qpos_targets[a] = np.clip(hold_qpos_targets[a], *model.actuator_ctrlrange[a])   # target outside the range would be clipped later and look like an unapplied command
        va = model.jnt_dofadr[model.actuator_trnid[a, 0]]
        episode_start.set_qvel(data, va, 0.0)  # kill any residual swing (SIMULATOR TOOLS: the rest setup)
    hold_qpos_targets[ped_aid] = robot_specs.PEDESTAL_SPECS["target_height"]
    mujoco.mj_forward(model, data)

    # Brief re-settle with PD active so everything stabilizes
    for i in range(resettle_steps):
        for a in unclaimed_ids:
            if is_pos[a]:
                command_channel.set_target(data, a, hold_qpos_targets[a])
        gff.apply(command_channel.live_targets(data), sense_kin())
        mujoco.mj_step(model, data)
    print(f"Arms locked at resting pose, re-settled at z={base_now().z:.4f}")

    # Arm and finger targets in "interpolate" mode: the ctrl of actuator a at physics step k of its ramp is ramp_from + (target - ramp_from) * k / ramp_len
    # (the target itself once k >= ramp_len). A command for the actuator starts a new ramp from the ctrl of the last physics step (`last_ctrl`).
    # Actuators without a ramp (the pedestal, the wheel motors) have ramp_k huge, so their ctrl is the target.
    last_ctrl = np.where(is_pos, hold_qpos_targets, 0.0)
    ramp_from, ramp_len, ramp_k = last_ctrl.copy(), np.ones(model.nu), np.full(model.nu, 1e12)
    steps_axis = np.arange(1, steps_per_frame + 1, dtype=float)[:, None]

    def ctrl_block():
        """Computes the ctrl vector of each physics step of the coming tick and moves the ramps on by one tick.

        Reads `hold_qpos_targets` and the ramp state of the enclosing function; sets `last_ctrl` to the last row. Wheel motors get 0.

        Returns:
            numpy.ndarray: Shape (steps_per_frame, model.nu).
        """
        nonlocal last_ctrl
        frac = np.clip((ramp_k[None, :] + steps_axis) / ramp_len[None, :], 0.0, 1.0)
        block = np.where(frac >= 1.0, hold_qpos_targets[None, :], ramp_from[None, :] + (hold_qpos_targets - ramp_from)[None, :] * frac)
        block = np.where(is_pos[None, :], block, 0.0)
        for k in range(block.shape[0]):                      # the head's servos: one setpoint step per physics step (speed-limited, src/head.py)
            head.advance(robot_specs.SIMULATION_TIMESTEP)
            block[k, head_act_ids] = head.servo_ctrl()
        for k in range(block.shape[0]):                      # M269: the elbow guard clamps each physics step's arm targets (measured pose at the tick's start)
            safe = elbow_guard.clamp(sense_kin().qpos, {s: block[k, arm_act[s]] for s in sides}, block[k, ped_aid])
            for s in sides:
                block[k, arm_act[s]] = safe[s]
        ramp_k[:] += steps_per_frame
        last_ctrl = block[-1].copy()
        return block

    def command_steps(src):
        """Returns the command period of a source in physics steps: from its "hz" (a number or a callable), at least one tick."""
        hz = src.get("hz")
        hz = hz() if callable(hz) else hz
        return steps_per_frame if not hz else max(steps_per_frame, int(round(physics_hz / hz)))

    replay = cfg["replay"]
    tick_dump = cfg.get("tick_dump")   # diagnostic only (data/logs/replay_check_20261125/diag_dump.py): called after each tick's physics with read-only references; None in every normal run
    recorder = None
    if replay is not None:
        replay["on_start"](model, data)
    elif cfg["record_run"]:
        recorder = RunRecorder(cfg["record_run"], model, data, {**cfg, "claimed_ids": list(cfg["claimed_ids"])}, cfg["record_meta"],
                               cfg["source_hz"], steps_per_frame, seed=cfg.get("run_seed"))

    # Sources that build things that need the settled robot (the teleop session, the fake operator's clock)
    for src in sources.values():
        if "start" in src:
            src["start"]()

    # --- Cameras: the viewer's GL context, or an offscreen one when headless ---
    rig, gl_keepalive = None, None
    if cfg["cameras"]:
        if viewer is not None:
            context = viewer["context"]
        else:
            gl_keepalive, context = _headless_context(model)
        # Render once so frames exist before the first camera tick.
        rig = CameraRig(model, robot_specs.CAMERA_SPECS, context, shadows=cfg["camera_shadows"])
        rig.render(data)
    cam_names = [cs["name"] for cs in robot_specs.CAMERA_SPECS]
    cam_tick = 0

    # --- Operator insets: their own rig (shadows off, small), rendered only on viewer redraws ---
    draw_every = max(1, round(cfg["source_hz"] / cfg["viewer_draw_hz"])) if viewer is not None else 1
    irig, inset_every, inset_tick = None, 1, 0
    if viewer is not None and cfg["inset_cameras"]:
        w_i, h_i = cfg["inset_res"]
        ispecs = [{**cs, "resolution": (w_i, h_i), "shadows": cfg["inset_shadows"]} for cs in robot_specs.CAMERA_SPECS]
        irig = CameraRig(model, ispecs, viewer["context"], shadows=cfg["inset_shadows"])
        irig.render(data)
        # renders per second = n_cameras * inset_hz, one every `inset_every` redraws
        inset_every = max(1, round((cfg["source_hz"] / draw_every) / (len(ispecs) * cfg["inset_hz"])))
        print(f"Viewer: redraw every {draw_every} ticks ({cfg['source_hz'] / draw_every:.1f} Hz); operator insets {w_i}x{h_i}, shadows "
              f"{'on' if cfg['inset_shadows'] else 'off'}, one camera every {inset_every} redraws "
              f"(each camera ~{cfg['source_hz'] / draw_every / inset_every / len(ispecs):.1f} Hz)")
    elif viewer is not None:
        print(f"Viewer: redraw every {draw_every} ticks ({cfg['source_hz'] / draw_every:.1f} Hz); no operator insets")

    # --- The loop's state: the applied targets, the base Twist, the exclusivity / hold bookkeeping ---
    st = {"twist": (0.0, 0.0)}
    ex = {"active": None, "pending": None, "hold_t0": None, "hold_blocker": None, "log": [], "warned": set(),
          "still": {"base": 0.0, "pedestal": 0.0, "arms": 0.0}}
    msgs_seen = set()

    # Gripper force limits: the force each finger of a gripper may apply (N). Set by a gripper command's max_force (default: the hardware ceiling) and
    # written into the finger actuators' force range, once per tick, here and only here (policies never touch the model). The model is shared by
    # episodes, so every run starts by putting the ceiling back.
    ceiling = limits["gripper_force_ceiling"]
    fingers_per_act = robot_specs.ARM_ACTUATOR_SPECS["fingers"]["fingers_per_actuator"]
    grip_force = {s: ceiling for s in sides}
    grip_set = {s: None for s in sides}

    def set_grip_force(forces):
        """Writes the finger force limits into the model's finger actuators.

        Changes `model.actuator_forcerange` of the gripper actuator of a side to [-n F, n F] (the one actuator drives both fingers, n = fingers_per_actuator, so each finger
        may press with F), only when F differs from the value written last time (kept in `grip_set` of the enclosing function).

        Args:
            forces (sequence of float): Force limit in newtons for each finger, one value for the left gripper and one for the right,
                in that order.
        """
        for s, F in zip(sides, forces):
            if grip_set[s] != F:
                model.actuator_forcerange[fing_act[s]] = [-fingers_per_act * F, fingers_per_act * F]
                grip_set[s] = F

    set_grip_force([ceiling, ceiling])

    def hold_arm_now():
        """The arm targets the loop holds now, after the sag trim and the bridge: {side: list of 7 radians}. The arms' own targets."""
        return {s: [float(hold_qpos_targets[a]) for a in arm_act[s]] for s in sides}

    def applied():
        """Reports what the sources see of the loop's targets (the "applied" entry of the observation).

        The arm targets are the ones the sources commanded (SF-119), not the held ones, so a source never reads back the sag trim, the
        bridge's limits or the safety filter's shaping. Reads the base Twist, the gripper force limits, the hold targets from the enclosing function.

        Returns:
            dict: With the keys
                "twist": (forward speed in metres per second, yaw rate in radians per second).
                "gripper_force": {side: force limit per finger in newtons}.
                "pedestal": pedestal lift target in metres.
                "arm_targets": {side: list of 7 joint targets in radians}.
                "gripper": {side: finger travel target in metres}.
                "mode": the active subsystem under exclusivity (a name or None).
        """
        arm_now = hold_arm_now()
        if src_arm_targets:
            # SF-119 (cut the loop, David 2026-11-22): the sources see the arm targets they commanded, for every source. Before the first arms
            # command there is nothing commanded yet, so the hold is shown. The arms get the corrected targets through the hold (apply_cmd).
            # Phase C step 3 (braking layer) already showed the commanded targets; this makes it the rule for all modes.
            arm_now = {s: list(src_arm_targets.get(s, arm_now[s])) for s in sides}
        return {"twist": st["twist"], "gripper_force": dict(grip_force), "pedestal": float(hold_qpos_targets[ped_aid]),
                "arm_targets": arm_now,
                "gripper": {s: float(hold_qpos_targets[fing_act[s][0]]) for s in sides}, "mode": ex["active"]}

    def apply_cmd(cmd):
        """Stores a validated command in the loop's targets (nothing is moved yet).

        An arms command also starts, in "interpolate" mode, the ramp of every actuator it sets (over cmd["period_steps"], one tick if absent).
        A base command sets the Twist `st["twist"]`; a pedestal command sets the pedestal entry of `hold_qpos_targets`; an arms command sets the arm and finger entries of
        `hold_qpos_targets` and the gripper force limits `grip_force` (None means the ceiling). Other modes change nothing.

        Args:
            cmd (dict): A command returned by `validate_command` (clean, with "mode").
        """
        mode = cmd["mode"]
        if mode == "base":
            st["twist"] = cmd["twist"]
        elif mode == "pedestal":
            hold_qpos_targets[ped_aid] = cmd["height"]
        elif mode == "arms":
            moved = []
            for s, q in cmd.get("arm_targets", {}).items():
                hold_qpos_targets[arm_act[s]] = q
                moved += arm_act[s]
            for s, g in cmd.get("gripper", {}).items():
                hold_qpos_targets[fing_act[s]] = g
                moved += fing_act[s]
            if interpolate and moved:                       # a new ramp from where the ctrl is now to the new target
                idx = np.asarray(moved, int)
                # 2026-11-30 (David, approved): the hold re-send (cmd["continue_ramp"]) does not restart a ramp still in progress; it keeps the source's ramp
                fresh = np.ones(len(idx), bool) if not cmd.get("continue_ramp") else ~(ramp_k[idx] < ramp_len[idx])
                fi = idx[fresh]
                ramp_from[fi], ramp_k[fi], ramp_len[fi] = last_ctrl[fi], 0.0, cmd.get("period_steps", steps_per_frame)
            for s, F in cmd.get("gripper_force", {}).items():
                grip_force[s] = ceiling if F is None else F

    # --- The command bridge (row M193): the real arms' command limits between the sources and the arm targets ---
    bcfg = {**COMMAND_BRIDGE_CFG, **(cfg.get("command_bridge") or {})}
    bridge = {"on": bool(bcfg["enabled"]) and cfg["replay"] is None, "cmd": None, "target": {}, "accepted": {}, "suspended": False, "log": [], "printed": 0, "shrink_log": [],
              "pending_clamp": {s_: np.zeros(7, bool) for s_ in sides}}      # SF-122 stage 2: clamped joints since the last update (for the "updates" count)
    bridge_every = max(1, int(round(cfg["source_hz"] / bcfg["rate_hz"])))
    sag_held = {}                        # answer 1: side -> the arm's last source target (the sag layer runs on it every tick)
    bridge_step = bcfg["max_joint_velocity_rad_s"] / bcfg["rate_hz"]                      # rad: the most the command moves per update
    bridge_buf = {s: buffer_limits(limits["arm"][s][0], limits["arm"][s][1]) for s in sides}   # SF-122 stage 1: the joint buffer (hard limits moved in by the 10-degree margin)
    for k_ in BRIDGE_CLAMP:
        for s_ in sides:
            BRIDGE_CLAMP[k_][s_] = np.zeros(7, int)
    BRIDGE_SHRINK.update({"updates": 0, "min_factor": 1.0, "rule": {"speed": 0, "step": 0}, "arm": {"left": 0, "right": 0}})
    del BRIDGE_TIME[:]
    arm_qadr = {s: [int(model.jnt_qposadr[model.actuator_trnid[a, 0]]) for a in arm_act[s]] for s in sides}
    held_validity = HeldLoadValidity(sides, PICK_PLACE_CFG["held_load_valid_window_s"], PICK_PLACE_CFG["held_load_valid_speed_rad_s"],
                                     PICK_PLACE_CFG["held_load_valid_acc_rad_s2"])     # M362 (2026-12-01): the record flag's state (one history per arm)
    # --- M253: the open catch (one per hand, always on) and the chunk player ---
    fq_adr = {s: int(model.jnt_qposadr[model.joint(f"openarm_{s}_finger_joint1").id]) for s in sides}
    fv_adr = {s: int(model.jnt_dofadr[model.joint(f"openarm_{s}_finger_joint1").id]) for s in sides}
    hold_det = {s: HoldDetector() for s in sides}
    relax = ReleaseRelax(sides)                                 # M364: the relax at release, one state per hand
    sf_plugin = None
    src_arm_targets = {}                 # Phase C step 3: the arm targets the sources commanded, before the safety filter's shaping (see applied())
    if cfg["safety_filter_mode"] != "off" and cfg["replay"] is None:     # row SF-59: off imports nothing; a replay feeds recorded inputs and is never filtered
        from src.safety_filter_plugin import make_sim_plugin
        sf_plugin = make_sim_plugin(model, data, cfg, {"fing_qadr": fq_adr, "ped_qadr": ped_qadr})
    catch = {s: OpenCatch(model, s, fq_adr[s], fv_adr[s]) for s in sides}
    gate = SourceGate(max(1, int(round(cfg["source_hz"] / CHUNK_CFG["rate_hz"]))))   # chunks play every 5 ticks at 150 Hz and 30 per second
    open_catch_log = []                                        # entries {"tick", "side", "kind", ...} (caught, repeat_ignored, released, failed_hold, opened, ...)
    # --- M262: the sag trim, one layer per arm (always on). Its posture target is cfg["sag_home_q"] (side -> 7 radians), else the joints at the start ---
    sag_home = cfg.get("sag_home_q") or {}
    sag = {s: SagLayer(model, kin.data, s, sag_home[s] if s in sag_home else rs.joint_angles(data, arm_qadr[s])) for s in sides}   # stage 2: the measure rule (T = 2 s, SF-127) is the production layer
    elbow_guard = ElbowGuard(model, sides, arm_qadr, ped_qadr)     # M269: the elbow joint centre stays above ELBOW_GUARD_CFG["min_joint_z_m"]
    # --- M369 (2026-12-01): the weighing of each hand at the controller's own lift (one per hand, always on; src/lift_weigh.py). The pad centre is the robot's own kinematics (the same point as the script's pad) ---
    def pad_point(s):
        tcp, pad = gff.pads[s]
        return lambda _kd: kin.data.xpos[tcp] + kin.data.xmat[tcp].reshape(3, 3) @ pad
    lw = {s: LiftWeigh(s, LIFT_WEIGH_CFG) for s in sides}
    lift_grip_open = {s: catch[s].is_open(float(hold_qpos_targets[fing_act[s][0]])) for s in sides}    # the hand's gripper command was open (the close event is a change of this)

    def release_cap(f):
        """M255: the force cap (N per finger) of a released open: the caught command's own max_force, clipped to the hardware ceiling as
        src/commands.py clips a requested max_force. A caught command with NO max_force gets the ceiling (the rule commands.py uses for an
        omitted max_force). NEEDS DECISION (David): that case is not yet decided."""
        ceiling = limits["gripper_force_ceiling"]
        return ceiling if f is None else min(f, ceiling)

    def bridge_note(frame_, side, joint, kind, value, limit):
        """Logs a bridge rejection or suspension (the joint's number is 1 to 7) and prints the first 20 distinct ones.

        An event that repeats the previous one (same kind, arm and joint, at most one update later) is not a new entry: its "count" and "last_tick" grow.
        """
        last = bridge["log"][-1] if bridge["log"] else None
        if last is not None and (last["kind"], last["side"], last["joint"]) == (kind, side, joint) and frame_ - last["last_tick"] <= bridge_every:
            last["count"] += 1
            last["last_tick"] = frame_
            return
        rec_ = {"tick": frame_, "time": float(rs.clock(data)), "status": status, "kind": kind, "side": side, "joint": joint, "value": float(value), "limit": float(limit), "count": 1, "last_tick": frame_}
        bridge["log"].append(rec_)
        if bridge["printed"] < 20:
            bridge["printed"] += 1
            print(f"[bridge] t={rec_['time']:.2f} s ({status}): {kind}: {side} joint {joint}, value {value:+.3f}, limit {limit:+.3f}")

    def bridge_override(frame_):
        """Part 2 (src/bridge_override.py): braking must exceed the bridge limits, so the bridge's command jumps to the latest target now and an
        ERROR is logged. The error means the look-ahead did not catch the obstacle early enough: a bug to investigate."""
        out, errors = force_to_target(bridge, bridge_step, bcfg["max_target_step_rad"])
        for line in errors:
            bridge_note(frame_, line.split(":")[0], 0, "ERROR override: braking exceeded the bridge limits", 1.0, 0.0)
            print(f"[bridge] ERROR t={rs.clock(data):.2f} s: {line}")
        if out:
            apply_cmd({"mode": "arms", "arm_targets": out, "period_steps": steps_per_frame})

    def bridge_precheck(cmd, frame_):
        """SF-122 stage 1: no rejection any more. An arms command's targets outside the joint limits are clamped into the joint buffer by
        bridge_take (targets) and bridge_update (commands); validate_command clips them to the hard limits first, as before."""
        return cmd

    def log_chain(stage, cmd_, name_):
        """Logging only: records the arm targets of one command at one stage (CMD_CHAIN)."""
        if cmd_.get("mode") != "arms" or not cmd_.get("arm_targets"):
            return
        for s__, q__ in cmd_["arm_targets"].items():
            CMD_CHAIN.append((float(rs.clock(data)), s__, stage, name_, np.asarray(q__, float).copy(), bool(relax.active(s__))))

    def sag_correct(cmd):
        """M262, S5 (Phase S): the sag trim layer for one command (src/sag_layer.py correct_command): every arm target; each arm's trim holds while its command stands still."""
        nominal = cmd.get("period_steps", steps_per_frame) * model.opt.timestep
        for s_ in sides:                                   # M226 (David 2026-11-25): the release freeze follows the open-catch helper's own state (src/open_catch.py), not the ramp to zero
            sag[s_].open_hold = catch[s_].state in ("ramp", "opening")
        return correct_command(sag, cmd, sense_kin(), t, nominal)

    MANIPULATION_SOURCES = ("vla",)   # the safety filter's manipulation flag (the cmd "manip" tag): the sources named here (M264). The sag trim no longer reads it (S5)

    def is_manipulation(name):
        """M264: whether a source is the manipulation source now: a source named in MANIPULATION_SOURCES, or the auto source (the scripted policy)
        while its orchestrator status says its current segment is a manipulation segment."""
        if name in MANIPULATION_SOURCES:
            return True
        return name == auto_src and "status" in sources[auto_src] and sources[auto_src]["status"]().get("module") == "manipulation"

    def bridge_take(cmd):
        """Keeps the arm targets of an arms command as the bridge's latest targets and returns the command without them (None if nothing else is in it)."""
        if not bridge["on"] or cmd["mode"] != "arms" or not cmd.get("arm_targets"):
            return cmd
        for s, q in cmd["arm_targets"].items():
            qc_, m_ = clamp_to_buffer(q, *bridge_buf[s])
            BRIDGE_TAKE.append((float(rs.clock(data)), s, np.array(q, float).copy(), qc_.copy()))                                 # SF-122 stage 1: the buffer clamp (not a rejection)
            BRIDGE_CLAMP["target"][s] += m_.astype(int)
            bridge["pending_clamp"][s] = bridge["pending_clamp"][s] | m_
            bridge["target"][s] = qc_
        rest = {kk: v for kk, v in cmd.items() if kk != "arm_targets"}
        return rest if any(kk in rest for kk in ("gripper", "gripper_force")) else None

    def bridge_update(frame_):
        """One update of the bridge (every `bridge_every` ticks): suspension check, rejection check, then the limited command is applied (ramped over the update period)."""
        if not bridge["on"] or not bridge["target"] or frame_ % bridge_every:
            return
        if bridge["cmd"] is None:
            bridge["cmd"] = {s: hold_qpos_targets[arm_act[s]].copy() for s in sides}
        cmd_q = bridge["cmd"]
        err = {s: cmd_q[s] - rs.joint_angles(data, arm_qadr[s]) for s in sides}                      # the command's distance from the measured joint angles
        worst = max(((float(np.max(np.abs(err[s]))), s) for s in sides))
        if worst[0] > bcfg["max_tracking_error_rad"]:
            if not bridge["suspended"]:
                bridge["suspended"] = True
                k = int(np.argmax(np.abs(err[worst[1]])))
                bridge_note(frame_, worst[1], k + 1, "suspended: tracking error", err[worst[1]][k], bcfg["max_tracking_error_rad"])
            for s_ in sides:                                                                 # SF-122 stage 2: the sag layer learns the held output and that the arm is suspended
                sag[s_].observe(cmd_q[s_], rs.clock(data), True)
            return
        if bridge["suspended"]:
            bridge["suspended"] = False
            bridge_note(frame_, worst[1], int(np.argmax(np.abs(err[worst[1]]))) + 1, "resumed: tracking error recovered", worst[0], bcfg["max_tracking_error_rad"])
        # stage 3 (David d0bc 2026-11-24): ONE uniform shrink for both arms. Each rule's factor (its limit over the largest per-joint move of either
        # arm), the smallest applied to every joint's move; no rejection, no per-joint clip. Within the limits the factor is 1 and the target is reached.
        moves = {s: (np.zeros(7) if bridge["target"].get(s) is None else bridge["target"][s] - cmd_q[s]) for s in sides}
        f, rule_, arm_, joint_, peak_ = shrink_factor(moves, bcfg["max_target_step_rad"], bridge_step)
        if f < 1.0:
            BRIDGE_SHRINK["updates"] += 1
            BRIDGE_SHRINK["min_factor"] = min(BRIDGE_SHRINK["min_factor"], f)
            BRIDGE_SHRINK["rule"][rule_] += 1
            BRIDGE_SHRINK["arm"][arm_] += 1
            bridge["shrink_log"].append({"tick": frame_, "time": float(rs.clock(data)), "factor": float(f), "rule": rule_, "arm": arm_, "joint": joint_,
                                         "peak_move_rad": float(peak_)})
        out = {}
        for s, tgt in bridge["target"].items():
            BRIDGE_TRACE.append((float(rs.clock(data)), s, np.array(tgt, float).copy(), cmd_q[s].copy(), float(f), rule_))
            cmd_q[s] = apply_shrink(cmd_q[s], tgt, f)
            bridge["accepted"][s] = np.array(tgt, float).copy()
            out[s] = [float(v) for v in cmd_q[s]]
        for s_ in sides:                                                                     # SF-122 stage 2: the bridge's output of this update goes to the sag layer (REF = output - dq)
            sag[s_].observe(cmd_q[s_], rs.clock(data), False)
            BRIDGE_CLAMP["updates"][s_] += bridge["pending_clamp"][s_].astype(int)           # the joints whose target was clamped since the last update
            bridge["pending_clamp"][s_] = np.zeros(7, bool)
        acc = bridge["accepted"]
        BRIDGE_ACCEPTED_LOG["tick"] = frame_
        BRIDGE_ACCEPTED_LOG["accepted_L"] = acc["left"].copy() if "left" in acc else None
        BRIDGE_ACCEPTED_LOG["accepted_R"] = acc["right"].copy() if "right" in acc else None
        BRIDGE_ACCEPTED_LOG["limited_L"], BRIDGE_ACCEPTED_LOG["limited_R"] = cmd_q["left"].copy(), cmd_q["right"].copy()
        apply_cmd({"mode": "arms", "arm_targets": out, "period_steps": bridge_every * steps_per_frame})

    # --- Exclusivity and the hold rule ---
    def measure_still():
        """Updates, per subsystem, how long its measured velocity has been below the settled threshold.

        Reads the measured velocities from `data.qvel` and the thresholds from `cfg` ("settle_*"). For the base the commanded Twist must be
        below the thresholds too. For each of "base", "pedestal" and "arms" the matching entry of `ex["still"]` grows by one tick
        (`tick_dt` seconds) while the subsystem is below its thresholds and is reset to 0 otherwise.
        """
        bp_ = base_now()                                   # the base's velocity: from the world model's base entry (the localizer's estimate in localizer mode, NAV-10/11; the sim-truth stand-in otherwise)
        base_ok = base_dof is None or (math.hypot(bp_.vx, bp_.vy) < cfg["settle_base_lin"]
                                       and abs(bp_.wz) < cfg["settle_base_ang"]
                                       and abs(st["twist"][0]) < cfg["settle_base_lin"] and abs(st["twist"][1]) < cfg["settle_base_ang"])
        ped_ok = abs(rs.joint_velocity(data, ped_vadr)) < cfg["settle_ped_speed"]
        arm_ok = max(abs(float(v)) for s in sides for v in rs.joint_velocities(data, arm_vadr[s])) < cfg["settle_arm_speed"] \
            and max(abs(float(v)) for v in rs.joint_velocities(data, fing_vadr)) < cfg["settle_finger_speed"]
        for name, ok in (("base", base_ok), ("pedestal", ped_ok), ("arms", arm_ok)):
            ex["still"][name] = ex["still"][name] + tick_dt if ok else 0.0

    dwell = {"base": cfg["settle_base_dwell"], "pedestal": cfg["settle_ped_dwell"], "arms": cfg["settle_arm_dwell"]}
    settled = lambda sub: ex["still"][sub] >= dwell[sub]

    def stop_base():
        """Brings the Twist toward zero by one tick at the configured deceleration (during a hold, after a mode switch, or on idle).

        Changes `st["twist"]` by at most cfg["base_stop_lin_decel"] and cfg["base_stop_ang_decel"] times the tick length, without
        crossing zero.
        """
        lin, ang = st["twist"]
        dl, da = cfg["base_stop_lin_decel"] * tick_dt, cfg["base_stop_ang_decel"] * tick_dt
        st["twist"] = (lin - math.copysign(min(abs(lin), dl), lin), ang - math.copysign(min(abs(ang), da), ang))

    def exclusive_select(cmds, t):
        """Reduces this tick's commands to the ones to apply now, at most one subsystem (the exclusivity and hold rule).

        If several non-idle commands arrive only the first is used (warned once per combination of modes). An idle command with nothing else
        clears any waiting command and brings the base to a stop. A command for the active subsystem, or for any subsystem once the active
        one has settled, is applied (a finished hold is logged in `ex["log"]` and printed). Otherwise it waits in `ex["pending"]`, replacing any older
        waiting command, and a moving base is brought to a stop meanwhile.

        Args:
            cmds (list of dict): This tick's validated commands.
            t (float): Simulation time in seconds.

        Returns:
            list of dict: The commands to apply now: empty or one command. Changes `ex`, and `st["twist"]` through `stop_base`.
        """
        nonidle = [c for c in cmds if c["mode"] != "idle"]
        modes = {c["mode"] for c in nonidle}
        if len(modes) > 1 and tuple(sorted(modes)) not in ex["warned"]:
            ex["warned"].add(tuple(sorted(modes)))
            print(f"[exclusive] commands for {sorted(modes)} in one tick: only the first ('{nonidle[0]['mode']}') is used")
        new = nonidle[0] if nonidle else None
        if new is None and any(c["mode"] == "idle" for c in cmds):
            ex["pending"] = None
            stop_base()
            return []
        cand = new if new is not None else ex["pending"]
        if cand is None:
            return []
        active = ex["active"]
        if active in (None, cand["mode"]) or settled(active):
            if ex["pending"] is not None or ex["hold_t0"] is not None:
                dur = t - ex["hold_t0"]
                ex["log"].append({"t_start": ex["hold_t0"], "t_end": t, "duration": dur, "waiting": cand["mode"],
                                  "blocked_by": ex["hold_blocker"], "applied": True})
                print(f"[hold] t={t:.2f} s: '{cand['mode']}' command applied after waiting {dur:.2f} s for '{ex['hold_blocker']}' to settle")
            ex["pending"], ex["hold_t0"], ex["hold_blocker"] = None, None, None
            ex["active"] = cand["mode"]
            return [cand]
        if ex["hold_t0"] is None:
            ex["hold_t0"], ex["hold_blocker"] = t, active
            print(f"[hold] t={t:.2f} s: '{cand['mode']}' command waits for '{active}' to settle")
        ex["pending"] = cand                       # newest replaces older
        if active == "base":
            stop_base()
        return []

    # --- Controller mode: "teleop" (the router as configured) or "auto" (the auto source owns every field) ---
    auto_src = cfg["auto_source"]
    if cfg["mode"] not in ("teleop", "auto"):
        raise ValueError(f"cfg['mode'] must be 'teleop' or 'auto', not {cfg['mode']!r}")
    if (cfg["mode"] == "auto" or auto_src is not None) and auto_src not in sources:
        raise ValueError(f"cfg['auto_source'] = {auto_src!r} is not one of the sources {sorted(sources)}")
    ctl = {"mode": "teleop", "note": None, "ramp": False, "log": [], "tables": {"teleop": dict(routes)},
           "requested": False, "responded": False, "alert_seq": 0}
    teleop = sources.get("teleop")

    def switch_mode(new, cause, reason=None):
        """Switches the controller between "teleop" and "auto" mode.

        Does nothing if the mode is already `new`. Otherwise it saves the operator's routing table when leaving teleop (and disables the teleop
        source if it owns the arms), replaces the router table in place (all fields to the auto source, or the saved teleop table, enabling the
        teleop source again if it owned the arms), sets the base-stop ramp, clears the exclusivity state, updates the operator-request flags and
        alert counter in `ctl`, appends a record to `ctl["log"]` (using the enclosing `frame` tick counter) and prints the switch.

        Args:
            new (str): The mode to switch to, "teleop" or "auto".
            cause (str): Why: "operator_key", "policy_request" or "initial".
            reason (str or None): Text given by the policy with a request, shown to the operator. Defaults to None.

        Raises:
            ValueError: If `new` is "auto" and the loop has no auto source.
        """
        old = ctl["mode"]
        if new == old:
            return
        if new == "auto" and auto_src is None:
            raise ValueError("no auto source: the loop has no auto mode")
        if old == "teleop":                               # keep the operator's arm routing (F2) for the way back
            ctl["tables"]["teleop"] = dict(routes)
            if teleop is not None and routes["arms.left"] == "teleop":
                teleop["disable"]()
        routes.clear()
        routes.update(ctl["tables"]["teleop"] if new == "teleop" else {k: auto_src for k in ROUTE_KEYS})
        if new == "auto":
            routes.update(cfg.get("auto_routes", {}))         # M260: fields that a second source also owns (the mock policy takes the arm and gripper)
        if new == "teleop" and teleop is not None and routes["arms.left"] == "teleop":
            teleop["enable"]()
        ctl.update(mode=new, ramp=True, note=reason if cause == "policy_request" else None, requested=cause == "policy_request", responded=False)
        if cause == "policy_request":
            ctl["alert_seq"] += 1
        ex.update(active=None, pending=None, hold_t0=None, hold_blocker=None)
        stage = None
        if auto_src is not None and "status" in sources[auto_src]:
            stage = sources[auto_src]["status"]().get("stage")
        ctl["log"].append({"tick": frame, "time": rs.clock(data), "from": old, "to": new, "cause": cause, "reason": reason, "stage": stage})
        print(f"[mode] t={rs.clock(data):.2f} s (tick {frame}): {old.upper()} -> {new.upper()}  ({cause}{': ' + reason if reason else ''})"
              + (f"  [stage {stage}]" if stage else ""))

    def key_down(spec):
        """Tells whether a hotkey is currently held down.

        Args:
            spec (int or tuple or list): One key code or several (for example Enter and the keypad Enter).

        Returns:
            bool: True if any of the keys is held, according to the `held` function of the enclosing function.
        """
        return any(held(c) for c in (spec if isinstance(spec, (tuple, list)) else (spec,)))

    def key_label(spec):
        """Gives a readable name for a hotkey, for the banner text.

        Args:
            spec (int or tuple or list): One key code, or several, of which the first is named.

        Returns:
            str: The name of the matching `glfw.KEY_*` constant without the prefix, in title case ("Delete"), or the key code as text if
            no constant matches.
        """
        import glfw
        code = spec[0] if isinstance(spec, (tuple, list)) else spec
        for n in dir(glfw):
            if n.startswith("KEY_") and getattr(glfw, n) == code:
                return n[4:].replace("_", " ").title()
        return str(code)

    all_keys = None

    def any_key_down():
        """Tells whether any keyboard key at all is held down (used to see that the operator has responded).

        Builds the list of all `glfw.KEY_*` codes on first use and keeps it in `all_keys` of the enclosing function.

        Returns:
            bool: True if any key is held, according to the `held` function of the enclosing function.
        """
        nonlocal all_keys
        if all_keys is None:
            import glfw
            all_keys = [getattr(glfw, n) for n in dir(glfw) if n.startswith("KEY_") and isinstance(getattr(glfw, n), int) and getattr(glfw, n) >= 0]
        return any(held(c) for c in all_keys)

    def banner():
        """Builds the operator banner for the viewer.

        Returns:
            tuple or None: None when the controller is in auto mode, or when there is neither an auto source nor an abort key. Otherwise
            (text, kind): kind "needed" with the text "OPERATOR NEEDED: <reason>" for a policy request the operator has not answered, or kind
            "control" with the text "OPERATOR CONTROL: <hand-back key> = hand back to policy, <abort key> = abort episode" (only the keys
            that are configured).
        """
        if ctl["mode"] != "teleop" or auto_src is None and not hk.get("abort"):
            return None
        if ctl["requested"] and not ctl["responded"]:
            return f"OPERATOR NEEDED: {ctl['note']}", "needed"
        keys = []
        if auto_src is not None and hk.get("hand_back") is not None:
            keys.append(f"{key_label(hk['hand_back'])} = hand back to policy")
        if hk.get("abort") is not None:
            keys.append(f"{key_label(hk['abort'])} = abort episode")
        return "OPERATOR CONTROL: " + ", ".join(keys), "control"

    # --- Bench / test hooks ---
    bench_log = None
    if cfg["bench_log"]:
        bench_log = open(cfg["bench_log"], "w", newline="")
        bench_csv = csv.writer(bench_log)
        log_joints = [model.joint(f"openarm_{sd}_joint{i}").qposadr[0] for sd in ("left", "right") for i in range(1, 8)] \
            + [model.joint(f"openarm_{sd}_finger_joint{k}").qposadr[0] for sd in ("left", "right") for k in (1, 2)]
        bench_csv.writerow(["sim_time", "base_x", "base_y", "base_yaw_deg", "pedestal_m"]
                           + [f"{sd}_joint{i}" for sd in ("left", "right") for i in range(1, 8)]
                           + [f"{sd}_finger{k}" for sd in ("left", "right") for k in (1, 2)])
    tm = {"phys": 0.0, "cam": 0.0, "inset": 0.0}
    bench_warmup = max(1, round(0.16 / tick_dt))      # ticks discarded before the benchmark timing (0.16 s: 10 ticks at 62.5 Hz)
    t_bench0 = None
    ds_state = sources["keyboard"]["state"]["drive"] if "keyboard" in sources else {}
    jog_ids = {"L3": arm_act["left"][2], "R1": arm_act["right"][0], "Lg": fing_act["left"][0], "Rg": fing_act["right"][0]}

    # --- hook API for cfg["on_tick"] ---
    stop_req = [None]
    rig_box = {"rig": rig, "gl": None}

    def render(name):
        """Renders one frame of a camera from the current state (the "render" entry of the hook API).

        Creates a camera rig on first use if the loop has none (with an offscreen context when there is no viewer); that rig is kept in
        `rig_box` and its context freed at the end of the run.

        Args:
            name (str): Camera name from robot_specs.CAMERA_SPECS.

        Returns:
            numpy.ndarray: A copy of the image, shape (height, width, 3), unsigned 8-bit red, green, blue.
        """
        if rig_box["rig"] is None:
            if viewer is not None:
                ctx = viewer["context"]
            else:
                rig_box["gl"], ctx = _headless_context(model)
            rig_box["rig"] = CameraRig(model, robot_specs.CAMERA_SPECS, ctx, shadows=cfg["camera_shadows"])
        rig_box["rig"].render(data, [name])
        return rig_box["rig"].images[name].copy()

    def snapshot_images():
        """Renders every camera at full quality from the current state (for the viewer's F3 snapshot key and test snapshots).

        Returns:
            dict: Camera name to image (numpy.ndarray of shape (height, width, 3), unsigned 8-bit), see `render`.
        """
        return {n: render(n) for n in cam_names}

    loop_api = {"routes": routes, "mode": lambda: ctl["mode"], "switch_mode": switch_mode, "stop": lambda reason="stop": stop_req.__setitem__(0, reason), "render": render}
    status = None

    def advance(vx, vy, wz, ctrl_steps):
        """Runs one tick of physics: `steps_per_frame` steps, with the ctrl and the base velocity written before each (shared by live runs and replays).

        After each step it counts the step in `step_count`, writes a row to the benchmark comma-separated values file every 75 steps if
        cfg["bench_log"] is set, calls the replay's "on_step" hook if replaying, and every `cam_every` steps renders the policy cameras
        (one camera per render with round robin, using and advancing `cam_tick`, otherwise all) and adds the time to `tm["cam"]`.

        Args:
            vx (float): World-frame base x velocity in metres per second.
            vy (float): World-frame base y velocity in metres per second.
            wz (float): Base yaw rate in radians per second.
            ctrl_steps (numpy.ndarray): The ctrl vector of each physics step, shape (steps_per_frame, model.nu).
        """
        nonlocal step_count, cam_tick
        ff_off = gff.torques(sense_kin()) / gff.kp          # M185: one tau_ff / kp per tick from the measured pose (the real controller's gravity torque), held for the tick's steps
        # Log gravity feedforward offset for diagnostic extraction
        SERVO_LOG["tau_ff"] = ff_off.copy()
        for s_ in sides:                             # David 2026-11-24, decision 3: the sag layer predicts with the offset the motors receive this tick
            sag[s_].set_applied_offset(ff_off[sag[s_].off:sag[s_].off + 7])
        for k in range(steps_per_frame):
            command_channel.set_targets(data, ctrl_steps[k])
            gff.apply_offsets(command_channel.live_targets(data), ff_off)
            if base_dof is not None:
                apply_base_velocity(data, base_dof, vx, vy, wz)
            mujoco.mj_step(model, data)
            step_count += 1
            if bench_log is not None and step_count % 75 == 0:
                bp_ = base_now()
                bench_csv.writerow([f"{rs.clock(data):.6f}", f"{bp_.x:.9f}", f"{bp_.y:.9f}",
                                    f"{math.degrees(bp_.yaw):.9f}",
                                    f"{rs.joint_angle(data, ped_qadr):.9f}"] + [f"{rs.joint_angle(data, a):.9f}" for a in log_joints])
            if replay is not None:
                replay["on_step"](step_count, data)
            if rig is not None and step_count % cam_every == 0:
                t_c0 = pc()
                if cfg["camera_roundrobin"]:
                    rig.render(data, [cam_names[cam_tick % len(cam_names)]])
                    cam_tick += 1
                else:
                    rig.render(data)
                tm["cam"] += pc() - t_c0

    print(f"--- entering loop ---")
    logging_active = False
    prev_l = False
    prev_t = False
    step_count = 0
    frame = 0
    base_vx = base_vy = base_wz = 0.0
    t_f0 = pc()
    prev_take = prev_back = prev_abort = False
    if cfg["mode"] == "auto":
        switch_mode("auto", "initial")
        ctl["ramp"] = False                                # nothing is moving at the start

    # ---------------------------------------------------------------
    while True:
      try:
        if replay is not None:                           # inputs from a recording: the same physics step, no sources, no hooks
            if frame >= replay["n_ticks"] or replay["stop"]():
                break
            blk = np.asarray(replay["ctrl"][frame])
            if replay.get("gripforce") is not None:
                set_grip_force(replay["gripforce"][frame])
            if replay.get("heldmass") is not None:                          # M196: the held-object compensation of the recorded tick (older recordings: none)
                for k, s_ in enumerate(sides):
                    hmr.set_replay_mass(model, s_, float(replay["heldmass"][frame][k]))
            advance(*replay["basevel"][frame], np.broadcast_to(blk, (steps_per_frame, model.nu)) if blk.ndim == 1 else blk)
            if tick_dump is not None:
                tick_dump(frame, {"model": model, "data": data, "sag": None, "bridge": None, "gate": None, "hold_det": None, "sag_held": None, "gff": gff, "replay": True})
            replay["on_tick_end"](frame, data)
            frame += 1
            continue
        t_f0 = pc()
        obs = observation(model, data)
        t = rs.clock(data)
        bp = base_now()
        obs.update(tick=frame, timestep=model.opt.timestep, steps_per_frame=steps_per_frame,
                   base_pose=(bp.x, bp.y, bp.yaw),                              # the world model's base pose (the localizer's estimate in localizer mode, NAV-10/11; the sim-truth stand-in otherwise)
                   pedestal_height=rs.joint_angle(data, ped_qadr), applied=applied(),
                   holding={s_: bool(hold_det[s_].holding) for s_ in sides},      # the finger rule's verdict per hand (src/holding.py): the robot's own "am I holding it?"
                   cameras=rig.images if rig else None, render=render, mode=ctl["mode"],
                   operator={"requested": ctl["requested"], "responded": ctl["responded"]})
        if auto_src is not None and "status" in sources[auto_src]:
            obs["policy"] = sources[auto_src]["status"]()
        if cfg["on_tick"] is not None:
            status = cfg["on_tick"](obs, loop_api)
            if stop_req[0] is not None:
                break

        # F2: move the arm joints between the keyboard and the teleop source (the old set_teleop)
        if teleop is not None and hk.get("toggle_route") is not None:
            cur_t_key = held(hk["toggle_route"])
            if cur_t_key and not prev_t:
                new = "keyboard" if routes["arms.left"] == "teleop" else "teleop"
                routes["arms.left"] = routes["arms.right"] = new
                teleop["enable"]() if new == "teleop" else teleop["disable"]()
            prev_t = cur_t_key

        # Operator keys. F9 takes over from the auto source; Enter hands control back (resume()); abort ends the episode. Enter and abort act
        # only while the operator has control. Any key at all counts as a response to a policy request.
        if ctl["mode"] == "teleop" and ctl["requested"] and not ctl["responded"] and any_key_down():
            ctl["responded"] = True
        if auto_src is not None and hk.get("take_over") is not None:
            cur = key_down(hk["take_over"])
            if cur and not prev_take and ctl["mode"] == "auto":
                switch_mode("teleop", "operator_key")
            prev_take = cur
        if auto_src is not None and hk.get("hand_back") is not None:
            cur = key_down(hk["hand_back"])
            if cur and not prev_back and ctl["mode"] == "teleop":
                switch_mode("auto", "operator_key")
                if "resume" in sources[auto_src]:
                    sources[auto_src]["resume"]()
            prev_back = cur
        if hk.get("abort") is not None:
            cur = key_down(hk["abort"])
            if cur and not prev_abort and ctl["mode"] == "teleop":
                print(f"[mode] t={rs.clock(data):.2f} s (tick {frame}): the operator aborted the episode")
                stop_req[0] = "aborted_by_operator"
                break
            prev_abort = cur

        # --- Commands: every source steps; each keeps what the router gives it ---
        for s in sides:                                     # M253: the holding verdict of each hand, every tick, before the open check
            hold_det[s].update(rs.actuator_effort(data, fing_act[s][0]), rs.joint_angle(data, fq_adr[s]))
        for s in sides:                                     # M263: the sag reset after a caught open's release, watched every tick (the release arms it; see src/sag_layer.py)
            sag[s].track_open(data, t)
        valid_by_side = held_validity.update(rs.clock(data), {s: rs.joint_angles(data, arm_qadr[s]) for s in sides})   # M362 (2026-12-01): valid while the arm is nearly still (measured joints, 0.1 s smoothing); every tick, for the weighing and the record
        for s in sides:                                     # M369: the weighing of each hand at the controller's own lift: a grasp that holds, is lifted 2 cm and is not weighed pauses its source until it is read
            cur_open = catch[s].is_open(float(hold_qpos_targets[fing_act[s][0]]))
            ev = "close" if (lift_grip_open[s] and not cur_open) else ("open" if (cur_open and not lift_grip_open[s]) else None)
            lift_grip_open[s] = cur_open                    # the gripper command applied in the last tick (a close is seen one tick after it is applied)
            act = lw[s].step(t, live_held_weight(model, kin.data, gff, s, rs.all_actuator_efforts(data)), valid_by_side[s], float(pad_point(s)(kin.data)[2]), hold_det[s].holding, ev)
            if act == "pause":
                gate.hold_source(s, "weigh")                # no source has commanded this hand yet: nothing to pause (the reading still runs)
            elif act == "resume":
                res = lw[s].result
                if res is not None and res["kind"] == "weighed":
                    hmr.set_target(model, s, res["kg"], t, frame)          # M369: the weight support, the existing ramp-in (held_mass_ramp_s)
                gate.release_source(s, "weigh")
                owner = gate.owner.get(s)
                if owner in sources and "weigh_resume" in sources[owner]:
                    sources[owner]["weigh_resume"](s, data)               # M369: the scripted routine takes its command from the measured arm (the M365 mechanism)
        cmds = []
        request = None
        for name, src in sources.items():
            if name == auto_src and ctl["mode"] == "teleop":
                continue                                    # the auto source is paused while the operator is in charge
            out = gate.output(name, lambda: src["step"](obs), frame)      # M253: a chunk plays at the policy rate; a paused source is not asked
            if out is None:
                continue
            for cmd in gate.filter(name, [out] if isinstance(out, dict) else out, catch, hold_det, t, frame, open_catch_log):   # M253: an open is caught while the hand holds
                if isinstance(cmd, dict) and cmd.get("mode") == "request_teleop":
                    clean, _ = validate_command(cmd, limits)
                    if name == auto_src and ctl["mode"] == "auto":
                        request = clean["reason"] or "operator control requested"
                    elif ("request", name) not in msgs_seen:
                        msgs_seen.add(("request", name))
                        print(f"[{name}] request_teleop ignored (only the auto source can ask, and only in auto mode)")
                    continue
                if isinstance(cmd, dict) and cmd.get("mode") in ("base", "pedestal", "arms", "idle"):
                    cmd = _filter_by_route(cmd, name, routes)       # a malformed command goes on to validate_command
                if cmd is None:
                    continue
                cmd = bridge_precheck(cmd, frame)
                if cmd is None:
                    continue
                clean, notes = validate_command(cmd, limits_src)           # SF-125: no arm clip here; the bridge's buffer clamp limits joint range
                for n in notes:
                    if (name, n) not in msgs_seen:
                        msgs_seen.add((name, n))
                        print(f"[{name}] {n}")
                if clean is not None:
                    clean["period_steps"] = command_steps(src)
                    clean["manip"] = is_manipulation(name)            # the safety filter's manipulation flag (the sag trim no longer reads it, S5)
                    cmds.append(clean)
        def release_hand(s_, v_, f_):
            """M253/M255/M263 (the open goes through) and M364: the open is sent to the hand; with the relax on, the hand's joint target becomes its measured angles
            (minus the sag offset that is added after it) until the source sends a different command. The catch releases only while the hand holds."""
            sag[s_].release_open(t)
            apply_cmd({"mode": "arms", "gripper": {s_: v_}, "gripper_force": {s_: release_cap(f_)}})
            if RELEASE_RELAX_CFG["enabled"]:
                relaxed = relax.trigger(s_, rs.joint_angles(data, arm_qadr[s_]), sag[s_].dq, src_arm_targets.get(s_),
                                        hold_det[s_].holding, t)
                if relaxed is not None:
                    sag_held[s_] = relaxed
                    RELAX_LOG["events"].append((frame, s_, "start"))
        gate.hold_steps(catch, hold_det, data, t, frame,
                        lambda s_, v_, f_: release_hand(s_, v_, f_),   # M253/M255: the release carries the caught command's own force cap; M263: it arms the sag reset (the only arming)
                        open_catch_log)   # M253: release the open after the ramp; resume the source after the opening
        if request is not None:
            cmds = []
            switch_mode("teleop", "policy_request", request)
        if ctl["ramp"]:                                     # after a switch: the base comes to rest first
            cmds = [c for c in cmds if c["mode"] != "base"]
            stop_base()
            if st["twist"] == (0.0, 0.0):
                ctl["ramp"] = False
        measure_still()
        to_apply = exclusive_select(cmds, t) if cfg["exclusive"] else [c for c in cmds if c["mode"] != "idle"]
        arms_now = False                                    # stage 2 follow-up (David 2026-11-25, answer 1): did a new arm command arrive this tick?
        if not cfg["exclusive"] and any(c["mode"] == "idle" for c in cmds):
            stop_base()
        for cmd in to_apply:
            if cmd.get("mode") == "arms" and cmd.get("gripper"):      # 2026-12-01 (M364 amended, item 4): a gripper close ends a release relax on that hand, whatever the arm command does
                for s_, v_ in cmd["gripper"].items():
                    p_ = OpenCatch.position(v_)
                    if p_ is not None and p_ < OPEN_CATCH_CFG["open_command_min_m"] and relax.gripper_close(s_):
                        RELAX_LOG["events"].append((frame, s_, "gripper close"))
            log_chain("source", cmd, name)                       # logging only
            if cmd.get("mode") == "arms" and cmd.get("arm_targets"):
                src_arm_targets.update({s_: [float(v) for v in q_] for s_, q_ in cmd["arm_targets"].items()})   # SF-119: the sources' view (applied()) is what the source commanded here
            if cmd.get("mode") == "arms" and cmd.get("arm_targets"):
                for s_ in sides:                    # M364: while the relax is on, the source's own command is checked here (before the safety filter)
                    if s_ in cmd["arm_targets"] and relax.active(s_):
                        use, ended = relax.source_command(s_, cmd["arm_targets"][s_])
                        cmd = {**cmd, "arm_targets": {**cmd["arm_targets"], s_: [float(v) for v in use]}}
                        if ended is not None:
                            RELAX_LOG["events"].append((frame, s_, ended))
            log_chain("relax", cmd, name)                        # logging only
            if sf_plugin is not None and cmd.get("mode") == "arms" and cmd.get("arm_targets"):   # row SF-59: the safety filter sits after the helpers (open catch, weighing) and before the sag trim
                # The filter's current targets (read at its first call only). With the braking layer on: the targets it was given, as before SF-119.
                # Otherwise the held targets, as before SF-119 (applied() now shows the commanded ones, which the filter must not read).
                filter_now = applied()["arm_targets"] if (sf_plugin.mode == "on" and getattr(sf_plugin, "braking", None) is not None) else hold_arm_now()
                cmd = {**cmd, "arm_targets": sf_plugin.process(cmd["arm_targets"], {s_: hold_det[s_].holding for s_ in sides}, filter_now, t, bool(cmd.get("manip")), cmd.get("held_object"), cmd.get("target_object"), cmd.get("exempt_context"))}
                log_chain("safety", cmd, name)                   # logging only
                if sf_plugin.limit_reached() and stop_req[0] is None:
                    stop_req[0] = "safety_filter_limit"
            if cmd.get("mode") == "arms" and cmd.get("arm_targets"):
                arms_now = True
                sag_held.update({s_: np.asarray(q_, float).copy() for s_, q_ in cmd["arm_targets"].items()})   # the arm's held source target (answer 1)
            cmd = sag_correct(cmd)                          # M262: the sag trim sits between the source and the bridge (every source; the same code)
            _tb = time.perf_counter()
            cmd = bridge_take(cmd)
            BRIDGE_TIME.append(time.perf_counter() - _tb)
            if cmd is not None and not bridge["on"] and cmd.get("mode") == "arms" and cmd.get("arm_targets"):
                for s_, q_ in cmd["arm_targets"].items():                                  # SF-122 stage 2: bridge off, the command is the output (REF = source target)
                    sag[s_].observe(np.array(q_, float), rs.clock(data), False)
            if cmd is not None:
                apply_cmd(cmd)
        if not arms_now and sag_held:
            # answer 1 (David 2026-11-25): the sag layer runs every control tick, on the arm's held source target, whether or not a new arm command
            # arrived. The correction (dq) of the held target is sent to the bridge each tick; the skip rules are unchanged.
            hcmd = {"mode": "arms", "arm_targets": {s_: [float(v) for v in q_] for s_, q_ in sag_held.items()}, "period_steps": steps_per_frame}
            hcmd = sag_correct(hcmd)
            hcmd = bridge_take(hcmd)
            if hcmd is not None and not bridge["on"] and hcmd.get("mode") == "arms" and hcmd.get("arm_targets"):
                for s_, q_ in hcmd["arm_targets"].items():
                    sag[s_].observe(np.array(q_, float), rs.clock(data), False)
            if hcmd is not None:
                hcmd["continue_ramp"] = True                  # 2026-11-30 (David): a ramp in progress continues (see apply_cmd)
                apply_cmd(hcmd)
        if sf_plugin is not None and sf_plugin.take_override():       # Part 2: braking had to exceed the bridge limits
            bridge_override(frame)
        _tb = time.perf_counter()
        bridge_update(frame)
        BRIDGE_TIME.append(time.perf_counter() - _tb)

        # The robot's body twist, moved along the TRUE heading by the simulator side (N1, NAV-13; was the world model's heading)
        base_vx, base_vy, base_wz = simulated_drive_velocity(data, *st["twist"])

        # --- Step physics with velocity drive ---
        t_p0 = pc()
        # The position targets are written as ctrl before every physics step (ramped between commands in "interpolate" mode); the MuJoCo
        # servos track them from the live state on every physics step.
        block = ctrl_block()
        if sf_plugin is not None:                           # M940 recording only: the arm targets applied this tick (after the sag trim, the bridge and the elbow guard), for the filter's exec_step
            sf_plugin.note_ctrl(np.concatenate([block[-1][arm_act[s_]] for s_ in sides]))
        # Log servo control signals for diagnostic extraction: capture raw joint targets (tau_cmd) before gravity offset applied
        SERVO_LOG["tick"] = frame
        SERVO_LOG["tau_cmd"] = block[0].copy() if block.ndim > 1 else block.copy()
        set_grip_force([grip_force[s] for s in sides])
        if recorder is not None:
            # 2026-11-30 (logging for the VLA dataset, no effect on the control): the applied joint torques of both arms and the live hanging load per hand (the landing rule's estimate)
            rec_torque = rs.actuator_efforts(data, [a for s in sides for a in arm_act[s]]) if all(len(arm_act[s]) == 7 for s in sides) else None
            rec_load = [live_held_weight(model, kin.data, gff, s, rs.all_actuator_efforts(data)) for s in sides]
            rec_valid = [valid_by_side[s] for s in sides]
            RELAX_LOG["active"] = {s: relax.active(s) for s in sides}     # M364: the relax state of this tick (logging)
            recorder.tick(frame, block, (base_vx, base_vy, base_wz), [grip_force[s] for s in sides], arm_torque=rec_torque, held_load=rec_load, held_valid=rec_valid,
                          relax_active=[relax.active(s) for s in sides])
            recorder.label(frame, status.split("  (")[0] if isinstance(status, str) else status)
        advance(base_vx, base_vy, base_wz, block)
        if recorder is not None:
            recorder.set_held_last([held_mass(model, s) for s in sides])   # the held mass this tick's physics used (read after the physics; see RunRecorder.set_held_last)
        if tick_dump is not None:
            tick_dump(frame, {"model": model, "data": data, "sag": sag, "bridge": bridge, "gate": gate, "hold_det": hold_det, "sag_held": sag_held, "gff": gff, "replay": False})
        if recorder is not None:
            recorder.end_tick(frame, data)
        tm["phys"] += pc() - t_p0

        # Logging
        if logging_active:
            logger.record(obs)
        if hk.get("toggle_log") is not None and logger is not None:
            cur_l = held(hk["toggle_log"])
            if cur_l and not prev_l:
                logging_active = not logging_active
                print(f"Logging: {'ON' if logging_active else 'OFF'}")
            prev_l = cur_l

        quit_now = False
        if viewer is not None:
            draw = frame % draw_every == 0
            if draw and irig is not None:
                if (frame // draw_every) % inset_every == 0:
                    t_c0 = pc()
                    irig.render(data, [cam_names[inset_tick % len(cam_names)]])
                    inset_tick += 1
                    tm["inset"] += pc() - t_c0
            res = viewer["frame"]({
                "draw": draw, "draw_every": draw_every, "tick_dt": tick_dt, "snapshot_images": snapshot_images,
                "frame": frame, "time": t, "t_frame_start": t_f0,
                "images": irig.images if irig is not None else (rig.images if rig else {}),
                "base_vel": (base_vx, base_vy, base_wz), "drive_state": ds_state, "targets": hold_qpos_targets,
                "teleop_status": teleop["status"]() if teleop is not None else None,
                "preview_frame": teleop["state"].get("preview_frame") if teleop is not None else None,
                "preview": cfg["preview"], "status": status, "mode": ctl["mode"] if auto_src is not None else None, "mode_note": ctl["note"],
                "banner": banner(), "alert_seq": ctl["alert_seq"]})
            quit_now = res["quit"]
            yaw_deg = res["yaw_deg"]
        else:
            yaw_deg = math.degrees(base_now().yaw)

        frame += 1
        if tick_ref is not None:
            tick_ref[0] = frame
        if cfg["bench_frames"]:
            if frame == bench_warmup:  # discard warm-up
                tm = dict.fromkeys(tm, 0.0)
                t_bench0 = pc()
            elif frame >= bench_warmup + cfg["bench_frames"]:
                n = cfg["bench_frames"]
                wall = pc() - t_bench0
                extra = " ".join(f"{k}={1000 * v / n:.0f}ms" for k, v in (viewer["timers"] if viewer else {}).items())
                print(f"BENCH {n} frames: {1000 * wall / n:.0f} ms/frame "
                      f"({n / wall:.1f} fps) | " + " ".join(f"{k}={1000 * v / n:.0f}ms" for k, v in tm.items()) + " " + extra)
                break
        # --- DEBUG ---
        verbose = (frame <= 10) or (frame % 60 == 0)
        if verbose:
            print(f"  f={frame:5d}  t={t:.2f}  "
                  f"lin={ds_state.get('linear',0):+.2f} ang={ds_state.get('angular',0):+.2f}  "
                  f"vel=[{base_vx:+.2f},{base_vy:+.2f}]  wz={base_wz:+.2f}  "
                  f"yaw={yaw_deg:+.1f}°  "
                  f"jog[L3={hold_qpos_targets[jog_ids['L3']]:+.2f} "
                  f"R1={hold_qpos_targets[jog_ids['R1']]:+.2f} "
                  f"Lg={hold_qpos_targets[jog_ids['Lg']]:.3f} "
                  f"Rg={hold_qpos_targets[jog_ids['Rg']]:.3f}]  "
                  f"pos={np.round([base_now().x, base_now().y, base_now().z], 3)}")

        if hk.get("quit") is not None and held(hk["quit"]):
            print("ESC pressed")
            break
        if quit_now:                                     # the window was closed
            break

      except Exception as e:
            print(f"EXCEPTION in loop at frame {frame}: {e}")
            import traceback; traceback.print_exc()
            break

    # ---------------------------------------------------------------
    if viewer is not None:
        viewer["finish"]()
    if bench_log is not None:
        bench_log.close()
    if recorder is not None:
        recorder.close({"stopped_by": stop_req[0], "frames": frame})
    print(f"\nLoop exited after {frame} frames.")
    if sf_plugin is not None:
        print(f"safety filter ({sf_plugin.mode}): {sf_plugin.n_calls} calls, recording {sf_plugin.close()}")
    if logging_active and logger is not None and len(logger.trajectory) > 0:
        logger.save()
    for src in sources.values():
        if "cleanup" in src and src.get("started", True):
            try:
                src["cleanup"]()
            except Exception as e:                       # a source that never started has nothing to clean up
                print(f"cleanup of source '{src.get('name')}' failed: {e}")
    if viewer is not None:
        viewer["close"]()
    for gl_ctx in (gl_keepalive, rig_box["gl"]):
        if gl_ctx is not None:
            try:
                gl_ctx.free()                            # avoids an EGL error message at interpreter exit
            except Exception:
                pass
    print("Done.")
    if bridge["on"]:
        kinds = {}
        for e in bridge["log"]:
            kinds[e["kind"]] = kinds.get(e["kind"], 0) + e["count"]
        print(f"[bridge] {len(bridge['log'])} log entries, {sum(kinds.values())} events: {kinds}")
    return {"frames": frame, "open_catch_log": open_catch_log, "sag_log": {s: sag[s].log for s in sides}, "weigh_log": {s: lw[s].log for s in sides}, "hold_log": ex["log"], "routes": routes, "stopped_by": stop_req[0], "mode_log": ctl["log"], "bridge_log": bridge["log"], "bridge_shrink": bridge["shrink_log"]}
