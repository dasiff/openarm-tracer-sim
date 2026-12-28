"""The command format of the control loop (src/control_loop.py), in one place, and validate_command().

A command tells the loop what ONE subsystem should do. A source's step(obs) returns a command, a list of commands,
or None / [] for "nothing new". Commands are plain dicts tagged with a mode (validate_command() checks one and returns a cleaned copy):

    {"mode": "base",     "twist": (vx, wz)}       forward speed along the base's x axis [m/s], yaw rate [rad/s] (a "Twist")
    {"mode": "pedestal", "height": h}             pedestal_lift command [m]: 0 = fully raised, negative = lowered (lowest -0.228)
    {"mode": "arms",     "arm_targets": {"left": [7 rad], "right": [7 rad]},     joint targets, joints 1-7
                         "gripper":     {"left": g, "right": g}}                  finger travel [m], 0 closed .. 0.044 open
    {"mode": "idle"}                              nothing is commanded; the base is brought to a stop
    {"mode": "request_teleop", "reason": str}     not a subsystem command: the task policy asks for operator control. The loop honours it
                                                  only from its auto source while the controller is in "auto" mode: it switches to "teleop"
                                                  at once (the rest of that tick's commands are dropped).

A gripper entry is a finger travel, or {"position": travel, "max_force": N} with the force in newtons (N): the fingers move toward the position (the servo's own gain) but the force
each finger can apply is capped at max_force, so closing on an object stops at the object and presses with at most that force. max_force must be
> 0; above the hardware ceiling (limits["gripper_force_ceiling"], robot_specs) it is clipped; omitted it is the ceiling, which is what the grippers
always had. The limit belongs to the gripper entry: it changes only when an entry is present (a plain travel resets it to the ceiling). The clean
command carries it as "gripper_force": {side: N or None (= the ceiling)}.

"arm_targets" and "gripper" are both optional in an arms command, and either side may be left out: only what is
present changes. Targets are absolute, not increments. Subsystems that are not commanded hold their last targets
(the base holds a zero Twist once it has been stopped).

Exclusivity (LOOP_CFG["exclusive"] in src/control_loop.py, off by default): when on, only one subsystem moves at a time. If a command for a
different subsystem arrives while the active one is still moving, the loop holds it until the active subsystem has
settled (logged), then applies it; a newer command replaces an older waiting one. When off, every command is applied
at once, so base, pedestal and arms can move together (the behavior of the keyboard / teleop / policy modes today).

Adding a subsystem means adding its name to SUBSYSTEMS and a branch in validate_command().
"""

import math

SUBSYSTEMS = ("base", "pedestal", "arms")
MODES = SUBSYSTEMS + ("idle", "request_teleop")
SIDES = ("left", "right")


def _finite(x):
    """Tells whether a value can be read as a finite number.

    Args:
        x (object): Value to test, normally a number.

    Returns:
        bool: True if `float(x)` works and gives a number that is neither infinite nor not-a-number; False otherwise (including None and
        strings that are not numbers).
    """
    try:
        return math.isfinite(float(x))
    except (TypeError, ValueError):
        return False


def validate_command(cmd, limits=None):
    """Checks one command and returns a cleaned copy.

    A malformed command (not a dict, unknown mode, missing or non-finite values, wrong lengths) returns None with the
    reasons. Out-of-range values are clipped to `limits` and reported in the messages (the command is still returned).

    Args:
        cmd (dict): The command to check, tagged with "mode" (see the module docstring for the format of each mode).
        limits (dict or None): Limits to clip to. All keys are optional; a missing key means no clipping of that kind. Defaults to None
            (no limits). The keys are:

            * "arm": {side: (lo, hi)}, where side is "left" or "right" and lo and hi are 7-element arrays of joint limits in radians.
            * "gripper": (lo, hi), the finger travel limits in metres.
            * "pedestal": (lo, hi), the pedestal lift command limits in metres.
            * "gripper_force_ceiling": the largest force one finger may apply, in newtons. A larger requested "max_force" is clipped to
              it, and a gripper entry without "max_force" is given it.

    Returns:
        tuple: (clean_command, messages).

        * clean_command (dict or None): None if the command is malformed. Otherwise a new dict with plain floats and tuples:
          {"mode": "idle"}; {"mode": "request_teleop", "reason": str}; {"mode": "base", "twist": (vx, wz)};
          {"mode": "pedestal", "height": float}; or {"mode": "arms"} with
          the optional keys "arm_targets" ({side: list of 7 floats}), "gripper" ({side: finger travel as a float}) and, whenever "gripper" is
          present, "gripper_force" ({side: force limit in newtons, or None to mean the loop's hardware ceiling}).
        * messages (list of str): One text for each reason the command was rejected (then clean_command is None), or for each value that
          was clipped. Empty when nothing was wrong.

    Raises:
        AttributeError: If "arm_targets" or "gripper" of an arms command is not a dict.
        TypeError: If a value that should be a sequence or a number (for example the twist or a side's joint list) has no length or cannot be
            iterated.
    """
    limits = limits or {}
    msgs = []
    if not isinstance(cmd, dict) or cmd.get("mode") not in MODES:
        return None, [f"unknown or missing mode in {cmd!r}"]
    mode = cmd["mode"]
    if mode == "idle":
        return {"mode": "idle"}, msgs
    if mode == "request_teleop":
        return {"mode": "request_teleop", "reason": str(cmd.get("reason", ""))}, msgs
    if mode == "base":
        tw = cmd.get("twist")
        if tw is None or len(tw) != 2 or not all(_finite(v) for v in tw):
            return None, [f"base command needs a finite twist (vx, wz), got {tw!r}"]
        return {"mode": "base", "twist": (float(tw[0]), float(tw[1]))}, msgs
    if mode == "pedestal":
        h = cmd.get("height")
        if not _finite(h):
            return None, [f"pedestal command needs a finite height, got {h!r}"]
        h = float(h)
        lo, hi = limits.get("pedestal", (-math.inf, math.inf))
        if not lo <= h <= hi:
            msgs.append(f"pedestal height {h:.4f} clipped to [{lo:.3f}, {hi:.3f}]")
            h = min(max(h, lo), hi)
        return {"mode": "pedestal", "height": h}, msgs
    # arms
    out = {"mode": "arms"}
    at = cmd.get("arm_targets")
    gr = cmd.get("gripper")
    if at is None and gr is None:
        return None, ["arms command needs arm_targets and/or gripper"]
    if at is not None:
        out["arm_targets"] = {}
        for side, q in at.items():
            if side not in SIDES or len(q) != 7 or not all(_finite(v) for v in q):
                return None, [f"arm_targets[{side!r}] must be 7 finite joint angles, got {q!r}"]
            q = [float(v) for v in q]
            if "arm" in limits and side in limits["arm"]:
                lo, hi = limits["arm"][side]
                clipped = [min(max(v, l), h) for v, l, h in zip(q, lo, hi)]
                if clipped != q:
                    msgs.append(f"arm_targets[{side!r}] clipped to the joint limits")
                q = clipped
            out["arm_targets"][side] = q
    if gr is not None:
        out["gripper"] = {}
        out["gripper_force"] = {}
        ceiling = limits.get("gripper_force_ceiling")
        for side, g in gr.items():
            fmax = None
            if isinstance(g, dict):                        # {"position": m, "max_force": N}: the Robot Operating System (ROS) gripper command (position + max effort)
                if "position" not in g:
                    return None, [f"gripper[{side!r}] needs a position, got {g!r}"]
                g, fmax = g["position"], g.get("max_force")
            if side not in SIDES or not _finite(g):
                return None, [f"gripper[{side!r}] must be a finite finger travel, got {g!r}"]
            if fmax is not None:
                if not _finite(fmax) or float(fmax) <= 0.0:
                    return None, [f"gripper[{side!r}] max_force must be a finite force > 0 (N per finger), got {fmax!r}"]
                fmax = float(fmax)
                if ceiling is not None and fmax > ceiling:
                    msgs.append(f"gripper[{side!r}] max_force {fmax:.2f} N clipped to the hardware ceiling {ceiling:.2f} N")
                    fmax = ceiling
            else:
                fmax = ceiling                             # omitted = the hardware ceiling (None = the loop's)
            out["gripper_force"][side] = fmax
            g = float(g)
            lo, hi = limits.get("gripper", (-math.inf, math.inf))
            if not lo <= g <= hi:
                msgs.append(f"gripper[{side!r}] {g:.4f} clipped to [{lo:.3f}, {hi:.3f}]")
                g = min(max(g, lo), hi)
            out["gripper"][side] = g
    ho = cmd.get("held_object")                          # Phase C step 7 (David): the object a hand is grasping, by world name; the filter's identity for it
    if ho is not None:
        if not isinstance(ho, dict) or any(side not in SIDES or not isinstance(name, str) or not name for side, name in ho.items()):
            return None, [f"held_object must map arm sides to object names, got {ho!r}"]
        out["held_object"] = {side: str(name) for side, name in ho.items()}
    to = cmd.get("target_object")                        # task 4d5f item 1 (M384): the hand's target object (the filter exempts that hand from it)
    if to is not None:
        if not isinstance(to, dict) or any(side not in SIDES or not isinstance(name, str) or not name for side, name in to.items()):
            return None, [f"target_object must map arm sides to object names, got {to!r}"]
        out["target_object"] = {side: str(name) for side, name in to.items()}
    ec = cmd.get("exempt_context")                       # M1068: the pick or place a hand is in, from the plan step (object, primitive, destination); the filter's surface exemption reads it
    if ec is not None:
        if not isinstance(ec, dict) or any(side not in SIDES or not isinstance(v, dict) or not isinstance(v.get("object"), str) or v.get("primitive") not in ("pick", "place") for side, v in ec.items()):
            return None, [f"exempt_context must map arm sides to {{object, primitive, destination}} for a pick or place, got {ec!r}"]
        out["exempt_context"] = {side: {"object": str(v["object"]), "primitive": str(v["primitive"]),
                                        "destination": None if v.get("destination") is None else str(v["destination"])} for side, v in ec.items()}
    return out, msgs
