"""Webcam teleoperation command source: the operator's arms, seen by a camera, move the robot's arms.

A body pose estimate from the MediaPipe library is turned into arm joint targets by the geo_kin library's
shoulder-elbow-wrist (SEW) mimic retargeting. This code was moved out of experiments/combined_controller.py.

The solver, the preview handling and the fake operator for testing are the old code. The SEW-mimic safety filter is
where it was: geo_kin's RetargetSession (collision_avoidance=True) inside session.solve(); nothing here moves it.

    source = make_teleop_source(model, data, camera=0, preview=True, fake=False, simclock=False)
    source["start"]()         # called by the loop after the settle (builds the session and the camera / fake operator)
    source["step"](obs)       # every tick: reads a camera frame; when enabled returns an arms command (arm_targets)
    source["enable"]() / source["disable"]()   # what F2 does through the loop's router

Only arm joint targets come from this source; the grippers, pedestal and base stay on the keyboard.
"""

import math
import time

import mujoco
import numpy as np

from src import robot_sensors as rs

# Cap on how fast the arm proportional-derivative (PD) position targets may
# move toward the solver's goal, so the first engaged frame (drooped rest
# pose -> tracked pose) ramps instead of snapping. step() applies it as
# TELEOP_MAX_JOINT_VEL times the tick length (obs["timestep"] * obs["steps_per_frame"]) radians per control tick.
TELEOP_MAX_JOINT_VEL = 3.0   # rad/s [row M127 PENDING David: no decision recorded]
PREVIEW_WINDOW = "MediaPipe Pose Estimation"   # title set by xrt_devices


def install_preview_capture(store):
    """Route the MediaPipe preview into `store` instead of an OpenCV window.

    The camera library draws its pose-overlay frame with cv2.imshow and quits
    the whole device if its window stops being visible. Replacing both
    functions (cv2.imshow and cv2.getWindowProperty, for the window named
    PREVIEW_WINDOW) lets the viewer draw the frame itself, as one more inset
    next to the simulated cameras: no second window to place on a small
    virtual machine (VM) screen (the window manager, mutter, ignores window
    moves), and the frame is stored in store["preview_frame"] for snapshots.
    The replacement is global: it stays in effect for the rest of the process.

    Args:
        store (dict): Receives the latest preview image under the key
            "preview_frame", as a copy in blue-green-red (BGR) order,
            shape (height, width, 3), dtype uint8.
    """
    import cv2
    orig_get_prop = cv2.getWindowProperty

    def imshow(name, img):
        store["preview_frame"] = img.copy()

    def get_window_property(name, prop):
        if name == PREVIEW_WINDOW:
            return 1.0  # "visible"; there is deliberately no window
        return orig_get_prop(name, prop)

    cv2.imshow = imshow
    cv2.getWindowProperty = get_window_property


class _FakeSource:
    """Scripted operator for testing without a webcam (CC_FAKE_TELEOP=1).

    In view for 4 s, out of view for 4 s, repeating. Draws a synthetic
    preview frame through cv2.imshow like the real camera thread does.
    `clock` is time.monotonic, or sim time (CC_FAKE_TELEOP_SIMCLOCK=1) for reproducible runs.

    Attributes:
        clock (Callable[[], float]): Returns the current time in seconds.
        t0 (float): Value of `clock` when the source was created.
    """

    def __init__(self, clock=time.monotonic):
        """Start the 8 second cycle now.

        Args:
            clock (Callable[[], float]): Returns the current time in seconds.
                Defaults to time.monotonic.
        """
        self.clock = clock
        self.t0 = clock()

    def get_frame(self):
        """Draw the synthetic preview frame and report whether the operator is in view.

        Shows a 640 by 480 pixel image through cv2.imshow (a grey background,
        a moving circle and a text line saying whether the fake operator is in
        view).

        Returns:
            object | None: A placeholder object while the operator is in view
            (any non-None value counts as engaged), None while out of view.
        """
        import cv2
        ph = (self.clock() - self.t0) % 8.0
        in_view = ph < 4.0
        img = np.full((480, 640, 3), 70 if in_view else 25, np.uint8)
        cv2.circle(img, (int(100 + 440 * (ph / 8.0)), 240), 40,
                   (0, 200, 255) if in_view else (80, 80, 80), -1)
        cv2.putText(img, "FAKE OPERATOR " + ("in view" if in_view else "out of view"),
                    (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        cv2.imshow(PREVIEW_WINDOW, img)
        return object() if in_view else None  # any non-None = engaged

    def cleanup(self):
        """Do nothing; the fake source holds no device."""


class _FakeSession:
    """Stand-in solver for _FakeSource: swings every arm joint gently.

    Attributes:
        lo (dict[str, numpy.ndarray]): Lower joint limits in radians, by side.
        hi (dict[str, numpy.ndarray]): Upper joint limits in radians, by side.
        clock (Callable[[], float]): Returns the current time in seconds.
        t0 (float): Value of `clock` when the session was created.
    """

    def __init__(self, lo, hi, clock=time.monotonic):
        """Remember the joint limits and the start time.

        Args:
            lo (dict[str, numpy.ndarray]): Lower joint limits in radians for
                "left" and "right" (arrays of 7).
            hi (dict[str, numpy.ndarray]): Upper joint limits in radians.
            clock (Callable[[], float]): Returns the current time in seconds.
                Defaults to time.monotonic.
        """
        self.lo, self.hi = lo, hi
        self.clock = clock
        self.t0 = clock()

    def reset(self, *args):
        pass

    def solve(self, frame, engaged, q_current_right, q_current_left):
        """Return a slow sine-wave goal for every joint of both arms, ignoring the inputs.

        Args:
            frame (object): Ignored. The operator frame.
            engaged (bool): Ignored. Whether the operator is in view.
            q_current_right (numpy.ndarray): Ignored. Current right arm joint
                angles in radians.
            q_current_left (numpy.ndarray): Ignored. Current left arm joint
                angles in radians.

        Returns:
            types.SimpleNamespace: With attributes q_goal_right and
            q_goal_left, each an array of 7 joint angles in radians:
            0.4 * sin(t + joint index), clipped to the joint limits, where t
            is the seconds since the session was created.
        """
        from types import SimpleNamespace
        ph = self.clock() - self.t0
        out = {}
        for sd in ("right", "left"):
            goal = 0.4 * np.sin(ph + np.arange(7))
            out[f"q_goal_{sd}"] = np.clip(goal, self.lo[sd], self.hi[sd])
        return SimpleNamespace(**out)


def make_teleop_source(model, data, camera=0, preview=True, fake=False, simclock=False):
    """Create the webcam teleoperation source.

    Nothing is opened until the returned "start" function is called. The arms
    start in manual mode (the keyboard moves them); "enable" switches them to
    the webcam operator.

    Args:
        model (mujoco.MjModel): The robot model.
        data (mujoco.MjData): The simulation state. Read for the current arm
            joint angles (and for the clock of the fake operator when
            `simclock` is true).
        camera (int): Index of the webcam. Defaults to 0.
        preview (bool): Whether to show the camera's pose-overlay frame. If
            true the frame is routed into the source's state under
            "preview_frame" for the viewer to draw as an inset. Defaults to
            True.
        fake (bool): Use a scripted operator and solver instead of a webcam
            (no safety filter). Defaults to False.
        simclock (bool): With `fake`, run the fake operator and solver on
            simulated time (data.time) instead of wall-clock time, for
            reproducible runs. Defaults to False.

    Returns:
        dict: The source, with these keys:
            "name" (str): "teleop".
            "start" (Callable[[], None]): Looks up the arm joints, builds the
                solver session and the camera (or the fake operator) and
                installs the preview capture. The loop calls it after the
                settling phase. Needs the geo_kin_core, openarm_teleop and
                xrt_devices packages unless `fake` is true.
            "step" (Callable[[dict], list[dict]]): Reads one camera frame and,
                when enabled, returns an arms command (see step() inside this
                function).
            "enable" (Callable[[], None]): Switch the arms to the webcam
                operator (the F2 key does this through the loop's router).
            "disable" (Callable[[], None]): Switch the arms back to the
                keyboard.
            "status" (Callable[[], str]): "MANUAL", "TELEOP tracking" or
                "TELEOP no body, holding".
            "state" (dict): "on" (bool, arms are on the webcam operator),
                "engaged" (bool, a body is being tracked), "warned" (set of
                (side, kind) pairs already warned about) and, with a
                preview, "preview_frame" (the latest camera frame in
                blue-green-red (BGR) order, or absent before the first one).
            "cleanup" (Callable[[], None]): Release the camera. Only valid
                after "start".
    """
    ctl = {"warned": set(), "engaged": False, "on": False}    # `teleop` in the old run(); also holds "preview_frame"
    box = {}                                                  # session, source, arm tables, filled in by start()

    def start():
        """Build the solver session and the camera, or the fake operator.

        Looks up the actuators, joint addresses and limits of joints 1-7 of
        both arms and stores them in `box`. For a real run it creates the
        geo_kin session with the collision-avoidance safety filter on, resets
        it to the current arm pose, opens the MediaPipe camera adapter and
        registers its cleanup to run at exit. For a fake run it creates the
        scripted operator and solver. If a preview is wanted it installs the
        preview capture. Fills `box` (session, source and the arm tables) and
        prints a summary.

        Raises:
            ImportError: If a package needed for a real run is missing.
        """
        import atexit
        from geo_kin_core.types import RetargetFrame
        box["RetargetFrame"] = RetargetFrame

        arm_ids = {}
        arm_qadr = {}
        arm_lo = {}
        arm_hi = {}
        for side in ("right", "left"):
            ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR,
                                     f"{side}_joint{i}_ctrl") for i in range(1, 8)]
            jids = [model.actuator_trnid[a, 0] for a in ids]
            arm_ids[side] = ids
            arm_qadr[side] = [model.jnt_qposadr[j] for j in jids]
            arm_lo[side] = np.array([model.jnt_range[j, 0] for j in jids])
            arm_hi[side] = np.array([model.jnt_range[j, 1] for j in jids])
        box.update(arm_ids=arm_ids, arm_qadr=arm_qadr, arm_lo=arm_lo, arm_hi=arm_hi)

        # The arms start in MANUAL (keyboard); F2 switches them to the webcam
        # operator and back, so the base can be driven into place first.
        if fake:
            clock = (lambda: data.time) if simclock else time.monotonic
            session = _FakeSession(arm_lo, arm_hi, clock)
            source = _FakeSource(clock)
            print("Teleop: FAKE scripted operator (CC_FAKE_TELEOP=1), no webcam; "
                  "no safety filter (the fake solver has none)")
        else:
            from openarm_teleop.session import make_session
            from xrt_devices.integrations.geo_kin import MediaPipeDeviceAdapter
            # Solver first, so a licence problem can't leave a camera running.
            # geo_kin's RetargetSession defaults to collision_avoidance=True
            # (checked in its signature). Passed explicitly, as Kong's demo
            # does, and deliberately not switchable: the safety filter stays on.
            session = make_session(collision_avoidance=True)
            session.reset(rs.joint_angles(data, arm_qadr["right"]),
                          rs.joint_angles(data, arm_qadr["left"]))
            # display=True makes the library draw the pose overlay on the
            # camera feed; install_preview_capture hands that frame to the
            # viewer instead of opening a window.
            source = MediaPipeDeviceAdapter(camera_id=camera, display=preview)
            atexit.register(source.cleanup)
        box.update(session=session, source=source)
        if preview:
            install_preview_capture(ctl)
        if not fake:
            print("Teleop safety filter (collision avoidance): ON")
        print(f"Teleop: camera {camera}, preview={'on' if preview else 'off'}. "
              f"Arms start MANUAL; press F2 for teleop, then raise both arms "
              f"to shoulder height to engage.")

    def _set(on):
        """Switch the arms between MANUAL keys and the TELEOP webcam operator (the old set_teleop).

        Does nothing if the arms are already in the requested mode. When
        switching on, resets the solver session to the current arm joint angles
        and clears ctl["engaged"], so that the operator has to engage again.
        Sets ctl["on"] and prints which mode is now active.

        Args:
            on (bool): True for the webcam operator, False for the keyboard.
        """
        if on == ctl["on"]:
            return
        if on:
            box["session"].reset(rs.joint_angles(data, box["arm_qadr"]["right"]),
                                 rs.joint_angles(data, box["arm_qadr"]["left"]))
            ctl["engaged"] = False
        ctl["on"] = on
        print("Arms: TELEOP (webcam operator; raise both arms to engage; "
              "grippers stay on keys)" if on else
              "Arms: MANUAL (jog keys: left arm 1-8 / Q-I, right arm A-K / Z-,)")

    def step(obs):
        """Read a camera frame and, when teleoperation is on, return arm targets.

        The frame is read on every tick, even when teleoperation is off, so
        that the preview stays fresh. When it is on, calls session.solve() with
        the frame (an empty frame when no body is seen), prints a message when
        tracking starts or is lost, and for each arm moves the applied arm
        target toward the solver's goal by at most TELEOP_MAX_JOINT_VEL times
        the tick length in radians per tick. A goal that is missing, has the wrong shape, is not
        finite or lies outside plus or minus pi is skipped for that arm (and
        warned about once); a goal outside the joint limits is clipped to them
        (and warned about once). Updates ctl["engaged"] and ctl["warned"].

        Args:
            obs (dict): Observation from the control loop. Uses
                obs["applied"]["arm_targets"], the arm joint targets in
                radians by side.

        Returns:
            list[dict]: Empty when teleoperation is off or no arm has a valid
            goal. Otherwise one command {"mode": "arms", "arm_targets":
            {side: [7 joint angles in radians]}} with the sides that have a
            valid goal.
        """
        # --- Teleop: arm PD targets from session.solve() ---
        tframe = box["source"].get_frame()  # also keeps the preview fresh
        if not ctl["on"]:
            return []
        arm_ids, arm_qadr, arm_lo, arm_hi = box["arm_ids"], box["arm_qadr"], box["arm_lo"], box["arm_hi"]
        q_cur = {sd: rs.joint_angles(data, arm_qadr[sd]) for sd in arm_ids}
        out = box["session"].solve(
            tframe if tframe is not None else box["RetargetFrame"](),
            engaged=tframe is not None,
            q_current_right=q_cur["right"], q_current_left=q_cur["left"])
        if (tframe is not None) != ctl["engaged"]:
            ctl["engaged"] = tframe is not None
            print("Teleop: " + ("ENGAGED" if ctl["engaged"]
                                else "tracking lost — holding last pose"))
        targets = {}
        if tframe is not None:
            for sd in ("right", "left"):
                goal = getattr(out, f"q_goal_{sd}", None)
                if goal is None:
                    if (sd, "none") not in ctl["warned"]:
                        ctl["warned"].add((sd, "none"))
                        print(f"Teleop WARNING: solve() gave no q_goal_{sd}")
                    continue
                goal = np.asarray(goal, dtype=float)
                if goal.shape != (7,) or not np.isfinite(goal).all() \
                        or np.abs(goal).max() > math.pi:
                    if (sd, "range") not in ctl["warned"]:
                        ctl["warned"].add((sd, "range"))
                        print(f"Teleop WARNING: q_goal_{sd} invalid or "
                              f"outside ±pi, frame ignored: {goal.round(2)}")
                    continue
                clipped = np.clip(goal, arm_lo[sd], arm_hi[sd])
                if (sd, "clip") not in ctl["warned"] and \
                        not np.allclose(clipped, goal):
                    ctl["warned"].add((sd, "clip"))
                    print(f"Teleop: q_goal_{sd} clipped to joint limits "
                          f"(first seen: {goal.round(2)})")
                cur_t = np.asarray(obs["applied"]["arm_targets"][sd], dtype=float)
                max_d = TELEOP_MAX_JOINT_VEL * obs["timestep"] * obs["steps_per_frame"]
                targets[sd] = [float(v) for v in cur_t + np.clip(clipped - cur_t, -max_d, max_d)]
        return [{"mode": "arms", "arm_targets": targets}] if targets else []

    def status():
        """Return the arm control status as text: "MANUAL", "TELEOP tracking" or "TELEOP no body, holding"."""
        return ("MANUAL" if not ctl["on"] else
                "TELEOP tracking" if ctl["engaged"] else
                "TELEOP no body, holding")

    return {"name": "teleop", "start": start, "step": step, "enable": lambda: _set(True), "disable": lambda: _set(False),
            "status": status, "state": ctl, "cleanup": lambda: box["source"].cleanup()}
