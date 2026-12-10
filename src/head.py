"""The torso camera's pan-tilt neck (camera-head task, David's geometry 2026-12-07; built 2026-12-08, row M456). PROVISIONAL: sim only until the hardware team confirms.

The camera ("eagle_cam") sits on the neck's tilt link. The neck is a fixed mounting plate on the torso top (openarm_body_link0), a pan joint
(vertical axis) on the plate, and a tilt joint (horizontal axis, 56.5 mm above the pan axis) on the pan part. Both joints move the camera.
Each joint has a position servo (MuJoCo position actuator).

Servo convention: the actuator's ctrl is the target as an OFFSET from the working ("home") pose, because the servo's bias carries the home
angle. So ctrl 0 means the working pose. Anything that steps a model with no control loop (tests, scratch copies) therefore holds the head at
the working pose, with no special setup.

Robot code reads the head only through the encoders and the robot model:
    read_encoders(model, data)        the two joint readings (rad), quantised to 4096 counts per turn, noise default 0
    camera_state(model, data)         the camera's position and axes in the world, computed through the robot model from those readings
    posed_data(model, data)           a scratch copy of data with the head at the readings, kinematics up to date (for renders)
Only the head's joints use the encoders; the base and the pedestal keep their state as before (the world model's stand-in).

Controller: HeadController holds the head's setpoint. command(pan_deg, tilt_deg) starts a minimum-jerk move whose peak speed is the speed
limit (robot_specs.HEAD_CFG "speed_limit_deg_s"); advance(dt) returns the setpoint each physics step. The control loop calls it and writes
servo_ctrl() to the head actuators (src/control_loop.py). Nothing else commands the head yet: the loop holds it at the working pose.

Geometry (robot_specs.HEAD_CFG, all David's numbers): the neck frame has its origin at the bottom of the mounting plate, x forward, y left, z up.
The tilt joint's zero is the neck's level. The camera's optical centre is the lens front (28.5, 0, 88 mm) moved 3 mm back along the lens axis,
and the lens axis is 17 degrees below level at tilt zero. The boxes are David's ranges (forward, left, up) in the neck frame at tilt zero.

Functions in this module:
    add_head(spec)                    builds the plate, the pan and tilt parts, the camera body on the tilt part and the two servos (before compiling)
    head_ids(model)                   the head joint and actuator ids
    read_encoders(model, data, rng=None)
    camera_state(model, data, readings=None)
    posed_data(model, data, readings=None)
    home_readings()                   the working pose, as the encoders would read it
    HeadController
"""

import math

import mujoco
import numpy as np

from src import robot_sensors, robot_specs, scratch_state

PAN_JOINT, TILT_JOINT = "head_pan_joint", "head_tilt_joint"
PAN_ACT, TILT_ACT = "head_pan_ctrl", "head_tilt_ctrl"
CAMERA = "eagle_cam"
ENCODER_STEP = 2.0 * np.pi / robot_specs.HEAD_CFG["encoder_counts_per_turn"]    # rad per count (about 0.088 deg)
def tilt_joint_from_below_level(deg):
    """The tilt joint's angle (deg, positive = down) for a tilt given in degrees BELOW LEVEL (the camera's optical axis). The joint reads
    -camera_pitch_deg (-17) with the camera level and 0 when the camera looks 17 deg below level. Commands, config and reports use the
    below-level value; this offset is internal (the joint and the encoders)."""
    return float(deg) - float(robot_specs.HEAD_CFG["camera_pitch_deg"])


def tilt_below_level_from_joint(deg):
    """The inverse of tilt_joint_from_below_level: degrees below level for a tilt joint angle in degrees."""
    return float(deg) + float(robot_specs.HEAD_CFG["camera_pitch_deg"])


def tilt_joint_range_deg(cfg=robot_specs.HEAD_CFG):
    """The tilt joint's limits in degrees (joint convention), from the below-level limits."""
    lo, hi = cfg["tilt_below_level_range_deg"]
    return (tilt_joint_from_below_level(lo), tilt_joint_from_below_level(hi))


_HOME = np.radians([robot_specs.HEAD_CFG["home_pan_deg"], tilt_joint_from_below_level(robot_specs.HEAD_CFG["home_tilt_below_level_deg"])])   # working pose, rad (pan, tilt joint)


def _rot_y(theta):
    """Rotation about +y by theta (rad): positive turns the +x (forward) axis down. Returns a 3x3 matrix."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _quat_y(theta):
    """The same rotation as a MuJoCo quaternion (w, x, y, z)."""
    return [math.cos(theta / 2.0), 0.0, math.sin(theta / 2.0), 0.0]


def _rot_z(theta):
    """Rotation about +up by theta (rad): positive turns the +x (forward) axis toward +y (left)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _quat_z(theta):
    """The rotation about up as a MuJoCo quaternion (w, x, y, z)."""
    return [math.cos(theta / 2.0), 0.0, 0.0, math.sin(theta / 2.0)]


def _quat_mul(a, b):
    """The product of two MuJoCo quaternions (w, x, y, z): the rotation a then b in the body frame (a * b)."""
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, np.asarray(a, float), np.asarray(b, float))
    return [float(v) for v in out]


def camera_geometry(cfg=robot_specs.HEAD_CFG):
    """The camera's place on the tilt link, from the neck numbers (m, the tilt link's frame at tilt zero).

    The tilt link's frame carries the tilt subassembly's yaw (cfg "tilt_subassembly_yaw_deg", from the CAD: the tilt axis and the camera
    axis are turned about up by that angle). The optical centre is the lens front's midpoint moved to the LEFT lens (cfg
    "camera_left_offset_mm" toward the robot's left) and then back along the lens axis by "optical_setback_mm".

    Returns:
        dict: "optical" (the camera body's origin: the optical centre, in the tilt link's frame, m), "axis_height" (the tilt axis above the
        pan axis, m), "pitch" (rad: the camera body's pitch below the tilt link's level, the body's rotation about +y), "yaw" (rad: the tilt
        link's yaw about up), "optical_neck" (the optical centre in the neck frame at tilt zero, m).
    """
    p = math.radians(cfg["camera_pitch_deg"])
    psi = math.radians(cfg["tilt_subassembly_yaw_deg"])
    h = float(cfg["tilt_axis_height_m"])
    lens = np.array(cfg["lens_front_mm"], float) / 1000.0 + np.array([0.0, cfg["camera_left_offset_mm"] / 1000.0, 0.0])
    axis = _rot_z(psi) @ _rot_y(p) @ np.array([1.0, 0.0, 0.0])               # the lens axis in the neck frame (pointing out of the lens)
    optical_neck = lens - cfg["optical_setback_mm"] / 1000.0 * axis
    optical = _rot_z(-psi) @ (optical_neck - np.array([0.0, 0.0, h]))        # in the tilt link's frame (origin on the tilt axis, yawed)
    return {"optical": optical, "axis_height": h, "pitch": p, "yaw": psi, "optical_neck": optical_neck}


_NECK_CAD_CACHE = {}


def neck_cad(cfg=robot_specs.HEAD_CFG):
    """The CAD record (assets/neck/neck_cad.json, written by tools/neck_cad.py): the solids with their body, mass and hull file, the visual
    meshes and the filter boxes. Read once per path."""
    import json
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    path = root / cfg["neck_cad_file"]
    if str(path) not in _NECK_CAD_CACHE:
        _NECK_CAD_CACHE[str(path)] = json.loads(path.read_text(encoding="utf-8"))
    return _NECK_CAD_CACHE[str(path)]


def add_head(spec, cfg=robot_specs.HEAD_CFG, body_specs=robot_specs.EAGLE_BODY_SPECS, camera_specs=robot_specs.CAMERA_SPECS):
    """Adds the neck to an MjSpec (not yet compiled): the mounting plate (body head_bracket), the pan part (head_pan), the tilt part
    (head_tilt) and the camera's body (the body named by body_specs), with the real geometry from the CAD record (neck_cad).

    Every solid of the CAD is one convex collision geom (a mesh of its convex hull, named by its label, mass from the CAD record). Each body
    also has one visual mesh geom (no mass, no collision; the simplified CAD mesh of the body). The tilt part's frame carries the tilt
    subassembly's yaw; the camera body's origin is the optical centre (camera_geometry). The servos are position servos on the two joints.

    Args:
        spec (mujoco.MjSpec): The robot's specification; changed.
        cfg (dict): robot_specs.HEAD_CFG.
        body_specs (dict): robot_specs.EAGLE_BODY_SPECS (the camera body's name).
        camera_specs (list of dict): robot_specs.CAMERA_SPECS; the one named eagle_cam must exist.

    Raises:
        ValueError: If the torso link or the camera is missing from the spec, or the CAD record names an unknown body.
    """
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    parent = spec.body(cfg["parent"])
    if parent is None:
        raise ValueError(f"head: torso link '{cfg['parent']}' not found in model")
    if next((c for c in camera_specs if c["name"] == CAMERA), None) is None:
        raise ValueError(f"head: camera '{CAMERA}' not in camera specs")
    geo = camera_geometry(cfg)
    rec = neck_cad(cfg)
    base = [float(v) for v in cfg["base_pos_m"]]
    bracket = parent.add_body(name="head_bracket", pos=base)                # the mounting plate's frame: the neck frame
    pan = bracket.add_body(name="head_pan", pos=[0.0, 0.0, 0.0])
    pan.add_joint(name=PAN_JOINT, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0.0, 0.0, 1.0],
                  range=list(np.radians(cfg["pan_range_deg"])), limited=True, armature=0.0005)
    # The tilt part's orientation at the working tilt (the joint's reference is the same angle), carried in the tilt subassembly's yaw.
    # Its origin is on the tilt axis, 56.5 mm above the pan axis.
    half = 0.5 * math.radians(tilt_joint_from_below_level(cfg["home_tilt_below_level_deg"]))
    quat_tilt = _quat_mul(_quat_z(geo["yaw"]), [math.cos(half), 0.0, math.sin(half), 0.0])
    tilt = pan.add_body(name="head_tilt", pos=[0.0, 0.0, geo["axis_height"]], quat=quat_tilt)
    tilt.add_joint(name=TILT_JOINT, type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0.0, 1.0, 0.0],
                   range=list(np.radians(tilt_joint_range_deg(cfg))), limited=True, armature=0.0005)
    # The camera body: origin at the optical centre, pitched by the camera's own angle on the tilt part.
    cam_name = body_specs["name"]
    cam_body = tilt.add_body(name=cam_name, pos=[float(v) for v in geo["optical"]], quat=_quat_y(geo["pitch"]))
    bodies = {"head_bracket": bracket, "head_pan": pan, "head_tilt": tilt, cam_name: cam_body}
    for solid in rec["solids"]:
        if solid["body"] not in bodies:
            raise ValueError(f"head: CAD solid {solid['label']} names an unknown body '{solid['body']}'")
        mesh_name = f"neck_hull_{solid['label']}"
        spec.add_mesh(name=mesh_name, file=str(root / solid["hull_file"]))
        rgba = [0.45, 0.47, 0.50, 1.0] if solid["body"] == "head_bracket" else [0.20, 0.20, 0.22, 1.0]
        bodies[solid["body"]].add_geom(name=solid["label"], type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh_name,
                                       mass=float(solid["mass_kg"]), rgba=rgba)
    target_of = {"head_bracket": "head_bracket", "head_pan": "head_pan", "head_tilt": "head_tilt", "eagle_cam_body": cam_name}
    for body_key, vis in rec["visual"].items():
        target = target_of[body_key]
        mesh_name = f"neck_visual_{body_key}"
        spec.add_mesh(name=mesh_name, file=str(root / vis["file"]))
        bodies[target].add_geom(name=f"{target}_visual", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh_name, density=0.0,
                                contype=0, conaffinity=0, rgba=[0.55, 0.57, 0.60, 1.0])

    # The joints' reference (qpos0) is the working pose, so a fresh or reset MjData starts there (no transient at start-up, no
    # scratch state that starts level). The joint ranges are absolute angles and do not change.
    spec.joint(PAN_JOINT).ref = float(_HOME[0])
    spec.joint(TILT_JOINT).ref = float(_HOME[1])
    kp, kv, fmax = cfg["servo_kp"], cfg["servo_kv"], cfg["servo_force_limit_nm"]
    _servo(spec, PAN_ACT, PAN_JOINT, kp, kv, fmax, home=_HOME[0])
    _servo(spec, TILT_ACT, TILT_JOINT, kp, kv, fmax, home=_HOME[1])


def _servo(spec, act_name, joint, kp, kv, fmax, home):
    """A position servo on a head joint whose ctrl is the offset from the home angle: force = kp * (home + ctrl - q) - kv * qdot, limited.
    The control range is left open: the joint's own range limits the motion."""
    act = spec.add_actuator()
    act.name = act_name
    act.target = joint
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
    act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    act.gainprm[0] = kp
    act.biasprm[:3] = [kp * home, -kp, -kv]
    act.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
    act.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
    act.forcerange = [-fmax, fmax]


def head_ids(model):
    """The head's joint and actuator ids: (pan joint, tilt joint, pan actuator, tilt actuator), joint ids in qpos order."""
    return (model.joint(PAN_JOINT).id, model.joint(TILT_JOINT).id,
            model.actuator(PAN_ACT).id, model.actuator(TILT_ACT).id)


def _qadr(model):
    jp, jt, _, _ = head_ids(model)
    return int(model.jnt_qposadr[jp]), int(model.jnt_qposadr[jt])


def home_readings():
    """The working pose as the encoders read it: (pan, tilt) in rad, each rounded to the nearest encoder count."""
    return np.round(_HOME / ENCODER_STEP) * ENCODER_STEP


def read_encoders(model, data, rng=None):
    """The head's joint readings (pan, tilt) in rad, as the encoders report them.

    Each reading is the joint angle rounded to the nearest count (4096 per turn, about 0.088 degrees). Gaussian noise with standard deviation
    robot_specs.HEAD_CFG "encoder_noise_deg" is added first (0 by default, so the noise is off unless a test turns it on and passes rng).

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The simulation state (only the head's two joint values are read).
        rng (numpy.random.Generator or None): Needed only when the noise is non-zero.

    Returns:
        numpy.ndarray: Shape (2,), (pan, tilt) in rad.
    """
    q = robot_sensors.joint_angles(data, _qadr(model))              # the sensors door: the head's two encoders
    sd = np.radians(robot_specs.HEAD_CFG["encoder_noise_deg"])
    if sd > 0.0:
        q = q + (rng or np.random.default_rng()).normal(0.0, sd, 2)
    return np.round(q / ENCODER_STEP) * ENCODER_STEP


def posed_data(model, data, readings=None):
    """A scratch copy of `data` with the head joints at the readings and the kinematics up to date (mj_kinematics).

    The rest of the state (base, pedestal, arms) is copied from `data`. The returned MjData is a shared scratch object: use it at once and do
    not keep it (the next call overwrites it). Renders and the view checks use it to see the camera where the encoders say it is.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The robot's state.
        readings (array-like or None): (pan, tilt) in rad. None reads them from `data` with read_encoders.

    Returns:
        mujoco.MjData: The scratch data.
    """
    if readings is None:
        readings = read_encoders(model, data)
    return scratch_state.head_scratch(model, data, _qadr(model), readings)      # the scratch door builds the copy


def camera_state(model, data, readings=None):
    """The camera's position (world, m) and axes (3x3, columns are the camera's x, y and z) from the head's readings, through the robot model.

    The camera's axes follow MuJoCo's convention (the camera looks along its -z, +y is up in the image, +x right).

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The robot's state (base, pedestal and arms are taken from it).
        readings (array-like or None): (pan, tilt) in rad; None reads them from `data` with read_encoders.

    Returns:
        tuple: (pos (3,), R (3, 3)) copies.
    """
    if readings is None:
        readings = read_encoders(model, data)
    return scratch_state.head_camera_pose(model, data, _qadr(model), readings, CAMERA)


class HeadController:
    """The head's setpoint and its speed-limited move.

    A command starts a minimum-jerk move from the current setpoint to the new pan and tilt. The move's duration is set so that the peak speed of
    each joint equals robot_specs.HEAD_CFG "speed_limit_deg_s" at most (the peak of a minimum-jerk curve is 1.875 times its average speed).
    Both joints move together and arrive together.

    Attributes:
        setpoint (numpy.ndarray): The current setpoint (pan, tilt) in rad, absolute.
    """

    def __init__(self, cfg=robot_specs.HEAD_CFG):
        self.cfg = cfg
        self.home = _HOME.copy()
        tlo, thi = tilt_joint_range_deg(cfg)
        self.lo = np.radians([cfg["pan_range_deg"][0], tlo])
        self.hi = np.radians([cfg["pan_range_deg"][1], thi])
        self.speed = np.radians(cfg["speed_limit_deg_s"])
        self.setpoint = self.home.copy()
        self._start, self._delta, self._dur, self._t = self.home.copy(), np.zeros(2), 0.0, 0.0

    def command(self, pan_deg, tilt_below_level_deg):
        """Starts a move to the given pan (degrees, absolute) and tilt (degrees BELOW LEVEL, absolute). Raises ValueError if outside the limits."""
        target = np.radians([pan_deg, tilt_joint_from_below_level(tilt_below_level_deg)])
        if np.any(target < self.lo - 1e-9) or np.any(target > self.hi + 1e-9):
            raise ValueError(f"head target pan {pan_deg} deg, tilt {tilt_below_level_deg} deg below level is outside the limits "
                             f"pan {self.cfg['pan_range_deg']}, tilt {self.cfg['tilt_below_level_range_deg']} below level")
        self._start = self.setpoint.copy()
        self._delta = target - self._start
        self._dur = 1.875 * float(np.max(np.abs(self._delta))) / self.speed
        self._t = 0.0

    def advance(self, dt):
        """Moves the setpoint on by dt seconds along the current move and returns it (absolute, rad)."""
        if self._dur > 0.0:
            self._t = min(self._t + dt, self._dur)
            tau = self._t / self._dur
            s = 10.0 * tau**3 - 15.0 * tau**4 + 6.0 * tau**5           # minimum-jerk position profile, 0 to 1
            self.setpoint = self._start + self._delta * s
        return self.setpoint.copy()

    def servo_ctrl(self):
        """The two servo ctrl values for the current setpoint: the offset from the working pose (the servo's convention)."""
        return self.setpoint - self.home

    @property
    def moving(self):
        """True while a move is under way."""
        return self._dur > 0.0 and self._t < self._dur
