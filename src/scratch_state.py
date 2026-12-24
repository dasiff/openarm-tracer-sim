"""Scratch copies of the simulation state, built from the robot's sensed joints and the world model (DECIDED 2026-12-02, no-peeking rule, Part 1).

A check (the full check, the stance checks, the trial run, the occlusion ray test) never copies the live MjData. It starts from:
  * the robot's own joints, as the sensors read them (src/robot_sensors.py), and
  * the base pose and the object poses and shapes, as the world model holds them (src/world_model.py; STAND-IN truth until perception).
A scratch MjData is made here, the joints are written into it, the base and the free objects are placed from the world model, and then the
kinematics are computed. The check runs on that copy (kinematics, contacts, or a render), never on the live state.

The fixed scene (walls, bench and the other lab fixtures) keeps the scene file's pose: it is fixed equipment, a MAP fixture (src/localization_map.py).
The hotplate is not a map fixture (decision M290: it comes from perception). It has no free joint, so it keeps the scene file's pose here, a
stand-in until its world-model entry is placed (stance no-peeking plan, rows S2 and S7).

    rq = robot_joint_addresses(model)                   # model metadata, read once: {qpos address: dof address}
    d = scratch_state(model, world, robot_q)            # robot_q: {qpos address: sensed angle}
"""

from pathlib import Path

import mujoco
import numpy as np

from src.task_config import BEAKER_ID, HOTPLATE_ID
from src.localization_map import robot_body_ids

ROOT = Path(__file__).resolve().parents[1]


def robot_joint_addresses(model):
    """The robot's own joints (its arms, fingers and pedestal: every joint of a robot body except the base's free joint).

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        dict: {qpos address: dof address} for each such joint, in model order.
    """
    bodies = set(robot_body_ids(model))
    base_free = set()
    out = {}
    for j in range(model.njnt):
        b = int(model.jnt_bodyid[j])
        if b not in bodies:
            continue
        if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
            base_free.add(j)
            continue
        out[int(model.jnt_qposadr[j])] = int(model.jnt_dofadr[j])
    return out


class SensedKinematics:
    """One reusable scratch state for the robot's kinematics (the control loop's): refreshed every tick from the sensed joints and the world
    model's base pose, then read by the kinematic consumers (gravity feedforward, sag layer, elbow guard, pad point). Objects are not placed in
    it (the robot's own kinematics do not need them). The live MjData is never passed to a kinematic consumer.

    Attributes:
        model (mujoco.MjModel): The compiled model.
        world (WorldModel): Gives the base pose (world.base_pose()).
        data (mujoco.MjData): The scratch state, refreshed in place.
        robot_qadr (list of int): The qpos addresses of the robot's own joints (the sensed ones).
    """

    def __init__(self, model, world, base_fn=None):
        """Makes the scratch state.

        Args:
            model (mujoco.MjModel): The compiled model.
            world (WorldModel): The knowledge base, with its base pose written by a source (src/world_model.BaseTruthSource).
            base_fn (callable or None): Gives the base pose (a BasePose). None: the world model's base pose (the control loop's default, unchanged). The scripted manipulation
                passes the sim's true base (row M863).
        """
        self.model, self.world = model, world
        self.base_fn = base_fn if base_fn is not None else world.base_pose
        self.data = mujoco.MjData(model)
        self.data.qpos[:] = model.qpos0
        self.robot_qadr = list(robot_joint_addresses(model).keys())

    def refresh(self, sensed):
        """Writes the sensed joints and the base pose into the scratch and computes the kinematics.

        Args:
            sensed (dict): {qpos address: sensed angle} of the robot's own joints.

        Returns:
            mujoco.MjData: The scratch state (self.data).
        """
        d = self.data
        base = self.base_fn()
        d.qpos[0:3] = (base.x, base.y, base.z)
        d.qpos[3:7] = base.quat
        for adr, val in sensed.items():
            d.qpos[int(adr)] = float(val)
        mujoco.mj_forward(self.model, d)
        return d


def scratch_state(model, world, robot_q, robot_dq=None):
    """Builds a scratch MjData: the sensed robot joints, the base pose and the free objects from the world model, kinematics computed.

    Args:
        model (mujoco.MjModel): The compiled model.
        world (WorldModel): The knowledge base (base pose, objects and loose furniture with their "body" and "quat" properties).
        robot_q (dict): {qpos address: sensed joint angle} of the robot's own joints (src/robot_sensors.joint_angles).
        robot_dq (dict or None): {dof address: sensed velocity}; zero when None.

    Returns:
        mujoco.MjData: The scratch state, with mj_kinematics applied. The live simulation is not touched.
    """
    d = mujoco.MjData(model)
    d.qpos[:] = model.qpos0
    for adr, val in robot_q.items():
        d.qpos[int(adr)] = float(val)
    for adr, val in (robot_dq or {}).items():
        d.qvel[int(adr)] = float(val)
    base = world.base_pose()
    d.qpos[0:3] = (base.x, base.y, base.z)
    d.qpos[3:7] = base.quat
    for e in world.entries():
        body = e.properties.get("body")
        if body is None or "quat" not in e.properties:
            continue                                                 # fixtures and fixed bodies keep the scene file's pose
        b = model.body(body).id
        j = int(model.body_jntadr[b])
        if j < 0 or int(model.body_jntnum[b]) == 0:
            continue
        adr = int(model.jnt_qposadr[j])
        pos = np.asarray(e.position, float)
        off = e.properties.get("entry_offset_in_body")             # an entry whose position is not the body origin (the hotplate: the centre of its top face): the origin is the entry minus the offset, turned by the entry's orientation
        if off is not None:
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, np.asarray(e.properties["quat"], float))
            pos = pos - R.reshape(3, 3) @ np.asarray(off, float)
        d.qpos[adr:adr + 3] = pos
        d.qpos[adr + 3:adr + 7] = np.asarray(e.properties["quat"], float)
    mujoco.mj_kinematics(model, d)
    return d


# ---------------------------------------------------------------- the torso camera's head (camera-head task; door: the head's readings and the scratch copy)
_HEAD_SCRATCH = {}     # one reusable scratch MjData per compiled model (keyed by id); used at once, never kept


def head_scratch(model, data, head_qadr, readings):
    """A scratch copy of `data` with the head's two joints set to the readings, kinematics and camera poses computed (mj_kinematics, mj_camlight).

    The rest of the copy keeps the state of `data` (base, pedestal, arms). The readings come from the head's encoders (src/head.py read_encoders,
    which reads them through src/robot_sensors.py). The returned object is shared: use it at once and do not keep it.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The robot's state.
        head_qadr (sequence of 2 int): The qpos addresses of the pan and tilt joints.
        readings (array-like): (pan, tilt) in rad.

    Returns:
        mujoco.MjData: The scratch state.
    """
    key = id(model)
    if key not in _HEAD_SCRATCH:
        _HEAD_SCRATCH[key] = mujoco.MjData(model)
    sc = _HEAD_SCRATCH[key]
    sc.qpos[:] = data.qpos
    sc.qvel[:] = 0.0
    sc.qpos[int(head_qadr[0])] = float(readings[0])
    sc.qpos[int(head_qadr[1])] = float(readings[1])
    mujoco.mj_kinematics(model, sc)
    mujoco.mj_camlight(model, sc)
    return sc


def head_camera_pose(model, data, head_qadr, readings, camera_name):
    """The camera's position (world, m) and axes (3x3 copy) with the head at the readings, through the robot model (see head_scratch)."""
    sc = head_scratch(model, data, head_qadr, readings)
    c = model.camera(camera_name).id
    return sc.cam_xpos[c].copy(), sc.cam_xmat[c].reshape(3, 3).copy()


# ---------------------------------------------------------------- ray occlusion inputs (door: reads the scratch state, never the live one)
_SPHERE, _CAPSULE, _CYLINDER, _BOX, _PLANE, _HFIELD = (int(mujoco.mjtGeom.mjGEOM_SPHERE), int(mujoco.mjtGeom.mjGEOM_CAPSULE),
                                                      int(mujoco.mjtGeom.mjGEOM_CYLINDER), int(mujoco.mjtGeom.mjGEOM_BOX),
                                                      int(mujoco.mjtGeom.mjGEOM_PLANE), int(mujoco.mjtGeom.mjGEOM_HFIELD))
_LAB_MAP = ROOT / "data" / "safety_filter" / "lab_map.json"            # the map's fixed fixtures (src/localization_map; the lab map file)


# ---------------------------------------------------------------- collision check on a scratch (door: reads the scratch copy, never the live one)
def scratch_collision_hit(model, data, active, moving, margin):
    """Runs the collision detection on a scratch state and tells whether a moving link touches an active geom closer than `margin`.

    Used by src/arm_collision.py (the stance check's arm filter). The scratch is the checker's own copy of the model at the stance pose, not the live simulation (task aa62 Part 5).

    Args:
        model (mujoco.MjModel): The scratch model (only the geoms that can touch the arm are switched on).
        data (mujoco.MjData): The scratch state, with kinematics computed.
        active (numpy.ndarray): Bool per geom: the geom takes part in the check.
        moving (numpy.ndarray): Bool per geom: the geom belongs to the arm under test (link1 to the hand and fingers).
        margin (float): Contacts closer than this count, metres (negative is penetration).

    Returns:
        bool: True when a contact involves a moving geom and an active geom, at a distance under `margin`.
    """
    mujoco.mj_collision(model, data)
    nc = data.ncon
    if not nc:
        return False
    g1, g2 = data.contact.geom1[:nc], data.contact.geom2[:nc]
    hit = active[g1] & active[g2] & (moving[g1] | moving[g2]) & (data.contact.dist[:nc] < margin)
    return bool(hit.any())


def _frame_from_up(up):
    """A rotation whose third column is the unit vector up (x and y chosen by Gram-Schmidt from world x)."""
    z = np.asarray(up, float) / np.linalg.norm(up)
    x = np.array([1.0, 0.0, 0.0]) - z * z[0]
    if np.linalg.norm(x) < 1e-9:
        x = np.array([0.0, 1.0, 0.0]) - z * z[1]
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def _sphere(c, r):
    return {"kind": "sphere", "centre": np.asarray(c, float), "r": float(r)}


def _box(c, R, half):
    return {"kind": "box", "centre": np.asarray(c, float), "R": np.asarray(R, float), "half": np.asarray(half, float)}


def robot_occluders(model, d):
    """The robot's collision shapes at the scratch state d (kinematics computed), as simple shapes: boxes and spheres; a capsule or a cylinder as
    a chain of five spheres along its axis; a mesh as its own local bounding box. Only the robot's own bodies (under base_link).
    Each shape also carries "geom": the MuJoCo geom name ("" when the geom is unnamed); a capsule's or cylinder's five spheres all carry the same name.
    The perception source uses it to leave out the camera's own housing (src/perception/known_occluders.py drop_camera_shapes)."""
    root = model.body("base_link").id
    out = []
    for g in range(model.ngeom):
        if not (model.geom_contype[g] or model.geom_conaffinity[g]):
            continue
        t = int(model.geom_type[g])
        if t in (_PLANE, _HFIELD):
            continue
        b = int(model.geom_bodyid[g])
        under = False
        while b > 0:
            if b == root:
                under = True
                break
            b = int(model.body_parentid[b])
        if not under:
            continue
        name = model.geom(g).name or ""
        c = np.array(d.geom_xpos[g], float)
        R = np.array(d.geom_xmat[g], float).reshape(3, 3)
        s = np.array(model.geom_size[g], float)
        if t == _SPHERE:
            out.append(dict(_sphere(c, s[0]), geom=name))
        elif t in (_CAPSULE, _CYLINDER):
            for f in np.linspace(-1.0, 1.0, 5):
                out.append(dict(_sphere(c + f * s[1] * R[:, 2], s[0]), geom=name))
        elif t == _BOX:
            out.append(dict(_box(c, R, s[:3]), geom=name))
        else:                                                         # mesh: its box in the geom's own frame (the mesh's local bounding box, oriented by the geom)
            out.append(dict(_box(c + R @ np.array(model.geom_aabb[g, :3], float), R, np.array(model.geom_aabb[g, 3:], float)), geom=name))
    return out


def occlusion_inputs(model, d, world, camera="eagle_cam"):
    """The numpy inputs of the ray occlusion test at the scratch state d: the camera, the two targets' shapes and the occluders' shapes.

    Targets and the other objects come from the world model (shapes and poses); the robot's shapes from d; the fixed fixtures from the lab map file.

    Returns:
        dict: {"camera": {pos, R, fovy_deg, width, height}, "targets": {name: shape}, "robot": [occluders], "objects": {entry id: occluder},
               "fixtures": [occluders]}.
    """
    from src.robot_specs import CAMERA_SPECS
    from src.head import camera_state
    cid = model.camera(camera).id
    spec = next(c for c in CAMERA_SPECS if c["name"] == camera)
    width, height = spec["resolution"]
    cam_pos, cam_R = camera_state(model, d)                       # the camera from the head's encoder readings through the model (src/head.py)
    cam = {"pos": np.array(cam_pos, float), "R": np.array(cam_R, float),
           "fovy_deg": float(model.cam_fovy[cid]), "width": int(width), "height": int(height)}
    targets, objects = {}, {}
    for e in world.entries():
        p = e.properties
        if e.id == "beaker":
            up = np.asarray(e.axis, float)
            targets[BEAKER_ID] = {"kind": "cylinder", "bottom": np.asarray(e.position, float), "up": up, "radius": float(p["shape"]["radius"]), "height": float(p["height"])}
            R = _frame_from_up(up)
            objects[BEAKER_ID] = _box(np.asarray(e.position, float) + up * p["height"] / 2, R, (p["shape"]["radius"], p["shape"]["radius"], p["height"] / 2))
        elif e.id == "hotplate":
            up = np.asarray(e.axis, float)
            h = float(p["height"])
            R = _frame_from_up(up)
            centre = np.asarray(e.position, float) - up * h / 2
            hx, hy = p["shape"]["half"]
            targets[HOTPLATE_ID] = {"kind": "box", "centre": centre, "R": R, "half": np.array([hx, hy, h / 2])}
            objects[HOTPLATE_ID] = _box(centre, R, (hx, hy, h / 2))
        elif e.kind == "furniture" and e.outline is not None and e.height_range is not None:
            xy = np.asarray(e.outline, float)
            z0, z1 = e.height_range
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            objects[e.id] = _box(((lo + hi) / 2).tolist() + [(z0 + z1) / 2], np.eye(3), ((hi - lo) / 2).tolist() + [(z1 - z0) / 2])
    fixtures = []
    if _LAB_MAP.exists():
        import json
        for f in json.loads(_LAB_MAP.read_text())["fixtures"]:
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, np.asarray(f["quat"], float))
            fixtures.append(_box(f["center"], R.reshape(3, 3), f["half"]))
    return {"camera": cam, "targets": targets, "robot": robot_occluders(model, d), "objects": objects, "fixtures": fixtures}
