"""PERCEPTION STAND-IN: the camera side of the fake detector (design plan section 18.2; rows M473, M474, M475, M549).

THIS IS THE ONLY MODULE OF src/perception/ THAT READS THE SIMULATOR'S OBJECT STATE: the scene's segmentation render tells which object each pixel
belongs to, and that object mask is what the stand-in draws its boxes from (M473; checked by experiments/perception_no_peek_test.py).
The render uses the TRUE state (the camera really is where the robot is). Everything the detector and the locator then use is the robot's
BELIEF: the camera pose comes from the world model's base pose and the head's encoder readings, through the robot model (the sensors door), so a
base error moves the rays exactly as it would on the robot.

What one capture gives (CameraFrame):
  boxes            {"beaker": (u0, v0, u1, v1, px)}: the visible pixels of each detected object (boxes_from_segmentation);
  cam_pos, cam_R   the BELIEVED camera pose: cam_R's columns are the camera's x (right), y (up) and z (back) in the world;
  fovy_deg, width, height   the eagle camera's lens (robot_specs.CAMERA_SPECS, 640 x 360);
  speed_mps        the camera's speed from the last believed pose (0 for the first frame);
  visible_spots_fn(pos3) -> bool   True when the point projects into this frame and the pixel there shows the bench, the floor or nothing
                   (not the robot and not another object): the fusion's "the old spot is seen empty" (M481).
  oracle_cam_pos, oracle_cam_R     ORACLE (the perception log only; design plan 18.8): the TRUE camera pose at this frame (oracle.camera_pose).
                   Nothing in the robot's chain reads them.
The renderer is created once per model (and reused).
"""

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from src import head, oracle, robot_sensors as rs, robot_specs
from src.localization_map import robot_body_ids
from src.perception.detector import boxes_from_segmentation
from src.scratch_state import SensedKinematics

_CACHE = {}     # (id(model), id(data), camera) -> (model, data, CameraFrames): the renderer is made once and kept (the model and data are held so their ids stay unique)


@dataclass
class CameraFrame:
    """One captured frame (see the module docstring). Attributes are plain values and arrays; visible_spots_fn is a callable."""
    t: float
    cam_pos: np.ndarray
    cam_R: np.ndarray
    fovy_deg: float
    width: int
    height: int
    speed_mps: float
    boxes: dict
    visible_spots_fn: object
    oracle_cam_pos: object = None      # ORACLE: the true camera position (3,), for the perception log only
    oracle_cam_R: object = None        # ORACLE: the true camera axes (3x3), for the perception log only


def scene_object_sizes(model):
    """STAND-IN (row M828): the size of each test-added object (a scene_<id> body, src/world_model.scene_object_bodies), read from its one geom:
    {id: (shape, size)} with shape "cylinder" (size: radius, half height) or "box" (size: half sizes). Until a catalogue exists for a test object,
    its size is the scene's own (the robot would be told it). Other geom types are refused."""
    from src.world_model import scene_object_bodies
    out = {}
    for oid, _b, g in scene_object_bodies(model):
        typ = int(model.geom_type[g])
        size = np.asarray(model.geom_size[g], float)
        if typ == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            out[oid] = ("cylinder", (float(size[0]), float(size[1])))
        elif typ == int(mujoco.mjtGeom.mjGEOM_BOX):
            out[oid] = ("box", tuple(float(v) for v in size))
        else:
            raise ValueError(f"test object {oid!r}: only cylinder and box geoms are supported (geom type {typ})")
    return out


def body_present(model, name):
    """True when the scene has a body of this name (the stand-in camera's labels are read from the scene's bodies; row M820)."""
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name) >= 0


def _occupied_geoms(model):
    """Boolean per geom: True for the robot's geoms and for every free-jointed body's geoms (the objects, the loose furniture, the robot base).
    The bench, the hotplate and the floor are not free, so a pixel on them is a clear surface."""
    robot = set(robot_body_ids(model))
    free = {int(model.jnt_bodyid[j]) for j in range(model.njnt) if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)}
    body = np.asarray(model.geom_bodyid)
    return np.array([int(body[g]) in robot or int(body[g]) in free for g in range(model.ngeom)], dtype=bool)


def _spot_visible(pos, cam_pos, cam_R, seg, occupied, fovy_deg, width, height):
    """True if pos projects into the image and the pixel there is clear (background, bench, floor), using the pinhole model of src/perception/locator.py."""
    rel = np.asarray(cam_R, dtype=float).T @ (np.asarray(pos, dtype=float) - cam_pos)     # the point in camera coordinates (x right, y up, z back)
    depth = -float(rel[2])
    if depth <= 0.0:
        return False                                                                          # behind the camera or level with it
    f = 0.5 * float(height) / math.tan(math.radians(float(fovy_deg)) / 2.0)
    u = width / 2.0 + f * float(rel[0]) / depth
    v = height / 2.0 - f * float(rel[1]) / depth
    if not (0.0 <= u < width and 0.0 <= v < height):
        return False
    g = int(seg[int(v), int(u)])
    return g < 0 or not bool(occupied[g])


class CameraFrames:
    """PERCEPTION STAND-IN. Renders and reads the eagle camera for the detector. Built once per model (make_camera_frames).

    Attributes:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live state (rendered and read through the doors; never the object poses directly).
        camera (str): The camera's name ("eagle_cam").
    """

    def __init__(self, model, data, object_bodies, camera="eagle_cam"):
        """Builds the renderer and the geom map.

        Args:
            model (mujoco.MjModel): The compiled model.
            data (mujoco.MjData): The live state.
            object_bodies (dict): {label: body name} of the objects the detector reports (for example {"beaker": "task_beaker"}).
            camera (str): The camera. Defaults to "eagle_cam".
        """
        self.model, self.data, self.camera = model, data, camera
        spec = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == camera)
        self.width, self.height = (int(v) for v in spec["resolution"])
        self.fovy_deg = float(spec["fovy"])
        self.cam_id = model.camera(camera).id
        pan, tilt, _, _ = head.head_ids(model)
        self.pan_adr, self.tilt_adr = int(model.jnt_qposadr[pan]), int(model.jnt_qposadr[tilt])
        self.geom_to_object = {}
        for label, body in object_bodies.items():
            b = model.body(body).id
            for g in range(model.ngeom):
                if int(model.geom_bodyid[g]) == b:
                    self.geom_to_object[g] = label
        self.occupied = _occupied_geoms(model)
        self._renderer = mujoco.Renderer(model, self.height, self.width)
        self._renderer.enable_segmentation_rendering()
        self._kin, self._kin_world = None, None
        self._last = None                                  # (sim time, believed camera position) of the last frame

    def _kinematics(self, world):
        """The robot's scratch kinematics for this world's base pose (made again if the world object changes)."""
        if self._kin is None or self._kin_world is not world:
            self._kin, self._kin_world = SensedKinematics(self.model, world), world
        return self._kin

    def _believed_camera(self, world):
        """The camera pose the robot believes: the world model's base pose, the sensed joints and the head's encoder readings, through the robot model."""
        kin = self._kinematics(world)
        sensed = {int(a): float(v) for a, v in zip(kin.robot_qadr, rs.joint_angles(self.data, kin.robot_qadr))}
        readings = head.read_encoders(self.model, self.data)
        sensed[self.pan_adr], sensed[self.tilt_adr] = float(readings[0]), float(readings[1])
        d = kin.refresh(sensed)
        return d.cam_xpos[self.cam_id].copy(), d.cam_xmat[self.cam_id].reshape(3, 3).copy()

    def _segmentation(self, posed):
        """The scene's geom ids per pixel (-1 where no geom is seen), rendered at the true head pose (posed: the head's real state, from head.posed_data)."""
        self._renderer.update_scene(posed, camera=self.camera)
        seg = self._renderer.render()
        ids, kinds = seg[:, :, 0], seg[:, :, 1]
        return np.where(kinds == int(mujoco.mjtObj.mjOBJ_GEOM), ids, -1)

    def capture(self, world, t):
        """Captures one frame at sim time t: the boxes of the detected objects, the believed camera pose and speed, and the spot test.

        Args:
            world (WorldModel): Gives the believed base pose (world.base_pose()).
            t (float): The simulator's time, s.

        Returns:
            CameraFrame: The frame.
        """
        pos, R = self._believed_camera(world)
        posed = head.posed_data(self.model, self.data)      # the scratch copy at the true head pose: used at once for the render and the ORACLE pose
        seg = self._segmentation(posed)
        true_pos, true_R = oracle.camera_pose(self.model, posed, self.camera)    # ORACLE: the log's truth columns only
        boxes = boxes_from_segmentation(seg, self.geom_to_object)
        speed = 0.0
        if self._last is not None and t > self._last[0]:
            speed = float(np.linalg.norm(pos - self._last[1]) / (t - self._last[0]))
        self._last = (float(t), pos.copy())
        occupied, fovy, w, h = self.occupied, self.fovy_deg, self.width, self.height
        spot = lambda p: _spot_visible(p, pos, R, seg, occupied, fovy, w, h)  # noqa: E731 (closes over this frame)
        return CameraFrame(float(t), pos, R, fovy, w, h, speed, boxes, spot, true_pos, true_R)


def make_camera_frames(model, data, object_bodies, camera="eagle_cam"):
    """The CameraFrames of this model and data (made once and kept; see _CACHE)."""
    key = (id(model), id(data), camera)
    if key not in _CACHE:
        _CACHE[key] = (model, data, CameraFrames(model, data, object_bodies, camera))
    return _CACHE[key][2]
