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
  valid            False for a frame whose rendered camera and believed camera are further apart than PERCEPTION_CFG["frame_pose_gate_m"] (row M900):
                   such a frame has no boxes and its spot test says "not seen" everywhere (see capture).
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
from src.task_config import PERCEPTION_CFG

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
    valid: bool = True                 # False: the image was taken from a place the robot does not believe it is at (row M900); no boxes, no spot claims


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
        # Row M900 (the pre-drive ghost): an image and a camera pose are of the same instant on a real robot. Before the episode's loop has spawned the robot
        # the simulator still shows it at the model's default place (3.3 m from where the world model believes the base is), so the first frame (t = 0) is a
        # view from the wrong place; its box, located with the believed pose, was the "ghost" beaker. A frame whose rendered camera is further than the gate
        # from the believed one is dropped: no boxes, and no spot is claimed seen empty. The gate is far above the localizer's errors (centimetres).
        valid = float(np.linalg.norm(np.asarray(true_pos, dtype=float) - pos)) <= float(PERCEPTION_CFG["frame_pose_gate_m"])
        if not valid:
            boxes = {}
        speed = 0.0
        if self._last is not None and t > self._last[0]:
            speed = float(np.linalg.norm(pos - self._last[1]) / (t - self._last[0]))
        self._last = (float(t), pos.copy())
        occupied, fovy, w, h = self.occupied, self.fovy_deg, self.width, self.height
        if valid:
            spot = lambda p: _spot_visible(p, pos, R, seg, occupied, fovy, w, h)  # noqa: E731 (closes over this frame)
        else:
            spot = lambda p: False  # noqa: E731 (an invalid frame sees no spot empty)
        return CameraFrame(float(t), pos, R, fovy, w, h, speed, boxes, spot, true_pos, true_R, valid)


def make_camera_frames(model, data, object_bodies, camera="eagle_cam"):
    """The CameraFrames of this model and data (made once and kept; see _CACHE)."""
    key = (id(model), id(data), camera)
    if key not in _CACHE:
        _CACHE[key] = (model, data, CameraFrames(model, data, object_bodies, camera))
    return _CACHE[key][2]
