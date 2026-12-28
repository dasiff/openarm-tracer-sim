"""PERCEPTION STAND-IN: the camera side of the fake detector (design plan section 18.2; rows M473, M474, M475, M549).

CAMERA: produces only images and distance readings; this file is the camera side of the PERCEPTION STAND-IN (it also hands the stand-in recognizer its boxes, read from the simulator's render).

THIS IS THE ONLY MODULE OF src/perception/ THAT READS THE SIMULATOR'S OBJECT STATE: the scene's segmentation render tells which object each pixel
belongs to, and that object mask is what the stand-in draws its boxes from (M473; checked by experiments/perception_no_peek_test.py).
The render uses the TRUE state (the camera really is where the robot is). Everything the detector and the locator then use is the robot's
BELIEF: the camera pose comes from the world model's base pose and the head's encoder readings, through the robot model (the sensors door), so a
base error moves the rays exactly as it would on the robot.

What one capture gives (CameraFrame):
  objects          [ObjectBox(label, instance, (u0, v0, u1, v1), px), ...]: ONE ENTRY PER VISIBLE OBJECT, each with its label (row M1039, David Dec 24 15:47;
                   objects_from_segmentation). Two beakers in one frame are two entries with the label "beaker". This is what the detector reads;
  boxes            {"beaker": (u0, v0, u1, v1, px)}: the older form, kept for the readers that index it by label: one entry per label, the object with the most
                   visible pixels (with one object per label it is the same as before the objects list existed);
  cam_pos, cam_R   the BELIEVED camera pose: cam_R's columns are the camera's x (right), y (up) and z (back) in the world;
  fovy_deg, width, height   the eagle camera's lens (robot_specs.CAMERA_SPECS, 640 x 360);
  speed_mps        the camera's speed from the last believed pose (0 for the first frame);
  visible_spots_fn(pos3) -> bool   True when the point projects into this frame and the pixel there shows the bench, the floor or nothing
                   (not the robot and not another object): the fusion's "the old spot is seen empty" (M481).
  oracle_cam_pos, oracle_cam_R     ORACLE (the perception log only; design plan 18.8): the TRUE camera pose at this frame (oracle.camera_pose).
                   Nothing in the robot's chain reads them.
  depth            PERCEPTION STAND-IN (sensor side, row M945): the eagle camera's depth image (m, planar: the distance along the camera's
                   z axis, as MuJoCo's depth render gives it), with the depth noise model added (depth_locator.add_depth_noise, seeded).
                   None unless the frame was captured with want_depth=True (capture()). Nothing is rendered for a frame without it.
The renderer is created once per model (and reused). The depth renderer is made only on the first frame that asks for depth.
"""

import math
import zlib
from dataclasses import dataclass

import mujoco
import numpy as np

from src import head, oracle, robot_sensors as rs, robot_specs
from src.localization_map import robot_body_ids
from src.perception.depth_locator import add_depth_noise
from src.perception.detector import objects_from_segmentation
from src.scratch_state import SensedKinematics
from src.task_config import BEAKER_ID

_CACHE = {}     # (id(model), id(data), camera, depth_seed) -> (model, data, CameraFrames): the renderer is made once and kept (the model and data are held so their ids stay unique)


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
    depth: object = None               # PERCEPTION STAND-IN: the noisy depth image (H, W) in m, or None when not asked for (row M945)
    robot_mask: object = None          # PERCEPTION STAND-IN (sensor side, Step 2e-2): (H, W) bool, True where the robot's own body is seen; None unless want_depth
    look: object = None                # the name of the fusion object this frame is a LOOK at (row M960), or None for a normal frame
    oracle_beaker_pos: object = None   # ORACLE (sighting log only, when oracle_diag is on): the true beaker base position (3,), or None
    oracle_occlusion: object = None    # ORACLE (sighting log only, when oracle_diag is on): sighting_diag.truth_occlusion dict, or None
    objects: object = None             # PERCEPTION STAND-IN (row M1039): the list of ObjectBox, one per visible object; None in a stub frame that gives only boxes (the detector then reads boxes)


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
    """PERCEPTION STAND-IN. Renders the eagle camera's images and reads the stand-in recognizer's boxes from them. Built once per model (make_camera_frames).

    Attributes:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): The live state (rendered and read through the doors; never the object poses directly).
        camera (str): The camera's name ("eagle_cam").
    """

    def __init__(self, model, data, object_bodies, camera="eagle_cam", depth_seed=0, depth_noise=None):
        """Builds the renderer and the geom map.

        Args:
            model (mujoco.MjModel): The compiled model.
            data (mujoco.MjData): The live state.
            object_bodies (dict): {label: body name} of the objects the detector reports (for example {"beaker": "task_beaker"}). A label may have several bodies (a tuple or list of names):
                each body is one object of that kind, reported on its own (row M1039).
            camera (str): The camera. Defaults to "eagle_cam".
            depth_seed (int): The seed of the depth noise (row M945). Defaults to 0.
            depth_noise (callable or None): the noise model hook for depth: depth image (m) -> noisy depth image. None (default) uses
                depth_locator.add_depth_noise with this camera's seeded generator.
        """
        self.model, self.data, self.camera = model, data, camera
        self._depth_renderer = None                                       # made on the first frame that asks for depth (row M945)
        self.oracle_diag = False                                          # logging only: True when the sighting log is on (adds the oracle fields to each frame)
        self._oracle_depth_renderer = None                                # logging only: clean depth renderer for the oracle occlusion, made on first use
        self._oracle_seg_renderer = None                                  # logging only: segmentation renderer without anti-aliasing for the oracle occlusion, made on first use
        self._geom_names = None                                           # logging only: {geom id: name} for all geoms, built on first use
        self._depth_rng = np.random.default_rng([int(depth_seed), zlib.crc32(b"depth")])
        self.depth_noise = depth_noise if depth_noise is not None else (lambda d: add_depth_noise(d, self._depth_rng))
        # row M1055 (David, Dec 25): a frame whose depth is wanted only by an object other than the beaker draws its noise from its own stream, so the beaker's depth
        # noise (the stream above) is the same as when no other object needs depth. Same noise model, seeded like the first with its own label.
        self._kinds_depth_rng = np.random.default_rng([int(depth_seed), zlib.crc32(b"depth_kinds")])
        self._depth_noise_is_default = depth_noise is None
        spec = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == camera)
        self.width, self.height = (int(v) for v in spec["resolution"])
        self.fovy_deg = float(spec["fovy"])
        self.cam_id = model.camera(camera).id
        pan, tilt, _, _ = head.head_ids(model)
        self.pan_adr, self.tilt_adr = int(model.jnt_qposadr[pan]), int(model.jnt_qposadr[tilt])
        self.geom_to_object = {}                                          # geom id -> label
        self.geom_to_instance = {}                                        # geom id -> (label, body name): one object per body (row M1039)
        for label, bodies in object_bodies.items():
            for body in ([bodies] if isinstance(bodies, str) else list(bodies)):
                b = model.body(body).id
                for g in range(model.ngeom):
                    if int(model.geom_bodyid[g]) == b:
                        self.geom_to_object[g] = label
                        self.geom_to_instance[g] = (label, body)
        self.occupied = _occupied_geoms(model)
        robot_ids = set(robot_body_ids(model))
        self._robot_geoms = np.array([int(np.asarray(model.geom_bodyid)[g]) in robot_ids for g in range(model.ngeom)], dtype=bool)
        # Row M1041 (David, Dec 24): the segmentation render is made with anti-aliasing OFF (offsamples 0), as the oracle's segmentation render is. With it on, the blended
        # edge colours between two neighbouring objects can decode to a geom id outside the renderer's table (IndexError), and they put stray ids into the boxes' pixel counts. The
        # model's own setting is put back right after the renderer is made (a renderer reads it when it is created), so no other render (depth, colour, video) changes.
        saved = int(model.vis.quality.offsamples)
        model.vis.quality.offsamples = 0
        try:
            self._renderer = mujoco.Renderer(model, self.height, self.width)
        finally:
            model.vis.quality.offsamples = saved
        self._renderer.enable_segmentation_rendering()
        self._kin, self._kin_world = None, None
        self._last = None                                  # (sim time, believed camera position) of the last frame

    def _kinematics(self, world):
        """The robot's scratch kinematics for this world's base pose (made again if the world object changes)."""
        if self._kin is None or self._kin_world is not world:
            self._kin, self._kin_world = SensedKinematics(self.model, world), world
        return self._kin

    def _believed_camera(self, world, readings=None):
        """The camera pose the robot believes: the world model's base pose, the sensed joints and the head's encoder readings, through the robot model.
        readings (pan, tilt) in rad: the head's readings to use instead of the encoders (a look at an aim, row M963); None reads the encoders."""
        kin = self._kinematics(world)
        sensed = {int(a): float(v) for a, v in zip(kin.robot_qadr, rs.joint_angles(self.data, kin.robot_qadr))}
        if readings is None:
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

    def _depth(self, posed, stream=None):
        """PERCEPTION STAND-IN (sensor side, row M945): the planar depth image (m) at the true head pose, with the depth noise model added.
        The depth renderer is a second renderer, made here on the first call only (a frame without want_depth never makes it)."""
        if self._depth_renderer is None:
            self._depth_renderer = mujoco.Renderer(self.model, self.height, self.width)
            self._depth_renderer.enable_depth_rendering()
        self._depth_renderer.update_scene(posed, camera=self.camera)
        clean = np.array(self._depth_renderer.render(), dtype=float)
        if stream == "kinds" and self._depth_noise_is_default:
            return add_depth_noise(clean, self._kinds_depth_rng)      # row M1055: depth wanted only by another kind: its own noise stream
        return self.depth_noise(clean)

    def _oracle_fields(self, posed, seg, true_pos, true_R):
        """ORACLE (sighting log only; called only when oracle_diag is on): the true beaker base position and the true occlusion of the beaker's
        outline. The depth is rendered CLEAN with a separate renderer: the noisy depth and its random stream are not touched."""
        from src.perception import sighting_diag
        from src.perception.locator import known_height, known_radius

        ob = oracle.beaker_position(self.model, self.data)
        if self._oracle_depth_renderer is None:
            self._oracle_depth_renderer = mujoco.Renderer(self.model, self.height, self.width)
            self._oracle_depth_renderer.enable_depth_rendering()
        self._oracle_depth_renderer.update_scene(posed, camera=self.camera)
        clean_depth = np.array(self._oracle_depth_renderer.render(), dtype=float)
        if self._oracle_seg_renderer is None:
            # the oracle's own segmentation renderer, made with anti-aliasing off (offsamples 0) and the model's setting put back afterwards:
            # the main renderer blends geom ids on the beaker's edge, which put stray ids into the truth occlusion counts
            saved = int(self.model.vis.quality.offsamples)
            self.model.vis.quality.offsamples = 0
            try:
                self._oracle_seg_renderer = mujoco.Renderer(self.model, self.height, self.width)
            finally:
                self.model.vis.quality.offsamples = saved
            self._oracle_seg_renderer.enable_segmentation_rendering()
        self._oracle_seg_renderer.update_scene(posed, camera=self.camera)
        raw = self._oracle_seg_renderer.render()
        seg_noaa = np.where(raw[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM), raw[:, :, 0], -1)
        if self._geom_names is None:
            self._geom_names = {g: mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(self.model.ngeom)}
        beaker_geoms = {g for g, label in self.geom_to_object.items() if label == BEAKER_ID}
        support_geoms = {self.model.geom("bench_top").id}
        try:
            occ = sighting_diag.truth_occlusion(seg_noaa, clean_depth, beaker_geoms, support_geoms, self._geom_names, ob, true_pos, true_R,
                                                self.fovy_deg, self.width, self.height, known_height(BEAKER_ID), known_radius(BEAKER_ID))
        except Exception:
            occ = None
        return ob, occ

    def capture(self, world, t, want_depth=False, readings=None, depth_stream=None):
        """Captures one frame at sim time t: the boxes of the detected objects, the believed camera pose and speed, and the spot test.

        Args:
            world (WorldModel): Gives the believed base pose (world.base_pose()).
            t (float): The simulator's time, s.
            want_depth (bool): True to also render the depth image (CameraFrame.depth, row M945) and the robot's own-body mask (robot_mask,
                Step 2e-2). Default False: no depth is rendered and the frame is the same as before the depth option existed.
            readings (array-like or None): (pan, tilt) in rad: the head is put at these readings for this frame (a look at an aim, row M963; the
                live neck does not move: the same scratch-copy stand-in as src/depth_camera.py). None (default) uses the encoders, as before.
            depth_stream (str or None): "kinds" draws the depth noise from the second stream (row M1055: depth wanted only by an object other than the beaker);
                None (default) uses the beaker's stream, as before.

        Returns:
            CameraFrame: The frame.
        """
        pos, R = self._believed_camera(world, readings)
        posed = head.posed_data(self.model, self.data, readings)      # the scratch copy at the true head pose: used at once for the render and the ORACLE pose
        seg = self._segmentation(posed)
        true_pos, true_R = oracle.camera_pose(self.model, posed, self.camera)    # ORACLE: the log's truth columns only
        objects = objects_from_segmentation(seg, self.geom_to_instance)       # one entry per visible object (row M1039)
        boxes = {}
        for ob in objects:                                                    # the older dict form: per label, the object with the most pixels
            if ob.label not in boxes or ob.px > boxes[ob.label][4]:
                boxes[ob.label] = (*ob.box, ob.px)
        depth = self._depth(posed, depth_stream) if want_depth else None
        robot_mask = ((seg >= 0) & self._robot_geoms[np.clip(seg, 0, None)]) if want_depth else None      # sensor stand-in: the robot's own body in view
        oracle_ob, oracle_occ = self._oracle_fields(posed, seg, true_pos, true_R) if self.oracle_diag else (None, None)   # logging only (sighting log)
        speed = 0.0
        if self._last is not None and t > self._last[0]:
            speed = float(np.linalg.norm(pos - self._last[1]) / (t - self._last[0]))
        self._last = (float(t), pos.copy())
        occupied, fovy, w, h = self.occupied, self.fovy_deg, self.width, self.height
        spot = lambda p: _spot_visible(p, pos, R, seg, occupied, fovy, w, h)  # noqa: E731 (closes over this frame)
        return CameraFrame(float(t), pos, R, fovy, w, h, speed, boxes, spot, true_pos, true_R, depth, robot_mask, None, oracle_ob, oracle_occ, objects)


def make_camera_frames(model, data, object_bodies, camera="eagle_cam", depth_seed=0):
    """The CameraFrames of this model and data (made once and kept; see _CACHE). depth_seed seeds the depth noise (row M945)."""
    key = (id(model), id(data), camera, int(depth_seed))
    if key not in _CACHE:
        _CACHE[key] = (model, data, CameraFrames(model, data, object_bodies, camera, depth_seed))
    return _CACHE[key][2]
