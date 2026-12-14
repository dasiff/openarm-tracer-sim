"""STAND-IN (simulator only): the robot's eagle camera depth render for the depth check (NAV-70 to NAV-73; src/depth_check.py).

On the robot this would be the camera's own depth frame. Here the simulator renders the camera at the commanded neck angles. The render uses
the TRUE state of the simulation (the camera really is where the robot is), which is the sensor; the robot code (src/depth_check.py) gets only the
returned depth and its own-body mask. The own-body mask comes from the scene's segmentation render (which geom each pixel shows): on the robot
the same mask would come from the robot's own kinematics, so it is a stand-in, labelled as such.

The head is set on a scratch copy of the state (head.posed_data), so the live state is never changed by a measurement.
"""

import mujoco
import numpy as np

from src import head, robot_specs
from src.depth_check import sample_grid
from src.localization_map import robot_body_ids

GEOM_KIND = int(mujoco.mjtObj.mjOBJ_GEOM)


class SimDepthCamera:
    """measure(pan_rad, tilt_rad) -> (depth, self_mask) on the sampled grid (src/depth_check.sample_grid). Depth is planar (m), NaN where no
    surface is seen."""

    def __init__(self, model, data, stride):
        lens = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == "eagle_cam")
        self.width, self.height = (int(v) for v in lens["resolution"])
        self.model, self.data, self.stride = model, data, int(stride)
        self.depth_r = mujoco.Renderer(model, self.height, self.width)
        self.depth_r.enable_depth_rendering()
        self.seg_r = mujoco.Renderer(model, self.height, self.width)
        self.seg_r.enable_segmentation_rendering()
        self.robot_geoms = np.array([g for g in range(model.ngeom) if int(model.geom_bodyid[g]) in set(robot_body_ids(model))], dtype=int)
        self.renders = 0

    def measure(self, pan_rad, tilt_rad):
        """Renders the eagle camera at the neck angles (rad, joint convention for tilt) and returns the depth and the robot's own-body mask."""
        posed = head.posed_data(self.model, self.data, readings=(float(pan_rad), float(tilt_rad)))
        self.depth_r.update_scene(posed, camera="eagle_cam")
        depth = np.array(self.depth_r.render(), dtype=float)
        self.seg_r.update_scene(posed, camera="eagle_cam")
        seg = self.seg_r.render()
        geom = np.where(seg[:, :, 1] == GEOM_KIND, seg[:, :, 0], -1)
        self_mask = np.isin(geom, self.robot_geoms) & (geom >= 0)
        self.renders += 1
        return sample_grid(depth, self.stride), sample_grid(self_mask, self.stride)
