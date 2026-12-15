"""The one place that loads a scene file and adds the robot's parts to it, in a fixed order (Dec 14 run, item 5a).

build_spec() is used by src/simulator.RobotSimulator (the pipeline's scene and every scene built from it, through load_task) and by the two
experiments that load the robot for their own purposes with their own subset of parts (experiments/arm_hold_drive_test.py, experiments/branch_jump_demo.py).
The order is the one RobotSimulator has always used: arm and finger actuators, base contacts, battery, pedestal lift, the eagle camera's body (head),
cameras, face, then the caller's own hooks. The order decides the body, geom and actuator order of the compiled model, so it is not changed here
(experiments/scene_builder_same_test.py checks the compiled models against the reference made before this module existed).

build_spec() returns the specification, not compiled: the caller adds its own parts, compiles and sets up the data. The safety filter's robot-only
loader (src/safety_filter/robot_model.py) is not on this path: its package may import only the robot helpers (experiments/safety_filter_structure_test.py).
"""

from pathlib import Path

import mujoco

from src import robot_specs
from src.arm_actuators import add_arm_actuators
from src.base_contacts import add_base_contacts
from src.battery import add_battery
from src.cameras import add_cameras
from src.face import add_face, is_enabled
from src.head import add_head
from src.pedestal import add_pedestal_lift


def build_spec(scene_path, *, arm_actuators=True, base_contacts=True, battery=True, pedestal_lift=None, head=True, cameras=None, face=None,
               spec_hooks=None):
    """Loads a scene (or the robot description) and adds the robot's parts, in the fixed order. Not compiled.

    Args:
        scene_path (str or pathlib.Path): The MuJoCo XML file to load. Resolved to an absolute path first (MjSpec mesh loading fails on relative paths).
        arm_actuators (bool): Adds the arm and finger position actuators (src/arm_actuators.py). Defaults to True.
        base_contacts (bool): Adds the base contact sensors (src/base_contacts.py, robot_specs.BASE_CONTACT_SPECS). Defaults to True.
        battery (bool or dict or None): True adds the battery pack with robot_specs.BATTERY_SPECS; a dict gives its specifications; None or False adds
            no battery. Defaults to True.
        pedestal_lift (dict or None): robot_specs.PEDESTAL_SPECS adds the placeholder pedestal lift (src/pedestal.py). None adds no pedestal. Defaults to None.
        head (bool): Adds the eagle camera's body on the torso, with the neck (src/head.py, robot_specs HEAD_CFG). Defaults to True.
        cameras (list of dict or None): Camera specifications (robot_specs.CAMERA_SPECS), added with src/cameras.py. None adds no cameras. Defaults to None.
        face (bool or None): Adds the visual-only face on the eagle camera's body (src/face.py). None follows face.is_enabled(). Defaults to None.
        spec_hooks (list of callable or None): Functions hook(spec), run last, after everything above (the scene's own parts, e.g. the beaker). Defaults to None.

    Returns:
        mujoco.MjSpec: The specification, with the parts added and the hooks run; not compiled.
    """
    spec = mujoco.MjSpec.from_file(str(Path(scene_path).resolve()))
    if arm_actuators:
        add_arm_actuators(spec)
    if base_contacts:
        add_base_contacts(spec, robot_specs.BASE_CONTACT_SPECS)
    if battery:
        add_battery(spec, robot_specs.BATTERY_SPECS if battery is True else battery)
    if pedestal_lift:
        add_pedestal_lift(spec, pedestal_lift)
    if head:
        add_head(spec)                                        # the bracket, the pan and tilt links and the camera's body on the tilt link (src/head.py, HEAD_CFG)
    if cameras:
        add_cameras(spec, cameras)
    if is_enabled() if face is None else face:
        add_face(spec)
    for hook in spec_hooks or []:
        hook(spec)
    return spec
