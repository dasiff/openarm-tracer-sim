"""STAND-IN (simulator only): the robot's eagle camera depth render for the depth check (NAV-70 to NAV-73; src/depth_check.py).

The class now lives in src/depth_camera.py (NAV-75, 2026-12-14) so the live pipeline can build it; this module keeps the old import path for
the study experiments (experiments/self_orientation_check.py, experiments/camera_confirm_calibration.py).
"""

from src.depth_camera import SimDepthCamera  # noqa: F401  (re-exported for the experiments)
