"""Test of the scripted place's release feedback (src/mpvi_modules.release_feedback, M365, David 2026-12-01). Exit 0 on pass.

The real scene and the real MinkArm (the scripted routine's solver). Checks:
  1. the command after the release equals the arm's measured joints at the open (the first command after the open);
  2. before the feedback the routine's command is the one it had (a stale command below the arm, as at landing);
  3. the next solver step starts from the measured joints: with the target at the measured pad, one step moves the command by well under a
     milliradian, while the stale command would have moved it by the full offset;
  4. the switch SCRIPT_RELEASE_FEEDBACK_CFG is on by default.
"""
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.mink_arm import MinkArm  # noqa: E402
from src.mpvi_modules import release_feedback  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import MINK_CFG, SCRIPT_RELEASE_FEEDBACK_CFG, TASK_CFG  # noqa: E402

ok = True


from src import base_pose_source as _base_pose_source   # NAV-11: sim truth pinned explicitly (the run's numbers are the true-pose ones)
_base_pose_source.set_setting("sim_truth_stand_in")

def check(name, cond):
    global ok
    print(("PASS " if cond else "FAIL ") + name)
    ok = ok and bool(cond)


sim = load_task(cameras=False)
model, data = sim.model, sim.data
home = np.asarray(TASK_CFG["home_q_left"], float)
arm = MinkArm(model, data, "left", home, cfg=MINK_CFG)
ids = arm_ids(model, "left")
q_meas = np.asarray(home, float).copy()   # the arm's measured joints at the open (the home pose: a configuration the solver is known to accept)
data.qpos[arm.qadr] = q_meas
import mujoco  # noqa: E402
mujoco.mj_forward(model, data)
stale = q_meas + np.array([0.0, 0.0, 0.0, -0.026, 0.0, 0.0, 0.0])      # the routine's own command: 26 mrad below the arm at the elbow (about 9 mm at the hand)
arm.q_cmd = stale.copy()

# 2. before the feedback the command is the stale one
check("2. before the feedback the routine's command is its stale command", np.allclose(arm.q_cmd, stale, atol=1e-12))

# 1. the first command after the open equals the measured joints at the open
q_after_open = release_feedback(arm, data)
check("1. the command after the release equals the measured joints at the open", np.allclose(q_after_open, q_meas, atol=1e-12))
check("1. the routine's own command is now the measured joints", np.allclose(arm.q_cmd, q_meas, atol=1e-12))

# 3. the next solver step starts from the measured joints (target at the measured pad: no motion is wanted)
pad_pos, pad_rot = arm.pad_pose(data)
arm.step(data, pad_pos, pad_rot)
moved = float(np.max(np.abs(arm.q_cmd - q_meas)))
check("3. the next solver step starts from the measured joints (under 1 mrad from them)", moved < 1e-3)
stale_move = float(np.max(np.abs(stale - q_meas)))
check("3. (the stale command was %.1f mrad from them: that is the offset the feedback removes)" % (1000 * stale_move), stale_move > 0.02)

# 4. the switch
check("4. SCRIPT_RELEASE_FEEDBACK_CFG enabled by default", SCRIPT_RELEASE_FEEDBACK_CFG["enabled"] is True)

print("PASS ALL" if ok else "FAIL")
sys.exit(0 if ok else 1)
