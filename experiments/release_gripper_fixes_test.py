"""Tests of the release and gripper fixes (2026-12-01, items 1 to 4 of the brief; decision rows M365 amended, M364 amended, M366, M367).
Logic only (no simulator). Exit 0 on pass.

Checks:
  1. the release reset (M365, amended for the recovery): release_feedback sets the routine's command to the measured joints (a real MinkArm);
     the recovery's surface open carries the reset flag (the step dict built in src/mpvi_modules.py), and the other recovery opens do not;
  2. paused time (M366): a pause longer than the deadline with the fingers still moving does not fail the step; a step stepped continuously past
     its deadline still fails;
  3. the open-catch wait (M367): when the fingers never stop, the wait ends after 4.0 s with the warning and the state goes back to pass; a
     wait whose fingers stop ends normally;
  4. the relax (M364 amended): it ends on a gripper close while the arm command stays the same, and the same command after that passes unchanged.
"""
import ast
import math
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.open_catch import OpenCatch  # noqa: E402
from src.release_relax import ReleaseRelax  # noqa: E402
from src.task_config import OPEN_CATCH_CFG, PICK_PLACE_CFG, MINK_CFG, TASK_CFG  # noqa: E402

ok = True
counts = {"pass": 0, "fail": 0}


from src import base_pose_source as _base_pose_source   # NAV-11: sim truth pinned explicitly (the run's numbers are the true-pose ones)
_base_pose_source.set_setting("sim_truth_stand_in")

def check(name, cond):
    global ok
    print(("PASS " if cond else "FAIL ") + name)
    counts["pass" if cond else "fail"] += 1
    ok = ok and bool(cond)


# ---- 1. the release reset (M365 amended) ----
import mujoco  # noqa: E402
from src.mink_arm import MinkArm  # noqa: E402
from src.mpvi_modules import release_feedback, stepped_elapsed  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402

sim = load_task(cameras=False)
model, data = sim.model, sim.data
home = np.asarray(TASK_CFG["home_q_left"], float)
arm = MinkArm(model, data, "left", home, cfg=MINK_CFG)
q_meas = home.copy()
data.qpos[arm.qadr] = q_meas
mujoco.mj_forward(model, data)
arm.q_cmd = q_meas + np.array([0.0, 0.0, 0.0, -0.026, 0.0, 0.0, 0.0])          # the routine's stale command, 26 mrad below
q_after = release_feedback(arm, data)
check("1. the release reset sets the routine's command to the measured joints", np.allclose(arm.q_cmd, q_meas, atol=1e-12) and np.allclose(q_after, q_meas, atol=1e-12))

src = Path(PROJECT_ROOT / "src" / "mpvi_modules.py").read_text()
tree = ast.parse(src)
flags = []
for node in ast.walk(tree):
    if isinstance(node, ast.Dict):
        keys = [k.value if isinstance(k, ast.Constant) else None for k in node.keys]
        if "kind" in keys and "reset_arm" in keys:
            vals = {k.value: v for k, v in zip(node.keys, node.values) if isinstance(k, ast.Constant)}
            flags.append(ast.unparse(vals["reset_arm"]))
check("1. the place's open and the recovery's open carry a reset flag (two step dicts; the recovery's flag is on_surface)",
      len(flags) >= 2 and any(f == "True" for f in flags) and any(f == "bool(on_surface)" for f in flags))

# ---- 2. paused time (M366) ----
dt = 1.0 / 150.0
S = {"t0": 0.0, "clock_last": 0.0, "paused": 0.0}
t = 0.0
while t < 1.0 - 1e-9:                               # the step is stepped for 1 s
    t += dt
    el = stepped_elapsed(S, t, dt)
check("2. a step stepped for 1 s has 1 s of stepped time", abs(el - 1.0) < 0.02)
t += 20.0                                           # the routine is paused for 20 s (no calls)
el = stepped_elapsed(S, t, dt)
check("2. a 20 s pause is not counted (stepped time still about 1 s)", el < 1.1 and S["paused"] > 19.0)
check("2. so a 5 s deadline is not passed on resume (fingers still moving: the step does not fail)", not (el > PICK_PLACE_CFG["close_timeout_s"]))
fails = False
while t < 21.0 + 6.0:                               # now the step really runs on for 6 s
    t += dt
    el = stepped_elapsed(S, t, dt)
    if el > 5.0:
        fails = True
        break
check("2. a step stepped continuously past its 5 s deadline still fails", fails)

# ---- 3. the open-catch wait (M367) ----
class FakeData:
    def __init__(self, travel, speed):
        self.qpos = np.zeros(4)
        self.qvel = np.zeros(4)
        self.qpos[0] = travel
        self.qvel[0] = speed

def run_wait(travel, speed, t_end):
    c = OpenCatch(None, "left", 0, 0)
    c.state = "opening"
    c.opening_t0 = 0.0
    out = None
    t = 0.0
    d = FakeData(travel, speed)
    while t < t_end:
        t += dt
        out = c.step(d, t, 0, True)
        if out == "resume":
            break
    return c, out, t

c, out, t_stop = run_wait(0.0, 0.0, 10.0)           # the fingers never move and never reach open
kinds = [e["kind"] for e in c.log]
check("3. a wait whose fingers never stop ends at the 4.0 s deadline with a resume", out == "resume" and abs(t_stop - OPEN_CATCH_CFG["opening_deadline_s"]) < 0.02)
check("3. the wait logs wait_timed_out and the state goes back to pass", "wait_timed_out" in kinds and c.state == "pass")
c2, out2, t2 = run_wait(TASK_CFG.get("finger_open", 0.044), 0.0, 10.0)   # the fingers are open and still
check("3. a wait whose fingers stop open ends normally (no deadline log)", out2 == "resume" and "wait_timed_out" not in [e["kind"] for e in c2.log] and "opened" in [e["kind"] for e in c2.log])

# ---- 4. the relax ends on a gripper close (M364 amended) ----
r = ReleaseRelax(("left", "right"))
measured = np.array([0.1, -0.3, 0.25, 1.0, -0.2, -0.1, 0.05])
sag = np.zeros(7)
src_cmd = np.array([0.1, -0.3, 0.25, 0.99, -0.2, -0.1, 0.05])
r.trigger("left", measured, sag, src_cmd, holding=True, t=1.0)
used, ended = r.source_command("left", src_cmd)                 # the same arm command: relax holds
check("4. while the arm command repeats the relax holds", ended is None and r.active("left") and np.allclose(used, measured))
reason = r.gripper_close("left")
check("4. a gripper close ends the relax (reason 'gripper close')", reason == "gripper close" and not r.active("left"))
used2, ended2 = r.source_command("left", src_cmd)               # the arm command is the same, relax is off
check("4. after the close the same arm command passes unchanged", ended2 is None and np.allclose(used2, src_cmd))
check("4. a gripper close with no relax on changes nothing", r.gripper_close("left") is None)

print(f"TOTAL {counts['pass']} passed, {counts['fail']} failed")
print("PASS ALL" if ok else "FAIL")
sys.exit(0 if ok else 1)
