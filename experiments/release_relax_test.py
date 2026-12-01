"""Test of the relax-at-release rule (src/release_relax.py, M364, David 2026-12-01). Exit 0 on pass. Logic only (no simulator).

Checks:
  1. no trigger when the hand is not holding (the gripper is empty): nothing starts;
  2. trigger while holding: the relaxed target is the measured angles minus the sag offset, so the command after the sag offset equals the measured angles;
  3. the relax holds while the source repeats its command (a repeat within 1e-9 rad, the same tolerance as the safety filter);
  4. the relax ends on the first different command, and that command passes unchanged;
  5. after the end, commands pass unchanged; a source that never sent a command ends the relax on its first command;
  6. the two hands are independent;
  7. the switch (RELEASE_RELAX_CFG["enabled"]) is on by default.
"""
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src.release_relax import TOL_RAD, ReleaseRelax  # noqa: E402
from src.task_config import RELEASE_RELAX_CFG  # noqa: E402

ok = True


def check(name, cond):
    global ok
    print(("PASS " if cond else "FAIL ") + name)
    ok = ok and bool(cond)


measured = np.array([0.10, -0.30, 0.25, 1.00, -0.20, -0.10, 0.05])
sag = np.array([0.001, -0.0005, 0.0, 0.002, 0.0, 0.0, 0.0])
source = np.array([0.10, -0.30, 0.25, 0.99, -0.20, -0.10, 0.05])      # the creep-end command, 0.01 rad below the measured elbow

# 1. not holding: no trigger
r = ReleaseRelax(("left", "right"))
out = r.trigger("left", measured, sag, source, holding=False, t=1.0)
check("1. no trigger when the hand is not holding", out is None and not r.active("left"))

# 2. trigger while holding: command after the sag offset equals the measured angles
r = ReleaseRelax(("left", "right"))
q = r.trigger("left", measured, sag, source, holding=True, t=1.0)
check("2. relaxed target = measured minus the sag offset", q is not None and np.allclose(q, measured - sag, atol=1e-12))
check("2. the command after the sag offset equals the measured angles", np.allclose(q + sag, measured, atol=1e-12))
check("2. relax is on after the trigger", r.active("left") and not r.active("right"))

# 3. the relax holds while the source repeats its command
rep1, end1 = r.source_command("left", source.copy())
rep2, end2 = r.source_command("left", source + 0.5 * TOL_RAD)          # within the tolerance: still the same command
check("3. a repeat of the trigger command keeps the relaxed target", end1 is None and np.allclose(rep1, q) and end2 is None and np.allclose(rep2, q))
check("3. the relax stays on while the command repeats", r.active("left"))

# 4. the first different command ends the relax and passes unchanged
different = source + np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.02, 0.0])   # the lift: a new target
used, ended = r.source_command("left", different)
check("4. a different command ends the relax", ended == "different command" and not r.active("left"))
check("4. the different command passes unchanged", np.allclose(used, different, atol=1e-12))

# 5. after the end, commands pass unchanged
used2, ended2 = r.source_command("left", source)
check("5. after the end, a command passes unchanged (no relax)", ended2 is None and np.allclose(used2, source, atol=1e-12))

r = ReleaseRelax(("left", "right"))
r.trigger("left", measured, sag, None, holding=True, t=1.0)           # the source never sent a command
used3, ended3 = r.source_command("left", source)
check("5. with no source command on record, the first command ends the relax", ended3 == "different command" and not r.active("left") and np.allclose(used3, source))

# 5b. a difference just above the tolerance is a different command
r = ReleaseRelax(("left", "right"))
r.trigger("left", measured, sag, source, holding=True, t=1.0)
bump = source.copy()
bump[3] += 2.0 * TOL_RAD
used4, ended4 = r.source_command("left", bump)
check("5b. a difference above 1e-9 rad ends the relax", ended4 == "different command" and not r.active("left"))

# 6. the two hands are independent
r = ReleaseRelax(("left", "right"))
r.trigger("left", measured, sag, source, holding=True, t=1.0)
used5, ended5 = r.source_command("right", source)
check("6. a command for the other hand does not end the left relax", ended5 is None and r.active("left") and np.allclose(used5, source))

# 7. the switch is on by default
check("7. RELEASE_RELAX_CFG enabled by default", RELEASE_RELAX_CFG["enabled"] is True)

print("PASS ALL" if ok else "FAIL")
sys.exit(0 if ok else 1)
