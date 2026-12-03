"""Each landing cue lands the beaker on its own (David, 2026-11-30; M360).

The place's DOWN ends at landing, declared by either of two cues: the load cue (the live held load has dropped to 30% of the weighed load)
or the blocked cue (the measured hand has stopped while the commanded hand is 3 mm below it, during the creep). This test runs the default
layout and the forced failing stance (pedestal 0.0775) twice each, once with only the blocked cue (the load cue is disabled, for this test
only) and once with only the load cue (the blocked cue is disabled). Each run must: succeed, land by the cue it was left with (its log's
"first cue"), and end with the beaker upright (tilt under 3 degrees), resting on the hotplate top (within 5 mm of the plate height) and
within 15 mm of the hotplate centre.

    MUJOCO_GL=egl python experiments/landing_cue_test.py

Runs experiments/drop_trace.py four times (each in its own temporary folder). Exit code 0 when all four pass. The production cue settings are
not changed by this test: the switches exist only as drop_trace options.
"""

import csv
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

from src.task_config import TASK_CFG  # noqa: E402

PLATE_TOP_M = 1.028            # the hotplate's top face at rest (the layout's plate height, from the trace: beaker z 1.0279 when landed)
FORCED = ["--layout", "moved", "--force-stance", "0.9738250442598457", "1.078537389040925", "-2.3152417899411613", "0.07753746406062677"]
DEFAULT = ["--layout", "default", "--sampler-seed", "4071112586"]


def run_case(name, args, cue_flag, expect):
    out = Path(tempfile.mkdtemp(prefix=f"landing_cue_{name}_"))
    cmd = [sys.executable, str(PROJECT_ROOT / "experiments" / "drop_trace.py"), *args, "--fullcheck-seed", "1", cue_flag, "--out", str(out),
           "--safety-filter", "off"]   # component test; the filter is tested by its own tests and the full pipeline runs
    log = subprocess.run(cmd, capture_output=True, text=True, cwd=str(PROJECT_ROOT))
    text = log.stdout + log.stderr
    m = re.search(r"OUTCOME (\S+)", text)
    outcome = m.group(1) if m else "NO OUTCOME"
    cue = re.search(r"first cue: (\w+)", text)
    cue = cue.group(1) if cue else None
    landed = re.search(r"LANDED at t=([\d.]+)", text)
    rows = list(csv.DictReader(open(out / "trace.csv"))) if (out / "trace.csv").exists() else []
    last = rows[-1] if rows else None
    ok = outcome == "SUCCESS" and cue == expect and landed is not None
    tilt = bx = by = bz = None
    if last:
        tilt, bx, by, bz = (float(last["beaker_tilt_deg"]), float(last["beaker_x"]), float(last["beaker_y"]), float(last["beaker_z"]))
        layout = args[args.index("--layout") + 1]
        hx, hy = TASK_CFG["hotplate_xy"]
        if layout == "moved":
            hx = hx + TASK_CFG["moved_shift_x_m"]
        dist = ((bx - hx) ** 2 + (by - hy) ** 2) ** 0.5
        upright = tilt < 3.0
        on_plate = abs(bz - PLATE_TOP_M) < 0.005
        centred = dist < 0.015
        ok = ok and upright and on_plate and centred
    else:
        dist = upright = on_plate = centred = None
    print(f"{name}: cue {expect} alone -> outcome {outcome}, first cue {cue}, landed {landed.group(1) if landed else None} s, "
          f"tilt {tilt}, beaker z {bz}, centre distance {None if dist is None else round(1000 * dist, 1)} mm -> {'PASS' if ok else 'FAIL'}")
    if not ok:
        print("  log tail:", text[-600:].replace("\n", " | "))
    return ok


def main():
    results = []
    results.append(run_case("default, blocked cue only", DEFAULT, "--only-blocked-cue", "blocked"))
    results.append(run_case("default, load cue only", DEFAULT, "--only-load-cue", "load"))
    results.append(run_case("forced failing, blocked cue only", FORCED, "--only-blocked-cue", "blocked"))
    results.append(run_case("forced failing, load cue only", FORCED, "--only-load-cue", "load"))
    print(f"\n{sum(results)}/{len(results)} cases passed")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
