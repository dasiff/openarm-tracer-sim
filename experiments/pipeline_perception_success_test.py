"""
One whole pick and place with the camera on (the perception stand-in chain), seed 1, and the existing success check.

    source .venv/bin/activate
    MUJOCO_GL=egl python experiments/pipeline_perception_success_test.py

What it does: runs experiments/pipeline_pick_place_run.py --seed 1 --perception in its own process (stance search, drive, pick, place; the beaker, and
every other object the world model learns, from the stand-in perception chain), then reads the run's summary.json. It passes only if the run succeeds by the
existing success check: the run's own "outcome" is "SUCCESS" (the oracle check of src/task_beaker_hotplate.check_success: the beaker upright on the
hotplate and at rest, the gripper open), which is also the script's exit code. No threshold of its own: nothing is read from the place offset or any other
number.

Why it exists (David, Dec 27): the suite had no test that runs the whole plan with a perception source, so a change that breaks the place with the camera
on (the hotplate-camera branch, row M1067) left the suite unchanged. Run time about 20 to 30 minutes and about 4.3 GB peak on this VM (see the report): it is
on the 6 GB list of experiments/run_tests.sh.

Output folder: data/test_runs/pipeline_perception_success_test/ (git-ignored; overwritten by the next run). Exit 0 on pass.
"""

import json
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
SEED = 1
OUT = PROJECT_ROOT / "data" / "test_runs" / "pipeline_perception_success_test"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, str(PROJECT_ROOT / "experiments" / "pipeline_pick_place_run.py"), "--seed", str(SEED), "--out", str(OUT / f"seed{SEED}"), "--perception"]
    print("running:", " ".join(cmd), flush=True)
    t0 = time.time()
    code = subprocess.run(cmd, cwd=PROJECT_ROOT).returncode
    print(f"the run took {time.time() - t0:.0f} s, exit code {code}", flush=True)
    summary_path = OUT / f"seed{SEED}" / "summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    print("summary:", {k: summary.get(k) for k in ("seed", "outcome", "result", "result_reason", "place_offset_mm", "object_source")}, flush=True)
    checks = [
        ("the run finished and wrote its summary", bool(summary)),
        ("the run used the camera chain (object_source is perception)", summary.get("object_source") == "perception"),
        ("the run's success check says SUCCESS (outcome SUCCESS, exit code 0)", summary.get("outcome") == "SUCCESS" and code == 0),
    ]
    for name, ok in checks:
        print(("PASS  " if ok else "FAIL  ") + name)
    passed = sum(ok for _, ok in checks)
    print(f"{passed}/{len(checks)} checks passed")
    return passed == len(checks)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
