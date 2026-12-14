"""
Runs experiments/nav_pipeline_follow_test.py (the 14 checks) with the route planner chosen on the command line, so the heading and the 2-D planner are compared on the same
test file, the same stance and the same seeds. Nothing in the test changes: only NAV_CFG["planner"] is set for this process (the default in src/task_config.py is not changed here;
the manager makes the planner default after 14 of 14 with the heading planner, item 3c).

    MUJOCO_GL=egl python experiments/route_shape_planner_run.py --planner heading --keep DIR
    MUJOCO_GL=egl python experiments/route_shape_planner_run.py --planner 2d --keep DIR

--keep DIR keeps the episode log and the recording of the run (the test's own option). Run it through experiments/run_capped.sh at CAP_GB=6, alone.
Exit code: the test's (0 = all checks passed).
"""

import argparse
import json
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import nav_pipeline_follow_test as F  # noqa: E402  (sets the sim-truth base pose at import, as the test does)
import mpvi_pipeline_test as T  # noqa: E402
from src import stance_failure_log as sfl  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", required=True, choices=["heading", "2d"])
    ap.add_argument("--keep", required=True)
    args = ap.parse_args()
    print("planner for this run:", args.planner, flush=True)
    print("run header (M281, generator state at the start of this run):", json.dumps(sfl.jsonable(sfl.run_header(11))), flush=True)
    planner_before, follow_before = NAV_CFG["planner"], NAV_CFG["follow"]
    NAV_CFG["planner"] = args.planner
    NAV_CFG["follow"] = True
    try:
        T.main(argparse.Namespace(keep=args.keep))
    finally:
        NAV_CFG["planner"], NAV_CFG["follow"] = planner_before, follow_before
    print(f"\n{sum(T.results)}/{len(T.results)} checks passed (follow on, planner {args.planner})")
    sys.exit(0 if all(T.results) else 1)
