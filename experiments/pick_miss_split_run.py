"""Logging-only wrapper for the 3b pick-miss split (Dec 14 run, David's read-only check 1). Runs the branch's localizer pipeline test
(experiments/nav_pipeline_follow_localizer_test.py) unchanged and keeps three extra records, without changing src/ or the episode:

  * every localizer tick of every localizer runtime (the robot's OWN estimate of the base: x, y, heading, and its spreads), from LocalizerRuntime.rows
  * every world.object_pose("beaker") call the robot makes (the beaker estimate the pick is planned from), with the latest localizer time
  * the staging's goal stance (the test prints it; the arrival and handoff errors are in its summary)

Output: <keep>/localizer_rows.csv (runtime index, t, phase, x, y, h, sd_xy_m, sd_heading_rad, ...), <keep>/beaker_calls.csv (t, x, y, z).
The episode log and recording are written as the test writes them (<keep>/episode, <keep>/recording).

    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/pick_miss_split_run.py --keep <dir>
"""

import argparse
import csv
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

from src import localizer_runtime as LR  # noqa: E402
from src import world_model as WM  # noqa: E402

RUNTIMES = []
BEAKER_CALLS = []
LAST = {"t": float("nan")}

_orig_init = LR.LocalizerRuntime.__init__


def _init(self, *a, **k):
    _orig_init(self, *a, **k)
    RUNTIMES.append(self)


_orig_log = LR.LocalizerRuntime._log


def _log(self, tick, scanned):
    LAST["t"] = float(self.t)
    return _orig_log(self, tick, scanned)


_orig_op = WM.WorldModel.object_pose


def _object_pose(self, entry_id):
    out = _orig_op(self, entry_id)
    if entry_id == "beaker":
        p = out["position"]
        BEAKER_CALLS.append({"t": LAST["t"], "x": float(p[0]), "y": float(p[1]), "z": float(p[2])})
    return out


LR.LocalizerRuntime.__init__ = _init
LR.LocalizerRuntime._log = _log
WM.WorldModel.object_pose = _object_pose

import nav_pipeline_follow_localizer_test as N  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402


def _write(path, rows):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep", required=True)
    args = ap.parse_args()
    out = Path(args.keep)
    out.mkdir(parents=True, exist_ok=True)
    print(f"pick_miss_split_run: localizer pipeline test, logging only, out {out}", flush=True)
    NAV_CFG["follow"] = True
    try:
        s = N.T.main(args)
    finally:
        NAV_CFG["follow"] = False
        N.base_pose_source.clear()
    rows = []
    for idx, rt in enumerate(RUNTIMES):
        for r in rt.rows:
            rows.append({"runtime": idx, **r})
    _write(out / "localizer_rows.csv", rows)
    _write(out / "beaker_calls.csv", BEAKER_CALLS)
    nav = (s or {}).get("nav") or {}
    print(f"pick_miss_split_run: wrote {len(rows)} localizer rows, {len(BEAKER_CALLS)} beaker calls, runtimes {len(RUNTIMES)}; "
          f"staging arrival {(s or {}).get('arrival_at_end_of_drive')}, handoff {(s or {}).get('base_pose_error_at_handoff')}, replans {nav.get('replans')}",
          flush=True)
    print(f"{sum(N.T.results)}/{len(N.T.results)} checks passed (follow on, localizer)", flush=True)
