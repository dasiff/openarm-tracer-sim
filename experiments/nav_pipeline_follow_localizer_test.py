"""
The minimal end-to-end MPVI pipeline (experiments/mpvi_pipeline_test.py) with NAV_CFG["follow"] on and the robot's OWN estimate as the base pose (navigation
no-peeking N8; decision NAV-16). The pinned version (experiments/nav_pipeline_follow_test.py) runs the same pipeline on sim truth. Same checks as the
pipeline test (success, every segment done, the beaker on the hotplate, the arms home, the recording replays bit-identically); the staging's arrival error
and lean are printed beside them, reported against the 2 cm and 1 degree line (PROVISIONAL, NAV-16), not failed.

    MUJOCO_GL=egl python experiments/nav_pipeline_follow_localizer_test.py [--keep DIR]

Importing mpvi_pipeline_test pins sim truth at import (its NAV-11 line). This file clears that pin right after the import, so the run uses the localizer
(the config's setting), asserts it, and clears the base pose source again at exit.
"""

import argparse
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))

import mpvi_pipeline_test as T  # noqa: E402  (pins sim truth at import; undone below)
from src import base_pose_source  # noqa: E402
from src import stance_failure_log as sfl  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402

base_pose_source.clear()   # undo the import's pin: this test runs with the localizer (NAV-16 N8)

_run_episode = T.run_episode


def _episode_then_pin(*a, **k):
    """Runs the episode on the localizer (run_episode builds and registers it, and removes it at the end). The checks that follow in
    mpvi_pipeline_test read the world model after the episode, where no localizer is registered any more; they are sim-truth checks by their own
    label, so the stand-in is pinned for them (the episode itself is not affected)."""
    try:
        return _run_episode(*a, **k)
    finally:
        base_pose_source.set_setting(base_pose_source.SIM_TRUTH)


T.run_episode = _episode_then_pin

ARRIVAL_LINE_MM = 20.0     # the reported line (NAV-16, PROVISIONAL): 2 cm and 1 degree
ARRIVAL_LINE_DEG = 1.0


def report(name, pose):
    """Prints a pose error against the reported line. Not a pass check."""
    if pose is None:
        print(f"  [report] {name}: not measured", flush=True)
        return
    inside = pose["pos_err_mm"] <= ARRIVAL_LINE_MM and abs(pose["yaw_err_deg"]) <= ARRIVAL_LINE_DEG
    print(f"  [report] {name}: {pose['pos_err_mm']:.1f} mm, {abs(pose['yaw_err_deg']):.2f} deg; "
          f"{'inside' if inside else 'outside'} the 2 cm and 1 degree line (not a pass check)", flush=True)


if __name__ == "__main__":
    import json
    print("run header (M281, generator state at the start of this run):", json.dumps(sfl.jsonable(sfl.run_header(11))), flush=True)
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep")
    args = ap.parse_args()
    is_localizer = base_pose_source.setting() == base_pose_source.LOCALIZER
    print(f"base pose source: {base_pose_source.setting()!r}", flush=True)
    if not is_localizer:
        print("FAIL  base pose source is not 'localizer'; this test needs it", flush=True)
        sys.exit(1)
    NAV_CFG["follow"] = True
    try:
        s = T.main(args)
    finally:
        NAV_CFG["follow"] = False
        base_pose_source.clear()
    nav = (s or {}).get("nav") or {}
    if s is not None:
        lean = (s.get("max_base_lean_deg_by_phase") or {}).get("DRIVE", float("nan"))
        print(f"  staging: outcome {s.get('outcome')}; peak lean DRIVE {lean:.2f} deg; replans {nav.get('replans')}, "
              f"cross-track {nav.get('cross_track_max_mm', float('nan')):.1f} mm")
        report("arrival at the approach spot", s.get("arrival_at_end_of_drive"))
        report("handoff pose error", s.get("base_pose_error_at_handoff"))
    print(f"\n{sum(T.results)}/{len(T.results)} checks passed (follow on, localizer)")
    sys.exit(0 if all(T.results) else 1)
