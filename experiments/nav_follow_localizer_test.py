"""
The follower in the simulator with the robot's OWN estimate (navigation no-peeking N8; decision NAV-16): the whole staging (ARMS, PEDESTAL, START, DRIVE, CREEP_IN)
with base_pose_source "localizer" (the default, not pinned here), NAV_CFG["follow"] off (the scripted DRIVE) and on (the navigation core plans, the follower drives on
the estimate). The arrival error at the approach spot and the handoff pose error are ORACLE numbers (the true pose); they are reported against the 2 cm and 1 degree
line, not failed. The pinned version (experiments/nav_follow_sim_test.py, sim truth) keeps the 1 cm and 1 degree checks.

    MUJOCO_GL=egl python experiments/nav_follow_localizer_test.py [--only on|off]

Pass (PROVISIONAL, NAV-16): the staging with follow on reaches the handoff; the peak lean in the DRIVE stays under 1 degree (the lean comes from the simulated tilt
sensor here); no replan was needed and the route did not leave its 5 cm band. The arrival and handoff errors of both runs are printed whatever the result.
The base pose source is checked to be "localizer" at the start, and cleared at exit.
"""

import argparse
import contextlib
import io
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import gc  # noqa: E402

from src import base_pose_source  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.task_beaker_hotplate import load_task, make_task  # noqa: E402
from src.task_config import NAV_CFG  # noqa: E402

results = []

ARRIVAL_LINE_MM = 20.0   # the reported line for the arrival and handoff errors (NAV-16, PROVISIONAL): 2 cm
ARRIVAL_LINE_DEG = 1.0   # ... and 1 degree


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  {detail}" if detail else ""), flush=True)


def report(name, pose):
    """Prints a pose error against the reported line. Not a pass check (NAV-16, PROVISIONAL)."""
    if pose is None:
        print(f"  [report] {name}: not measured", flush=True)
        return
    inside = pose["pos_err_mm"] <= ARRIVAL_LINE_MM and abs(pose["yaw_err_deg"]) <= ARRIVAL_LINE_DEG
    print(f"  [report] {name}: {pose['pos_err_mm']:.1f} mm, {abs(pose['yaw_err_deg']):.2f} deg; "
          f"{'inside' if inside else 'outside'} the 2 cm and 1 degree line (not a pass check)", flush=True)


def staging_run(follow):
    NAV_CFG["follow"] = follow
    try:
        sim = load_task(cameras=True)
        task = make_task(None)
        t0 = time.time()
        with contextlib.redirect_stdout(io.StringIO()):
            s = run_episode(task, sim.model, sim.data, stop_after_handoff_s=0.5)
        s["_wall_s"] = time.time() - t0
        return s
    finally:
        NAV_CFG["follow"] = False
        gc.collect()


def show(tag, s):
    a, h = s["arrival_at_end_of_drive"], s["base_pose_error_at_handoff"]
    if a is None or h is None:
        print(f"  [{tag}] outcome {s['outcome']}: {s.get('staging_error')}", flush=True)
        return
    print(f"  [{tag}] outcome {s['outcome']}; DRIVE {s['phase_durations_s'].get('DRIVE', float('nan')):.1f} s, CREEP_IN {s['phase_durations_s'].get('CREEP_IN', float('nan')):.1f} s; "
          f"peak lean DRIVE {s['max_base_lean_deg_by_phase'].get('DRIVE', float('nan')):.2f} deg; min clearance to the bench {s['min_base_to_bench_clearance_during_drive_mm']:.0f} mm; wall {s['_wall_s']:.0f} s", flush=True)
    report(f"{tag}: arrival at the approach spot", a)
    report(f"{tag}: handoff pose error", h)


def main(only):
    is_localizer = base_pose_source.setting() == base_pose_source.LOCALIZER
    check("the base pose source is the localizer at the start (not pinned)", is_localizer, f"setting {base_pose_source.setting()!r}")
    if not is_localizer:
        return False
    out = {}
    try:
        for tag, follow in (("off", False), ("on", True)):
            if only and only != tag:
                continue
            print(f"\nstaging with follow {tag}, localizer", flush=True)
            out[tag] = staging_run(follow)
            show(tag, out[tag])
        if "on" in out:
            s = out["on"]
            nav = s.get("nav") or {}
            r0 = (nav.get("routes") or [{}])[0]
            print(f"  route: length {r0.get('length', float('nan')):.2f} m, lead-in {r0.get('lead_in_m')}, lead-out {r0.get('lead_out_m')}, smoothed {r0.get('smoothed')}, max curvature {r0.get('max_curvature', float('nan')):.2f} 1/m; "
                  f"curvature used {nav.get('max_curvature_used', float('nan')):.2f}; build {nav.get('build_seconds', float('nan')):.1f} s, planning {nav.get('plan_seconds', float('nan')):.2f} s; footprint {nav.get('footprint')}")
            for row in nav.get("trace", []):
                print("   trace", row)
            check("follow on, localizer: the episode reaches the handoff", s["outcome"] == "STAGING_COMPLETE", f"{s['outcome']} {s.get('staging_error')}")
            check("follow on, localizer: the peak lean in the DRIVE stays under 1 degree (the simulated tilt sensor)", s["max_base_lean_deg_by_phase"].get("DRIVE", 99.0) < 1.0,
                  f"peak {s['max_base_lean_deg_by_phase'].get('DRIVE', float('nan')):.2f} deg")
            check("follow on, localizer: no replan, and the route stayed within its 5 cm band", nav.get("replans") == 0 and nav.get("cross_track_max_mm", 99999) < 50.0,
                  f"replans {nav.get('replans')}, cross-track {nav.get('cross_track_max_mm', float('nan')):.1f} mm")
    finally:
        base_pose_source.clear()          # the test's run is over: the config's setting applies again, no localizer is left registered
    print(f"\n{sum(results)}/{len(results)} checks passed")
    return all(results)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("on", "off"))
    a = ap.parse_args()
    sys.exit(0 if main(a.only) else 1)
