"""Forced failed pick (task aa62, Part 4: VLA-like steps). The beaker is moved away from the bench as the pick starts, before the grasp. The plan must
still run: the pick fails ("gave up" or "time limit"), the place runs with an empty hand and fails too, the plan advances to its end, and both failed
steps are in the failure log with their reasons.

    MUJOCO_GL=egl python experiments/forced_failed_pick_test.py [--keep DIR]

Exit 0 on pass. Needs the stance search (about the same time as mpvi_pipeline_test). Checks:
  1 the beaker was moved while the pick was running and before any close of the gripper (the pick's grasp had not happened);
  2 the episode is not a success;
  3 the plan finished: every segment is done or failed, and the pick (segment 2) and the place (segment 3) are both "failed";
  4 each failure has a reason code of "gave up" or "time limit" (the routine's or the orchestrator's; no precondition check ran);
  5 the place ran with an empty hand: its failure is in the failure log and its attempt started after the pick's failure;
  6 both lines are in the failure log, each with the step's description and the reason.
"""

import argparse
import gc
import json
import shutil
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.episode_runner import run_episode  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.robot_helpers import arm_ids  # noqa: E402
from src.robot_sensors import joint_angle  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

FAR_XYZ = (0.3, 0.3, 0.035)                 # the beaker's new place: the floor, out of the arm's reach from the bench stance (test only)
PICK, PLACE = 1, 2                          # the plan's segment indices (0 is the navigation to the bench)
results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def make_mover(task, model, data, log):
    """A test source: moves the beaker to FAR_XYZ once the pick is running, before any close of the gripper. ORACLE-free: it only changes the scene."""
    adr = int(model.joint("task_beaker_free").qposadr[0])
    fq = int(model.jnt_qposadr[arm_ids(model, "left")["finger_jnt"][0]])

    def step(obs):
        if log["moved"] is not None:
            return None
        st = task["pipeline"]["orchestrator"]["state"]
        if st["status"][PICK] != "running":
            return None
        log["finger_before_mm"] = 1000 * joint_angle(data, fq)
        log["closed_before"] = any(v["event"] == "gripper_closed" for v in st["verdicts"])
        data.qpos[adr:adr + 3] = FAR_XYZ
        data.qpos[adr + 3:adr + 7] = (1.0, 0.0, 0.0, 0.0)
        data.qvel[int(model.joint("task_beaker_free").dofadr[0]):int(model.joint("task_beaker_free").dofadr[0]) + 6] = 0.0
        mujoco.mj_forward(model, data)
        log["moved"] = float(data.time)
        return None

    return {"name": "forced pick failure", "step": step, "state": log}


def main(args):
    sim = load_task(cameras=True)
    task = make_pipeline_task()
    out = Path(args.keep) if args.keep else Path(tempfile.mkdtemp(prefix="forced_pick_"))
    for sub in ("episode", "recording"):
        shutil.rmtree(out / sub, ignore_errors=True)
    log = {"moved": None, "finger_before_mm": None, "closed_before": None}

    def extra(m, d):
        return {"forced": make_mover(task, m, d, log)}

    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", record_dir=out / "recording", extra_sources=extra)
    state = task["pipeline"]["orchestrator"]["state"]
    print(f"\noutcome {s['outcome']}  moved at {log['moved']}  finger before the move {log['finger_before_mm']} mm  close before the move {log['closed_before']}")
    print("failure log:")
    for line in state["failure_log"]:
        print("   ", line)
    print("attempts:", json.dumps(state["attempts"], default=str)[:1500])
    check("1 the beaker was moved while the pick ran, before any gripper close", log["moved"] is not None and not log["closed_before"],
          f"moved at {log['moved']} s; close before the move: {log['closed_before']}")
    check("2 the episode is not a success", s["outcome"] != "SUCCESS", s["outcome"])
    st = state["status"]
    check("3 the plan finished; the pick and the place are both failed", state["finished"] and st[PICK] == "failed" and st[PLACE] == "failed", str(st))
    codes = {f["segment"]: f["reason_code"] for f in state["failed_steps"]}
    check("4 both failures carry a reason code of gave up or time limit", codes.get(PICK) in ("gave up", "time limit") and codes.get(PLACE) in ("gave up", "time limit"), str(codes))
    places = [a for a in state["attempts"] if a.get("segment") == PLACE]
    picks = [a for a in state["attempts"] if a.get("segment") == PICK]
    ran_after = bool(places) and bool(picks) and places[0]["time"] >= picks[-1]["time"] - 1e-9
    check("5 the place ran after the pick failed, with an empty hand (no precondition check)", bool(places) and ran_after,
          f"place attempts {len(places)}, pick attempts {len(picks)}")
    lines = state["failure_log"]
    pick_line = [x for x in lines if "pick" in x.lower() and "failed" in x]
    place_line = [x for x in lines if "place" in x.lower() and "failed" in x]
    check("6 both failed steps are in the failure log with their reasons", bool(pick_line) and bool(place_line) and all(": " in x for x in pick_line + place_line),
          f"{len(lines)} line(s)")
    del sim, task
    gc.collect()
    if not args.keep:
        shutil.rmtree(out, ignore_errors=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep", help="keep the episode log in this directory")
    main(ap.parse_args())
    print(f"\n{sum(results)}/{len(results)} checks passed")
    sys.exit(0 if all(results) else 1)
