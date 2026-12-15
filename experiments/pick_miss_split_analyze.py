"""Read-only analysis for the 3b pick-miss split (David's check 1). Reads the logging run's output folder (written by pick_miss_split_run.py)
and prints, for the pick's CLOSE, the horizontal miss of the left pad against the true beaker, split into:

  (a) base estimate effect: the pad moves with the base, so a base estimate error e shows up in the pad as (true base minus estimated base),
  (b) arm tracking: the pad in the estimated frame minus the pick's IN target (what the arm itself sees and corrects),
  (c) beaker estimate: the IN target (the beaker estimate the pick was planned from) minus the true beaker.
Also: base arrival error (true base minus the goal stance) and the heading error.

    python experiments/pick_miss_split_analyze.py --run data/logs/p3b/pickmiss_20261215_1150 [--json out.json]
"""

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
from src.gripper_geometry import gripper_frame  # noqa: E402

SCENE = PROJECT_ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml"
LEFT_JOINTS = [f"openarm_left_joint{i}" for i in range(1, 8)]
GOAL = {"x": 1.0314, "y": 1.1156, "yaw_deg": -123.0}   # the staging's goal stance (the test prints it)


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def fnum(v):
    return float(v) if v not in ("", None) else float("nan")


def rot(yaw, v):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    run = Path(a.run)
    ep = read(run / "episode" / "episode_log.csv")
    loc = read(run / "localizer_rows.csv")
    bc = read(run / "beaker_calls.csv")

    close = next((r for r in ep if "CLOSE" in r["phase"] and "PICK" in r["phase"]), None)
    if close is None:
        close = next((r for r in ep if "CLOSE" in r["phase"]), None)
    if close is None:
        print("no CLOSE row in the episode log; nothing to split")
        return
    tc = fnum(close["sim_time"])

    # the robot's estimate at the CLOSE: the last localizer tick at or before it
    est_rows = [r for r in loc if fnum(r["t"]) <= tc]
    est = est_rows[-1] if est_rows else None
    # the beaker estimate the pick was planned from: the last beaker call before the CLOSE
    bcs = [r for r in bc if fnum(r["t"]) <= tc]
    b_est = bcs[-1] if bcs else None

    # the pad in the base frame (base at the origin, yaw 0), from the measured joints of the CLOSE row
    m = mujoco.MjModel.from_xml_path(str(SCENE))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    for n in LEFT_JOINTS:
        d.qpos[m.jnt_qposadr[m.joint(n).id]] = fnum(close[n.replace("openarm_", "")])
    base_adr = m.jnt_qposadr[m.joint("base_float").id]
    d.qpos[base_adr:base_adr + 7] = [0, 0, 0, 1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    gf = gripper_frame(m, "left")
    tcp = m.body("openarm_left_hand_tcp").id
    pad_b = d.xpos[tcp] + d.xmat[tcp].reshape(3, 3) @ np.asarray(gf["pad_center_in_tcp"], float)
    pad_b = pad_b[:2]

    bx, by, byaw = fnum(close["base_x"]), fnum(close["base_y"]), math.radians(fnum(close["base_yaw_deg"]))
    tb = np.array([fnum(close["beaker_x"]), fnum(close["beaker_y"])])
    pad_true = np.array([bx, by]) + rot(byaw, pad_b)

    out = {"t_close": tc, "phase": close["phase"], "goal": GOAL}
    out["arrival_true_minus_goal_mm"] = [1000 * (bx - GOAL["x"]), 1000 * (by - GOAL["y"])]
    out["arrival_yaw_err_deg"] = fnum(close["base_yaw_deg"]) - GOAL["yaw_deg"]
    out["beaker_truth"] = tb.tolist()
    if est is not None:
        ex, ey, eh = fnum(est["x"]), fnum(est["y"]), fnum(est["h"])
        out["est_row_t"] = fnum(est["t"])
        out["base_est_minus_true_mm"] = [1000 * (ex - bx), 1000 * (ey - by)]
        out["base_yaw_est_minus_true_deg"] = math.degrees(math.atan2(math.sin(eh - byaw), math.cos(eh - byaw)))
        out["base_est_sd_xy_mm"] = 1000 * fnum(est["sd_xy_m"])
        pad_est = np.array([ex, ey]) + rot(eh, pad_b)
        a_term = pad_true - pad_est                     # (a) what the base error does to the pad
        out["a_base_effect_mm"] = (1000 * a_term).tolist()
        if b_est is not None:
            tgt = np.array([fnum(b_est["x"]), fnum(b_est["y"])])
            out["beaker_est_at_plan_t"] = fnum(b_est["t"])
            out["c_beaker_est_minus_true_mm"] = (1000 * (tgt - tb)).tolist()
            out["b_tracking_mm"] = (1000 * (pad_est - tgt)).tolist()
            out["miss_true_mm"] = (1000 * (pad_true - tb)).tolist()
            out["miss_true_horizontal_mm"] = 1000 * float(np.linalg.norm(pad_true - tb))
            out["check_sum_mm"] = (1000 * (a_term + (pad_est - tgt) + (tgt - tb))).tolist()
    print(json.dumps(out, indent=1))
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
