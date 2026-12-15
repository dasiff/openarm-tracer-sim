"""Item 2d: the table for the perception episodes report (pure file reading, no simulator).

    python experiments/perception_episodes_table.py <run folder> [<run folder> ...]

For each pick and place run folder (written by experiments/pipeline_pick_place_run.py) it prints one markdown row:
seed, object source, outcome, pick success, place success, the beaker estimate error at the grasp (perception runs only),
the sim time of the end, the wall time and the failure reason (if any).

Definitions (PROVISIONAL, for this report only; not read by the robot):
- pick success: the beaker rises at least PICK_LIFT_M above its resting height during PICK: UP and stays up until PLACE: OPEN
  (ORACLE, from episode_log.csv beaker_z). The gripper_closed verdict is printed too, because it can say "not held" while the beaker is lifted.
- place success: the episode outcome is SUCCESS (the runner's own success check: footprint, height, upright, at rest).
- grasp estimate error: perception_log.csv error_m (ORACLE: the estimate against the true beaker) at the first row at or after PICK: CLOSE.
"""

import csv
import json
import sys
from pathlib import Path

PICK_LIFT_M = 0.02          # m: the beaker must rise this much above its resting height to count as picked up (PROVISIONAL)


def _rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def _phase_time(rows, name):
    for r in rows:
        if name in r["phase"]:
            return float(r["sim_time"])
    return None


def analyse(folder):
    folder = Path(folder)
    summary = json.loads((folder / "summary.json").read_text())
    ep = _rows(folder / "episode_log.csv")
    t_close = _phase_time(ep, "PICK: CLOSE")
    t_up = _phase_time(ep, "PICK: UP")
    t_open = _phase_time(ep, "PLACE: OPEN")
    rest = None
    if t_up is not None:
        before = [float(r["beaker_z"]) for r in ep if float(r["sim_time"]) < t_up]
        rest = before[-1] if before else None
    lifted = 0.0
    if rest is not None and t_up is not None and t_open is not None:
        lifted = max((float(r["beaker_z"]) - rest) for r in ep if t_up <= float(r["sim_time"]) <= t_open)
    pick_ok = lifted >= PICK_LIFT_M
    ep_summary_path = folder / "episode_summary.json"
    grip = None
    reason = ""
    if ep_summary_path.exists():
        es = json.loads(ep_summary_path.read_text())
        for v in es.get("verdicts", []) or []:
            if v.get("event") == "gripper_closed":
                grip = (v.get("passed"), v.get("reason", ""))
    err = None
    if (folder / "perception_log.csv").exists() and t_close is not None:
        pl = _rows(folder / "perception_log.csv")
        for r in pl:
            if float(r["sim_time_s"]) >= t_close and r["error_m"] not in ("", None):
                err = float(r["error_m"])
                break
    outcome = summary.get("outcome")
    if outcome != "SUCCESS":
        reason = f"outcome {outcome}"
    if not pick_ok:
        reason = (reason + "; " if reason else "") + f"beaker lifted {100 * lifted:.1f} cm (need {100 * PICK_LIFT_M:.0f} cm)"
    if grip is not None and not grip[0]:
        reason = (reason + "; " if reason else "") + "gripper_closed verdict: " + grip[1]
    return {
        "folder": str(folder), "seed": summary.get("seed"), "source": summary.get("object_source", "sim_truth"),
        "outcome": outcome, "pick_ok": pick_ok, "lifted_cm": round(100 * lifted, 1),
        "place_ok": outcome == "SUCCESS", "place_offset_mm": summary.get("place_offset_mm"),
        "grasp_err_mm": None if err is None else round(1000 * err, 1),
        "grip_verdict": None if grip is None else grip[0], "t_end_s": round(float(ep[-1]["sim_time"]), 1),
        "handoff_s": summary.get("handoff_time_s"), "reason": reason,
    }


def main(argv):
    print("| seed | object source | outcome | pick (lift cm) | place | place offset mm | grasp estimate error mm | gripper verdict | end sim s | failure reason |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for folder in argv:
        a = analyse(folder)
        grip = {True: "pass", False: "not held", None: "-"}[a["grip_verdict"]]
        print(f"| {a['seed']} | {a['source']} | {a['outcome']} | {'yes' if a['pick_ok'] else 'no'} ({a['lifted_cm']}) | "
              f"{'yes' if a['place_ok'] else 'no'} | {a['place_offset_mm']} | {'-' if a['grasp_err_mm'] is None else a['grasp_err_mm']} | "
              f"{grip} | {a['t_end_s']} | {a['reason'] or '-'} |")


if __name__ == "__main__":
    main(sys.argv[1:])
