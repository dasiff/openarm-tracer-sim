"""One NORMAL pick and place with the scripted MPVI pipeline, on the robot's own localizer (navigation NAV-12).

    MUJOCO_GL=egl python experiments/pipeline_pick_place_run.py --seed S --out <run folder> [--level none|realistic|harsh] [--perception]

--perception (Job 13 step 2, design plan section 18): the beaker comes from the perception STAND-IN chain instead of the simulator's truth, and
perception_log.csv and perception_kinds_log.csv (row M723) are written in the run folder. Without the flag nothing changes.

This is the normal run, not the stage 6 harness: base_pose_source is NOT pinned, so the config default ("localizer") applies. The stance search
uses the remembered start as the robot's belief (the turn has not happened yet); the episode runner builds the localizer for the staging, and the
staging drives on its estimate. If any base-pose read had no localizer, the run would stop with the error of src/base_pose_source.py; the report
counts the reads that the localizer answered (stand-in reads: none is possible on this path).

ORACLE (this script only, for the report): the true base pose at the handoff against the chosen stance (the parking error), and the beaker's
position against the hotplate's at the end (the place offset). Neither is read by the robot's software.

Writes in the run folder: the episode files of run_episode, summary.json (outcome, result and its reason, skipped steps, the episode end time, handoff,
parking error, place offset, localizer reads, the stance report's seed and chosen stance, and "fallback_warning": false, which is the NAV-12 check),
and end_of_run_report.json and end_of_run_report.txt (src/end_of_run_report.py: the world model's belief about each task object at the end, next to
the ORACLE truth for scoring).
"""

import argparse
import json
import math
import os
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from src import base_pose_source, oracle, perception_source, robot_specs  # noqa: E402
from src.end_of_run_report import build as build_end_report, object_ids as task_object_ids, write as write_end_report  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.perception.log import make_kinds_log, make_perception_log, make_pick_gap_log, make_sighting_log  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.stance_select import StanceSelectionError  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402


def _pick_gap_records(task):
    """The pick gap rows the scripted manipulation has recorded so far (row M930); none before the pipeline's policy is built."""
    manip = (task.get("pipeline") or {}).get("manipulation") or {}
    return manip.get("state", {}).get("pick_gaps", [])


def oracle_positions(sim, ids):
    """ORACLE: the simulator's true position of each object (scoring only). beaker: its base site; hotplate: its top site; any other entry: None (no truth here)."""
    out = {}
    for oid in ids:
        if oid == "beaker":
            out[oid] = oracle.beaker_position(sim.model, sim.data)
        elif oid == "hotplate":
            out[oid] = sim.data.site("hotplate_top").xpos
        else:
            out[oid] = None
    return out


def write_json(path, obj):
    """Writes a JSON file through a temporary name, so an interrupted write leaves the old file intact."""
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True, default=str)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True, help="the run's seed (stance search and localizer: lidar S+1, odometry S+2, filter S+3, stored pose S+4)")
    ap.add_argument("--out", required=True, help="the run folder (created)")
    ap.add_argument("--level", default=None, choices=sorted(robot_specs.ODOMETRY_SPECS["levels"]),
                    help="the odometry error level (default: robot_specs' level, realistic)")
    ap.add_argument("--follow", action="store_true",
                    help="NAV_CFG follow on for this run: the navigation core plans the DRIVE and the follower drives it (default: NAV_CFG as set, the scripted DRIVE)")
    ap.add_argument("--planner", choices=("heading", "2d"), default=None,
                    help="NAV_CFG planner for this run: heading = A* over position and heading (NAV-20), 2d = the plain 2-D A* (default: NAV_CFG as set)")
    ap.add_argument("--perception", action="store_true",
                    help="the beaker comes from the PERCEPTION STAND-IN chain (PERCEPTION_CFG source 'perception', design plan section 18) instead of the "
                         "simulator's truth; writes perception_log.csv in the run folder (the truth column there is ORACLE, for the chart only)")
    ap.add_argument("--sighting-log", action="store_true",
                    help="logging only: writes sighting_log.jsonl (one JSON object per beaker sighting) in the run folder; needs --perception")
    ap.add_argument("--record-run", default=None,
                    help="record the run's physics inputs in this folder for an exact offline replay and video (src/run_record.py, experiments/replay_run.py); "
                         "logging only, the run is unchanged (default: no recording)")
    args = ap.parse_args()
    out = Path(args.out)
    if args.follow:
        NAV_CFG["follow"] = True                                  # the flag only; the default NAV_CFG is unchanged
    if args.planner is not None:
        NAV_CFG["planner"] = args.planner
    out.mkdir(parents=True, exist_ok=True)
    if args.perception:
        perception_source.set_setting(perception_source.PERCEPTION)                 # the switch: every world model built from now on takes the beaker from the stand-in (no flag: not touched)

    # count the localizer's answers to the base-pose reads (the normal path must never reach the stand-in)
    reads = {"localizer": 0, "errors": 0}
    original_runtime = base_pose_source.localizer_runtime

    def counting_runtime():
        runtime = original_runtime()
        if runtime is None:
            reads["errors"] += 1
        else:
            reads["localizer"] += 1
        return runtime

    base_pose_source.localizer_runtime = counting_runtime

    if args.level is not None:
        robot_specs.ODOMETRY_SPECS["odometry_error_level"] = args.level      # the odometry sensor reads this default when built
    sim = load_task(cameras=True)
    try:
        task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=out / "search", stance_seed=args.seed)
    except StanceSelectionError as e:
        write_json(out / "summary.json", {"seed": args.seed, "outcome": "no_stance", "stop": str(e), "fallback_warning": False})
        print(f"FAIL  no stance: {e}", flush=True)
        return False
    task["localizer_seed"] = args.seed

    truth_rows = []

    def extra(model, data):
        def log_truth(obs):
            x, y, h = oracle.base_pose(model, data)[:3]                 # ORACLE: the log only
            truth_rows.append((float(obs["time"]), x, y, h))
        sources = {"truth log": {"name": "truth log", "step": log_truth}}
        if args.perception:                                             # the chart's log of the stand-in (its truth column is ORACLE)
            sources["perception log"] = make_perception_log(model, data, out / "perception_log.csv")
            sources["perception kinds log"] = make_kinds_log(model, data, out / "perception_kinds_log.csv")   # row M723: the other known kinds (located, not fused)
            if args.sighting_log:
                sources["sighting log"] = make_sighting_log(out / "sighting_log.jsonl")
        if perception_source.setting() == perception_source.PERCEPTION:                 # row M930: estimate against the true beaker at each pick plan (logging only; no file with the switch OFF)
            sources["pick gap log"] = make_pick_gap_log(out / "pick_gap_log.csv", lambda: _pick_gap_records(task))
        return sources

    # END-OF-RUN REPORT (row M943): the world model's belief at the episode end against the ORACLE truth (scoring only).
    # It is built inside the episode (on_end, before the episode's localizer is unregistered: NAV-12), because the base pose
    # read of the world refresh needs the localizer; after run_episode returns there is none registered.
    def _report_statuses():
        """The perception source's statuses for the report (row M953), or None when the beaker is not from the perception chain (the switch OFF)."""
        cam = perception_source.active() if perception_source.setting() == perception_source.PERCEPTION else None
        return None if cam is None else cam.report_statuses()

    def end_of_run(summary):
        """Writes end_of_run_report.json and .txt for the episode that has just ended (called by run_episode before the localizer is unregistered)."""
        built = task.get("pipeline") or {}
        if built.get("world") is None:
            return
        end_world = built["world"]
        end_world.refresh(float(sim.data.time))
        grounded = built["orchestrator"]["state"]["grounded"]
        ids = task_object_ids(grounded)
        end_report = build_end_report(end_world, ids, oracle_positions(sim, ids), summary.get("result"), summary.get("result_reason", ""), summary.get("sim_time_end"),
                                      skipped_steps=summary.get("skipped_steps", []), home_move=summary.get("home_move"),     # M944: the skipped steps and the home move
                                      statuses=_report_statuses())                                                              # M953 / Step 2e-2: found, moved or lost from the perception source (none with the switch OFF)
        write_end_report(out, end_report)

    summary = run_episode(task, sim.model, sim.data, out_dir=out, extra_sources=extra, stop_after_handoff_s=None,
                          record_dir=args.record_run, on_end=end_of_run)

    # parking error: the true base at the handoff against the chosen stance (ORACLE)
    chosen = (task.get("stance_selection") or {}).get("chosen")
    gx, gy = chosen["xy"] if chosen else TASK_CFG["staging_xy"]
    gyaw = chosen["yaw"] if chosen else TASK_CFG["staging_yaw"]
    handoff = summary.get("handoff_time")
    parking = None
    if handoff is not None and truth_rows:
        rows = sorted(truth_rows)
        k = min(range(len(rows)), key=lambda i: abs(rows[i][0] - handoff))
        tx, ty, th = rows[k][1], rows[k][2], rows[k][3]
        ex, ey = tx - gx, ty - gy
        parking = {"along_cm": round(100 * (ex * math.cos(gyaw) + ey * math.sin(gyaw)), 3),
                   "cross_cm": round(100 * (-ex * math.sin(gyaw) + ey * math.cos(gyaw)), 3),
                   "distance_cm": round(100 * math.hypot(ex, ey), 3),
                   "heading_deg": round(math.degrees(math.atan2(math.sin(th - gyaw), math.cos(th - gyaw))), 3)}

    # place offset: the beaker's base against the hotplate's top, at the end of the run (ORACLE)
    d = sim.data
    beaker = d.site("beaker_base").xpos
    plate = d.site("hotplate_top").xpos
    place_offset_mm = round(1000 * math.hypot(beaker[0] - plate[0], beaker[1] - plate[1]), 2)

    report = {
        "seed": args.seed, "level": args.level or robot_specs.ODOMETRY_SPECS["odometry_error_level"],
        "outcome": summary.get("outcome"), "result": summary.get("result"), "result_reason": summary.get("result_reason"),
        "skipped_steps": summary.get("skipped_steps", []), "episode_end_time_s": summary.get("sim_time_end"),
        "handoff_time_s": handoff, "parking_truth": parking,
        "place_offset_mm": place_offset_mm,
        "localizer_reads": reads["localizer"], "stand_in_or_error_reads": reads["errors"],
        "fallback_warning": reads["errors"] > 0,
        "chosen_stance": chosen,
    }
    if args.follow or args.planner is not None:                  # the key only for the planner comparison runs: a default run's summary keeps its bytes
        report["nav"] = {"follow": NAV_CFG["follow"], "planner": NAV_CFG["planner"], "heading_count": NAV_CFG["heading_count"], "turn_cost_m_per_rad": NAV_CFG["turn_cost_m_per_rad"]}
    if args.perception:                                                 # only with the flag, so a run without it writes the same summary as before
        report["object_source"] = perception_source.setting()
    write_json(out / "summary.json", report)
    print(json.dumps({k: report[k] for k in ("seed", "outcome", "handoff_time_s", "parking_truth", "place_offset_mm", "fallback_warning")}, default=str), flush=True)
    return summary.get("outcome") == "SUCCESS"


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
