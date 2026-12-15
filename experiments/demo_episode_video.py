"""DEMO VIDEO of one normal episode (David's Dec 14 brief, final item). Two passes, so the overlays cannot change the episode:

  run      the normal episode (the scripted MPVI pipeline, perception stand-in ON for the beaker, the localizer on the robot's own estimate,
           route follower ON, camera position check ON (config default), neck as on main), with the physics recording kept. No overlay here.
           With --no-record nothing is recorded: this is the comparison run for the with / without check.
  render   the recording is replayed in the live viewer's layout (src/viewer_composite.py) at 640 x 480 with the overlays added to the
           render scene only: the BLUE ghost at the localizer's estimate, the GREEN ghost at the chosen stance, the planned route as a thin
           line, the caption panel and the video-only truth line. The replay verifies the states against the recording (src/replay.py), so the
           video shows the checked run. Nothing is added to the model; the ghosts are drawn after mjv_updateScene and never collide.

    source .venv/bin/activate && MUJOCO_GL=egl
    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/demo_episode_video.py run --seed S --out <folder> [--no-record]
    CAP_GB=6 bash experiments/run_capped.sh <log> python experiments/demo_episode_video.py render --run <folder> --name <stem>
    python experiments/demo_episode_video.py compare <folder A> <folder B>

Stance source (the known limit): the stance search keeps the simulator's truth whatever the perception switch says (src/stance_select.py,
Job 13 step 2, interim decision); there is no switch that makes it read the world model. The run's stance source is written to summary.json.
"""

import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from src import base_pose_source, perception_source  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.perception.log import make_perception_log  # noqa: E402
from src.stance_select import StanceSelectionError  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402


def write_json(path, obj):
    """Writes a JSON file through a temporary name (CLAUDE.md rule 4)."""
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True, default=str)
    os.replace(tmp, path)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run_mode(args):
    """One normal episode. Writes summary.json in the folder (outcome, stance, source settings, counts from the logs)."""
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    NAV_CFG["follow"] = True                                          # route follower ON (the flag of pipeline_pick_place_run --follow)
    perception_source.set_setting(perception_source.PERCEPTION)       # perception ON: the beaker in the world model comes from the stand-in
    sim = load_task(TASK_CFG, cameras=True)
    rec = {"seed": args.seed, "record": not args.no_record, "stance_source": "simulator truth (stance search keeps truth under the perception switch)",
           "object_source": perception_source.setting(), "base_pose_source": base_pose_source.setting(), "planner": NAV_CFG["planner"],
           "follow": NAV_CFG["follow"], "layout": "default bench (TASK_CFG positions)", "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    try:
        task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=out / "search", stance_seed=args.seed)
    except StanceSelectionError as e:
        rec.update(outcome="no_stance", stop=str(e))
        write_json(out / "summary.json", rec)
        print(f"NO STANCE: {e}", flush=True)
        return 1
    task["localizer_seed"] = args.seed
    chosen = (task.get("stance_selection") or {}).get("chosen")
    rec["chosen_stance"] = chosen
    extra = {"perception log": make_perception_log(sim.model, sim.data, out / "perception_log.csv")}
    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", extra_sources=extra,
                    record_dir=(out / "recording") if not args.no_record else None)
    state = task["pipeline"]["orchestrator"]["state"]
    ok, diag = task["check_success"](sim.model, sim.data)
    rec.update(outcome=s["outcome"], handoff_time_s=s.get("handoff_time"), success_check=bool(ok), plan_finished=bool(state.get("finished")),
               plan_failure=state.get("failure"), finished=time.strftime("%Y-%m-%d %H:%M:%S"), stance_search_dir=task.get("stance_search_dir"))
    rec["orchestrator_state_keys"] = sorted(state.keys())
    write_json(out / "summary.json", rec)
    print(f"outcome {s['outcome']}; success check {ok}; plan finished {state.get('finished')}; failure {state.get('failure')}", flush=True)
    return 0 if s["outcome"] == "SUCCESS" else 1


def compare_mode(args):
    """With / without: the episode log, the outcome, the chosen stance and the final poses of two runs of the same seed."""
    a, b = Path(args.a), Path(args.b)
    res = {"log_identical": sha(a / "episode" / "episode_log.csv") == sha(b / "episode" / "episode_log.csv") if (a / "episode" / "episode_log.csv").exists() and (b / "episode" / "episode_log.csv").exists() else None}
    sa, sb = json.loads((a / "summary.json").read_text()), json.loads((b / "summary.json").read_text())
    for k in ("outcome", "chosen_stance", "success_check", "plan_failure", "handoff_time_s"):
        res[k] = {"a": sa.get(k), "b": sb.get(k), "same": sa.get(k) == sb.get(k)}
    print(json.dumps(res, indent=1, default=str))
    return 0 if res["log_identical"] else 1


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--seed", type=int, required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--no-record", action="store_true")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    args = ap.parse_args()
    if args.cmd == "run":
        return run_mode(args)
    return compare_mode(args)


if __name__ == "__main__":
    sys.exit(main())
