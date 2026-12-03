"""One layout's full episode with the scripted MPVI pipeline (task brief section 4; David 2026-12-03: "the scripted routine" = the plan-driven MPVI pipeline
with the scripted pick and place skills and the fixed canned plan of experiments/mpvi_pipeline_test.py; Gemini is never called; the hold / request_operator /
cheat arm stages are not used). Success = the pipeline's own place check (beaker released, upright, on the hotplate, plan finished).

    source .venv/bin/activate
    python experiments/layouts30_episode.py --layout <index 0..29 | default> --out <folder> [--layouts <layout json>]

Writes <folder>/result.json (always, also when the stance search stops), the episode log and the recording (for experiments/replay_run.py).
The stance search uses the sampler's default seed (the clock), as in every normal run; the seed is written to the result.
"""
import argparse
import copy
import json
import os
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

DEFAULT_LAYOUTS = PROJECT_ROOT / "data" / "layouts30" / "layouts30_seed20261203.json"


def git_commit():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True, text=True).stdout.strip()
    except OSError:
        return None


def write_result(out, rec):
    out.mkdir(parents=True, exist_ok=True)
    tmp = out / "result.json.tmp"
    tmp.write_text(json.dumps(rec, indent=1, default=str))
    os.replace(tmp, out / "result.json")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True, help="the layout's index in the layout file, or 'default' (the scene's own positions)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--layouts", default=str(DEFAULT_LAYOUTS))
    args = ap.parse_args()
    out = Path(args.out)
    rec = {"layout": args.layout, "code_commit": git_commit(), "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    t_wall, t_cpu = time.perf_counter(), time.process_time()

    from src.episode_runner import run_episode
    from src.mpvi_pipeline import make_pipeline_task
    from src.stance_select import StanceSelectionError
    from src.task_beaker_hotplate import load_task
    from src.task_config import TASK_CFG

    cfg = copy.deepcopy(TASK_CFG)
    if args.layout != "default":
        doc = json.loads(Path(args.layouts).read_text())
        lay = doc["layouts"][int(args.layout)]
        cfg["beaker_xy"] = (float(lay["beaker_xy"][0]), float(lay["beaker_xy"][1]))
        cfg["hotplate_xy"] = (float(lay["hotplate_xy"][0]), float(lay["hotplate_xy"][1]))
        rec["layout_xy"] = {"beaker": lay["beaker_xy"], "hotplate": lay["hotplate_xy"], "edge_gap_m": lay["edge_gap_m"], "range": lay["range"]}
    rec["beaker_hotplate_xy"] = {"beaker": list(cfg["beaker_xy"]), "hotplate": list(cfg["hotplate_xy"])}

    sim = load_task(cfg, cameras=True)
    t_load = time.perf_counter() - t_wall
    cpu_load = time.process_time() - t_cpu
    try:
        task = make_pipeline_task(task_cfg=cfg, run_dir=out / "search")
    except StanceSelectionError as e:
        rec.update(outcome="no_stance", stop=str(e), search_wall_s=round(time.perf_counter() - t_wall - t_load, 1),
                   search_cpu_s=round(time.process_time() - t_cpu - cpu_load, 1), load_cpu_s=round(cpu_load, 1))
        rec.update(cpu_s=round(time.process_time() - t_cpu, 1), wall_s=round(time.perf_counter() - t_wall, 1))
        write_result(out, rec)
        print(f"NO STANCE: {e}", flush=True)
        return
    t_search = time.perf_counter() - t_wall - t_load
    rec["stance_search_wall_s"] = round(t_search, 1)
    rec["search_cpu_s"] = round(time.process_time() - t_cpu - cpu_load, 1)     # CPU of the stance search alone (the load of the scene is not counted)
    rec["load_cpu_s"] = round(cpu_load, 1)
    rec["stance_search_dir"] = task.get("stance_search_dir")
    print(f"stance found after {t_search:.0f} s; running the episode", flush=True)
    t_ep = time.perf_counter()
    s = run_episode(task, sim.model, sim.data, out_dir=out / "episode", record_dir=out / "recording")
    rec["episode_wall_s"] = round(time.perf_counter() - t_ep, 1)
    state = task["pipeline"]["orchestrator"]["state"]
    ok, diag = task["check_success"](sim.model, sim.data)
    rec.update(outcome=s["outcome"], timeout_kind=s.get("timeout_kind"), operator_assisted=s.get("operator_assisted"),
               success_check=bool(ok), plan_finished=bool(state.get("finished")),
               success_diag={k: v for k, v in diag.items() if k != "plan_finished"},
               replay_command=f"python experiments/replay_run.py {out / 'recording'}")
    rec.update(cpu_s=round(time.process_time() - t_cpu, 1), wall_s=round(time.perf_counter() - t_wall, 1), finished=time.strftime("%Y-%m-%d %H:%M:%S"))
    write_result(out, rec)
    print(f"outcome {s['outcome']}; success check {ok}; plan finished {state.get('finished')}", flush=True)


if __name__ == "__main__":
    main()
