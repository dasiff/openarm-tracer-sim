# Read-only trace (no episode, no arm physics): the staging-layout stance selection, exactly as make_pipeline_task calls it.
import json
import sys
from pathlib import Path

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import demo_video as dv  # noqa: E402  (the pipeline's own imports; nothing runs at import)
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import apply_stance_selection  # noqa: E402
from src.task_config import LLM_CFG, TASK_CFG, BENCH_STANCE_CFG  # noqa: E402

caller = dv.GeminiCaller(mode="cache_only")
plan = dv.make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))("put the beaker on the hotplate")
tagged = postprocess(plan, True)
sel = apply_stance_selection(tagged, TASK_CFG, say=lambda s: print("[say]", s, flush=True))
rep = sel["report"]
out = {"ok": sel["ok"], "stop": sel["stop"], "chosen": rep.get("chosen"), "pedestal_cfg": {k: BENCH_STANCE_CFG[k] for k in ("pedestal_range", "pedestal_step", "grid_m", "forward_range", "lateral_range", "stance_check_mode", "rank_keep", "full_check_fallbacks", "navigation")},
       "runs": [{"steps": r["steps"], "stance": r["stance"], "overlay_run_q": r.get("overlay_run_q"), "full_check": [{k: t.get(k) for k in ("xy", "q", "full_check_ok", "failed", "reason")} for t in r["full_check"]],
                 "approach_angles": {str(k): v for k, v in r.get("approach_angles", {}).items()}, "place_theta_deg": r.get("place_theta_deg"), "ranked_top": [{"xy": c["xy"], "q": c["q"], "score": c.get("score")} for c in r["ranked"][:5]], "ranked_n": len(r["ranked"])} for r in rep["runs"]],
       "task_cfg_out": {"staging_xy": sel["task_cfg"]["staging_xy"], "staging_yaw": sel["task_cfg"]["staging_yaw"], "pedestal_q": sel["task_cfg"]["pedestal_q"]}}
Path(sys.argv[1]).write_text(json.dumps(out, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
print("WROTE", sys.argv[1], flush=True)
