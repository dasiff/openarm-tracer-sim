# Selection only (NOT an episode): stance selection at the staging layout with the polar draw and the body-check gate, once. One top-down picture.
import json, sys, math
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "experiments")); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import numpy as np, mujoco
import demo_video as dv
from src.mpvi_postprocess import postprocess
from src.stance_select import apply_stance_selection
from src.task_config import LLM_CFG, TASK_CFG
import show_home_clearance as S
from src.stance_checks import StanceChecks
from src.stance_finder import robot_geometry
caller = dv.GeminiCaller(mode="cache_only")
plan = dv.make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))("put the beaker on the hotplate")
tagged = postprocess(plan, True)
sel = apply_stance_selection(tagged, TASK_CFG, say=lambda s: print("[say]", s, flush=True))
rec = sel["report"]["sampler"]
out = {"ok": sel["ok"], "stop": sel["stop"], "seed": rec["seed"], "batch": rec["batch"], "attempts": rec["attempts"], "drops": rec["drops"],
       "pedestal_redraws": rec["pedestal_redraws"], "gate_failures": rec.get("gate_failures"), "gate_pairs": sorted(rec.get("gate_pairs", {}).items(), key=lambda kv: -kv[1])[:10],
       "score": rec["score"], "draws": [{k: r[k] for k in ("draw", "x", "y", "heading", "pedestal", "score", "weight", "ok", "failed", "reason", "seconds", "seed", "dz", "d")} for r in rec["draws"]],
       "chosen_draw": None if rec["chosen"] is None else rec["chosen"]["draw"], "task_cfg": {"staging_xy": list(sel["task_cfg"]["staging_xy"]), "staging_yaw": sel["task_cfg"]["staging_yaw"], "pedestal_q": sel["task_cfg"]["pedestal_q"]}}
# the stance to show: the selected one, or the last stance tried
if rec["draws"]:
    last = rec["chosen"] or rec["draws"][-1]
    show = (last["x"], last["y"], last["heading"], last["pedestal"])
else:
    show = None
out["picture_stance"] = None if show is None else {"x": show[0], "y": show[1], "heading_deg": math.degrees(show[2]), "pedestal": show[3], "which": "selected" if rec["chosen"] else "last tried"}
(ROOT / "docs/reports/home_clearance_images_20261110").mkdir(parents=True, exist_ok=True)
(ROOT / "docs/reports/home_clearance_images_20261110/selection_demo.json").write_text(json.dumps(out, indent=1, default=float))
print(json.dumps({k: v for k, v in out.items() if k != "draws"}, indent=1, default=float), flush=True)
if show is not None:
    model, data, _, c, hs = S.stance_points()
    chk = StanceChecks(model, data, robot_geometry(model)["base_z"])
    x, y, th, q = show
    views = {"top": {"camera": None, "lookat": [x + 0.25 * math.cos(th), y + 0.25 * math.sin(th), 1.0], "distance": 2.6, "azimuth": 90.0, "elevation": -89.0}}
    files = S.render_stance(model, data, chk, show, "selection_demo", f"selection demo x {x:.4f} y {y:.4f} heading {math.degrees(th):.0f} deg pedestal {q:.4f}", [], views)
    out["picture"] = str(S.OUT / files["top"])
    (ROOT / "docs/reports/home_clearance_images_20261110/selection_demo.json").write_text(json.dumps(out, indent=1, default=float))
    print("picture", out["picture"], flush=True)
