# Selection only (NOT an episode): stance selection at the staging layout, once, clock seed, held heading -90 deg, polar draw + body gate.
# Then pictures: the selected stance, or the highest-scoring failure of each failing check (top and side views, closest pair marked for distance checks).
import json, sys, math, time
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
t0 = time.time()
sel = apply_stance_selection(tagged, TASK_CFG, say=lambda s: print(s, flush=True))
rec = sel["report"]["sampler"]
print("SELECTION_SECONDS", round(time.time() - t0, 1), "RECORD", rec.get("record_path"), flush=True)
draws = rec["draws"]
table = [{k: r[k] for k in ("draw", "x", "y", "heading", "pedestal", "score", "weight", "ok", "failed", "reason", "seconds", "seed")} for r in draws]
out = {"seed": rec["seed"], "record_path": rec.get("record_path"), "stop": rec["stop"], "ok": rec["ok"], "gate_failures": rec["gate_failures"], "gate_pairs": rec["gate_pairs"],
       "score": rec["score"], "attempts": rec["attempts"], "drops": rec["drops"], "pedestal_redraws": rec["pedestal_redraws"], "table": table,
       "selected_draw": None if rec["chosen"] is None else rec["chosen"]["draw"]}
# the pictures: stances to show
todo = {}
if rec["chosen"]:
    c = rec["chosen"]
    todo["selected"] = (c["x"], c["y"], c["heading"], c["pedestal"], [])
else:
    fails = {}
    for r in draws:
        for name in r["failed"]:
            if name not in fails or r["score"] > fails[name]["score"]:
                fails[name] = r
    for name, r in fails.items():
        todo[f"failed_{name}"] = (r["x"], r["y"], r["heading"], r["pedestal"], [name])
out["pictures_for"] = {k: {"x": v[0], "y": v[1], "heading_deg": math.degrees(v[2]), "pedestal": v[3]} for k, v in todo.items()}
model, data, _, c, hs = S.stance_points()
chk = StanceChecks(model, data, robot_geometry(model)["base_z"])
beaker_body = model.body("task_beaker").id
beaker_geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body or any(int(model.body_parentid[b]) == beaker_body for b in [int(model.geom_bodyid[g])])]
arm_geoms = list(chk.arm_geoms)
def closest_beaker_pair(stance):
    chk.place(stance); mujoco.mj_forward(model, chk.d)
    best, pair = 9.0, None
    ft = np.zeros(6)
    for a in arm_geoms:
        for b in beaker_geoms:
            v = mujoco.mj_geomDistance(model, chk.d, a, b, 0.3, ft)
            if v < best:
                best, pair = v, {"gap_mm": 1000 * float(v), "arm_part": model.geom(a).name, "object": model.geom(b).name, "p_arm": ft[:3].tolist(), "p_obj": ft[3:].tolist()}
    return [pair] if pair else []
pics = {}
for tag, (x, y, th, q, names) in todo.items():
    stance = (float(x), float(y), float(th), float(q))
    if "home_clearance" in names or tag == "selected":
        pairs = S.pairs_at(chk, model, data, stance, 1)
    elif "placed_beaker" in names:
        pairs = closest_beaker_pair(stance)
    else:
        pairs = []
    views = {"top": {"camera": None, "lookat": [x + 0.25 * math.cos(th), y + 0.25 * math.sin(th), 1.0], "distance": 2.6, "azimuth": 90.0, "elevation": -89.0, "mark": True},
             "side": {"camera": None, "lookat": [x + 0.25 * math.cos(th), y + 0.25 * math.sin(th), 1.0], "distance": 2.2, "azimuth": 90.0, "elevation": 0.0, "mark": True}}
    label = f"{tag} x {x:.4f} y {y:.4f} heading {math.degrees(th):.0f} deg pedestal {q:.4f}" + (f" | gap {pairs[0]['gap_mm']:.1f} mm" if pairs else " | not a distance check" if not pairs else "")
    files = S.render_stance(model, data, chk, stance, f"sel_{tag}", label, pairs, views)
    pics[tag] = {"files": files, "pair": pairs[0] if pairs else None}
out["pictures"] = pics
dst = ROOT / "docs/reports/home_clearance_images_20261110/selection_pictures.json"
dst.write_text(json.dumps(out, indent=1, default=float))
print("WROTE", dst, flush=True)
print("PICS_DONE", flush=True)
