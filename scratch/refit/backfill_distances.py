# Backfill (logging only, no draws): the distances for the full-checked stances already saved: the selection record of seed 2986646089 (1 draw, passed)
# and the earlier 10-draw demo (selection_demo.json). Writes docs/reports/home_clearance_images_20261110/comparison_draws.json and adds the fields to the record.
import json, sys, math, os
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "experiments")); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import numpy as np
import show_home_clearance as S
from src.stance_finder import robot_geometry
from src.reach_model import arm_params, shoulder_height, predict_count_asym
from src.task_config import TASK_CFG
model, data, points, c, hs = S.stance_points()
geom = robot_geometry(model)
sx, sy, sz = geom["shoulder"]["left"]
P = np.array(points)
print("points (pick, place expected):", np.round(P, 4).tolist(), "beaker_xy", TASK_CFG["beaker_xy"], "hotplate_xy", TASK_CFG["hotplate_xy"], flush=True)
def shoulder_of(x, y, h, q):
    c_, s_ = math.cos(h), math.sin(h)
    return (x + c_ * sx - s_ * sy, y + s_ * sx + c_ * sy, float(shoulder_height(geom, "left", q)))
def fields(x, y, h, q):
    S3 = shoulder_of(x, y, h, q)
    dpts = [float(np.linalg.norm(np.array(S3) - P[j])) for j in range(len(P))]
    return {"shoulder": list(S3), "shoulder_to_pick_m": dpts[0], "shoulder_to_place_m": dpts[1], "shoulder_to_point_m": dpts, "point_labels": ["pick", "place"],
            "base_to_bench_edge_m": S.bench_distance((x, y), c, hs)}
rows = []
rec_path = ROOT / "data/logs/sampler_records/sampler_2986646089.json"
rec = json.loads(rec_path.read_text())
for d in rec["draws"]:
    f = fields(d["x"], d["y"], d["heading"], d["pedestal"])
    d.update(f)
    rows.append({"source": "selection record seed 2986646089", "draw": d["draw"], "x": d["x"], "y": d["y"], "heading": d["heading"], "pedestal": d["pedestal"],
                 "shoulder_to_pick_m": f["shoulder_to_pick_m"], "shoulder_to_place_m": f["shoulder_to_place_m"], "base_to_bench_edge_m": f["base_to_bench_edge_m"],
                 "A8_score": d["score"], "ok": d["ok"], "failed": d["failed"], "reason": d["reason"], "check_s": d["seconds"]})
rec["distances_backfilled"] = True
tmp = rec_path.with_suffix(".json.tmp"); tmp.write_text(json.dumps(rec, indent=1, default=float)); os.replace(tmp, rec_path)
demo = json.loads((ROOT / "docs/reports/home_clearance_images_20261110/selection_demo.json").read_text())
for d in demo["draws"]:
    f = fields(d["x"], d["y"], d["heading"], d["pedestal"])
    rows.append({"source": "selection demo seed 381989416", "draw": d["draw"], "x": d["x"], "y": d["y"], "heading": d["heading"], "pedestal": d["pedestal"],
                 "shoulder_to_pick_m": f["shoulder_to_pick_m"], "shoulder_to_place_m": f["shoulder_to_place_m"], "base_to_bench_edge_m": f["base_to_bench_edge_m"],
                 "A8_score": d["score"], "ok": d["ok"], "failed": d["failed"], "reason": d["reason"], "check_s": d["seconds"]})
out = {"rows": rows, "note": "distances from the saved stances (shoulder from base + offset turned by heading; points from stance_points); logging backfill, no draws"}
(ROOT / "docs/reports/home_clearance_images_20261110/comparison_draws.json").write_text(json.dumps(out, indent=1, default=float))
for r in rows:
    print(r["source"][:20], r["draw"], round(r["x"], 4), round(r["y"], 4), round(r["pedestal"], 4), "pick", round(r["shoulder_to_pick_m"], 4), "place", round(r["shoulder_to_place_m"], 4),
          "bench", round(r["base_to_bench_edge_m"], 3), "A8", round(r["A8_score"], 3), r["ok"], r["failed"], flush=True)
