# Read-only: the Revision 3 batch for a fixed new seed (no full check is run): drops, attempts, score spread, the first draws, base over the bench.
import json
import sys
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import math
import numpy as np
import show_home_clearance as S
from src.stance_finder import robot_geometry
from src.stance_sampling import a8_scores, draw_batch
from src.task_config import BENCH_STANCE_CFG
from src.reach_model import A8
model, data, points, c, hs = S.stance_points()
geom = robot_geometry(model)
cfg = dict(BENCH_STANCE_CFG)
SEED = 20261110
b = draw_batch(points, geom, cfg["arm"], cfg, SEED, held_heading=None)
xs, ys, qs, hd = b["xs"], b["ys"], b["qs"], b["headings"]
scores = a8_scores(xs, ys, qs, hd, points, geom, cfg["arm"])
w = scores ** 2
bench_d = np.array([S.bench_distance((x, y), c, hs) for x, y in zip(xs, ys)])
out = {"seed": SEED, "points": [list(map(float, p)) for p in points], "r_in": b["r_in"], "r_out": b["r_out"], "offset_torso_xy": list(b["offset"]),
       "batch": len(xs), "attempts": b["attempts"], "drops": b["drops"], "pedestal_redraws": b["pedestal_redraws"], "cap_hit": b["cap_hit"],
       "score": {"min": float(scores.min()), "median": float(np.median(scores)), "max": float(scores.max()), "zero_fraction": float(np.mean(scores <= 0)), "positive_fraction": float(np.mean(scores > 0))},
       "weight_sum": float(w.sum()), "base_over_bench_fraction": float(np.mean(bench_d < 0)), "base_over_bench_or_within_0.05_fraction": float(np.mean(bench_d < 0.05)),
       "dz_range": [float(b["dz"].min()), float(b["dz"].max())], "d_range": [float(b["d"].min()), float(b["d"].max())]}
top = np.argsort(-w)[:8]
out["top_by_weight"] = [{"index": int(i), "x": float(xs[i]), "y": float(ys[i]), "heading_deg": float(math.degrees(hd[i])), "pedestal": float(qs[i]),
                         "shoulder": [float(v) for v in b["shoulder"][i]], "d": float(b["d"][i]), "dz": float(b["dz"][i]), "score": float(scores[i]),
                         "bench_distance_m": float(bench_d[i])} for i in top]
Path(ROOT / "docs/reports/home_clearance_images_20261110").mkdir(parents=True, exist_ok=True)
(ROOT / "docs/reports/home_clearance_images_20261110/revision3_batch_stats.json").write_text(json.dumps(out, indent=1))
print(json.dumps({k: v for k, v in out.items() if k not in ("top_by_weight", "points")}, indent=1))
for t in out["top_by_weight"][:5]:
    print(round(t["x"], 4), round(t["y"], 4), round(t["heading_deg"], 1), round(t["pedestal"], 4), "score", round(t["score"], 3), "bench d", round(t["bench_distance_m"], 3))
