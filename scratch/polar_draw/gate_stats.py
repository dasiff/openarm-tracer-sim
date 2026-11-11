# Read-only measurement: the body-check gate on a drawn batch (no full check). Time per body check, gate failures and their colliding pairs.
import json, sys, time, math
from pathlib import Path
from collections import Counter
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import numpy as np
import show_home_clearance as S
from src.full_check import FullCheck
from src.stance_finder import robot_geometry
from src.stance_sampling import draw_batch
from src.task_config import BENCH_STANCE_CFG, TASK_CFG
from src.bench_stance import load_maps
N_TIME = int(sys.argv[1]) if len(sys.argv) > 1 else 200
N_GATE = int(sys.argv[2]) if len(sys.argv) > 2 else 2000
model, data, points, c, hs = S.stance_points()
geom = robot_geometry(model)
fc = FullCheck(maps={**load_maps(ROOT / "data/reach_map")}, task_cfg=TASK_CFG, maps_dir=str(ROOT / "data/reach_map"))
cfg = dict(BENCH_STANCE_CFG)
b = draw_batch(points, geom, cfg["arm"], cfg, 20261110, held_heading=None)
xs, ys, qs, hd = b["xs"], b["ys"], b["qs"], b["headings"]
limit = fc.cfg["body_clearance"]
times, pairs, fails = [], Counter(), 0
dists = []
t_all = time.time()
for i in range(min(N_GATE, len(xs))):
    st = (float(xs[i]), float(ys[i]), float(hd[i]), float(qs[i]))
    t0 = time.perf_counter()
    bd, pair = fc.clear.body_distance(st)
    times.append(time.perf_counter() - t0)
    dists.append(bd)
    if bd <= limit:
        fails += 1
        pairs[pair] += 1
out = {"stances_checked": min(N_GATE, len(xs)), "time_checked": len(times), "time_per_check_s": {"mean": float(np.mean(times[:N_TIME])), "max": float(np.max(times[:N_TIME])), "n": min(N_TIME, len(times))},
       "gate_failures": fails, "gate_fail_fraction": fails / max(1, len(times)), "limit_m": limit,
       "top_pairs": pairs.most_common(15), "min_distance_m": float(np.min(dists)), "wall_s": time.time() - t_all}
Path(ROOT / "docs/reports/home_clearance_images_20261110").mkdir(parents=True, exist_ok=True)
(ROOT / "docs/reports/home_clearance_images_20261110/gate_stats.json").write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=1))
