"""Scratch: why the synthetic single-object fraction kept is ~50 % (2026-11-10)."""
import sys, copy
import numpy as np
sys.path.insert(0, ".")
from src.edge_sampling import pieces_for, draw_stances, region
from src.task_config import BENCH_STANCE_CFG
from experiments.edge_sampling_test import geom_synthetic, cfg_test
geom = geom_synthetic(); cfg = cfg_test()
edge = {"furniture": "bench", "edge": 0, "side": "-y", "p0": (-1.0, 0.0), "p1": (1.0, 0.0), "n": (0.0, -1.0), "length": 2.0, "top_z": 0.72}
obj = {"name": "b", "points": [{"kind": "fixed", "p": (0.2, 0.3, 1.20)}, {"kind": "fixed", "p": (0.2, 0.3, 1.25)}], "edges": [edge], "pick": (0.2, 0.3, 1.22), "place": (0.2, 0.3, 1.22), "mid": (0.2, 0.3, 1.22)}
pc = pieces_for([obj], geom, "left", cfg)
for p in pc:
    if p["feasible"]:
        print("rect", np.round(p["rect"], 4), "area %.4f" % p["area"], "feasible pts", p["feasible_points"])
        xmin, xmax, ymin, ymax = p["rect"]
        # fraction inside per pedestal, on a fine grid over the rect
        X, Y = np.meshgrid(np.linspace(xmin, xmax, 300), np.linspace(ymin, ymax, 300))
        X, Y = X.ravel(), Y.ravel()
        for q in (0.05, 0.15, 0.25):
            ok = region(X, Y, np.full(len(X), q), [obj], geom, "left", cfg)[0]
            print(f"pedestal {q}: fraction of rect inside {ok.mean():.3f}")
d = draw_stances(pc, [obj], geom, "left", cfg, seed=11)
print("draw fraction", len(d["xs"]) / d["attempts"], "attempts", d["attempts"])
