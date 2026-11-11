# Comparison (no draws, no checks): A8 and A9 scores of the 11 full-checked stances, the failure boundaries, and the reach-count plot.
import json, sys, math
from pathlib import Path
ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "experiments")); sys.path.insert(0, str(ROOT / "scratch/home_clearance_images"))
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import show_home_clearance as S
from src.stance_finder import robot_geometry
from src.reach_model import arm_params, shoulder_height, predict_count_asym, A8
from reach_model_fit_asym import count_a9
from reach_model_fit import load_counts, cell_coords
from src.task_config import TASK_CFG
model, data, points, c, hs = S.stance_points()
geom = robot_geometry(model)
sx, sy, _ = geom["shoulder"]["left"]
P = np.array(points)
a9 = json.loads((ROOT / "docs/reports/reach_model_fit_a9.json").read_text())["A9_near_far_distance_term"]
A9P = (a9["C_bins"], a9["r0_m"], a9["sigma_near_m"], a9["sigma_far_m"], a9["sigma_theta_neg_rad"], a9["sigma_theta_neg_per_m_rad"], a9["sigma_theta_pos_rad"], a9["sigma_theta_pos_per_m_rad"])
A9Z = a9["z_cut_m"]
A8P, A8Z = arm_params("left")
def scores(x, y, h, q):
    cs, sn = math.cos(h), math.sin(h)
    Sx, Sy = x + cs * sx - sn * sy, y + sn * sx + cs * sy
    Sz = float(shoulder_height(geom, "left", q))
    out8, out9, dists = [], [], []
    for j in range(len(P)):
        dx, dy, dz = P[j, 0] - Sx, P[j, 1] - Sy, P[j, 2] - Sz
        r = math.sqrt(dx * dx + dy * dy + dz * dz)
        xl, yl = cs * dx + sn * dy, -sn * dx + cs * dy
        th = math.atan2(yl, xl)
        out8.append(float(predict_count_asym(r, th, dz, A8P, A8Z)))
        out9.append(float(count_a9(np.array(r), np.array(th), np.array(dz), A9P, A9Z)))
        dists.append(r)
    return min(out8), min(out9), dists
rows = json.loads((ROOT / "docs/reports/home_clearance_images_20261110/comparison_draws.json").read_text())["rows"]
# the passing stance of the selection record
rec = json.loads((ROOT / "data/logs/sampler_records/sampler_2986646089.json").read_text())
for d in rec["draws"]:
    rows.append({"source": "selection record seed 2986646089", "draw": d["draw"], "x": d["x"], "y": d["y"], "heading": d["heading"], "pedestal": d["pedestal"],
                 "A8_score": d["score"], "ok": d["ok"], "failed": d["failed"], "reason": d["reason"], "check_s": d["seconds"]})
table = []
seen = set()
for r in rows:
    key = (round(r["x"], 4), round(r["y"], 4), round(r["pedestal"], 4))
    if key in seen:
        continue
    seen.add(key)
    s8, s9, dd = scores(r["x"], r["y"], r["heading"], r["pedestal"])
    table.append({"source": r["source"], "draw": r["draw"], "x": r["x"], "y": r["y"], "pedestal": r["pedestal"], "pick_m": dd[0], "place_m": dd[1],
                  "result": "PASS" if r["ok"] else "FAIL", "failing": ",".join(r["failed"]) if r["failed"] else "", "A8_score_recomputed": s8, "A8_score_stored": r["A8_score"], "A9_score": s9,
                  "reason": r.get("reason") or "", "check_s": r.get("check_s")})
fails = lambda name: [t for t in table if name in t["failing"]]
place_fail = [t["place_m"] for t in fails("placed_beaker")]
ik_fail = [t for t in fails("ik")]
passes = [t for t in table if t["result"] == "PASS"]
bounds = {"placed_beaker_failures_place_m_range": [min(place_fail), max(place_fail)] if place_fail else None,
          "placed_beaker_largest_failing_place_m": max(place_fail) if place_fail else None,
          "ik_smallest_failing_pick_m": min(t["pick_m"] for t in ik_fail) if ik_fail else None, "ik_smallest_failing_place_m": min(t["place_m"] for t in ik_fail) if ik_fail else None,
          "ik_failing_place_m": sorted(round(t["place_m"], 4) for t in ik_fail),
          "passes_pick_m": [round(t["pick_m"], 4) for t in passes], "passes_place_m": [round(t["place_m"], 4) for t in passes],
          "home_clearance_failing_place_m": sorted(round(t["place_m"], 4) for t in fails("home_clearance"))}
r0_9, sn9, sf9, r0_8, sr8 = a9["r0_m"], a9["sigma_near_m"], a9["sigma_far_m"], A8["r0"], A8["sr"]
near = {"A9_50pct_r_m": r0_9 - sn9 * math.sqrt(math.log(2)), "A9_10pct_r_m": (r0_9 - sn9 * math.sqrt(math.log(10))) if r0_9 - sn9 * math.sqrt(math.log(10)) > 0 else None,
        "A9_fraction_at_r0_minus_r_at_r_0": math.exp(-(r0_9 / sn9) ** 2), "A8_50pct_r_m": r0_8 - sr8 * math.sqrt(math.log(2)), "A8_10pct_r_m": r0_8 - sr8 * math.sqrt(math.log(10))}
out = {"table": table, "boundaries": bounds, "near_side": near, "A9": a9, "A8_held_out": json.loads((ROOT / "docs/reports/reach_model_fit_asym.json").read_text())["forms"]["A8 asymmetric bearing, widths linear in z (8 parameters)"]["held_out_slices"], "A9_held_out": a9["held_out_slices"]}
(ROOT / "docs/reports/refit_a9_20261110/comparison.json").write_text(json.dumps(out, indent=1, default=float))
for t in table:
    print(f"{t['source'][:12]} {t['draw']:>2} x {t['x']:.4f} y {t['y']:.4f} ped {t['pedestal']:.4f} pick {t['pick_m']:.4f} place {t['place_m']:.4f} {t['result']} {t['failing']:<15} A8 {t['A8_score_recomputed']:.3f} (stored {t['A8_score_stored']:.3f}) A9 {t['A9_score']:.3f}")
print(json.dumps(bounds, indent=1)); print(json.dumps(near, indent=1))
# plot: mean reachable-bin count per 2 cm bin of r, cells in the task's bearing (|theta| <= 45 deg) and height (z in [-0.40, -0.10] m) ranges
cnt, origin = load_counts()
d, th, z, iz = cell_coords(cnt, origin)
y = cnt.ravel().astype(float)
r_all = np.hypot(d, z)
sel = (np.abs(th) <= math.pi / 4) & (z >= -0.40) & (z <= -0.10)
edges = np.arange(0.0, 1.0 + 1e-9, 0.02)
mid = 0.5 * (edges[1:] + edges[:-1])
obs, m8, m9, n = [], [], [], []
p8 = predict_count_asym(r_all[sel], th[sel], z[sel], A8P, A8Z)
p9 = count_a9(r_all[sel], th[sel], z[sel], A9P, A9Z)
for lo, hi in zip(edges[:-1], edges[1:]):
    k = (r_all[sel] >= lo) & (r_all[sel] < hi)
    n.append(int(k.sum()))
    obs.append(float(y[sel][k].mean()) if k.sum() else np.nan)
    m8.append(float(p8[k].mean()) if k.sum() else np.nan)
    m9.append(float(p9[k].mean()) if k.sum() else np.nan)
fig, ax = plt.subplots(figsize=(8, 4.8))
ax.plot(mid, obs, "o-", color="#222", ms=4, label="maps: mean reachable bins (2 cm bins)")
ax.plot(mid, m8, "-", color="#1f77b4", label="A8 (mean over the same cells)")
ax.plot(mid, m9, "-", color="#d62728", label="A9 (mean over the same cells)")
ax.axvline(0.0497, color="#2ca02c", ls=":", label="r_in = 0.0497 m")
ax.axvline(r0_8, color="#1f77b4", ls="--", lw=1, label=f"A8 r0 = {r0_8:.3f} m")
ax.axvline(r0_9, color="#d62728", ls="--", lw=1, label=f"A9 r0 = {r0_9:.3f} m")
ax.set_xlim(0, 1.0); ax.set_xlabel("3D distance from the left shoulder, r (m)"); ax.set_ylabel("reachable approach bins (of 12)")
ax.set_title("Reach maps vs A8 and A9; |bearing| <= 45 deg, z in [-0.40, -0.10] m", fontsize=10); ax.legend(fontsize=8)
fig.tight_layout(); fig.savefig(ROOT / "docs/reports/refit_a9_20261110/reach_count_vs_r.png", dpi=110)
print("cells in range", int(sel.sum()), "PNG saved", flush=True)
