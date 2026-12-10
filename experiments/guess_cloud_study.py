"""Guess clouds at the end of each try, for two failed self-orientation starts (navigation stage 6, Part B3). READ-ONLY: it changes no procedure.

    python experiments/guess_cloud_study.py --out <output folder> --picture <png path>

It reruns start 14 (realistic) and start 25 (harsh) of experiments/self_orientation_check.py with the SAME seeds (the same starts, the same noise),
and records the guess cloud each time a try ends (after the full turn, before the retry drive) and at the stop. The first rerun is checked against
the saved study row (same outcome and error), so the snapshots are from the same run. The pictures show each cloud over the localization map,
with the true pose (ORACLE, this script only), the best estimate, and the look-alike clusters.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import self_orientation_check as soc  # noqa: E402
from src.localization_map import OCCUPIED, base_rest_height, load_or_build_localization_map  # noqa: E402
from src.self_orientation import SelfOrientation, clusters, cluster_share, good_fit_share  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

STARTS = ((14, "realistic"), (25, "harsh"))   # (index in the study, level), as in the saved study JSON
SNAPSHOTS = []                                   # filled while a start runs
CURRENT = {"index": None, "truth": None}


def _record(self, label):
    est = self.loc.estimate()
    pose = (est["x_m"], est["y_m"], est["heading_rad"])
    share = cluster_share(self.loc.particles, self.loc.weights, pose, float(self.so["cluster_position_m"]),
                          float(self.so["cluster_heading_deg"]))
    found = clusters(self.loc.particles, self.loc.weights, float(self.so["look_alike_bin_m"]), float(self.so["look_alike_min_share"]))
    truth = CURRENT["truth"]                       # ORACLE (this script only): the diagnostics against the true pose
    near_truth = cluster_share(self.loc.particles, self.loc.weights, truth, 0.25, 10.0)
    scan = self._latest_scan()
    fit_truth, _ = good_fit_share(self.maps, self.lidar, truth, scan, float(self.so["good_fit_range_m"]))
    fit_est, _ = good_fit_share(self.maps, self.lidar, pose, scan, float(self.so["good_fit_range_m"]))
    SNAPSHOTS.append({"index": CURRENT["index"], "label": label, "try": self.tries, "time_s": round(self.time_s, 2),
                      "particles": self.loc.particles.copy(), "weights": self.loc.weights.copy(),
                      "estimate": pose, "cluster_share": round(share, 4), "share_near_truth_25cm_10deg": round(near_truth, 4),
                      "good_fit_at_truth": round(fit_truth, 4), "good_fit_at_estimate": round(fit_est, 4), "phase": self.loc.phase,
                      "clusters": [(round(s, 3), round(x, 3), round(y, 3)) for s, x, y in found],
                      "turn_done_deg": round(math.degrees(self.turn_done_rad), 1), "state": self.state})


ORIG_END_TRY = SelfOrientation._end_try
ORIG_STOP = SelfOrientation._stop


def _end_try_snapshot(self):
    _record(self, f"end of try {self.tries} (turn {round(math.degrees(self.turn_done_rad))} deg)")
    ORIG_END_TRY(self)


def _stop_snapshot(self, reason):
    if not (SNAPSHOTS and SNAPSHOTS[-1]["time_s"] == round(self.time_s, 2)):   # the stop after a try's end is the same cloud: not drawn twice
        _record(self, f"stop: {reason}")
    ORIG_STOP(self, reason)


SelfOrientation._end_try = _end_try_snapshot
SelfOrientation._stop = _stop_snapshot


def draw_panel(ax, maps, snap, truth, title, size=8):
    meta = maps["meta"]
    ny, nx = meta["shape"]
    cell = meta["cell_m"]
    extent = [meta["x0"], meta["x0"] + nx * cell, meta["y0"], meta["y0"] + ny * cell]
    ax.imshow(maps["state"] == OCCUPIED, origin="lower", extent=extent, cmap="Greys", vmin=0, vmax=1.6, interpolation="nearest")
    ax.contour(np.linspace(extent[0] + cell / 2, extent[1] - cell / 2, nx), np.linspace(extent[2] + cell / 2, extent[3] - cell / 2, ny),
               maps["start_mask"].astype(float), levels=[0.5], colors="tab:blue", linewidths=0.6)
    p = snap["particles"]
    w = snap["weights"]
    ax.scatter(p[:, 0], p[:, 1], s=5, c="tab:orange", alpha=0.6, linewidths=0)
    for s, x, y in snap["clusters"]:
        ax.scatter([x], [y], s=60, facecolors="none", edgecolors="tab:purple", linewidths=1.2)
    ax.scatter([truth[0]], [truth[1]], marker="*", s=160, c="black", zorder=5, label="true pose (oracle)")
    ax.arrow(truth[0], truth[1], 0.25 * math.cos(truth[2]), 0.25 * math.sin(truth[2]), color="black", width=0.02, zorder=6)
    est = snap["estimate"]
    ax.scatter([est[0]], [est[1]], marker="x", s=90, c="tab:red", zorder=5, label="best estimate")
    ax.set_title(title, fontsize=size, pad=4)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=6)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--picture", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    soc.ARGS = argparse.Namespace(out=str(out))
    t0 = time.time()
    sim = soc.lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = soc.clear_radius_report(sim.model)
    clear_radius = radius["clear_radius_m"]
    count = sum(n for _, n in soc.LEVELS)
    accepted, _ = soc.sample_starts_parking_rule(sim, base_z, maps, clear_radius, count, soc.START_SEED)
    saved = json.loads((ROOT / "data/nav9_so_check/self_orientation_check.json").read_text())
    saved_rows = {r["index"]: r for r in saved["rows"]}
    result = {"map_source": source, "starts": []}
    panels = []
    for index, level in STARTS:
        CURRENT["index"] = index
        SNAPSHOTS.clear()
        s = accepted[index]
        CURRENT["truth"] = s["pose"]
        row = soc.run_random(sim, maps, base_z, index, level, s["pose"], (7000 + index, 8000 + index, 9000 + index), clear_radius)
        ref = saved_rows[index]
        same = (row["success"] == ref["success"] and row["tries"] == ref["tries"] and row["hand_err_cm"] == ref["hand_err_cm"]
                and row["status"] == ref["status"])
        truth = s["pose"]
        entry = {"index": index, "level": level, "start_xy_h_deg": row["start_xy_h_deg"], "reason": row["reason"], "tries": row["tries"],
                 "success": row["success"], "matches_saved_study_row": bool(same), "snapshots": []}
        for snap in SNAPSHOTS:
            ecm, ehd = soc.error_to_truth((snap["estimate"][0], snap["estimate"][1], snap["estimate"][2]), truth)
            entry["snapshots"].append({"label": snap["label"], "time_s": snap["time_s"], "state": snap["state"], "phase": snap["phase"],
                                       "cluster_share": snap["cluster_share"], "clusters": snap["clusters"],
                                       "share_near_truth_25cm_10deg": snap["share_near_truth_25cm_10deg"],
                                       "good_fit_at_truth": snap["good_fit_at_truth"], "good_fit_at_estimate": snap["good_fit_at_estimate"],
                                       "estimate_error_cm": round(100 * ecm, 2), "estimate_heading_err_deg": round(ehd, 2)})
            np.savez_compressed(out / f"snapshot_{index:02d}_{len(panels) % 100:02d}.npz", particles=snap["particles"], weights=snap["weights"])
            panels.append((index, snap, truth))
        result["starts"].append(entry)
        print(f"start {index} ({level}): reason {row['reason']}, tries {row['tries']}, matches saved row: {same}, "
              f"snapshots {len(SNAPSHOTS)}", flush=True)
    result["time_s"] = round(time.time() - t0, 1)
    target = out / "guess_cloud_study.json"
    tmp = target.with_suffix(".tmp.json")
    tmp.write_text(json.dumps(result, indent=1))
    tmp.replace(target)
    cols = max(sum(1 for p in panels if p[0] == idx) for idx, _ in STARTS)
    fig, axes = plt.subplots(len(STARTS), cols, figsize=(4.4 * cols, 5.2 * len(STARTS)), squeeze=False)
    for r, (index, level) in enumerate(STARTS):
        mine = [p for p in panels if p[0] == index]
        for c in range(cols):
            ax = axes[r][c]
            if c >= len(mine):
                ax.axis("off")
                continue
            _, snap, truth = mine[c]
            draw_panel(ax, maps, snap, truth, f"start {index} ({level}), {snap['label']}\n"
                       f"t {snap['time_s']} s, clusters {len(snap['clusters'])}, best share {snap['cluster_share']}, "
                       f"weight near truth {snap['share_near_truth_25cm_10deg']}\n"
                       f"good fit at truth {snap['good_fit_at_truth']}, at estimate {snap['good_fit_at_estimate']}", size=7)
    axes[0][0].legend(loc="upper left", fontsize=6)
    fig.suptitle("Guess clouds at the end of each try (orange dots), purple rings = look-alike clusters; map: dark = solid, blue line = start mask",
                 fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.97), h_pad=3.0)
    fig.savefig(args.picture, dpi=110)
    print(f"wrote {target} and {args.picture} ({result['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
