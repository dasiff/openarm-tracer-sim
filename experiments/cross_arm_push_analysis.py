"""Cross-arm push during PLACE OVER (F6, follow-up to docs/reports/20261213_1119_arm_lag_diagnosis.md). Reads existing records only.

For each run (beaker seeds 1 to 3, no-beaker seed 1) it takes the PLACE OVER window from episode_log.csv and, per safety-filter tick
(filter recording plugin_runs/run_*.npz):
  - places the robot's shapes at the RAW command (the routine's target) and at the FILTERED command (what the robot receives) with
    the filter's own shapes and kinematics (RobotShapes, touch.gap_between), and takes the gap of every left-arm shape against every
    right-arm shape that the touch rules check, with each pair's margin (touch.pair_rule; config MARGINS);
  - reports the closest pair per tick (in gap minus margin), the status share and the pair counts of the filter's own record;
  - measures the right arm's joints (episode_log right_joint columns and the filter's q_meas) against TASK_CFG home_q_right;
  - for the dominant closest pair at the filtered command: the closing speed (minus the gap's rate of change) against the gap rule's
    allowed approach speed gap_rule.allowed_approach_speed(gap, margin) = approach_per_s x (gap - margin).

Run (the robot-only MuJoCo model is loaded, so it goes through the job wrapper):
  SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh <log> python experiments/cross_arm_push_analysis.py --records-root <data dir>
--records-root is the data/ folder that holds logs/arm_lag/ and safety_filter/plugin_runs/ (the arm-lag worktree's data/).
Writes <repo>/data/logs/cross_arm_push/summary.json and prints the tables used in the report.
"""
import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import task_config as tc                                   # noqa: E402
from src.safety_filter import config as sfcfg                       # noqa: E402
from src.safety_filter import gap_rule, touch                       # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model     # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState        # noqa: E402

# name, episode folder under logs/arm_lag, filter recording (stem under safety_filter/plugin_runs)
RUNS = [
    ("seed1_beaker", "20261213_043047_seed1_beaker", "run_20261213_094044"),
    ("seed2_beaker", "20261213_043047_seed2_beaker", "run_20261213_095213"),
    ("seed3_beaker", "20261213_043047_seed3_beaker", "run_20261213_100203"),
    ("seed1_nobeaker", "20261213_043047_seed1_nobeaker", "run_20261213_103540"),
]
OVER = "3/3 PLACE: OVER"
DOWN = "3/3 PLACE: DOWN"
HOME_R = np.array(tc.TASK_CFG["home_q_right"], float)               # rad, the right arm's home (zombie) pose


def phase_window(rows, name):
    """(start, end) sim time of a phase: the first row with that phase and the first row of the next phase."""
    start = end = None
    for r in rows:
        if start is None and r["phase"].startswith(name):
            start = float(r["sim_time"])
        elif start is not None and not r["phase"].startswith(name):
            end = float(r["sim_time"])
            break
    return start, end


def closest_pairs(L, R):
    """For every checked left-right pair: (gap - margin, gap, margin, left id, right id). Exempt pairs are skipped."""
    out = []
    for a in L:
        for b in R:
            rule = touch.pair_rule(a, b)
            if not isinstance(rule, touch.Rule):
                continue
            g = float(touch.gap_between(a, b)[0])
            out.append((g - rule.margin, g, rule.margin, a.id, b.id, rule.kind))
    return out


def analyse(name, ep_dir, stem, records, shapes):
    ep_rows = list(csv.DictReader(open(records / "logs" / "arm_lag" / ep_dir / "episode_log.csv")))
    t0, t1 = phase_window(ep_rows, OVER)
    z = np.load(records / "safety_filter" / "plugin_runs" / (stem + ".npz"), allow_pickle=True)
    t = z["t"]
    idx = np.where((t >= t0) & (t < t1))[0]
    status = z["status"][idx]
    wp = z["worst_pair"][idx]
    res = {"run": name, "over_window_s": [t0, t1], "filter_ticks": int(idx.size),
           "status_share": {k: round(float(np.mean(status == k)), 3) for k in np.unique(status)}}
    res["worst_pair_counts_kong_push"] = Counter(p for p, s in zip(wp, status) if s == "KONG_PUSH" and p).most_common(8)

    # --- geometry per tick: raw command and filtered command ---
    cl_raw, cl_fil, closest_fil_ids, closest_raw_ids = [], [], [], []
    gap_pair_fil = {}
    for k in idx:
        for label, q, store in (("raw", z["raw"][k], cl_raw), ("fil", z["filtered"][k], cl_fil)):
            st = RobotState(base_xyz=tuple(z["base"][k, :3]), base_quat=tuple(z["base"][k, 3:]), pedestal_m=float(z["pedestal"][k]),
                            q_left=tuple(q[0]), q_right=tuple(q[1]),
                            finger_left=float(z["fingers"][k, 0]), finger_right=float(z["fingers"][k, 1]))
            placed = shapes.place(st)
            L = [s for s in placed if s.arm == "left"]
            R = [s for s in placed if s.arm == "right"]
            pairs = closest_pairs(L, R)
            best = min(pairs, key=lambda p: p[0])
            store.append((float(t[k]), best[0], best[1], best[2], best[3], best[4], best[5]))
            if label == "fil":
                gap_pair_fil[(best[3], best[4])] = gap_pair_fil.get((best[3], best[4]), 0) + 1
    cr = np.array([(c[0], c[1], c[2]) for c in cl_raw])
    cf = np.array([(c[0], c[1], c[2]) for c in cl_fil])
    res["closest_pair_raw"] = {"min_gap_m": round(float(cr[:, 1].min()), 4), "min_gap_minus_margin_m": round(float(cr[:, 1].min() - 0.03), 4)}
    res["closest_pair_filtered"] = {"min_gap_m": round(float(cf[:, 1].min()), 4),
                                    "min_gap_minus_margin_m": round(float((cf[:, 1] - cf[:, 2]).min()), 4),
                                    "ticks_below_margin": int(np.sum(cf[:, 1] < cf[:, 2]))}
    res["margins_filtered_closest"] = dict(Counter(round(float(c[3]), 3) for c in cl_fil))
    res["closest_pair_ids_filtered"] = Counter(f"{c[4]}|{c[5]}" for c in cl_fil).most_common(6)
    res["closest_pair_ids_raw"] = Counter(f"{c[4]}|{c[5]}" for c in cl_raw).most_common(6)
    res["closest_kinds_filtered"] = dict(Counter(c[6] for c in cl_fil))

    # --- distance over time (filtered command), every 0.5 s ---
    series = []
    last = -1.0
    for c_raw, c_fil in zip(cl_raw, cl_fil):
        if c_fil[0] - last >= 0.5 - 1e-9:
            series.append({"t": round(c_fil[0], 2), "raw_gap": round(c_raw[1], 4), "fil_gap": round(c_fil[1], 4),
                           "fil_pair": f"{c_fil[4]}|{c_fil[5]}"})
            last = c_fil[0]
    res["gap_series_every_0_5s"] = series

    # --- release speed: closing rate of the dominant filtered pair vs the gap rule ---
    dom = max(gap_pair_fil, key=gap_pair_fil.get)
    tt = np.array([c[0] for c in cl_fil])
    gg = np.array([c[1] for c in cl_fil])
    mm = np.array([c[2] for c in cl_fil])
    pid = [(c[4], c[5]) for c in cl_fil]
    same = np.array([p == dom for p in pid])
    rate = -np.gradient(gg, tt)                                       # m/s, positive = closing
    allowed = np.array([gap_rule.allowed_approach_speed(g, m) for g, m in zip(gg, mm)])
    res["dominant_pair_filtered"] = f"{dom[0]}|{dom[1]}"
    rel = same & (rate > 1e-4) & (gg < 0.2)
    res["release_ticks"] = int(rel.sum())
    if rel.sum():
        res["release_closing_rate_median_m_s"] = round(float(np.median(rate[rel])), 4)
        res["release_gap_minus_margin_median_m"] = round(float(np.median(gg[rel] - mm[rel])), 5)
        res["release_allowed_speed_median_m_s"] = round(float(np.median(allowed[rel])), 4)
        res["release_ratio_closing_over_allowed_median"] = round(float(np.median(rate[rel] / np.maximum(allowed[rel], 1e-12))), 3)
        res["release_window_s"] = [round(float(tt[rel][0]), 2), round(float(tt[rel][-1]), 2)]
    # filter's own speed record (brake layer ramp speed) for comparison
    res["brake_speed_left_median_m_s"] = round(float(np.median(z["brake_speed"][idx, 0])), 4)

    # --- right arm vs home ---
    ev = [r for r in ep_rows if t0 <= float(r["sim_time"]) < t1]
    rj = np.array([[float(r[f"right_joint{j}"]) for j in range(1, 8)] for r in ev])
    dev = rj - HOME_R
    res["right_arm_episode_log"] = {
        "max_abs_dev_from_home_rad_per_joint": [round(float(v), 4) for v in np.max(np.abs(dev), axis=0)],
        "max_abs_dev_from_home_rad": round(float(np.max(np.abs(dev))), 4),
        "end_dev_rad": [round(float(v), 4) for v in dev[-1]],
        "home_q_right_rad": [round(float(v), 4) for v in HOME_R],
        "right_at_OVER_start_rad": [round(float(v), 4) for v in rj[0]],
    }
    qm = z["q_meas"][idx, 1]
    res["right_arm_filter_qmeas_max_abs_dev_rad_per_joint"] = [round(float(v), 4) for v in np.max(np.abs(qm - HOME_R), axis=0)]
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--records-root", required=True, help="data/ folder holding logs/arm_lag and safety_filter/plugin_runs")
    ap.add_argument("--only", default="", help="comma-separated run names (default all)")
    args = ap.parse_args()
    records = Path(args.records_root)
    model = load_robot_only_model()
    shapes = RobotShapes(model, ROOT / sfcfg.SHAPES_FILE)
    out = []
    for name, ep_dir, stem in RUNS:
        if args.only and name not in args.only.split(","):
            continue
        r = analyse(name, ep_dir, stem, records, shapes)
        out.append(r)
        print(f"== {name}: OVER {r['over_window_s']} ticks {r['filter_ticks']} status {r['status_share']}", flush=True)
        print("  KONG_PUSH worst pairs:", r["worst_pair_counts_kong_push"][:5])
        print("  closest left-right pair, filtered:", r["closest_pair_filtered"], "ids:", r["closest_pair_ids_filtered"][:4])
        print("  closest left-right pair, raw:", r["closest_pair_raw"], "ids:", r["closest_pair_ids_raw"][:4])
        print("  margins of closest pair:", r["margins_filtered_closest"], "kinds:", r["closest_kinds_filtered"])
        print("  dominant filtered pair:", r.get("dominant_pair_filtered"), "release ticks", r.get("release_ticks"),
              "closing median", r.get("release_closing_rate_median_m_s"), "allowed median", r.get("release_allowed_speed_median_m_s"),
              "ratio", r.get("release_ratio_closing_over_allowed_median"), "gap-margin", r.get("release_gap_minus_margin_median_m"))
        print("  right arm (episode log):", r["right_arm_episode_log"])
        print("  right arm (filter q_meas) max dev:", r["right_arm_filter_qmeas_max_abs_dev_rad_per_joint"])
        for s in r["gap_series_every_0_5s"]:
            print("   ", s)
    outdir = ROOT / "data" / "logs" / "cross_arm_push"
    outdir.mkdir(parents=True, exist_ok=True)
    tmp = outdir / "summary.json.tmp"
    tmp.write_text(json.dumps(out, indent=1, default=str))
    tmp.replace(outdir / "summary.json")
    print("wrote", outdir / "summary.json")


if __name__ == "__main__":
    main()
