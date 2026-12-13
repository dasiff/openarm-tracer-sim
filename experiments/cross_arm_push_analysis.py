"""Cross-arm push during PLACE OVER (F6, follow-up to docs/reports/20261213_1119_arm_lag_diagnosis.md). Reads existing records only.

For each run (beaker seeds 1 to 3, no-beaker seed 1) it takes the PLACE OVER window from episode_log.csv and, per safety-filter tick
(filter recording plugin_runs/run_*.npz), places the robot's shapes with the filter's own shapes and kinematics (RobotShapes) at:
  - the RAW command (the routine's target, the record's raw) and
  - the FILTERED command (what the robot receives, the record's filtered),
and takes the gap of every left-arm shape against every right-arm shape that the touch rules check (touch.pair_rule gives the
margin; touch.gap_between gives the gap). Then:
  - the closest pair per tick in gap minus margin (raw and filtered), and the margin of that pair;
  - the KEY pair = the pair the filter names most often as its worst pair during KONG_PUSH in the window: its gap over time at the
    raw and filtered command, its closing rate at the filtered command (minus the gap's rate of change), the gap rule's allowed
    approach speed gap_rule.allowed_approach_speed(gap, margin) = approach_per_s x (gap - margin), and the filter's own left-arm ramp
    speed (record brake_speed, the look-ahead layer's speed v);
  - the right arm's joints (episode_log right_joint columns and the filter's q_meas) against TASK_CFG home_q_right.

Run (loads the robot-only MuJoCo model, so it goes through the job wrapper):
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
from src.safety_filter import braking as brk                        # noqa: E402
from src.safety_filter import config as cfgmod                      # noqa: E402
from src.safety_filter import gap_rule, touch                       # noqa: E402
from src.safety_filter.braking_math import stopping_distance        # noqa: E402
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


def pair_gaps(shapes, st):
    """{(left id, right id): (gap, margin, kind)} for every left-right pair the touch rules check, at the state st."""
    placed = shapes.place(st)
    L = [s for s in placed if s.arm == "left"]
    R = [s for s in placed if s.arm == "right"]
    out = {}
    for a in L:
        for b in R:
            rule = touch.pair_rule(a, b)
            if not isinstance(rule, touch.Rule):
                continue
            out[(a.id, b.id)] = (float(touch.gap_between(a, b)[0]), rule.margin, rule.kind)
    return out


def stoppable_speed(d, a_lim, j_lim, cap):
    """The filter's _stoppable_speed with a0 = 0 and no cushion: the largest speed (m/s, <= cap) that can stop within d (m)."""
    if d <= 0.0:
        return 0.0
    if stopping_distance(cap, 0.0, a_lim, j_lim, 0.0) <= d:
        return cap
    lo, hi = 0.0, cap
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if stopping_distance(mid, 0.0, a_lim, j_lim, 0.0) <= d:
            lo = mid
        else:
            hi = mid
    return lo


def analyse(name, ep_dir, stem, records, shapes):
    ep_rows = list(csv.DictReader(open(records / "logs" / "arm_lag" / ep_dir / "episode_log.csv")))
    t0, t1 = phase_window(ep_rows, OVER)
    z = np.load(records / "safety_filter" / "plugin_runs" / (stem + ".npz"), allow_pickle=True)
    t = z["t"]
    idx = np.where((t >= t0) & (t < t1))[0]
    status = z["status"][idx]
    wp = z["worst_pair"][idx]
    res = {"run": name, "over_window_s": [round(t0, 2), round(t1, 2)], "filter_ticks": int(idx.size),
           "status_share": {str(k): round(float(np.mean(status == k)), 3) for k in np.unique(status)}}
    kp_pairs = Counter(str(p) for p, s in zip(wp, status) if s == "KONG_PUSH" and p)
    res["worst_pair_counts_kong_push"] = kp_pairs.most_common(6)
    key = tuple(kp_pairs.most_common(1)[0][0].split("|")) if kp_pairs else None
    res["key_pair"] = "|".join(key) if key else None

    # --- geometry per tick ---
    rows = []                        # per tick: t, closest raw/fil (id, gap, margin), key raw/fil gap, margin, brake speed, tool-point numbers
    tool = brk.make_tool_fn(shapes)
    a_lim = cfgmod.derived()["effective_accel_limit"]
    j_lim, cap = float(cfgmod.BRAKING["jerk_limit_m_s3"]), float(cfgmod.BRAKING["hand_speed_cap_m_s"])
    dt = 1.0 / float(cfgmod.BRAKING["tick_hz"])
    for k in idx:
        base = dict(base_xyz=tuple(z["base"][k, :3]), base_quat=tuple(z["base"][k, 3:]), pedestal_m=float(z["pedestal"][k]),
                    finger_left=float(z["fingers"][k, 0]), finger_right=float(z["fingers"][k, 1]))
        # the ramp's own limit (braking.py _stoppable_speed): last output (filtered, previous tick) to this tick's source command, at the tool point
        st_k = RobotState(q_left=tuple(z["raw"][k, 0]), q_right=tuple(z["raw"][k, 1]), **base)
        tp = tool(np.asarray(z["filtered"][k - 1], float), st_k)[0]
        tr = tool(np.asarray(z["raw"][k], float), st_k)[0]
        d_tool = float(np.linalg.norm(tr - tp))
        vs = d_tool / dt
        v_pred = min(cap, vs, stoppable_speed(vs * dt, a_lim, j_lim, cap))
        # the same with the last SENT command (record 'sent') as the ramp's last command
        ts = tool(np.asarray(z["sent"][k - 1], float), st_k)[0]
        d_sent = float(np.linalg.norm(tr - ts))
        v_pred_sent = min(cap, d_sent / dt, stoppable_speed(d_sent, a_lim, j_lim, cap))
        pr = pair_gaps(shapes, RobotState(q_left=tuple(z["raw"][k, 0]), q_right=tuple(z["raw"][k, 1]), **base))
        pf = pair_gaps(shapes, RobotState(q_left=tuple(z["filtered"][k, 0]), q_right=tuple(z["filtered"][k, 1]), **base))
        cr = min(pr, key=lambda p: pr[p][0] - pr[p][1])
        cf = min(pf, key=lambda p: pf[p][0] - pf[p][1])
        kr = pr.get(key, (np.nan, np.nan, ""))
        kf = pf.get(key, (np.nan, np.nan, ""))
        rows.append(dict(t=float(t[k]), st=str(z["status"][k]), cr=(cr, pr[cr][0], pr[cr][1]), cf=(cf, pf[cf][0], pf[cf][1]),
                         kr=kr[0], kf=kf[0], km=kf[1], bs=float(z["brake_speed"][k, 0]), kind=kf[2], d_tool=d_tool, v_pred=v_pred, d_sent=d_sent, v_pred_sent=v_pred_sent))

    def closest(key_name, which):
        vals = [r[which] for r in rows]
        gaps = np.array([v[1] for v in vals])
        marg = np.array([v[2] for v in vals])
        ids = Counter(f"{v[0][0]}|{v[0][1]}" for v in vals)
        return {"min_gap_m": round(float(gaps.min()), 4), "min_gap_minus_margin_m": round(float((gaps - marg).min()), 4),
                "ticks_below_margin": int(np.sum(gaps < marg)), "ids": ids.most_common(3)}

    res["closest_pair_raw"] = closest("raw", "cr")
    res["closest_pair_filtered"] = closest("fil", "cf")

    # --- key pair: distance over time and release ---
    tt = np.array([r["t"] for r in rows])
    kr = np.array([r["kr"] for r in rows])
    kf = np.array([r["kf"] for r in rows])
    km = np.array([r["km"] for r in rows])
    bs = np.array([r["bs"] for r in rows])
    res["key_pair_min_gap_raw_m"] = round(float(np.nanmin(kr)), 4)
    res["key_pair_min_gap_filtered_m"] = round(float(np.nanmin(kf)), 4)
    res["key_pair_margin_m"] = round(float(np.nanmedian(km)), 4)
    res["key_pair_kind"] = rows[0]["kind"] if rows else ""
    series = []
    last = -1.0
    for r in rows:
        if r["t"] - last >= 0.5 - 1e-9:
            series.append({"t": round(r["t"], 2), "status": r["st"], "raw_gap": round(r["kr"], 4), "fil_gap": round(r["kf"], 4)})
            last = r["t"]
    res["key_pair_series_every_0_5s"] = series
    rate = -np.gradient(kf, tt)                                      # m/s, positive = closing (filtered command)
    allowed = np.array([gap_rule.allowed_approach_speed(g, m) for g, m in zip(kf, km)])
    rel = (rate > 1e-4) & np.array([r["st"] == "KONG_PUSH" for r in rows])
    res["release_ticks"] = int(rel.sum())
    if rel.sum():
        res["release_window_s"] = [round(float(tt[rel][0]), 2), round(float(tt[rel][-1]), 2)]
        res["release_closing_rate_median_m_s"] = round(float(np.median(rate[rel])), 4)
        res["release_gap_minus_margin_median_m"] = round(float(np.median(kf[rel] - km[rel])), 4)
        res["release_gap_grow_gap_rule_allowed_median_m_s"] = round(float(np.median(allowed[rel])), 3)
        res["release_ratio_closing_to_gap_rule_median"] = round(float(np.median(rate[rel] / np.maximum(allowed[rel], 1e-12))), 4)
        res["release_brake_speed_median_m_s"] = round(float(np.median(bs[rel])), 4)
        res["release_ratio_closing_to_brake_speed_median"] = round(float(np.median(rate[rel] / np.maximum(bs[rel], 1e-12))), 3)
    res["brake_speed_left_median_m_s_over"] = round(float(np.median(bs)), 4)
    dtool = np.array([r["d_tool"] for r in rows])
    vpred = np.array([r["v_pred"] for r in rows])
    if rel.sum():
        res["release_tool_distance_median_mm"] = round(1000 * float(np.median(dtool[rel])), 3)
        res["release_v_pred_median_m_s"] = round(float(np.median(vpred[rel])), 4)
        res["release_ratio_brake_to_v_pred_median"] = round(float(np.median(bs[rel] / np.maximum(vpred[rel], 1e-12))), 3)
        dsent = np.array([r["d_sent"] for r in rows])
        vps = np.array([r["v_pred_sent"] for r in rows])
        res["release_sent_tool_distance_median_mm"] = round(1000 * float(np.median(dsent[rel])), 3)
        res["release_v_pred_sent_median_m_s"] = round(float(np.median(vps[rel])), 4)
        res["release_ratio_brake_to_v_pred_sent_median"] = round(float(np.median(bs[rel] / np.maximum(vps[rel], 1e-12))), 3)
    res["a_lim_m_s2"] = round(float(a_lim), 4)
    res["jerk_m_s3"] = j_lim
    res["hand_cap_m_s"] = cap

    # --- right arm vs home ---
    ev = [r for r in ep_rows if t0 <= float(r["sim_time"]) < t1]
    rj = np.array([[float(r[f"right_joint{j}"]) for j in range(1, 8)] for r in ev])
    dev = rj - HOME_R
    res["right_arm"] = {
        "max_abs_dev_from_home_rad_per_joint": [round(float(v), 4) for v in np.max(np.abs(dev), axis=0)],
        "max_abs_dev_from_home_rad": round(float(np.max(np.abs(dev))), 4),
        "right_at_OVER_start_rad": [round(float(v), 4) for v in rj[0]],
        "home_q_right_rad": [round(float(v), 4) for v in HOME_R],
        "filter_qmeas_max_abs_dev_rad_per_joint": [round(float(v), 4) for v in np.max(np.abs(z["q_meas"][idx, 1] - HOME_R), axis=0)],
    }
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--records-root", required=True, help="data/ folder holding logs/arm_lag and safety_filter/plugin_runs")
    ap.add_argument("--only", default="", help="comma-separated run names (default all)")
    args = ap.parse_args()
    records = Path(args.records_root)
    shapes = RobotShapes(load_robot_only_model(), ROOT / sfcfg.SHAPES_FILE)
    out = []
    for name, ep_dir, stem in RUNS:
        if args.only and name not in args.only.split(","):
            continue
        r = analyse(name, ep_dir, stem, records, shapes)
        out.append(r)
        print(f"== {name}: OVER {r['over_window_s']} ticks {r['filter_ticks']} status {r['status_share']}", flush=True)
        print("  KONG_PUSH worst pairs:", r["worst_pair_counts_kong_push"][:4], "key:", r["key_pair"], r["key_pair_kind"])
        print("  closest raw:", r["closest_pair_raw"])
        print("  closest filtered:", r["closest_pair_filtered"])
        print("  key pair: min gap raw", r["key_pair_min_gap_raw_m"], "filtered", r["key_pair_min_gap_filtered_m"],
              "margin", r["key_pair_margin_m"])
        print("  release:", {k: v for k, v in r.items() if k.startswith("release")})
        print("  right arm:", r["right_arm"])
        print("  ramp check:", {k: v for k, v in r.items() if k.startswith("release_") and ("tool" in k or "v_pred" in k or "ratio_brake" in k)})
        for s in r["key_pair_series_every_0_5s"]:
            print("   ", s)
    outdir = ROOT / "data" / "logs" / "cross_arm_push"
    outdir.mkdir(parents=True, exist_ok=True)
    tmp = outdir / "summary.json.tmp"
    tmp.write_text(json.dumps(out, indent=1, default=str))
    tmp.replace(outdir / "summary.json")
    print("wrote", outdir / "summary.json")


if __name__ == "__main__":
    main()
