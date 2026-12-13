"""Arm lag summary across runs (numpy only, no simulator): per run and phase, the gap between the PRE-filter source command
(episode_log.csv cmd_<side>_joint<j>, the routine's own command before the safety filter, sag trim and bridge), the POST-filter target
(tick.csv src_, the target after the safety filter), the bridge output (out_) and the measured joint (meas_).

Run:  python experiments/arm_lag_summary.py <run folder> [<run folder> ...]
Prints one table per run: phase, joint, pre-filter stop time, measured settle time, delay, max pre-filter gap, max post-filter gap,
bridge-to-measured gap, the joint's closing speed in the release, the force saturation, the hard-limit and buffer distance (min),
and the BACK residual at the phase end. Writes <folder>/arm_lag_summary.json.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

PHASES = ("PLACE: OVER", "PLACE: DOWN", "PLACE: OPEN", "PLACE: LIFT", "PLACE: BACK")
JOINTS = range(1, 8)


def phase_windows(folder):
    rows = list(csv.DictReader(open(Path(folder) / "episode_log.csv")))
    import re
    seq = []
    for r in rows:
        m = re.search(r"((?:PICK|PLACE|NAV): [A-Z_ ]+?)\s*(?:\[|$)", r["phase"].strip())
        seq.append((float(r["sim_time"]), m.group(1).strip() if m else r["phase"].strip()))
    out = {}
    for i, (t, name) in enumerate(seq):
        if name in PHASES and name not in out:
            t_end = next((t2 for t2, n2 in seq[i + 1:] if n2 != name), seq[-1][0])
            out[name] = (t, t_end)
    return out, rows


def summarize(folder):
    folder = Path(folder)
    meta = json.load(open(folder / "meta.json"))
    d = np.genfromtxt(folder / "tick.csv", delimiter=",", names=True)
    t = d["time"]
    win, rows = phase_windows(folder)
    et = np.array([float(r["sim_time"]) for r in rows])
    res = {"folder": str(folder), "seed": meta["seed"], "remove_at_s": meta["remove_at_s"], "phases": {}}
    print(f"## {folder.name}  seed {meta['seed']}  beaker removed at {meta['remove_at_s']}")
    for name in PHASES:
        if name not in win:
            continue
        t0, t1 = win[name]
        m = (t >= t0) & (t <= t1)
        tt = t[m]
        sel = {}
        print(f"\n### {name}: {t0:.2f} to {t1:.2f} s ({t1 - t0:.2f} s)")
        print("| joint | pre-filter stop (s) | measured settled (s) | delay (s) | max pre-filter gap (rad) | max post-filter gap (rad) | max bridge-measured gap (rad) | release speed (rad/s) | qfrc max / range (Nm) | sat ticks | limit min (mrad) | buffer min (mrad) | end residual pre-filter (rad) |")
        print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
        for j in JOINTS:
            pre = np.interp(tt, et, np.array([float(r[f"cmd_left_joint{j}"]) for r in rows]))
            pre_end = float(np.interp(t1 - 0.1, et, np.array([float(r[f"cmd_left_joint{j}"]) for r in rows])))
            meas = d[f"meas_L{j}"][m]
            post = d[f"src_L{j}"][m]
            out = d[f"out_L{j}"][m]
            qf = d[f"qfrc_L{j}"][m]
            lim = d[f"lim_L{j}"][m] * 1000
            buf = d[f"buf_L{j}"][m] * 1000
            fr = np.asarray(meta["force_range"]["left"])[j - 1]
            # the source's plateau: the first time in the phase from which the pre-filter command stays within 2 mrad for 0.5 s
            k_plat = None
            for k in range(len(tt)):
                later = pre[k:]
                tk = tt[k:]
                ok = tk <= tk[0] + 0.5
                if np.any(ok) and tk[ok][-1] - tk[0] >= 0.45 and np.max(np.abs(later[ok] - later[0])) < 0.002:
                    k_plat = k
                    break
            final = float(pre[k_plat]) if k_plat is not None else pre_end
            stop_t = float(tt[k_plat]) if k_plat is not None else float(tt[-1])
            # settle search runs up to 3 s past the phase end (the filter releases the target after the source has stopped)
            mx = (t >= stop_t) & (t <= t1 + 3.0)
            tx, mex = t[mx], d[f"meas_L{j}"][mx]
            settled = np.where(np.abs(mex - final) < 0.02)[0]
            settle_t = float(tx[settled[0]]) if settled.size else float("nan")     # measured joint first within 0.02 rad of the final source command
            # release speed: slope of the post-filter target between the source stop and the measured settle (rad/s)
            if np.isfinite(settle_t) and settle_t - stop_t > 0.3:
                px = d[f"src_L{j}"][mx]
                rel = tx <= settle_t
                speed = float(np.polyfit(tx[rel], px[rel], 1)[0])
            else:
                speed = float("nan")
            sat = int(np.sum(np.abs(qf) >= 0.98 * fr[1]))
            rec = {"stop_t": stop_t, "settle_t": settle_t, "delay_s": settle_t - stop_t if np.isfinite(settle_t) else None,
                   "pre_gap_max": float(np.max(np.abs(pre - meas))), "post_gap_max": float(np.max(np.abs(post - meas))),
                   "out_gap_max": float(np.max(np.abs(out - meas))), "release_speed": speed, "qfrc_max": float(np.max(np.abs(qf))),
                   "range": [float(fr[0]), float(fr[1])], "sat_ticks": sat, "lim_min_mrad": float(np.min(lim)), "buf_min_mrad": float(np.min(buf)),
                   "end_residual_pre": float(pre_end - meas[-1])}
            sel[f"J{j}"] = rec
            print(f"| {j} | {stop_t:.2f} | {settle_t:.2f} | {"not settled in phase" if rec["delay_s"] is None else round(rec["delay_s"], 2)} | "
                  f"{rec['pre_gap_max']:+.3f} | {rec['post_gap_max']:.3f} | {rec['out_gap_max']:.3f} | {speed:+.3f} | "
                  f"{rec['qfrc_max']:.1f} / [{fr[0]:.0f}, {fr[1]:.0f}] | {sat} | {rec['lim_min_mrad']:.1f} | {rec['buf_min_mrad']:.1f} | {rec['end_residual_pre']:+.3f} |")
        res["phases"][name] = {"t0": t0, "t1": t1, "joints": sel}
    json.dump(res, open(folder / "arm_lag_summary.json", "w"), indent=1)
    return res


if __name__ == "__main__":
    for f in sys.argv[1:]:
        summarize(f)
        print()
