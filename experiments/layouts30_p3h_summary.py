"""Summary of the item 3h logs (experiments/layouts30_episode_p3h.py) for a layouts30 runs folder.

Per layout with a finished drive (the staging drive ended, ORACLE arrival present):
  arrival error  = the localizer's estimate minus the true base pose at the end of the DRIVE phase (position in mm, heading in deg)
  overshoot      = the true base past the staging pose at the handoff (from the episode summary's ORACLE along_mm; positive = past it), mm
Over all filter updates (localizer_updates.csv): the size of each update's correction (position mm, heading deg).

    python experiments/layouts30_p3h_summary.py --runs <runs folder> [--json <out.json>]
"""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path


def sd(values):
    return statistics.stdev(values) if len(values) > 1 else float("nan")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def tick_at(rows, t):
    best = min(rows, key=lambda r: abs(r["sim_time_s"] - t)) if rows else None
    return best if best is not None and abs(best["sim_time_s"] - t) <= 0.15 else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    runs = Path(args.runs).expanduser()
    arrivals, overshoots, jumps_mm, jump_heading_deg, per_layout = [], [], [], [], {}
    for d in sorted(runs.glob("layout_*")):
        i = int(d.name.split("_")[1])
        summ = d / "episode" / "episode_summary.json"
        ticks = d / "p3h" / "localizer_ticks.csv"
        ups = d / "p3h" / "localizer_updates.csv"
        rec = {"layout": i, "arrival": None, "overshoot_mm": None, "updates": 0}
        if ups.exists():
            rows = list(csv.DictReader(ups.open()))
            rec["updates"] = len(rows)
            for r in rows:
                jumps_mm.append(1000 * float(r["jump_xy_m"]))
                jump_heading_deg.append(math.degrees(float(r["jump_heading_rad"])))
        if summ.exists():
            s = json.loads(summ.read_text())
            nav = s.get("navigation") or {}
            drive = (nav.get("phase_times") or {}).get("DRIVE")
            if nav.get("arrival_at_end_of_drive_ORACLE_true") and drive and drive[1] is not None and ticks.exists():
                trows = [{k: (v if k in ("phase", "state") else float(v)) for k, v in r.items()} for r in csv.DictReader(ticks.open())]
                tr = tick_at(trows, float(drive[1]))
                if tr is not None:
                    dx, dy = tr["est_x_m"] - tr["true_x_m"], tr["est_y_m"] - tr["true_y_m"]
                    dh = math.degrees(wrap(tr["est_h_rad"] - tr["true_h_rad"]))
                    rec["arrival"] = {"t": float(drive[1]), "dx_mm": 1000 * dx, "dy_mm": 1000 * dy, "err_mm": 1000 * math.hypot(dx, dy),
                                      "err_heading_deg": dh}
                    arrivals.append(rec["arrival"])
            h = nav.get("base_pose_error_at_handoff_ORACLE_true")
            if h and h.get("along_mm") is not None:
                rec["overshoot_mm"] = max(0.0, -float(h["along_mm"]))
                overshoots.append(rec["overshoot_mm"])
        per_layout[i] = rec
    arr_e = [a["err_mm"] for a in arrivals]
    res = {"runs": str(runs),
           "arrival_error": {"n": len(arrivals), "sd_error_mm": sd(arr_e), "mean_error_mm": statistics.fmean(arr_e) if arr_e else None,
                             "sd_dx_mm": sd([a["dx_mm"] for a in arrivals]), "sd_dy_mm": sd([a["dy_mm"] for a in arrivals]),
                             "sd_heading_deg": sd([a["err_heading_deg"] for a in arrivals])},
           "overshoot_mm": {"n": len(overshoots), "max_mm": max(overshoots) if overshoots else None,
                            "mean_mm": statistics.fmean(overshoots) if overshoots else None},
           "jumps": {"n": len(jumps_mm), "sd_size_mm": sd(jumps_mm), "mean_size_mm": statistics.fmean(jumps_mm) if jumps_mm else None,
                     "max_size_mm": max(jumps_mm) if jumps_mm else None, "sd_heading_deg": sd(jump_heading_deg)},
           "per_layout": per_layout}
    print(json.dumps({k: v for k, v in res.items() if k != "per_layout"}, indent=1))
    if args.json:
        Path(args.json).write_text(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
