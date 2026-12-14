"""Summary table of the creep-in drift diagnosis, one column per seed (read-only; reads the summaries that experiments/creep_drift_diagnosis.py wrote).

    python experiments/creep_drift_summary.py --tag r4 --seeds 3 1 2 4 5

Reads data/logs/creep_drift/seed<S>_<tag>_summary.json and prints the rows used in docs/reports/20261213_0835_creep_drift_diagnosis.md.
Bench frame: toward = -y (toward the bench face), along = +x (along the bench). Creep frame: along the chosen stance heading.
Scan-only best positions are on the 5 mm grid of the diagnosis (their medians are quantized to 0, 2.5 and 5 mm).
"""

import argparse
import json
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent

ROWS = [
    ("creep duration (s)", "creep_duration_s", "{:.2f}"),
    ("creep travel along creep heading (mm)", "creep_travel_mm", "{:.1f}"),
    ("start: true distance to goal (mm)", "start_true_to_goal_mm", "{:.1f}"),
    ("start: true heading error (deg)", "start_heading_err_deg", "{:.3f}"),
    ("start: estimated heading error (deg)", "start_heading_err_est_deg", "{:.3f}"),
    ("start: true goal-line lateral offset (mm)", "goal_line_lateral_start_mm", "{:.2f}"),
    ("end: true distance to goal (mm)", "end_true_to_goal_mm", "{:.2f}"),
    ("end: true toward / along bench (mm)", ("end_true_toward_mm", "end_true_along_mm"), "{:.1f} / {:.1f}"),
    ("end: estimated distance to goal (mm)", "end_est_to_goal_mm", "{:.2f}"),
    ("end: filter error, est minus true (mm)", "end_filter_err_mm", "{:.2f}"),
    ("end: true heading error (deg)", "end_heading_err_deg", "{:.3f}"),
    ("end: true goal-line lateral offset (mm)", "goal_line_lateral_end_mm", "{:.2f}"),
    ("lateral drift over creep, true (mm)", "lateral_drift_mm", "{:.2f}"),
    ("lateral predicted from TRUE start heading (mm)", "lateral_pred_from_start_heading_mm", "{:.2f}"),
    ("updates in CREEP_IN", "updates", "{:d}"),
    ("usable beams per update (median)", "usable_median", "{:.0f}"),
    ("effective particles (median / min)", ("eff_median", "eff_min"), "{:.0f} / {:.0f}"),
    ("beams on mapped fixed geoms (share)", "beam_share_mapped", "{:.3f}"),
    ("beams on bench legs (share)", "beam_share_bench_leg", "{:.3f}"),
    ("beams on loose furniture (share)", "beam_share_loose", "{:.3f}"),
    ("score drop per cm, toward bench", "sharp_toward_drop_median", "{:.3f}"),
    ("score drop per cm, along bench", "sharp_along_drop_median", "{:.3f}"),
    ("prior error at scan, along bench median abs (mm)", "prior_along_mm_median_abs", "{:.2f}"),
    ("posterior error at scan, along bench median abs (mm)", "post_along_mm_median_abs", "{:.2f}"),
    ("prior error at scan, toward bench median abs (mm)", "prior_toward_mm_median_abs", "{:.2f}"),
    ("posterior error at scan, toward bench median abs (mm)", "post_toward_mm_median_abs", "{:.2f}"),
    ("score posterior / truth (median)", "score_post_over_true_median", "{:.3f}"),
    ("score prior / truth (median)", "score_prior_over_true_median", "{:.3f}"),
    ("filter shift over scan pull (projection ratio)", "shift_over_pull_ratio", "{:.3f}"),
    ("scan pull, sum of abs (mm)", "pull_abs_sum_mm", "{:.1f}"),
    ("filter shift, sum of abs (mm)", "shift_abs_sum_mm", "{:.2f}"),
    ("goal (x, y) (m)", "goal_xy", "{:.3f}, {:.3f}"),
    ("goal yaw (deg)", "goal_yaw_deg", "{:.1f}"),
]


def fmt(summary, key, pattern):
    """One cell: the value (or a tuple of values) of a summary key, formatted; '-' if missing."""
    if isinstance(key, tuple):
        vals = [summary.get(k) for k in key]
        if any(v is None for v in vals):
            return "-"
        return pattern.format(*vals)
    v = summary.get(key)
    if v is None:
        return "-"
    if isinstance(v, list):
        return pattern.format(*v)
    if key == "updates":
        return str(v)
    return pattern.format(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="r4")
    ap.add_argument("--seeds", type=int, nargs="+", default=[3, 1, 2, 4, 5])
    ap.add_argument("--dir", default=str(PROJECT_ROOT / "data" / "logs" / "creep_drift"))
    args = ap.parse_args()
    base = Path(args.dir)
    summaries = {s: json.loads((base / f"seed{s}_{args.tag}_summary.json").read_text()) for s in args.seeds}
    head = "| quantity | " + " | ".join(f"seed {s}" for s in args.seeds) + " |"
    print(head)
    print("|---|" + "---|" * len(args.seeds))
    for label, key, pattern in ROWS:
        print(f"| {label} | " + " | ".join(fmt(summaries[s], key, pattern) for s in args.seeds) + " |")


if __name__ == "__main__":
    main()
