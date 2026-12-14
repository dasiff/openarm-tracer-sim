"""Side-by-side table of study runs (item 3g follow-up, Dec 14): reads the study JSON files given and prints one row per run.

    python experiments/study_table.py <label>=<study folder or self_orientation_check.json> [...]

Columns: confident (of 30), false confidences, worst error at confidence (cm), median time to confidence (s), camera confirmation refusals
(total and in how many starts), how many of those refusals had a true position error under 1 cm, upper-body refusals (by reason), and the stop reasons.
Numbers only; no judgement. Reads JSON only (no simulator).
"""

import json
import sys
from pathlib import Path


def load(path):
    p = Path(path)
    if p.is_dir():
        p = p / "self_orientation_check.json"
    return json.loads(p.read_text())


def row(label, r):
    rows = r["rows"]
    s = r["summary"]["all"]
    refusals = [(c[2]["passed"], c[3]) for row_ in rows for c in row_["camera_log"]]
    refused = [err for passed, err in refusals if not passed]
    under_1cm = sum(1 for err in refused if err is not None and err[0] < 1.0)
    starts_refused = sum(1 for row_ in rows if row_["confirm_rejects"])
    upper = {}
    for row_ in rows:
        for b in row_["upper_blocks"]:
            key = f"{b[1]}:{b[3] if len(b) > 3 else '?'}"
            upper[key] = upper.get(key, 0) + 1
    endings = s["endings"]
    return (f"{label:<22} {s['successes']:>2}/30  false {s['false_confidence']}  worst conf err {s['worst_error_at_confidence_cm']} cm  "
            f"median t {s['median_time_to_confidence_s']} s  camera refusals {len(refused)} in {starts_refused} starts "
            f"({under_1cm} under 1 cm true error)  upper-body refusals {upper}  endings {endings}")


def main():
    for arg in sys.argv[1:]:
        label, _, path = arg.partition("=")
        print(row(label, load(path)), flush=True)


if __name__ == "__main__":
    main()
