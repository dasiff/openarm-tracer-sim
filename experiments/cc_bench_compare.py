"""
Compare a CC_BENCH_LOG CSV with the CURRENT baseline of a scenario: max absolute difference per column.

    python experiments/cc_bench_compare.py <manual|teleop|policy> new.csv [--index PATH]

The baseline is the CURRENT row of experiments/baselines/INDEX.csv for the scenario (see experiments/baselines/README.md).
If the index is missing, or the scenario has no CURRENT baseline (NO_CURRENT), this stops with a message and exit code 2 or 3.
It never falls back to a retired file.

Base position in mm, yaw and joints in degrees, pedestal in mm, fingers in mm. Rows are matched by index (both logs
are written every 75 physics steps), and the row counts and sim times must agree.

Environment first (decision M534): the environment record of the run (<run>.environment.txt, written beside the run's CSV by
cc_bench_scenarios.sh) is compared with the baseline's record (<baseline>.environment.txt, written by cc_bench_regen.sh) before
the numbers. This compares the two runs' environments, not the environment of this comparison process. If either record is
missing, or they differ, the output says "environment changed, results not comparable" (or "no environment record") and lists
what changed, and the exit code is 4 (the numbers are still printed, for information only). Exit codes otherwise: 0 = same
environment and byte-identical; 1 = same environment, numbers differ.
"""

import csv
import filecmp
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cc_bench_index  # noqa: E402  (the index reader, next to this file)
import env_record  # noqa: E402  (the environment record, next to this file)

EXIT_SAME, EXIT_DIFFERS, EXIT_ENV_CHANGED = 0, 1, 4


def _read_record(path):
    with open(path) as f:
        return env_record.parse_record(f.read())


def environment_check(baseline_csv, new_csv):
    """Compares the environment record of the new run (written beside it by cc_bench_scenarios.sh) with the baseline's record.
    Prints the verdict; returns the list of changed items (empty = the environments match), or None if a record is missing."""
    base_rec = os.path.splitext(baseline_csv)[0] + ".environment.txt"
    run_rec = os.path.splitext(new_csv)[0] + ".environment.txt"
    if not os.path.isfile(base_rec):
        print(f"environment: no environment record for the baseline ({base_rec}): results not comparable")
        return None
    if not os.path.isfile(run_rec):
        print(f"environment: no environment record for the run ({run_rec}): results not comparable")
        return None
    changes = env_record.diff(_read_record(base_rec), _read_record(run_rec))
    if changes:
        print(f"environment changed, results not comparable. Changed between the baseline ({base_rec}) and the run ({run_rec}):")
        print("\n".join(env_record.describe(changes)))
    else:
        print(f"environment matches the baseline record ({base_rec})")
    return changes


def load(path):
    with open(path) as f:
        r = csv.reader(f)
        head = next(r)
        return head, np.array([[float(v) for v in row] for row in r])


def current_baseline(scenario, index_path):
    """The path of the CURRENT baseline file for a scenario. Stops with a message and exit code 2 (no index or no row) or 3 (NO_CURRENT)."""
    def stop(code, text):
        print(f"cc_bench_compare: {text}\nNo comparison was made.", file=sys.stderr)
        sys.exit(code)
    try:
        rel = cc_bench_index.current(scenario, index_path)
    except cc_bench_index.IndexMissing as e:
        stop(2, f"baseline index missing or unreadable: {e}")
    except cc_bench_index.NoCurrent as e:
        stop(3, f"{e}. Make a baseline first (experiments/cc_bench_regen.sh {scenario}).")
    except cc_bench_index.NoRow as e:
        stop(2, str(e))
    path = os.path.join(os.path.dirname(index_path), rel)
    if not os.path.isfile(path):
        stop(2, f"the CURRENT file {path} does not exist")
    return path


def main(a_path, b_path):
    changes = environment_check(a_path, b_path)
    env_ok = changes is not None and not changes
    if not env_ok:
        print("  (the comparison below is for information only: results not comparable in this environment)")
    ha, A = load(a_path)
    hb, B = load(b_path)
    common = [h for h in ha if h in hb]                     # a log with extra columns (the neck's) is compared on the shared ones
    A = A[:, [ha.index(h) for h in common]]
    B = B[:, [hb.index(h) for h in common]]
    ha = common
    extra = [h for h in hb if h not in common]
    if extra:
        print(f"  (columns only in {b_path}, not compared: {extra})")
    n = min(len(A), len(B))
    print(f"{a_path}: {len(A)} rows; {b_path}: {len(B)} rows; comparing {n}")
    if len(A) != len(B):
        print("  NOTE: row counts differ")
    d = np.abs(A[:n] - B[:n])
    print(f"  max sim-time difference {d[:, 0].max():.2e} s")
    worst = 0.0
    for i, name in enumerate(ha):
        if i == 0:
            continue
        unit, scale = ("mm", 1000.0) if name in ("base_x", "base_y", "pedestal_m") or "finger" in name else ("deg", 1.0) if name == "base_yaw_deg" else ("deg", 180 / np.pi)
        v = d[:, i].max() * scale
        row = int(d[:, i].argmax())
        print(f"  {name:14s} max diff {v:10.6f} {unit}  (row {row}, t={A[row, 0]:.2f} s)")
        worst = max(worst, v if unit == "mm" else v)
    identical = filecmp.cmp(a_path, b_path, shallow=False)
    print(f"  byte-identical: {'yes' if identical else 'no'}")
    if not env_ok:
        return EXIT_ENV_CHANGED
    return EXIT_SAME if identical else EXIT_DIFFERS


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Compare a bench CSV with the CURRENT baseline of its scenario (from INDEX.csv).")
    ap.add_argument("scenario", choices=["manual", "teleop", "policy"])
    ap.add_argument("new_csv", help="the CSV to check, e.g. CC_BENCH_LOG output")
    ap.add_argument("--index", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "baselines", "INDEX.csv"),
                    help="the baseline index (default experiments/baselines/INDEX.csv)")
    a = ap.parse_args()
    if not os.path.isfile(a.new_csv):
        print(f"cc_bench_compare: {a.new_csv} does not exist", file=sys.stderr)
        sys.exit(2)
    sys.exit(main(current_baseline(a.scenario, a.index), a.new_csv))
