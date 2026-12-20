"""PICK GAP LOG rows (row M930: logging only). Pure: no scene is loaded, no simulator runs.

The scripted manipulation writes one row per pick plan (src/perception/log.py pick_gap_row) when the perception switch is ON: the world model's
estimate of the picked object, the true pose (ORACLE, for the chart only), the 3-D gap and the per-axis differences (estimate minus truth).
The passive writer (make_pick_gap_log) puts those rows in pick_gap_log.csv. Checks:
  1. the header has the 13 columns in the agreed order;
  2. a row with known inputs: the cells are the estimate, the truth, gap_m = sqrt(dx^2 + dy^2 + dz^2) and the signed differences (estimate minus truth);
  3. a small z-only error gives gap_m equal to that error and a negative gap_dz when the estimate is below the truth;
  4. with no truth (true=None) the truth and gap cells are blank, the estimate cells are kept, and the row still has 13 cells;
  5. the file writer writes the header, then only the rows not yet written on each call, in plan order, and counts them in state["rows"].

Run: python experiments/pick_gap_log_test.py   (exit 0 = pass).
"""

import csv
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.perception import log  # noqa: E402

FAILS = []
COLUMNS = ("t_s", "object", "est_x", "est_y", "est_z", "true_x", "true_y", "true_z", "gap_m", "gap_dx", "gap_dy", "gap_dz", "source")


def check(name, ok, detail=""):
    """Records one check: prints PASS or FAIL with the detail."""
    print(("PASS  " if ok else "FAIL  ") + name + (f"  ({detail})" if detail else ""))
    if not ok:
        FAILS.append(name)


def close(a, b, tol=1e-12):
    """True when two numbers agree to tol."""
    return abs(float(a) - float(b)) <= tol


def main():
    check("columns: 13 names in the agreed order", tuple(log.PICK_GAP_COLUMNS) == COLUMNS, f"{len(log.PICK_GAP_COLUMNS)} names")

    row = log.pick_gap_row(12.5, "beaker", (1.0, 2.0, 3.0), (0.0, 0.0, 0.0), "perception")
    check("known inputs: 13 cells", len(row) == 13, f"{len(row)} cells")
    check("known inputs: t_s, object, source echoed", row[0] == 12.5 and row[1] == "beaker" and row[12] == "perception", str(row[:2]) + " " + row[12])
    check("known inputs: estimate cells", [row[2], row[3], row[4]] == [1.0, 2.0, 3.0], str(row[2:5]))
    check("known inputs: truth cells", [row[5], row[6], row[7]] == [0.0, 0.0, 0.0], str(row[5:8]))
    gap_expect = math.sqrt(14.0)
    check("known inputs: gap_m is the 3-D distance sqrt(14)", close(row[8], gap_expect, 1e-12), f"{row[8]:.12f} vs {gap_expect:.12f}")
    check("known inputs: signed differences estimate minus truth", [row[9], row[10], row[11]] == [1.0, 2.0, 3.0], str(row[9:12]))

    row2 = log.pick_gap_row(3.0, "beaker", (0.10, 0.20, 0.296), (0.10, 0.20, 0.300), "perception")
    check("z-only error: gap_m equals the z error (4 mm)", close(row2[8], 0.004, 1e-12), f"{row2[8]:.12f}")
    check("z-only error: gap_dz negative when the estimate is below the truth", close(row2[11], -0.004, 1e-12) and close(row2[9], 0.0) and close(row2[10], 0.0),
          f"dx {row2[9]} dy {row2[10]} dz {row2[11]}")

    row3 = log.pick_gap_row(4.0, "beaker", (0.5, -0.25, 0.1), None, "perception")
    check("no truth: 13 cells, estimate kept", len(row3) == 13 and row3[2:5] == [0.5, -0.25, 0.1], f"{len(row3)} cells")
    check("no truth: truth and gap cells blank", all(c == "" for c in row3[5:12]), str(row3[5:12]))

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "pick_gap_log.csv"
        records = [row, row2]
        lg = log.make_pick_gap_log(path, lambda: records)
        lg["step"]({"time": 0.0})
        check("writer: first call writes the header and the two existing rows", lg["state"]["rows"] == 2, f"rows {lg['state']['rows']}")
        records.append(row3)
        lg["step"]({"time": 0.1})
        lg["step"]({"time": 0.2})
        check("writer: a later row is written once, on the next call", lg["state"]["rows"] == 3, f"rows {lg['state']['rows']}")
        with open(path, newline="") as f:
            rows = list(csv.reader(f))
        check("writer: file header is the 13 columns", tuple(rows[0]) == COLUMNS, str(rows[0][:3]))
        check("writer: three data rows in plan order", len(rows) == 4 and [r[0] for r in rows[1:]] == ["12.5", "3.0", "4.0"], str([r[0] for r in rows[1:]]))
        check("writer: every data row has 13 cells", all(len(r) == 13 for r in rows[1:]), str([len(r) for r in rows]))

    print("RESULT: " + ("PASS" if not FAILS else f"FAIL ({len(FAILS)} check(s))"))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
