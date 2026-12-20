"""Gate table for the overnight perception gate (pure file reading, no simulator).

    python experiments/perception_gate_table.py <run folder> [<run folder> ...]

The run folders are written by experiments/pipeline_pick_place_run.py with --perception. For each folder it prints the beaker position error
statistics and the pick outcome, then the gate verdict over all folders given.

Definitions (PROVISIONAL, David reviews; this script is read by nobody but the report):
- beaker position error: perception_log.csv error_m (ORACLE: the fused estimate against the true beaker, metres) over the rows whose status is
  "confirmed" (a tentative object is not in the world model) and whose sim time is at or before PICK: CLOSE (the grasp), so the arm has not
  touched the beaker yet. The gate number is the MEDIAN of these rows pooled over every folder given.
- pick success: as experiments/perception_episodes_table.py (the beaker rises at least PICK_LIFT_M above its resting height and stays up
  until PLACE: OPEN; ORACLE).
- gate: PASS if the pooled median error is at most GATE_MEDIAN_ERROR_M AND at least GATE_MIN_PICKS folders have pick success.
"""

import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from perception_episodes_table import PICK_LIFT_M, _phase_time, _rows, analyse  # noqa: E402

GATE_MEDIAN_ERROR_M = 0.015   # m: the pooled median beaker position error must be at most this (David's brief, PROVISIONAL)
GATE_MIN_PICKS = 2            # at least this many folders must have a successful pick (David's brief, PROVISIONAL)


def run_errors(folder):
    """The error_m values (metres) of the confirmed rows up to the grasp close in one run folder."""
    folder = Path(folder)
    ep = _rows(folder / "episode_log.csv")
    t_close = _phase_time(ep, "PICK: CLOSE")
    pl = _rows(folder / "perception_log.csv")
    out = []
    for r in pl:
        if r["status"] != "confirmed" or r["error_m"] in ("", None):
            continue
        if t_close is not None and float(r["sim_time_s"]) > t_close:
            continue
        out.append(float(r["error_m"]))
    return out, t_close


def main(argv):
    pooled = []
    picks = 0
    print("| folder | seed | outcome | pick | rows | median error mm | max error mm |")
    print("|---|---|---|---|---|---|---|")
    for folder in argv:
        a = analyse(folder)
        e, t_close = run_errors(folder)
        pooled += e
        picks += 1 if a["pick_ok"] else 0
        med = "-" if not e else f"{1000 * statistics.median(e):.1f}"
        mx = "-" if not e else f"{1000 * max(e):.1f}"
        print(f"| {Path(folder).name} | {a['seed']} | {a['outcome']} | {'yes' if a['pick_ok'] else 'no'} ({a['lifted_cm']} cm) | {len(e)} | {med} | {mx} |")
    med_all = statistics.median(pooled) if pooled else float("nan")
    ok_err = bool(pooled) and med_all <= GATE_MEDIAN_ERROR_M
    ok_pick = picks >= GATE_MIN_PICKS
    print(f"\npooled median error {1000 * med_all:.2f} mm over {len(pooled)} rows (limit {1000 * GATE_MEDIAN_ERROR_M:.0f} mm): {'ok' if ok_err else 'FAIL'}")
    print(f"picks {picks} of {len(argv)} (need {GATE_MIN_PICKS}): {'ok' if ok_pick else 'FAIL'}")
    print("GATE:", "PASS" if (ok_err and ok_pick) else "FAIL")
    return 0 if (ok_err and ok_pick) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
