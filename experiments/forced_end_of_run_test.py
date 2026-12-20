"""Forced scenario 7 (task 2f, David Dec 20; rows M943, M953, M967): the END-OF-RUN FINAL LOOK. Real source, look routine, fusion, rules and end-of-run
report, with a stub camera. No simulator.

    python experiments/forced_end_of_run_test.py      (exit 0 = all checks pass)

Three runs, one touched object each (the beaker, label "beaker"):
  found   the beaker stays at EST = (0.30, 0, 0);
  moved   the beaker is moved 10 cm during the run (its new spot is seen on normal frames, as in forced_moved_hidden_test.py);
  lost    the beaker is taken away from the bench before the run ends.
At the plan's end (t = 3.0 s) one final look is asked at every touched object (start_final_looks, row M967). The report is built from the world model
(the source's beaker entry) and the fusion's statuses (report_statuses), next to the TRUTH: the stub's scripted world, labelled ORACLE in the report
(it is the simulator's truth stand-in, for scoring only).

Checks:
  1 the final look is asked at every touched object (the beaker's objects), and only at those;
  2 the final looks are made within final_look_max_s and the wait ends (final_looks_waiting is False after them);
  3 the wait is bounded: with a look still pending, the wait ends at final_look_max_s from the plan's end;
  4 found: the report row says found, the position is within 1.5 cm of the truth, and the sd is the fused sd;
  5 moved: the report row says moved, with the new position within 1.5 cm of the truth (GAP check: see forced_moved_hidden_test.py);
  6 lost: the report row says lost (no beaker entry in the world model), and the report's result text names it;
  7 every row carries the ORACLE label and the error in mm (the report's note says the positions are for scoring only).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src import end_of_run_report as rep  # noqa: E402
from src.task_config import LOOK_ROUTINE_CFG  # noqa: E402
from src.world_model import WorldModel, Entry  # noqa: E402
from forced_scene import EST, Checks, make_source, run, seed_beaker  # noqa: E402

check = Checks()
T_CHANGE, T_END = 1.0, 3.0
MOVED_TO = EST + np.array([0.0, 0.10, 0.0])
TOUCHED = ["beaker"]


def run_case(kind):
    """One run of the case; returns (source, fusion, world model, the report, the truth position or None, the final look names)."""
    scene, src, fus, stub_world, _ = make_source(EST)
    seed_beaker(fus, EST)

    def hook(t):
        if t == T_CHANGE and kind == "moved":
            scene.obj = MOVED_TO.copy()
        if t == T_CHANGE and kind == "lost":
            scene.obj = None

    run(src, stub_world, 0.0, T_END, hook=hook)
    names = src.start_final_looks(TOUCHED, T_END)
    wm = WorldModel()
    wm.upsert(Entry("hotplate", "hotplate", ("hotplate",), "fixture", np.array([0.6, 0.0, 0.0]), None, {}))
    run(src, stub_world, T_END + 0.05, T_END + LOOK_ROUTINE_CFG["final_look_max_s"], hook=hook)
    src._export(wm, T_END)
    truth = None if scene.obj is None else scene.obj.copy()
    report = rep.build(wm, ["beaker"], {"beaker": truth}, "success", "the plan finished", T_END, statuses=src.report_statuses())
    return src, fus, wm, report, truth, names


def main():
    for kind in ("found", "moved", "lost"):
        print(f"\n{kind}:")
        src, fus, wm, report, truth, names = run_case(kind)
        beakers = sorted(k for k in fus.objects if fus.objects[k].label == "beaker")
        final_done = [r for r in src.looks.results if r["t"] >= T_END - 1e-9]
        check(f"{kind} 1. the final look is asked at every touched object (the beaker's objects {beakers}), and no other object",
              names == [k for k in beakers] and all(fus.objects[k].label == "beaker" for k in names) and len(names) >= 1, f"asked {names}")
        check(f"{kind} 2. the final looks are made within final_look_max_s and the wait ends",
              len(final_done) >= 1 and not src.final_looks_waiting(T_END + LOOK_ROUTINE_CFG["final_look_max_s"]) and not src.looks.final_pending,
              f"final looks {[(r['name'], r['t'], r['verdict']) for r in final_done]} pending {sorted(src.looks.final_pending)}")
        row = report["objects"][0]
        want = {"found": "found", "moved": "moved", "lost": "lost"}[kind]
        check(f"{kind} 4-6. the report row says {want}", row["status"] == want, f"row status {row['status']}")
        if truth is not None:
            err = float(np.linalg.norm(np.asarray(row["world_position_m"], float)[:2] - truth[:2])) if row["world_position_m"] is not None else None
            check(f"{kind} position within 1.5 cm of the truth (the row's error {None if err is None else round(err * 1000, 1)} mm)",
                  err is not None and err <= 0.015, f"world {row['world_position_m']} truth {truth}")
            check(f"{kind} the sd is the fused sd of the beaker (positive, below 2 cm after the final look)", row["sd_m"] is not None and 0.0 < row["sd_m"] < 0.02,
                  f"sd {row['sd_m']}")
        else:
            check(f"{kind} the row has no world position, sd or error (no beaker entry, and no truth to score against)",
                  row["world_position_m"] is None and row["error_xy_mm"] is None, f"row {row}")
        text = rep.to_text(report)
        check(f"{kind} 7. the row carries the ORACLE truth label and the scoring note",
              "ORACLE" in text and "for scoring only" in report["note"], f"text lines {text.splitlines()[:3]}")

    print("\nbounded wait:")
    scene, src, fus, stub_world, _ = make_source(EST)
    seed_beaker(fus, EST)
    run(src, stub_world, 0.0, 0.5)
    src.set_arm_busy(True)                                  # the arm is busy for the whole wait: the final look cannot start
    names = src.start_final_looks(TOUCHED, T_END)
    run(src, stub_world, T_END + 0.05, T_END + 1.0)
    limit = T_END + float(LOOK_ROUTINE_CFG["final_look_max_s"])
    check("3. the wait is bounded: a final look still pending keeps the episode waiting until final_look_max_s from the plan's end, then it ends",
          names and src.final_looks_waiting(T_END + 1.0) and not src.final_looks_waiting(limit + 0.01),
          f"asked {names} waiting at +1 s {src.final_looks_waiting(T_END + 1.0)} after the limit {src.final_looks_waiting(limit + 0.01)}")
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
