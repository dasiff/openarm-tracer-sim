"""Forced scenario 1 (task 2f, David Dec 20; rows M944, M943): a pick FAILS AFTER ITS RETRIES. Orchestrator level, stub modules, no simulator.

    python experiments/forced_failed_pick_rule_test.py      (exit 0 = all checks pass)

The manipulation module is the fake of experiments/orchestrator_retry_test.py; the routine's re-attempt is reported through its "reattempts" list
(the real module's key, src/mpvi_modules.py), so the orchestrator counts the pick as failed after 2 tries. The plan is: pick the beaker, place the
beaker on the hotplate, go to the sink (no beaker in it).

Checks:
  1 the pick ends after its retry with the routine's give-up ("gave up" in the failure log, 2 tries counted);
  2 the place that names the beaker is skipped with the reason "pick of beaker failed after 2 tries" and is never started;
  3 the arm goes to its safe pose (the module's recover(), once) and the home move ends at home;
  4 the run goes on: the sink step (no beaker) runs to its end;
  5 the result is a FAILURE with the pick's reason, and the skipped step is listed with its segment and reason;
  6 the end-of-run report carries the skipped step and the home move;
  7 a plan whose pick fails with no retry left gives the same skip with "after 1 tries" (control).
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src import end_of_run_report as rep  # noqa: E402
from src.grounding import make_grounder  # noqa: E402
from src.orchestrator import make_orchestrator  # noqa: E402
from src.task_config import ORCH_CFG  # noqa: E402
import orchestrator_retry_test as ort  # noqa: E402
from forced_scene import Checks  # noqa: E402

check = Checks()
GAVE_UP = "the arm did not settle"
SINK = {"type": "navigation", "description": "Go to the sink", "completion_criteria": "At the sink", "target": "the sink"}


def run_plan(segments, reattempts, ticks=400):
    """One plan with the fake modules; reattempts is the routine's re-attempt log of the failed pick (the real module's "reattempts" key)."""
    world = ort.World()
    manip = ort.Manip(world, fail_on=[1])
    nav = ort.Nav()
    m = manip.module()
    m["reattempts"] = lambda: list(reattempts)
    modules = {"navigation": nav.module(), "manipulation": m, "checker": ort.checker(), "world": world.w, "grounder": make_grounder(world.w)}
    orch = make_orchestrator(ort.make_plan(segments), modules, ORCH_CFG)
    for k in range(ticks):
        orch["step"]({"time": 0.01 * k})
        if orch["state"]["finished"] or orch["state"]["failure"]:
            break
    return orch, manip, world, nav


def main():
    print("1-6. a pick that fails after its routine's retry: the place is skipped, the arm goes home, the sink step runs, the result is a failure")
    orch, manip, world, nav = run_plan([ort.PICK, ort.PLACE, SINK], [{"primitive": "pick", "reason": GAVE_UP, "time": 0.0}])
    st = orch["state"]
    res = st["result"]
    check("1. the pick failed after its retry: the step is failed with the routine's reason, the failure log names it, and 2 tries are counted",
          st["status"][0] == "failed" and st["failed_picks"] and st["failed_picks"][0]["tries"] == 2 and st["failed_picks"][0]["reason"] == GAVE_UP
          and any(GAVE_UP in line for line in st["failure_log"]), f"status {st['status']} failed_picks {st['failed_picks']}")
    check("2. the place that names the beaker is skipped with the reason 'after 2 tries' and never started",
          st["status"][1] == "skipped" and [s["primitive"] for s in manip.starts] == ["pick"]
          and st["skipped_steps"] and st["skipped_steps"][0]["reason"] == "pick of beaker failed after 2 tries",
          f"status {st['status']} starts {[s['primitive'] for s in manip.starts]} skipped {st['skipped_steps']}")
    check("3. the arm goes to its safe pose once (the module's recover) and the home move ends at home",
          manip.recovers == 1 and st["home_move"] is not None and st["home_move"]["at_home"] is True, f"recovers {manip.recovers} home {st['home_move']}")
    check("4. the run goes on: the sink step (no beaker) runs to its end, the plan finishes, no exception",
          st["status"][2] == "done" and [s["description"] for s in nav.started] == [SINK["description"]] and st["finished"] and st["failure"] is None,
          f"status {st['status']} nav {[s['description'] for s in nav.started]}")
    check("5. the result is a failure with the pick's reason; the skipped step is listed with its segment and reason",
          res["result"] == "failure" and res["reason"] == f"segment 1/3 (Pick up the beaker): {GAVE_UP}"
          and [(s["segment"], s["reason"]) for s in res["skipped_steps"]] == [(1, "pick of beaker failed after 2 tries")], f"{res}")
    report = rep.build(ort.World().w, ["beaker", "hotplate"], {}, res["result"], res["reason"], st["t"], skipped_steps=res["skipped_steps"], home_move=st["home_move"])
    text = rep.to_text(report)
    check("6. the end-of-run report carries the skipped step, its reason and the home move (record and text)",
          report["skipped_steps"] == res["skipped_steps"] and report["home_move"]["at_home"] is True
          and "skipped: segment 2 (Place the beaker on the hotplate): pick of beaker failed after 2 tries" in text and "the arm is at its home pose" in text)

    print("\n7. control: the same pick with no re-attempt left counts 1 try")
    orch, manip, world, nav = run_plan([ort.PICK, ort.PLACE, SINK], [])
    st = orch["state"]
    check("7. with no re-attempt the skip reason says 'after 1 tries' and the run still goes on to the sink",
          st["skipped_steps"] and st["skipped_steps"][0]["reason"] == "pick of beaker failed after 1 tries" and st["status"][2] == "done" and st["result"]["result"] == "failure")

    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
