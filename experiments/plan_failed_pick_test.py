"""Tests of the failed pick (row M944, David, Dec 20; task 2a): plain Python with the fake modules of experiments/orchestrator_retry_test.py, no simulator, no API call.

    python experiments/plan_failed_pick_test.py

1. A failed pick (the routine gave up, nothing held): the place that names the beaker is SKIPPED (never started, no check), the arm's home move IS issued (the module's recover(),
   the zombie pose), the run goes on to the end without an exception, the result is a failure with the reason and the skipped step listed with its reason.
2. A pick that succeeds: nothing changes (the place runs, its check decides, the result is a success, no skipped steps, no home move).
3. A failed pick that runs out of its time limit: the home move is issued and ends at the time limit (the plan does not wait); the place is skipped; result failure.
4. A later step that does NOT name the beaker still runs after the home move (the plan goes on); only the steps that name the object are skipped.
5. A failed PLACE is not affected by this rule (it still advances, as before; result success).
6. skip_dependents(plan_state, object_id, reason): the unit rule (names by phrase or by a whole word of the description; the current and earlier steps untouched; an empty name refused).
"""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src import end_of_run_report as rep  # noqa: E402
from src.grounding import make_grounder  # noqa: E402
from src.orchestrator import make_orchestrator, skip_dependents  # noqa: E402
from src.task_config import ORCH_CFG  # noqa: E402
import orchestrator_retry_test as ort  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")


SINK = {"type": "navigation", "description": "Go to the sink", "completion_criteria": "At the sink", "target": "the sink"}
LIMIT = {**ORCH_CFG, "manip_time_limit_s": 0.5}
GAVE_UP = "the arm did not settle"


def run_plan(segments, **kw):
    """experiments/orchestrator_retry_test.py's run(): an exception in the run is not caught, so the test exits non-zero."""
    return ort.run(segments, **kw)


def main():
    print("1. a failed pick: the place is skipped, the arm goes home, the run ends with a failure and the skipped step listed")
    orch, manip, world, ck, _ = run_plan([ort.PICK, ort.PLACE], manip_kw={"fail_on": [1]})
    st = orch["state"]
    res = st["result"]
    check("the place is not executed: only the pick was started, and no check of the place ran", [s["primitive"] for s in manip.starts] == ["pick"] and ck["calls"] == [],
          f"starts {[s['primitive'] for s in manip.starts]} checks {ck['calls']}")
    check("the home move IS issued: the module's recover() (the zombie pose) once, and it ends at home", manip.recovers == 1 and st["home_move"] is not None
          and st["home_move"]["started"] and st["home_move"]["at_home"] is True, f"recovers {manip.recovers} home_move {st['home_move']}")
    check("the run continues to the end without an exception: the plan is finished, the step states are failed and skipped",
          st["finished"] and st["failure"] is None and st["status"] == ["failed", "skipped"], f"finished {st['finished']} status {st['status']} failure {st['failure']}")
    check("the result is a failure, with the failed pick's reason in the result", res["result"] == "failure" and res["reason"] == f"segment 1/2 (Pick up the beaker): {GAVE_UP}", f"{res}")
    check("the skipped step is listed with its reason ('pick of beaker failed after 1 tries')",
          res["skipped_steps"] == [{"segment": 1, "description": ort.PLACE["description"], "reason": "pick of beaker failed after 1 tries"}], f"{res['skipped_steps']}")
    check("the failed pick's attempt records the decision (skip and home), and the failed step is in failed_steps", st["attempts"][0]["decision"].startswith("failed pick")
          and st["failed_steps"] == [{"segment": 0, "reason_code": "gave up", "reason": GAVE_UP}], f"{st['attempts'][0]['decision']} {st['failed_steps']}")

    report = rep.build(ort.World().w, ["beaker", "hotplate"], {}, res["result"], res["reason"], st["t"], skipped_steps=res["skipped_steps"], home_move=st["home_move"])
    text = rep.to_text(report)
    check("the end-of-run report carries the skipped step, its reason and the home move (json record and text)",
          report["skipped_steps"] == res["skipped_steps"] and report["home_move"]["at_home"] is True and "skipped: segment 2 (Place the beaker on the hotplate): pick of beaker failed after 1 tries" in text
          and "the arm is at its home pose" in text, text.splitlines()[2:5])

    print("\n2. a pick that succeeds: nothing changes")
    orch, manip, world, ck, _ = run_plan([ort.PICK, ort.PLACE], manip_kw={"fail_on": []})
    st = orch["state"]
    check("the place runs after a successful pick and its check decides; the result is a success with no skipped steps and no home move",
          st["finished"] and st["status"] == ["done", "done"] and [s["primitive"] for s in manip.starts] == ["pick", "place"] and ck["calls"] == [ort.PICK["description"], ort.PLACE["description"]]
          and st["result"]["result"] == "success" and st["result"]["skipped_steps"] == [] and st["home_move"] is None and manip.recovers == 0,
          f"status {st['status']} result {st['result']} recovers {manip.recovers}")

    print("\n3. a failed pick that runs out of its time limit: the home move ends at the time limit; the plan does not wait")
    world = ort.World()
    manip = ort.Hang(world, hang_on=(1,))
    ck = ort.checker()
    orch = make_orchestrator(ort.make_plan([ort.PICK, ort.PLACE]), {"navigation": ort.Nav().module(), "manipulation": manip.module(), "checker": ck, "world": world.w,
                                                                    "grounder": make_grounder(world.w)}, LIMIT)
    for k in range(400):
        orch["step"]({"time": 0.01 * k})
        if orch["state"]["finished"] or orch["state"]["failure"]:
            break
    st = orch["state"]
    check("the time-limit pick: the place is skipped, the plan ends at the failure with its time-limit reason, and the home move is marked as not finished",
          st["finished"] and st["status"] == ["failed", "skipped"] and st["result"]["result"] == "failure" and "time limit" in st["result"]["reason"]
          and st["home_move"]["at_home"] is False and "time limit" in st["home_move"]["error"] and manip.recovers == 1, f"{st['result']} {st['home_move']}")

    print("\n4. a later step that does not name the beaker still runs after the home move")
    orch, manip, world, ck, nav = run_plan([ort.PICK, ort.PLACE, SINK], manip_kw={"fail_on": [1]}, ticks=400)
    st = orch["state"]
    check("the place (names the beaker) is skipped; the sink step (no beaker) runs; the result stays a failure",
          st["status"] == ["failed", "skipped", "done"] and [s["description"] for s in nav.started] == [SINK["description"]] and st["result"]["result"] == "failure"
          and [s["segment"] for s in st["result"]["skipped_steps"]] == [1], f"status {st['status']} nav {[s['description'] for s in nav.started]}")

    print("\n5. a failed place is not affected: it advances as before")
    orch, manip, world, ck, _ = run_plan([ort.PICK, ort.PLACE], manip_kw={"fail_on": [2]})
    st = orch["state"]
    check("a failed place advances (the plan finishes), no home move, no skipped steps, the result stays a success (as before)",
          st["finished"] and st["status"] == ["done", "failed"] and st["home_move"] is None and manip.recovers == 0 and st["result"]["result"] == "success"
          and st["result"]["skipped_steps"] == [], f"status {st['status']} result {st['result']}")

    print("\n6. skip_dependents: the unit rule")
    steps = [
        {"description": "Pick up the beaker", "type": "manipulation", "objects": [{"phrase": "the beaker", "role": "manipulated"}]},
        {"description": "Place the beaker on the hotplate", "type": "manipulation", "objects": [{"phrase": "the beaker", "role": "manipulated"}, {"phrase": "the hotplate", "role": "destination"}]},
        {"description": "Go to the sink", "type": "navigation", "objects": None},
        {"description": "Place the flask on the hotplate", "type": "manipulation", "objects": [{"phrase": "the flask", "role": "manipulated"}, {"phrase": "the hotplate", "role": "destination"}]},
        {"description": "Go to the bench with the beaker and the hotplate", "type": "navigation", "objects": None},
    ]
    state = {"steps": steps, "status": ["failed", "pending", "pending", "pending", "pending"], "index": 0, "skipped_steps": []}
    got = skip_dependents(state, "The Beaker", "pick of beaker failed after 1 tries")
    check("the steps that name the beaker (by object phrase, or as a word of the description) are skipped; the flask and the sink steps are not; the current step is untouched",
          got == [1, 4] and state["status"] == ["failed", "skipped", "pending", "pending", "skipped"] and [s["segment"] for s in state["skipped_steps"]] == [1, 4]
          and state["skipped_steps"][0]["reason"] == "pick of beaker failed after 1 tries", f"{got} {state['status']}")
    state2 = {"steps": steps, "status": ["failed", "pending", "pending", "pending", "pending"], "index": 0, "skipped_steps": []}
    check("a name that is only part of a word does not match ('bea' is not 'beaker')", skip_dependents(state2, "bea", "x") == [] and state2["skipped_steps"] == [], f"{state2['status']}")
    refused = False
    try:
        skip_dependents({"steps": steps, "status": ["pending"] * 5, "index": 0, "skipped_steps": []}, "  the ", "x")
    except ValueError:
        refused = True
    check("an empty object name is refused (it would name every step)", refused)

    print(f"\n{sum(results)}/{len(results)} checks passed")
    return all(results)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
