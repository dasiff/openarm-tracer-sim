"""Forced scenario 4 (task 2f, David Dec 20; rows M949, M950, M951, M953, M968): the BEAKER IS REMOVED from the bench. Real chain (source, fusion, look
routine, look rules) and the real orchestrator, with a stub camera and a scripted world. No simulator.

    python experiments/forced_removed_beaker_test.py      (exit 0 = all checks pass)

Script: the beaker stands at EST = (0.30, 0, 0) and is seen. At t = 1.0 s it is taken away (no sighting anywhere). The spot is in view and
empty, so the not-found rule asks for a look. The first look has a hole in the depth image over one corner of the base footprint (a partial
look). At t = 2.0 s the hole is gone. Then a clear look, with a bare zone including its base footprint, can make the beaker lost.

Checks:
  1 the beaker stays "not lost" after the empty spot is seen (no look has been clear yet);
  2 a partial look (the hole at the footprint corner) changes nothing: unchanged, not lost, estimate and flag as they were, the look stays asked;
  3 a re-check of the spot after the hole is gone makes a clear look by itself (the spot is looked at again): the beaker becomes lost. Gap check:
    the routine makes one look per trigger (M964), so this is expected to FAIL when the first look was partial;
  4 a clear look (a new trigger: the flag cleared as a decided look would, then a failed pick of the beaker asks again) makes the beaker lost;
  5 the clear look covered the footprint: its zone had depth at every point, including the footprint corner the hole was over;
  6 the lost beaker's later steps are skipped by the real orchestrator (lost rule, M968): the place is skipped with the lost reason, the pick runs, the result
    is a failure that names the lost object;
  7 the end-of-run report shows the beaker as lost (status from the fusion object, row M953).
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from src import end_of_run_report as rep  # noqa: E402
from src.end_of_run_report import STATUS_LOST  # noqa: E402
from src.grounding import make_grounder  # noqa: E402
from src.orchestrator import make_orchestrator  # noqa: E402
from src.perception.locator import known_radius  # noqa: E402
from src.task_config import ORCH_CFG  # noqa: E402
import orchestrator_retry_test as ort  # noqa: E402
from forced_scene import EST, Checks, hole, make_source, project_point, rect_around, run, seed_beaker  # noqa: E402

check = Checks()
T_GONE, T_HOLE_OFF, T_END = 1.0, 2.0, 3.0
SINK = {"type": "navigation", "description": "Go to the sink", "completion_criteria": "At the sink", "target": "the sink"}


def corner_hole():
    """A hole in the depth image over the footprint corner (EST + the radius on both axes): inside the zone, and not seen with depth."""
    r = float(known_radius("beaker"))
    u, v, _ = project_point(EST + np.array([r, r, 0.0]))
    return hole(rect_around(u, v, 3))


def main():
    scene, src, fus, world, _hand = make_source(EST)
    name = seed_beaker(fus, EST)
    o = fus.objects[name]

    def hook(t):
        if t == T_GONE:
            scene.obj = None
            scene.paint = [corner_hole()]
        if t == T_HOLE_OFF:
            scene.paint = []

    run(src, world, 0.0, 1.5, hook=hook)
    est_before, flag_before = o.estimate.copy(), o.moved_flag
    partial = [r for r in src.looks.results]
    check("1. the empty spot is seen but no clear look has been made yet: the beaker is not lost",
          o.status != "lost" and o.look_needed and o.look_reason == "not_found", f"status {o.status} look {o.look_needed} {o.look_reason}")
    check("2. the partial look (the footprint corner hidden) changes nothing: unchanged, not lost, estimate and flag as before, the look stays asked",
          bool(partial) and all(r["verdict"] == "unchanged" and r["clear"] is False for r in partial) and any(r["zone_with_depth"] is False for r in partial)
          and o.status != "lost" and o.moved_flag == flag_before and np.allclose(o.estimate, est_before) and o.look_needed,
          f"looks {[(r['t'], r['verdict'], r['clear'], r['zone_with_depth']) for r in partial]}")

    run(src, world, 1.55, T_END, hook=hook)
    check("3. a re-check of the spot after the hole is gone makes a clear look by itself and the beaker becomes lost (row M970: a partial look is repeated)",
          o.status == "lost", f"status {o.status}; looks {[(r['t'], r['verdict']) for r in src.looks.results]}")

    fus.set_look_needed(name, False)           # the flag cleared, as a decided look would (apply_look), so a new trigger can ask again
    src.note_pick_failed("beaker")             # a failed pick of the beaker asks for a look (row M949); the spot is bare now
    run(src, world, T_END + 0.05, T_END + 1.0, hook=hook)
    clear = [r for r in src.looks.results if r["clear"]]
    check("4. the clear look (a new trigger) makes the beaker lost: its verdict is LOST, the status is lost, the look is no longer asked",
          o.status == "lost" and clear and clear[-1]["verdict"] == "lost" and not o.look_needed, f"clear looks {[(r['t'], r['verdict']) for r in clear]}")
    check("5. the clear look's zone had depth at every point, the footprint corner included, and no arm in it",
          bool(clear) and clear[-1]["zone_with_depth"] is True and clear[-1]["blocked_by_arm"] is False, f"{clear[-1] if clear else None}")

    print("\n  the real orchestrator with the real source as its perception module:")
    world_o = ort.World()
    manip = ort.Manip(world_o)
    modules = {"navigation": ort.Nav().module(), "manipulation": manip.module(), "checker": ort.checker(), "world": world_o.w,
               "grounder": make_grounder(world_o.w), "perception": src}
    orch = make_orchestrator(ort.make_plan([ort.PICK, ort.PLACE, SINK]), modules, ORCH_CFG)
    for k in range(400):
        orch["step"]({"time": 0.01 * k})
        if orch["state"]["finished"] or orch["state"]["failure"]:
            break
    st = orch["state"]
    check("6. the lost beaker's later step (the place) is skipped with the lost reason; the pick runs; the sink runs; the result is a failure naming the object",
          st["status"] == ["done", "skipped", "done"] and st["skipped_steps"] and "beaker is lost" in st["skipped_steps"][0]["reason"]
          and st["result"]["result"] == "failure" and "lost object" in st["result"]["reason"], f"status {st['status']} result {st['result']}")

    report = rep.build(ort.World().w, ["beaker"], {"beaker": None}, st["result"]["result"], st["result"]["reason"], st["t"],
                       skipped_steps=st["result"]["skipped_steps"], statuses=src.report_statuses())
    row = report["objects"][0]
    text = rep.to_text(report)
    check("7. the end-of-run report shows the beaker as lost (status from the fusion object), with the lost reason in the result",
          src.report_statuses() == {"beaker": STATUS_LOST} and row["status"] == STATUS_LOST and "lost" in text, f"row {row['status']}")
    return check.done()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
