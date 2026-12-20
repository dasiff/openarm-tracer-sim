"""STANCE SEARCH SOURCE switch (row M931) and the knowledge-base stop (row M932). Builds the task's scene with FullCheck (no search runs).

STANCE_SEARCH_CFG["source"] (src/task_config.py) chooses what the stance search reads: "oracle" (the simulator's truth, as before, the default) or
"world_model" (the world model as the perception switch builds it, make_sim_world_model(..., source=None)). Checks:
  1. the config: the default is "oracle"; stance_search_source() returns it; a bad value is refused (ValueError), and the check does not change state.
  2. missing_for_search: the beaker is named first, then the hotplate; None when both are in the world model (fake worlds, no simulator).
  3. switch OFF, world_model = oracle: the search's two worlds built the way apply_stance_selection builds them (the trial world with source "sim_truth"
     or None, the search world as WorldModel([SimGroundTruthSource]) or make_sim_world_model(source None)) hold the same entries, field by field
     (ids, kinds, phrases, positions, axes, properties, found, times), and the beaker and hotplate poses are equal.
  4. the report notes: apply_stance_selection records "stance search source: ORACLE (simulator truth, labelled stand-in)" or
     "stance search source: world model" as the first note, with the switch OFF (a plan with no manipulation step stops before any search).
  5. switch ON, world_model: the beaker is not in the knowledge base after the first refresh (precondition, checked on a fresh scene), and
     apply_stance_selection returns out["stop"] = "object not in the knowledge base: beaker (the survey must run first)" with ok False; the note is recorded.
  6. switch ON, oracle: the search still reads the truth (no stop for the beaker); the plan with no manipulation step stops as before.

Run: MUJOCO_GL=egl python experiments/stance_source_switch_test.py   (exit 0 = pass). Heavy: builds the scene a few times (run it through run_capped).
"""

import dataclasses
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

from src import base_pose_source, perception_source  # noqa: E402
from src.full_check import FullCheck  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import STANCE_SOURCE_NOTE, apply_stance_selection, missing_for_search, stance_search_source  # noqa: E402
from src.task_config import STANCE_SEARCH_CFG, TASK_CFG  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel, make_sim_world_model  # noqa: E402

FAILS = []
ORACLE_NOTE = STANCE_SOURCE_NOTE["oracle"]
WORLD_NOTE = STANCE_SOURCE_NOTE["world_model"]
BEAKER_STOP = "object not in the knowledge base: beaker (the survey must run first)"


def check(name, cond, detail=""):
    """Prints one line per check; a failed check is recorded."""
    print(f"  {'ok  ' if cond else 'FAIL'} {name} {detail}")
    if not cond:
        FAILS.append(name)


def norm(v):
    """A comparable form of an entry field (arrays to tuples, dicts and lists recursively)."""
    if isinstance(v, np.ndarray):
        return ("array", tuple(np.asarray(v, float).ravel().tolist()), v.shape)
    if isinstance(v, dict):
        return tuple(sorted((str(k), norm(x)) for k, x in v.items()))
    if isinstance(v, (list, tuple)):
        return tuple(norm(x) for x in v)
    return v


def signature(world):
    """{entry id: the normalised fields of every entry} of a world model."""
    return {e.id: tuple((f.name, norm(getattr(e, f.name))) for f in dataclasses.fields(e)) for e in world.entries()}


class FakeWorld:
    """A stand-in for the world model's get(): holds the named entries only."""

    def __init__(self, names):
        self.names = set(names)

    def get(self, name):
        if name not in self.names:
            raise KeyError(f"the world model has no entry {name!r}")
        return name


def check_config():
    print("1. the config and the switch")
    check("the default source is oracle", STANCE_SEARCH_CFG["source"] == "oracle", f"(config {STANCE_SEARCH_CFG['source']!r})")
    check("stance_search_source() returns oracle", stance_search_source() == "oracle")
    STANCE_SEARCH_CFG["source"] = "camera"
    try:
        stance_search_source()
        check("a bad value is refused", False)
    except ValueError:
        check("a bad value is refused", True)
    finally:
        STANCE_SEARCH_CFG["source"] = "oracle"
    check("the config is back to oracle", stance_search_source() == "oracle")


def check_missing():
    print("2. missing_for_search")
    check("both entries present: None", missing_for_search(FakeWorld(["beaker", "hotplate", "bench"])) is None)
    check("beaker missing: beaker", missing_for_search(FakeWorld(["hotplate"])) == "beaker")
    check("hotplate missing: hotplate", missing_for_search(FakeWorld(["beaker"])) == "hotplate")
    check("both missing: beaker first", missing_for_search(FakeWorld([])) == "beaker")


def check_equal_worlds(fc):
    print("3. switch OFF: the world_model worlds equal the oracle worlds")
    perception_source.clear()
    t = fc.scene_data.time
    trial_oracle = make_sim_world_model(fc.model, fc.scene_data, TASK_CFG, source="sim_truth")          # the trial world, oracle (as before)
    trial_wm = make_sim_world_model(fc.model, fc.scene_data, TASK_CFG, source=None)                      # the trial world, world_model (switch OFF)
    search_oracle = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, TASK_CFG)])               # the search world, oracle (as before)
    search_oracle.refresh(t)
    search_wm = make_sim_world_model(fc.model, fc.scene_data, TASK_CFG)                                  # the search world, world_model (switch OFF)
    search_wm.refresh(t)
    check("the trial worlds hold the same entries", signature(trial_oracle) == signature(trial_wm), f"({len(trial_oracle.entries())} entries)")
    check("the search worlds hold the same entries", signature(search_oracle) == signature(search_wm), f"({len(search_oracle.entries())} entries)")
    check("the search world holds the beaker and the hotplate", missing_for_search(search_wm) is None)
    for name in ("beaker", "hotplate"):
        a, b = search_oracle.object_pose(name), search_wm.object_pose(name)
        check(f"{name} pose equal (oracle and world_model, switch OFF)", np.array_equal(a["position"], b["position"]) and np.array_equal(a["axis"], b["axis"]),
              f"at {np.round(a['position'], 4).tolist()}")
    perception_source.clear()


def run_apply(plan_tagged, run_dir):
    """apply_stance_selection with the default maps, the run folder in run_dir."""
    return apply_stance_selection(plan_tagged, TASK_CFG, say=lambda *a, **k: None, run_dir=run_dir)


def check_notes_and_no_manipulation():
    print("4. report notes, switch OFF (a plan with no manipulation step stops before the search)")
    empty = {"segments": []}
    with tempfile.TemporaryDirectory() as tmp:
        for mode in ("oracle", "world_model"):
            perception_source.clear()
            STANCE_SEARCH_CFG["source"] = mode
            try:
                out = run_apply(empty, tmp)
            finally:
                STANCE_SEARCH_CFG["source"] = "oracle"
            notes = out["report"]["notes"]
            want = ORACLE_NOTE if mode == "oracle" else WORLD_NOTE
            check(f"{mode}: first note is the source", notes and notes[0] == want, f"({notes[0] if notes else None!r})")
            check(f"{mode}: stops with the plan message, ok False", out["ok"] is False and out["stop"] == "the plan has no manipulation step", f"({out['stop']!r})")
    perception_source.clear()


def check_switch_on(beaker_plan, empty):
    print("5. switch ON, world_model: the beaker is missing, the search stops")
    perception_source.set_setting(perception_source.PERCEPTION)
    try:
        fresh = FullCheck(task_cfg=TASK_CFG, maps_dir=None, failure_log_dir=None)
        wm = make_sim_world_model(fresh.model, fresh.scene_data, TASK_CFG)                # the precondition: the world as the search builds it
        check("precondition: the beaker is not in the knowledge base yet (perception, first refresh)", missing_for_search(wm) == "beaker",
              f"(missing: {missing_for_search(wm)!r})")
        perception_source.clear()
        perception_source.set_setting(perception_source.PERCEPTION)
        with tempfile.TemporaryDirectory() as tmp:
            STANCE_SEARCH_CFG["source"] = "world_model"
            try:
                out = run_apply(beaker_plan, tmp)
            finally:
                STANCE_SEARCH_CFG["source"] = "oracle"
        check("world_model + switch ON: out['stop'] is the knowledge-base message", out["stop"] == BEAKER_STOP, f"({out['stop']!r})")
        check("world_model + switch ON: ok is False", out["ok"] is False)
        check("world_model + switch ON: the note is recorded first", out["report"]["notes"][0] == WORLD_NOTE, f"({out['report']['notes'][0]!r})")
        check("world_model + switch ON: the stop is in the notes too", out["report"]["notes"][-1] == BEAKER_STOP)
        perception_source.clear()
        print("6. switch ON, oracle: the search reads the truth (no knowledge-base stop); the plan with no manipulation step stops as before")
        with tempfile.TemporaryDirectory() as tmp:
            out = run_apply(empty, tmp)
        check("oracle + switch ON: the note is ORACLE", out["report"]["notes"][0] == ORACLE_NOTE, f"({out['report']['notes'][0]!r})")
        check("oracle + switch ON: the stop is the plan message, not the beaker one", out["stop"] == "the plan has no manipulation step", f"({out['stop']!r})")
    finally:
        perception_source.clear()


def main():
    from stance_search_proof import BEAKER_ON_HOTPLATE_PLAN             # the pipeline's own beaker-on-hotplate plan (experiments/)
    # This test builds world models outside a run (no localizer is registered here, NAV-12), so the base pose is pinned to the stand-in for these builds.
    # With the stand-in pinned, apply_stance_selection does not register its remembered start (it does under the localizer); the checks here stop before any base-pose read.
    base_pose_source.set_setting(base_pose_source.SIM_TRUTH)
    beaker_plan = postprocess(BEAKER_ON_HOTPLATE_PLAN, False, say=lambda *a, **k: None)
    empty = {"segments": []}
    check_config()
    check_missing()
    fc = FullCheck(task_cfg=TASK_CFG, maps_dir=None, failure_log_dir=None)
    check_equal_worlds(fc)
    check_notes_and_no_manipulation()
    check_switch_on(beaker_plan, empty)
    base_pose_source.set_setting(None)
    print("RESULT " + ("PASS" if not FAILS else f"FAIL ({len(FAILS)}): " + "; ".join(FAILS)))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
