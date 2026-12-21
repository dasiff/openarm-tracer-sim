"""Tests of layer 2 and layer 3 of grounding (row M868): the encoder match with its threshold, and the operator's question (src/grounding.py, src/grounding_encoder.py).

    python tests/test_grounding_encoder.py

Needs the encoder package (sentence-transformers) and the simulator's world model imports (mujoco) in the same environment, and the pinned model folder
(data/models/all-MiniLM-L6-v2). Exits 0 when all checks pass.

(a) an exact match resolves with no encoder call; (b) "flask" scores above the threshold and resolves to beaker; (c) a nonsense word scores below it and the operator is asked (the mock
operator always picks the first option); (d) a word of the synonym list that scores above the threshold for the wrong object is accepted and logged with wrong_kind set; (e) adding
an object rebuilds the prototypes and the new object can be matched.
"""

import sys
from pathlib import Path
from unittest import mock

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

import numpy as np  # noqa: E402

from src import grounding_encoder  # noqa: E402
from src.grounding import make_grounder, make_scripted_operator  # noqa: E402
from src.task_config import GROUNDING_CFG, OBJECT_SYNONYMS  # noqa: E402
from src.world_model import Entry, WorldModel  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")


PHRASES = {"beaker": ("beaker", "glass beaker"), "hotplate": ("hotplate", "hot plate"), "bench": ("bench", "lab bench")}


def make_world(ids=("beaker", "hotplate", "bench")):
    w = WorldModel([])
    for i in ids:
        w.upsert(Entry(i, i, PHRASES.get(i, (i,)), "object" if i == "beaker" else "fixture", np.zeros(3)))
    return w


def pick(phrase):
    return {"primitive": "pick", "objects": [{"phrase": phrase, "role": "manipulated"}]}


def run(world, phrase, operator=None):
    g = make_grounder(world, operator=operator)
    r = g["begin"](pick(phrase))
    while r["state"] == "asking":
        r = g["poll"]()
    return r, g["log"]


def encoder_logs(log):
    return [x for x in log if x["kind"].startswith("encoder")]


def main():
    thr = GROUNDING_CFG["threshold"]
    print("(a) exact match, no encoder call")
    world = make_world()
    with mock.patch.object(grounding_encoder, "encode", side_effect=AssertionError("encoder called")), \
            mock.patch.object(WorldModel, "prototypes", side_effect=AssertionError("prototypes built")):
        r, log = run(world, "beaker")
    check("'beaker' resolves to beaker by name, the encoder is not called", r["state"] == "resolved" and r["resolved"]["manipulated"].id == "beaker" and not encoder_logs(log))

    print("(b) 'flask' is accepted by score")
    r, log = run(world, "flask")
    e = encoder_logs(log)
    score = e[0]["score"] if e else None
    check("'flask' resolves to beaker with a score at or above the threshold",
          r["state"] == "resolved" and r["resolved"]["manipulated"].id == "beaker" and e and e[0]["kind"] == "encoder_accepted" and score >= thr,
          f"score {score}, runner-up {e[0]['runner_up']} {e[0]['runner_up_score']}, threshold {thr}")
    check("the log has the phrase, the object, the score and the runner-up", e and {"phrase", "entry", "score", "runner_up", "runner_up_score"} <= set(e[0]))

    print("(c) a nonsense word is below the threshold and the operator is asked")
    operator = make_scripted_operator([1, 1, 1], polls=0)            # always the first option
    r, log = run(world, "xqzvb blorf", operator=operator)
    below = [x for x in log if x["kind"] == "encoder_below"]
    check("the best score is below the threshold (logged as encoder_below)", below and below[0]["score"] < thr, f"score {below[0]['score'] if below else None}")
    check("the operator is asked once, with the phrase and the known objects", len(operator["asked"]) == 1 and operator["asked"][0][0] == "xqzvb blorf" and len(operator["asked"][0][1]) == 3)
    check("the operator's first option is taken and logged", r["state"] == "resolved" and any(x["kind"] == "operator_chose" and x["number"] == 1 for x in log))

    print("(d) a wrong-kind acceptance is logged with the flag")
    # 'beeker' is listed for beaker. Prototypes built without the word send it to bench above the threshold (the case found by the synonym test's own lists).
    saved = list(OBJECT_SYNONYMS["beaker"])
    try:
        OBJECT_SYNONYMS["beaker"].remove("beeker")
        world_d = make_world()
        world_d.prototypes()
    finally:
        OBJECT_SYNONYMS["beaker"] = saved                             # the list is restored before the lookup, so the flag can see the owner
    r, log = run(world_d, "beeker")
    acc = [x for x in log if x["kind"] == "encoder_accepted"]
    check("'beeker' is accepted to bench (wrong for beaker) above the threshold",
          r["state"] == "resolved" and r["resolved"]["manipulated"].id == "bench" and acc and acc[0]["score"] >= thr, f"{acc[0] if acc else None}")
    check("the wrong-kind flag is set and the owner named", acc and acc[0]["wrong_kind"] is True and acc[0]["listed_for"] == "beaker")

    print("(e) a new object rebuilds the prototypes and can be matched")
    world_e = make_world()
    before = sorted(world_e.prototypes())
    OBJECT_SYNONYMS["pipette"] = ["dropper", "dropper pipette"]
    try:
        world_e.upsert(Entry("pipette", "pipette", ("pipette",), "object", np.zeros(3)))
        after = sorted(world_e.prototypes())
        r, log = run(world_e, "dropper")
    finally:
        del OBJECT_SYNONYMS["pipette"]
    check("the prototypes are rebuilt for the new object", before == ["beaker", "bench", "hotplate"] and after == ["beaker", "bench", "hotplate", "pipette"], f"{before} -> {after}")
    check("'dropper' resolves to the new object", r["state"] == "resolved" and r["resolved"]["manipulated"].id == "pipette", f"{encoder_logs(log)}")

    n_ok = sum(results)
    print(f"{n_ok}/{len(results)} checks passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
