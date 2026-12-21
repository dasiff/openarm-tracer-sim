"""Tests of layer 2 and layer 3 of grounding (row M868): the encoder match with its threshold, and the operator's question (src/grounding.py, src/grounding_encoder.py).

    python tests/test_grounding_encoder.py

Needs the encoder package (sentence-transformers) and the simulator's world model imports (mujoco) in the same environment, and the pinned model folder
(data/models/all-MiniLM-L6-v2). Exits 0 when all checks pass.

(a) an exact match resolves with no encoder call; (b) "flask" scores above the threshold and resolves to beaker; (c) a nonsense word scores below it and the operator is asked (the mock
operator always picks the first option); (d) a word of the synonym list that scores above the threshold for the wrong object is accepted and logged with wrong_kind set; (e) adding
an object rebuilds the prototypes and the new object can be matched.

Full catalogue and search fallback (decided 2026-12-21; fake search and fake operator): (f) "flask" with beaker not yet in the world model: the encoder matches beaker in the catalogue,
search is called and says not implemented, the operator is asked; (g) the same, and search finds beaker: it is added to the world model and returned; (h) "xqzvb" below the threshold:
search is called with "xqzvb" as it is, finds nothing, the operator is asked; (i) the same, and search finds "xqzvb": it is added and returned.
(j) "flask" with beaker unfound: the operator is offered every catalogue object, picks beaker, search for "beaker" fails, the plan stops with "object not found after search: beaker";
(k) the same, and the operator picks 0: the plan stops with "operator rejected all matches: flask".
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


def run(world, phrase, operator=None, search=None):
    g = make_grounder(world, search=search, operator=operator)
    r = g["begin"](pick(phrase))
    while r["state"] == "asking":
        r = g["poll"]()
    return r, g["log"]


def fake_search(calls, status, entries=()):
    """A search stand-in: records each phrase it is called with and returns the given status and entries."""
    def search(phrase, world):
        calls.append(phrase)
        return {"status": status, "entries": list(entries)}
    return {"name": "fake search", "search": search}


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

    print("(f) 'flask' with beaker not yet found: the catalogue match is beaker, search is called and says not implemented, the operator is asked")
    world_f = make_world(ids=("hotplate", "bench"))                       # beaker is not in the world model yet
    ranked = grounding_encoder.rank("flask", world_f.prototypes())       # the catalogue's scores (every object, found or not)
    scores = dict(ranked)
    print(f"     scores for 'flask': beaker {scores['beaker']:.4f}, hotplate {scores['hotplate']:.4f}, bench {scores['bench']:.4f} (threshold {thr})")
    check("the best catalogue match for 'flask' is beaker, at or above the threshold", ranked[0][0] == "beaker" and ranked[0][1] >= thr, f"best {ranked[0][0]} {ranked[0][1]:.4f}")
    check("the encoder does not match hotplate or bench (both below the threshold)", scores["hotplate"] < thr and scores["bench"] < thr)
    calls_f = []
    operator_f = make_scripted_operator([0], polls=0)                    # the operator says none, so the step fails
    r, log = run(world_f, "flask", operator=operator_f, search=fake_search(calls_f, "not_implemented"))
    check("search is called with 'flask' (after the encoder match, before the operator)", calls_f == ["flask"])
    asked_f = operator_f["asked"]
    check("the operator is asked once with 'flask', offered every catalogue object", len(asked_f) == 1 and asked_f[0][0] == "flask" and sorted(asked_f[0][1]) == ["beaker", "bench", "hotplate"],
          f"{asked_f}")
    check("the operator's none fails the step: 'operator rejected all matches: flask'",
          r["state"] == "failed" and r["not_found"] is True and r["reason"] == "operator rejected all matches: flask", f"{r.get('reason')}")

    print("(g) 'flask' with beaker not yet found, search finds beaker: beaker is added to the world model and returned")
    world_g = make_world(ids=("hotplate", "bench"))
    calls_g = []
    beaker_found = Entry("beaker", "beaker", PHRASES["beaker"], "object", np.zeros(3))
    operator_g = make_scripted_operator([1], polls=0)
    r, log = run(world_g, "flask", operator=operator_g, search=fake_search(calls_g, "found", [beaker_found]))
    check("search is called with 'flask' and the step resolves to beaker", calls_g == ["flask"] and r["state"] == "resolved" and r["resolved"]["manipulated"].id == "beaker",
          f"{r.get('reason', '')}")
    check("beaker is in the world model now", "beaker" in {e.id for e in world_g.entries()})
    check("the operator is not asked", operator_g["asked"] == [])

    print("(h) 'xqzvb' below the threshold: search is called with 'xqzvb' as it is, finds nothing, the operator is asked")
    world_h = make_world()
    calls_h = []
    operator_h = make_scripted_operator([0], polls=0)
    r, log = run(world_h, "xqzvb", operator=operator_h, search=fake_search(calls_h, "not_found"))
    below_h = [x for x in log if x["kind"] == "encoder_below"]
    check("'xqzvb' is below the threshold (logged as encoder_below), and search is called with 'xqzvb'",
          below_h and below_h[0]["score"] < thr and calls_h == ["xqzvb"], f"score {below_h[0]['score'] if below_h else None}")
    check("the operator is asked once with 'xqzvb' after search has found nothing",
          len(operator_h["asked"]) == 1 and operator_h["asked"][0][0] == "xqzvb")
    check("the operator's none fails the step as not found", r["state"] == "failed" and r["not_found"] is True)

    print("(i) 'xqzvb' below the threshold, search finds 'xqzvb': it is added to the world model and returned")
    world_i = make_world()
    calls_i = []
    xqzvb_found = Entry("xqzvb", "xqzvb", ("xqzvb",), "object", np.zeros(3))
    operator_i = make_scripted_operator([0], polls=0)
    r, log = run(world_i, "xqzvb", operator=operator_i, search=fake_search(calls_i, "found", [xqzvb_found]))
    check("search finds 'xqzvb': the step resolves to it", r["state"] == "resolved" and r["resolved"]["manipulated"].id == "xqzvb", f"{r.get('reason', '')}")
    check("'xqzvb' is in the world model now", "xqzvb" in {e.id for e in world_i.entries()})
    check("the operator is not asked", operator_i["asked"] == [])

    print("(j) 'flask' with beaker unfound: search says not implemented, the operator is offered beaker, bench and hotplate and picks beaker, search is called for 'beaker', and that fails too")
    world_j = make_world(ids=("hotplate", "bench"))
    calls_j = []
    operator_j = make_scripted_operator([1], polls=0)                    # the first offered option
    r, log = run(world_j, "flask", operator=operator_j, search=fake_search(calls_j, "not_implemented"))
    offered_j = operator_j["asked"][0][1] if operator_j["asked"] else []
    print(f"     offered to the operator, in order: {[getattr(c, 'id', c) for c in offered_j]}")
    check("the operator is offered beaker, bench and hotplate", sorted(getattr(c, "id", c) for c in offered_j) == ["beaker", "bench", "hotplate"],
          f"{[getattr(c, 'id', c) for c in offered_j]}")
    check("the operator picks beaker (the first offered, and the best catalogue match)", offered_j and getattr(offered_j[0], "id", offered_j[0]) == "beaker")
    check("search is called for 'flask', then for 'beaker' after the pick", calls_j == ["flask", "beaker"], f"{calls_j}")
    check("the plan stops with 'object not found after search: beaker'",
          r["state"] == "failed" and r["reason"] == "object not found after search: beaker", f"{r.get('reason')}")

    print("(k) same setup, the operator picks 0: the plan stops with 'operator rejected all matches: flask'")
    world_k = make_world(ids=("hotplate", "bench"))
    calls_k = []
    operator_k = make_scripted_operator([0], polls=0)
    r, log = run(world_k, "flask", operator=operator_k, search=fake_search(calls_k, "not_implemented"))
    check("the plan stops with 'operator rejected all matches: flask'",
          r["state"] == "failed" and r["reason"] == "operator rejected all matches: flask", f"{r.get('reason')}")
    check("search is called only for 'flask' (not for any object the operator did not pick)", calls_k == ["flask"], f"{calls_k}")

    n_ok = sum(results)
    print(f"{n_ok}/{len(results)} checks passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
