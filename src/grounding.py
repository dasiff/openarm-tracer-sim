"""Grounding of the plan's object phrases at dispatch time (design plan 8, D4 addendum 3).

    grounder = make_grounder(world, search=make_search_stub(), operator=make_operator(), side="left")
    r = grounder["begin"](step)       # when a manipulation step starts
    while r["state"] == "asking": r = grounder["poll"]()      # a tick later, until the operator has answered
    r["state"]        "resolved" (r["resolved"] = {role: Entry}), "failed" (r["reason"]) or "asking" (the operator is being asked)

When a step starts (not when the plan is made, so a moved object is handled), each object phrase of the step is resolved against the world model (src/world_model.py). The matching is
deterministic, no LLM: the phrase lower-cased with articles removed; a phrase equal to one of an entry's own phrases matches that entry first; property words ("full", "empty", "hot") must hold for the entry; the last remaining word is the head noun and must be the
head (last word) of one of the entry's phrases; every other word must be a word of the entry (its phrases, its text properties). A phrase with no noun ("the full one") matches every entry whose
property words hold. Three results:
  * one match: the entry is the step's object for that role.
  * none: the search module is called (search(phrase, world) -> {"status": "found" | "not_found" | "not_implemented", "entries": [...]}); found entries are written into the world model and used
    (the phrase is not matched again); the stub returns "not_implemented" and the plan stops with "object not found, search not implemented: <phrase>"; the real search is item B8 of design plan 9.
  * several: for a place step, the candidates are first narrowed to the ones the manipulating hand holds. If several remain the operator is asked (the candidates are printed on the console, with
    their positions and properties, and shown in the viewer's status text; the operator answers with a number; the choice is logged). With no operator present (unattended runs, the default)
    the plan stops with "ambiguous reference: <phrase>" and the candidates.
Layers 2 and 3 (row M868; the full-catalogue and search-fallback decisions of 2026-12-21). When no entry matches by its names, a sentence-transformer encoder scores the phrase against
every object of the catalogue (OBJECT_SYNONYMS in src/task_config.py, found or not; src/grounding_encoder.py). The chain, stopping at the first match:
  2a. the best score is at or above GROUNDING_CFG["threshold"] and that object is in the world model: accepted ("encoder_accepted", logged with the runner-up and whether the phrase is
      listed for another object, "wrong_kind");
  2b. at or above the threshold but the object is not in the world model yet: search(phrase, world); an entry the search returns for that object is written into the world model and used;
      otherwise the operator is asked;
  3. below the threshold against everything: search(phrase, world) with the phrase as it is; found entries are written into the world model and used; otherwise the operator is asked.
The operator is asked only after search has failed or is not implemented, and only when there is an operator: the operator is offered every catalogue object, by score (the ones not yet found
as CatalogueObject, by name), and picks one or answers 0 for none. A picked object not in the world model is searched for by its name; if that search fails, the plan stops with
"object not found after search: <name>"; 0 stops it with "operator rejected all matches: <phrase>".
Without an operator (unattended) the plan stops at the search result. With the encoder off or unavailable, the search path runs alone. The encoder is not used for words that resolve by names
(layer 1), and no LLM is used for word matching.
Then the step's own checks: a pick needs a manipulated object that nothing holds, in a hand that holds nothing; a place needs the manipulated object to be the one in the manipulating hand
(the phrase must resolve to what the hand holds, or the step stops), and a destination.

The operator is a dict: {"present": bool, "ask": ask(phrase, candidates, kind="ambiguous") (shows the request; kind "failure" is the orchestrator's question after a failed step, whose candidates are the options
retry / skip / abort: src/orchestrator.py), "answer": answer() -> the chosen number (1 to len(candidates)) or None while nobody has answered}.
make_operator() gives an unattended one (present False). make_scripted_operator() answers from a list after some polls (tests, and a stand-in for the viewer keys, which are LATER).

Every decision goes to grounder["log"]: dicts with "kind" ("resolved", "search", "operator_asked", "operator_chose", "failed"), the phrase, and the candidates' ids.

Contents:
    tokens, resolve, make_search_stub, make_operator, make_scripted_operator, make_grounder.
"""

import re

from src.grounding_encoder import owner_of
from src.task_config import GROUNDING_CFG

ARTICLES = {"the", "a", "an", "this", "that", "these", "those", "some", "one", "ones", "it"}
PROPERTY_WORDS = {
    "full": lambda e: e.properties.get("contents", "empty") != "empty",
    "empty": lambda e: e.properties.get("contents", "empty") == "empty",
    "hot": lambda e: e.properties.get("hot") is True,
}


def tokens(phrase):
    """Splits a phrase into lower-case words.

    Args:
        phrase (str): For example "The glass beaker".

    Returns:
        list[str]: The words ("the", "glass", "beaker").
    """
    return re.findall(r"[a-z0-9]+", phrase.lower())


def resolve(world, phrase):
    """Matches a phrase against the world model's entries.

    Args:
        world (WorldModel): The knowledge base.
        phrase (str): The phrase from the plan.

    Returns:
        list[Entry]: The matching entries (see the module docstring for the rule), in the model's order.
    """
    toks = [t for t in tokens(phrase) if t not in ARTICLES]
    exact = [e for e in world.entries() if toks and any(tokens(ph) == toks for ph in e.phrases)]
    if exact:                                                      # a phrase that is one of the entry's own ("hot plate") is not split into a property word and a noun
        return exact
    props = [t for t in toks if t in PROPERTY_WORDS]
    nouns = [t for t in toks if t not in PROPERTY_WORDS]
    out = []
    for e in world.entries():
        if not all(PROPERTY_WORDS[p](e) for p in props):
            continue
        if nouns:
            words = e.words()
            if not any(tokens(ph)[-1] == nouns[-1] for ph in e.phrases) or not set(nouns[:-1]) <= words:
                continue
        out.append(e)
    return out


def _rank_by_encoder(world, phrase, note):
    """Layer 2 (row M868, full catalogue decided 2026-12-21): the phrase scored against every object of the catalogue (OBJECT_SYNONYMS), found or not, best first.

    Returns:
        list of (str, float): (catalogue name, score) pairs, or None when the encoder cannot be used (logged as "encoder_unavailable").
    """
    from src import grounding_encoder as ge
    try:
        protos = world.prototypes()
    except (ImportError, FileNotFoundError) as e:
        note("encoder_unavailable", phrase=phrase, reason=str(e))
        return None
    return ge.rank(phrase, protos)


def make_search_stub():
    """Builds the search module's stand-in: it reports that search is not implemented.

    Returns:
        dict: {"name": "search stub", "search": search(phrase, world) -> {"status": "not_implemented", "entries": []}}.
    """
    return {"name": "search stub", "search": lambda phrase, world: {"status": "not_implemented", "entries": []}}


def make_operator(present=False):
    """Builds an operator that cannot answer (unattended runs).

    Args:
        present (bool): Whether an operator is there. Defaults to False.

    Returns:
        dict: See the module docstring; ask() only prints, answer() is always None.
    """
    def ask(phrase, candidates, kind="ambiguous", scores=None):
        if kind == "unrecognised":                          # layer 3 (row M868): every known object with its score; 0 = none of them
            text = "; ".join(f"{i + 1}) {c.describe()} score {s:.3f}" for i, (c, s) in enumerate(zip(candidates, scores)))
            print(f"[grounding] {phrase!r} matches no object by name and no score reaches the threshold; 0) none; {text}")
            return
        text = "; ".join(f"{i + 1}) {c.describe()}" for i, c in enumerate(candidates))
        print(f"[operator] {phrase}: {text}" if kind == "failure" else f"[grounding] {phrase!r} is ambiguous; candidates: {text}")
    return {"name": "operator" if present else "no operator", "present": present, "ask": ask, "answer": lambda: None}


def make_scripted_operator(answers, polls=1):
    """Builds an operator that answers from a list, `polls` polls after each question (tests).

    Args:
        answers (list[int]): The numbers to answer, one per question, in order.
        polls (int): How many answer() calls return None before the answer. Defaults to 1.

    Returns:
        dict: See the module docstring, plus "asked": the list of (phrase, candidate ids) asked.
    """
    S = {"i": 0, "wait": 0, "open": False, "asked": []}
    base = make_operator(True)

    def ask(phrase, candidates, kind="ambiguous", scores=None):
        base["ask"](phrase, candidates, kind, scores)
        S["asked"].append((phrase, [c.id for c in candidates]))
        S["open"], S["wait"] = True, polls

    def answer():
        if not S["open"]:
            return None
        if S["wait"] > 0:
            S["wait"] -= 1
            return None
        S["open"] = False
        S["i"] += 1
        return answers[S["i"] - 1]
    return {"name": "scripted operator", "present": True, "ask": ask, "answer": answer, "asked": S["asked"]}


class CatalogueObject:
    """A catalogue object (OBJECT_SYNONYMS) that is not in the world model yet. The operator can pick it by its name; grounding then searches for the name (row M868).

    Attributes:
        id (str): The catalogue name, which is the world-model id the object will have.
    """

    def __init__(self, name):
        self.id = name

    def describe(self):
        return f"{self.id} (not found yet)"


def make_grounder(world, search=None, operator=None, side="left"):
    """Builds the grounding module.

    Args:
        world (WorldModel): The knowledge base (refreshed at every begin()).
        search (dict or None): The search module. Defaults to the stub.
        operator (dict or None): The operator. Defaults to none present.
        side (str): The manipulating hand, "left" or "right". Defaults to "left".

    Returns:
        dict: {"begin"(step) -> result, "poll"() -> result, "phase"() -> str (the viewer's text while asking), "log": list}. A result is {"state": "resolved", "resolved": {role: Entry}},
        {"state": "failed", "reason": str} or {"state": "asking", "phrase", "candidates"}.
    """
    search = search or make_search_stub()
    operator = operator or make_operator()
    log = []
    S = {"gen": None, "candidates": None, "phrase": None}

    def note(kind, **kw):
        log.append({"time": world.time, "kind": kind, **kw})

    def fail(reason, **kw):
        note("failed", reason=reason, **kw)
        return {"state": "failed", "reason": reason, "phrase": kw.get("phrase"), "not_found": bool(kw.get("not_found"))}

    def run(step):
        """Generator: yields ("ask", phrase, candidates) and receives the operator's number; returns the final result dict."""
        prim, resolved = step["primitive"], {}

        def world_ids():
            return {e.id for e in world.entries()}

        def not_found(phrase, sr):
            if sr is not None and sr["status"] == "not_implemented":
                return fail(f"object not found, search not implemented: {phrase}", phrase=phrase, not_found=True)
            return fail(f"object not found: {phrase}", phrase=phrase, not_found=True)

        def search_once(phrase):
            sr = search["search"](phrase, world)
            note("search", phrase=phrase, status=sr["status"])
            return sr

        def operator_pick(phrase, ranking, sr):
            """Generator, layer 3 (row M868): asked only after search has failed. The operator is offered EVERY catalogue object (OBJECT_SYNONYMS), best score first: the ones in
            the world model as their entries, the others as CatalogueObject (by name). 0 = none. A picked object that is not in the world model is searched for by its name.
            Returns (entry, None) or (None, failure)."""
            if not operator["present"]:
                return None, not_found(phrase, sr)
            known = {e.id: e for e in world.entries()}
            cands = [known.get(name) or CatalogueObject(name) for name, _ in ranking]
            scores = [round(s, 3) for _, s in ranking]
            note("operator_asked", phrase=phrase, candidates=[c.id for c in cands], why="unrecognised", scores=scores)
            n = yield ("ask", phrase, cands, {"kind": "unrecognised", "scores": scores})
            if not isinstance(n, int) or not 0 <= n <= len(cands):
                return None, fail(f"the operator's answer {n!r} is not one of 0 to {len(cands)} for {phrase!r}", phrase=phrase)
            if n == 0:
                note("operator_chose", phrase=phrase, chosen=None, number=0)
                return None, fail(f"operator rejected all matches: {phrase}", phrase=phrase, not_found=True)
            chosen = cands[n - 1]
            note("operator_chose", phrase=phrase, chosen=chosen.id, number=n)
            if isinstance(chosen, CatalogueObject):                  # not in the world model yet: search for its name
                sr_name = search_once(chosen.id)
                hit = [] if sr_name["status"] == "not_implemented" else [e for e in sr_name["entries"] if e.id == chosen.id]
                if not hit:
                    return None, fail(f"object not found after search: {chosen.id}", phrase=phrase, not_found=True)
                for e in sr_name["entries"]:
                    world.upsert(e)
                return hit[0], None
            return chosen, None

        for o in step["objects"]:
            phrase, role = o["phrase"], o["role"]
            found = resolve(world, phrase)                                 # layer 1: exact match on the names and synonyms of the entries in the world model
            ranking = None
            if not found and GROUNDING_CFG["enabled"]:
                ranking = _rank_by_encoder(world, phrase, note)            # layer 2: the phrase against the whole catalogue (OBJECT_SYNONYMS), found or not
            if ranking is not None and ranking[0][1] >= GROUNDING_CFG["threshold"] and not found:
                best, score = ranking[0]
                runner, runner_score = ranking[1] if len(ranking) > 1 else (None, None)
                owner = owner_of(phrase)
                note("encoder_accepted", phrase=phrase, entry=best, score=round(score, 4), runner_up=runner, runner_up_score=runner_score and round(runner_score, 4),
                     listed_for=owner, wrong_kind=owner is not None and owner != best)
                if best in world_ids():                                    # 2a: the catalogue object is in the world model
                    found = [world.get(best)]
                else:                                                      # 2b: it is not found yet: search for the phrase
                    sr = search_once(phrase)
                    hit = [] if sr["status"] == "not_implemented" else [e for e in sr["entries"] if e.id == best]
                    if hit:
                        for e in sr["entries"]:
                            world.upsert(e)
                        found = hit
                    else:
                        found, failed = yield from operator_pick(phrase, ranking, sr)
                        if failed:
                            return failed
                        found = [found]
            elif ranking is not None and not found:                        # 3: below the threshold against everything: search for the phrase as it is
                note("encoder_below", phrase=phrase, best=ranking[0][0], score=round(ranking[0][1], 4))
                sr = search_once(phrase)
                if sr["status"] != "not_implemented" and sr["entries"]:
                    for e in sr["entries"]:
                        world.upsert(e)
                    found = list(sr["entries"])
                else:
                    found, failed = yield from operator_pick(phrase, ranking, sr)
                    if failed:
                        return failed
                    found = [found]
            if not found:                                                  # the encoder is off or cannot be used: the search path as before
                sr = search_once(phrase)
                if sr["status"] == "not_implemented" or not sr["entries"]:
                    return not_found(phrase, sr)
                for e in sr["entries"]:
                    world.upsert(e)
                found = list(sr["entries"])
            if len(found) > 1 and prim == "place" and role == "manipulated":
                held = [e for e in found if e.properties.get("held_by") == side]
                if held:
                    found = held
            if len(found) > 1:
                if not operator["present"]:
                    return fail(f"ambiguous reference: {phrase!r}; candidates: " + "; ".join(e.describe() for e in found), phrase=phrase, candidates=[e.id for e in found])
                note("operator_asked", phrase=phrase, candidates=[e.id for e in found])
                n = yield ("ask", phrase, found)
                if not isinstance(n, int) or not 1 <= n <= len(found):
                    return fail(f"the operator's answer {n!r} is not one of 1 to {len(found)} for {phrase!r}", phrase=phrase)
                found = [found[n - 1]]
                note("operator_chose", phrase=phrase, chosen=found[0].id, number=n)
            resolved[role] = found[0]
            note("resolved", phrase=phrase, role=role, entry=found[0].id)
        man, dest = resolved.get("manipulated"), resolved.get("destination")
        # No precondition checks on the hand (DECIDED 2026-12-02, Part 4: the paper's steps run as written): a pick runs even if the hand is full and a place runs even
        # if the hand is empty; the routine attempts it, and the check decides. Only the names are checked here.
        if prim == "pick" and man is None:
            return fail("the pick step names no object to pick up")
        if prim == "place" and (man is None or dest is None):
            return fail("the place step needs an object (manipulated) and a surface (destination)")
        return {"state": "resolved", "resolved": resolved}

    def advance(value=None):
        try:
            item = S["gen"].send(value) if value is not None else next(S["gen"])
        except StopIteration as stop:
            S["gen"] = None
            return stop.value
        _, phrase, cands = item[0], item[1], item[2]
        meta = item[3] if len(item) > 3 else {}
        S["phrase"], S["candidates"] = phrase, cands
        operator["ask"](phrase, cands, **meta)
        return {"state": "asking", "phrase": phrase, "candidates": cands}

    def begin(step):
        world.refresh()
        S["gen"] = run(step)
        return advance()

    def poll():
        if S["gen"] is None:
            return {"state": "failed", "reason": "no grounding in progress"}
        n = operator["answer"]()
        if n is None:
            return {"state": "asking", "phrase": S["phrase"], "candidates": S["candidates"]}
        return advance(n)

    def phase():
        if S["gen"] is None:
            return "GROUNDING"
        return f"ASK OPERATOR {S['phrase']!r}: " + "; ".join(f"{i + 1}) {c.describe()}" for i, c in enumerate(S["candidates"]))

    return {"name": "grounding", "begin": begin, "poll": poll, "phase": phase, "log": log}
