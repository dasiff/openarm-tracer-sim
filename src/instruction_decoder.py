"""Rule-based decoder of simple instructions: the planner's first try, no API call (decisions-log M866, M867).

    result = decode("Put the beaker on the hotplate")      # (plan, labels), or None when no pattern matches
    plan, labels = result

The instruction is lower-cased, the articles "the", "a" and "an" are removed, and it is matched against the table DECODER_PATTERNS in src/task_config.py (see the comment there). The patterns are
tried in table order and the first one that matches wins. A pattern matches when the instruction starts with one of its verb phrases and, for a pattern with prepositions, one of them
follows later. X is the object phrase (the words between the verb and the preposition, or after the verb) and Y the destination phrase (the words after the preposition).

Plan shape "not_implemented" gives one manipulation segment "action not implemented: <verb> the X <prep> the Y" (primitive "other", no navigation, no labels): the orchestrator stops at it with "no primitive for this step".
Plan shape "pick_and_place" gives four segments: navigate to X, pick up the X, navigate to Y, place the X on the Y. Plan shape "pick_only" gives two: navigate to X, pick up the X. The plan is
in the format of src/mpvi_schemas.Plan (the manipulation segments carry their primitive and object phrases); `labels` holds the same primitives and phrases apart, in the format of
src/mpvi_plan.attach_labels ({"labels": [{"index", "primitive", "objects"}]}). Navigation targets stay the bare phrases ("beaker"); the world model resolves them later. The check tags (the last
manipulation step before a navigation step, and the last step of the plan) are added by src/mpvi_postprocess.postprocess(), as for a reply of the LLM.

An instruction that matches no pattern, or whose X or Y is empty, gives None: the decoder does not guess. Simplification (kept from the old grammar file): in a pick_only pattern a trailing
"up" is dropped from X ("pick the beaker up"), and X or Y that is only "up" or "down" is not a phrase.

Contents:
    normalize, decode.
"""

import re

from src.task_config import DECODER_PATTERNS

_ARTICLES = re.compile(r"\b(the|a|an)\b")
_NOT_A_PHRASE = {"up", "down"}
_PLANS = ("pick_and_place", "pick_only", "not_implemented")


def normalize(instruction):
    """Lower case, trailing punctuation off, articles removed, spaces collapsed."""
    text = instruction.lower().strip().rstrip(".!?").strip()
    return " ".join(_ARTICLES.sub(" ", text).split())


def _split(words, preps):
    """Finds the first preposition (more than one word allowed) after at least one word; returns (x_words, prep_words, y_words) or None. At one position the longest preposition wins."""
    options = sorted((p.lower().split() for p in preps), key=len, reverse=True)
    for i in range(1, len(words)):
        for prep in options:
            if words[i:i + len(prep)] == prep:
                return words[:i], prep, words[i + len(prep):]
    return None


def _nav(target):
    return {"type": "navigation", "description": f"Navigate to the {target}", "completion_criteria": f"The robot is positioned in front of the {target}", "target": target,
            "primitive": None, "objects": None}


def _pick(x):
    return {"type": "manipulation", "description": f"pick up the {x}", "completion_criteria": f"the {x} is held by the gripper", "target": None,
            "primitive": "pick", "objects": [{"phrase": f"the {x}", "role": "manipulated"}]}


def _place(x, y):
    return {"type": "manipulation", "description": f"place the {x} on the {y}", "completion_criteria": f"the {x} is on the {y}", "target": None,
            "primitive": "place", "objects": [{"phrase": f"the {x}", "role": "manipulated"}, {"phrase": f"the {y}", "role": "destination"}]}


def _not_implemented(instruction, verb, x, prep, y):
    """One manipulation segment that the orchestrator stops at ("no primitive for this step": its primitive is "other"). No navigation segments; the labels are None."""
    text = f"{verb} the {x}" + (f" {prep} the {y}" if y else "")
    segment = {"type": "manipulation", "description": f"action not implemented: {text}", "completion_criteria": "n/a", "target": None, "primitive": "other", "objects": []}
    return {"task_name": instruction.strip(), "segments": [segment]}


def decode(instruction, patterns=None):
    """Reads a simple instruction by the sentence patterns of DECODER_PATTERNS.

    Args:
        instruction (str): The typed instruction, e.g. "Put the beaker on the hotplate".
        patterns (list or None): A pattern table in the format of DECODER_PATTERNS. Defaults to DECODER_PATTERNS.

    Returns:
        tuple or None: (plan, labels): labels is None for a not_implemented pattern; plan is a dict in the format of src/mpvi_schemas.Plan, labels a dict {"labels": [{"index", "primitive", "objects"}]} for the manipulation segments;
        None when no pattern matches or an object phrase is empty.

    Raises:
        ValueError: If a pattern names a plan shape other than pick_and_place, pick_only or not_implemented.
    """
    patterns = DECODER_PATTERNS if patterns is None else patterns
    text = normalize(instruction)
    for entry in patterns:
        if entry["plan"] not in _PLANS:
            raise ValueError(f"pattern {entry!r}: plan is one of {_PLANS}")
        for verb in sorted((v.lower() for v in entry["verbs"]), key=len, reverse=True):
            if not text.startswith(verb + " "):
                continue
            rest = text[len(verb):].split()
            if entry["plan"] == "pick_only":
                if entry["preps"]:
                    raise ValueError(f"pattern {entry!r}: a pick_only pattern has no prepositions")
                xw, prep, yw = (rest[:-1] if len(rest) > 1 and rest[-1] == "up" else rest), [], None   # Strips trailing 'up' from the object phrase for 'pick the beaker up' phrasings.
            elif entry["preps"]:
                found = _split(rest, entry["preps"])
                if found is None:
                    continue
                xw, prep, yw = found
            else:   # not_implemented without prepositions: X is everything after the verb
                xw, prep, yw = rest, [], None
            x, y = " ".join(xw), " ".join(yw or [])
            place = entry["plan"] in ("pick_and_place", "not_implemented") and yw is not None
            if not x or x in _NOT_A_PHRASE or (place and (not y or y in _NOT_A_PHRASE)):
                return None
            if entry["plan"] == "not_implemented":
                return _not_implemented(instruction, verb, x, " ".join(prep), y), None
            segments = [_nav(x), _pick(x)] + ([_nav(y), _place(x, y)] if place else [])
            plan = {"task_name": instruction.strip(), "segments": segments}
            labels = {"labels": [{"index": i, "primitive": s["primitive"], "objects": [dict(o) for o in s["objects"]]} for i, s in enumerate(segments) if s["type"] == "manipulation"]}
            return plan, labels
    return None
