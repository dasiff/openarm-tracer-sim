"""Rule-based decoder of simple instructions: the planner's first try, no API call (decisions-log M866).

    result = decode("Put the beaker on the hotplate")      # (plan, labels), or None when no pattern matches
    plan, labels = result

The instruction is lower-cased, the articles "the", "a" and "an" are removed, and it is matched against three sentence patterns. X is the object phrase (the text between the verb and the
preposition, or after the verb) and Y the destination phrase (the text after the preposition):

    1. put / place X on / in Y        set X down on Y
    2. move X to / onto / on to Y
    3. pick up X      pick X up      grab X      pick X

Patterns 1 and 2 give four segments: navigate to X, pick up the X, navigate to Y, place the X on the Y. Pattern 3 gives two: navigate to X, pick up the X. The plan is in the format of
src/mpvi_schemas.Plan (the manipulation segments carry their primitive and object phrases); `labels` holds the same primitives and phrases apart, in the format of src/mpvi_plan.attach_labels
({"labels": [{"index", "primitive", "objects"}]}). Navigation targets stay the bare phrases ("beaker"); the world model resolves them later. The check tags (the last manipulation step before a
navigation step, and the last step of the plan) are added by src/mpvi_postprocess.postprocess(), as for a reply of the LLM.

An instruction that matches no pattern, or whose X or Y is empty, gives None: the decoder does not guess.

Contents:
    decode(instruction).
"""

import re

_ARTICLES = re.compile(r"\b(the|a|an)\b")
_PREP_DEST = r"(?:on|in)"
_PATTERNS = (
    ("place", re.compile(rf"^(?:put|place) (?P<x>.+?) {_PREP_DEST} (?P<y>.+)$")),
    ("place", re.compile(r"^set (?P<x>.+?) down on (?P<y>.+)$")),
    ("place", re.compile(r"^move (?P<x>.+?) (?:onto|on to|to) (?P<y>.+)$")),
    ("pick", re.compile(r"^pick up (?P<x>.+)$")),
    ("pick", re.compile(r"^pick (?P<x>.+?) up$")),
    ("pick", re.compile(r"^grab (?P<x>.+)$")),
    ("pick", re.compile(r"^pick (?P<x>.+)$")),
)


def _normalize(instruction):
    """Lower case, trailing punctuation off, articles removed, spaces collapsed."""
    text = instruction.lower().strip().rstrip(".!?").strip()
    return " ".join(_ARTICLES.sub(" ", text).split())


def _nav(target):
    return {"type": "navigation", "description": f"Navigate to the {target}", "completion_criteria": f"The robot is positioned in front of the {target}", "target": target,
            "primitive": None, "objects": None}


def _pick(x):
    return {"type": "manipulation", "description": f"pick up the {x}", "completion_criteria": f"the {x} is held by the gripper", "target": None,
            "primitive": "pick", "objects": [{"phrase": f"the {x}", "role": "manipulated"}]}


def _place(x, y):
    return {"type": "manipulation", "description": f"place the {x} on the {y}", "completion_criteria": f"the {x} is on the {y}", "target": None,
            "primitive": "place", "objects": [{"phrase": f"the {x}", "role": "manipulated"}, {"phrase": f"the {y}", "role": "destination"}]}


def decode(instruction):
    """Reads a simple instruction by its sentence pattern.

    Args:
        instruction (str): The typed instruction, e.g. "Put the beaker on the hotplate".

    Returns:
        tuple or None: (plan, labels): plan is a dict in the format of src/mpvi_schemas.Plan, labels a dict {"labels": [{"index", "primitive", "objects"}]} for the manipulation segments;
        None when no pattern matches or an object phrase is empty.
    """
    text = _normalize(instruction)
    for kind, pattern in _PATTERNS:
        m = pattern.match(text)
        if m is None:
            continue
        x, y = m.group("x").strip(), (m.groupdict().get("y") or "").strip()
        if not x or x == "up" or (kind == "place" and not y):      # "pick up" alone would read as X = "up"
            return None
        segments = [_nav(x), _pick(x)] + ([_nav(y), _place(x, y)] if kind == "place" else [])
        plan = {"task_name": instruction.strip(), "segments": segments}
        labels = {"labels": [{"index": i, "primitive": s["primitive"], "objects": [dict(o) for o in s["objects"]]} for i, s in enumerate(segments) if s["type"] == "manipulation"]}
        return plan, labels
    return None
