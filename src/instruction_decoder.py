"""Rule-based decoder of simple instructions: the planner's first try, no API call (decisions-log M866).

    result = decode("Put the beaker on the hotplate")      # (plan, labels), or None when no pattern matches
    plan, labels = result

The instruction is lower-cased, the articles "the", "a" and "an" are removed, and it is matched against the sentence patterns in models/instruction_grammar.json (DECODER_CFG["grammar_file"]; the
first rule that matches wins). X is the object phrase (the text between the verb and the preposition, or after the verb) and Y the destination phrase (the text after the preposition). The file
starts with three patterns:

    1. put / place X on / in Y        set X down on Y
    2. move X to / onto / on to Y
    3. pick up X      pick X up      grab X      pick X

A new phrasing is a new line in the file, no code (a rule learned from the LLM is proposed by src/instruction_learning.py and added only after a person approves it).

Patterns 1 and 2 give four segments: navigate to X, pick up the X, navigate to Y, place the X on the Y. Pattern 3 gives two: navigate to X, pick up the X. The plan is in the format of
src/mpvi_schemas.Plan (the manipulation segments carry their primitive and object phrases); `labels` holds the same primitives and phrases apart, in the format of src/mpvi_plan.attach_labels
({"labels": [{"index", "primitive", "objects"}]}). Navigation targets stay the bare phrases ("beaker"); the world model resolves them later. The check tags (the last manipulation step before a
navigation step, and the last step of the plan) are added by src/mpvi_postprocess.postprocess(), as for a reply of the LLM.

An instruction that matches no pattern, or whose X or Y is empty, gives None: the decoder does not guess.

Contents:
    GrammarError, compile_rule, load_grammar, normalize, decode.
"""

import json
import re
from pathlib import Path

from src.task_config import DECODER_CFG

PROJECT_ROOT = Path(__file__).resolve().parent.parent
_ARTICLES = re.compile(r"\b(the|a|an)\b")
_PIECES = re.compile(r"(\{x\}|\{y\}|\([^()]*\))")
_cache = {}


class GrammarError(ValueError):
    """The grammar file or a rule in it is not usable."""


def compile_rule(rule):
    """Checks one rule and turns its pattern into a regular expression.

    Args:
        rule (dict): {"shape": "place" or "pick", "pattern": "put {x} (on|in) {y}"}; see models/instruction_grammar.json.

    Returns:
        tuple: (shape, compiled regular expression with the groups x and, for place, y).

    Raises:
        GrammarError: If the rule breaks the pattern rules (a missing slot, a repeated slot, two slots side by side, no leading word, an empty alternative).
    """
    shape, pattern = rule.get("shape"), str(rule.get("pattern", "")).lower().strip()
    if shape not in ("place", "pick"):
        raise GrammarError(f"rule {rule!r}: the shape is place or pick")
    if pattern.count("{x}") != 1 or pattern.count("{y}") != (1 if shape == "place" else 0):
        raise GrammarError(f"rule {rule!r}: a place pattern holds {{x}} once and {{y}} once, a pick pattern {{x}} once and no {{y}}")
    if re.search(r"\}\s*\{", pattern) or not re.match(r"^[a-z(]", pattern):
        raise GrammarError(f"rule {rule!r}: the pattern must start with a word and keep the slots apart by a word")
    out = []
    for piece in _PIECES.split(pattern):
        if piece == "{x}":
            out.append("(?P<x>.+?)")
        elif piece == "{y}":
            out.append("(?P<y>.+)")
        elif piece.startswith("("):
            alts = [a.strip() for a in piece[1:-1].split("|")]
            if not all(alts):
                raise GrammarError(f"rule {rule!r}: an empty alternative")
            out.append("(?:" + "|".join(re.escape(a) for a in sorted(alts, key=len, reverse=True)) + ")")
        else:
            out.append(re.escape(piece))
    return shape, re.compile("^" + "".join(out) + "$")


def _literal_length(pattern):
    """The number of fixed characters in a pattern (slots do not count, a group counts its longest alternative): its specificity."""
    total = 0
    for piece in _PIECES.split(pattern.lower()):
        if piece in ("{x}", "{y}"):
            continue
        total += max(len(a.strip()) for a in piece[1:-1].split("|")) if piece.startswith("(") else len(piece.strip())
    return total


def load_grammar(path=None):
    """Reads the grammar file (re-read when it changes).

    Args:
        path (str or Path or None): Defaults to DECODER_CFG["grammar_file"].

    Returns:
        dict: {"rules": [(shape, regex, pattern)], "not_a_phrase": set}.
    """
    path = PROJECT_ROOT / (path or DECODER_CFG["grammar_file"])
    stamp = path.stat().st_mtime_ns
    if _cache.get("path") == path and _cache.get("stamp") == stamp:
        return _cache["grammar"]
    data = json.loads(path.read_text())
    rules = [(*compile_rule(r), r["pattern"]) for r in data["rules"]]
    rules.sort(key=lambda r: -_literal_length(r[2]))              # the most specific pattern first; ties keep the file's order
    grammar = {"rules": rules, "not_a_phrase": set(data.get("not_a_phrase", []))}
    _cache.update(path=path, stamp=stamp, grammar=grammar)
    return grammar


def normalize(instruction):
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


def decode(instruction, grammar=None):
    """Reads a simple instruction by the sentence patterns of the grammar file.

    Args:
        instruction (str): The typed instruction, e.g. "Put the beaker on the hotplate".
        grammar (dict or None): As load_grammar() returns. Defaults to the grammar file.

    Returns:
        tuple or None: (plan, labels): plan is a dict in the format of src/mpvi_schemas.Plan, labels a dict {"labels": [{"index", "primitive", "objects"}]} for the manipulation segments;
        None when no pattern matches or an object phrase is empty.
    """
    grammar = grammar or load_grammar()
    text = normalize(instruction)
    for shape, regex, _ in grammar["rules"]:
        m = regex.match(text)
        if m is None:
            continue
        x, y = m.group("x").strip(), (m.groupdict().get("y") or "").strip()
        if not x or x in grammar["not_a_phrase"] or (shape == "place" and (not y or y in grammar["not_a_phrase"])):
            return None
        segments = [_nav(x), _pick(x)] + ([_nav(y), _place(x, y)] if shape == "place" else [])
        plan = {"task_name": instruction.strip(), "segments": segments}
        labels = {"labels": [{"index": i, "primitive": s["primitive"], "objects": [dict(o) for o in s["objects"]]} for i, s in enumerate(segments) if s["type"] == "manipulation"]}
        return plan, labels
    return None
