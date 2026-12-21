"""Learning new sentence patterns from the LLM, with a person's approval (decisions-log M867).

When the rule decoder cannot read an instruction and the LLM can, the planner proposes one candidate rule: the instruction with its object phrases cut out and replaced by {x} and {y}
("carry the beaker over to the hotplate" -> "carry {x} over to {y}"). The candidate is written to DECODER_CFG["pending_file"]. The decoder never reads that file, so nothing is learned until a
person runs tools/instruction_rules.py approve, which adds the rule to the grammar file (models/instruction_grammar.json). The LLM never edits the grammar.

Only two plan shapes give a candidate: pick (one pick step) and place (a pick step then a place step of the same object); any other plan gives none. The candidate must match the instruction it was
made from and give back the same phrases.

Contents:
    propose_rule, record_candidate, load_pending, approve, reject, write_json_atomic.
"""

import datetime
import json
import os
import re
import tempfile
from pathlib import Path

from src.instruction_decoder import PROJECT_ROOT, compile_rule, normalize
from src.task_config import DECODER_CFG


def write_json_atomic(path, text):
    """Writes a file through a temporary file and a rename (an interrupted write leaves the old file)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    with os.fdopen(fd, "w") as f:
        f.write(text)
    json.loads(Path(tmp).read_text())
    os.replace(tmp, path)


def _phrase(objects, role):
    found = [normalize(o["phrase"]) for o in objects or [] if o["role"] == role]
    return found[0] if len(found) == 1 else None


def _find_once(text, phrase):
    spans = [m.span() for m in re.finditer(r"(?<!\S)" + re.escape(phrase) + r"(?!\S)", text)]
    return spans[0] if len(spans) == 1 else None


def propose_rule(instruction, plan):
    """Makes a candidate rule from an instruction the LLM planned.

    Args:
        instruction (str): The instruction the decoder could not read.
        plan (dict): The LLM's plan (src/mpvi_schemas.Plan as a dict).

    Returns:
        dict or None: {"shape", "pattern", "example", "x", "y"}; None when the plan is not a plain pick or pick-and-place, a phrase is not found exactly once in the instruction, or the pattern
        would not match the instruction it came from.
    """
    manip = [s for s in plan["segments"] if s["type"] == "manipulation"]
    prims = [s["primitive"] for s in manip]
    if prims == ["pick"]:
        shape, x, y = "pick", _phrase(manip[0]["objects"], "manipulated"), None
    elif prims == ["pick", "place"]:
        x, y = _phrase(manip[1]["objects"], "manipulated"), _phrase(manip[1]["objects"], "destination")
        shape = "place" if x and y and x == _phrase(manip[0]["objects"], "manipulated") and x != y else None
    else:
        return None
    text = normalize(instruction)
    if not shape or not x or (shape == "place" and not y):
        return None
    spans = [("{x}", _find_once(text, x))] + ([("{y}", _find_once(text, y))] if shape == "place" else [])
    if any(sp is None for _, sp in spans):
        return None
    spans.sort(key=lambda p: p[1])
    if any(a[1][1] > b[1][0] for a, b in zip(spans, spans[1:])):
        return None
    pattern, at = "", 0
    for slot, (i, j) in spans:
        pattern += text[at:i] + slot
        at = j
    pattern += text[at:]
    pattern = " ".join(pattern.split())
    if re.search(r"[(){}|]", pattern.replace("{x}", "").replace("{y}", "")):
        return None
    try:
        got_shape, regex = compile_rule({"shape": shape, "pattern": pattern})
    except ValueError:
        return None
    m = regex.match(text)
    if m is None or m.group("x") != x or (shape == "place" and m.group("y") != y):
        return None
    return {"shape": shape, "pattern": pattern, "example": instruction.strip(), "x": x, "y": y}


def load_pending(path=None):
    """The pending candidates: a list of dicts (empty when there is no file)."""
    path = PROJECT_ROOT / (path or DECODER_CFG["pending_file"])
    return json.loads(path.read_text()) if path.is_file() else []


def _known_patterns(grammar_path=None):
    data = json.loads((PROJECT_ROOT / (grammar_path or DECODER_CFG["grammar_file"])).read_text())
    return {r["pattern"] for r in data["rules"]}


def record_candidate(candidate, pending_path=None, grammar_path=None):
    """Adds a candidate to the pending file unless its pattern is already a rule or already pending.

    Returns:
        bool: True when it was added.
    """
    pending = load_pending(pending_path)
    if candidate["pattern"] in _known_patterns(grammar_path) or any(c["pattern"] == candidate["pattern"] and c["shape"] == candidate["shape"] for c in pending):
        return False
    pending.append({**candidate, "proposed": datetime.date.today().isoformat()})
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return True


def _grammar_text(data):
    head = {k: v for k, v in data.items() if k != "rules"}
    lines = [f"  {json.dumps(k)}: {json.dumps(v)}," for k, v in head.items()]
    rules = ",\n".join("    " + json.dumps(r) for r in data["rules"])
    return "{\n" + "\n".join(lines) + '\n  "rules": [\n' + rules + "\n  ]\n}\n"


def approve(index, pending_path=None, grammar_path=None):
    """Moves pending candidate number `index` into the grammar file (the person's approval).

    Returns:
        dict: The rule added.

    Raises:
        IndexError, ValueError: If there is no such candidate, or the rule is not valid or already there.
    """
    pending = load_pending(pending_path)
    cand = pending[index]
    rule = {"shape": cand["shape"], "pattern": cand["pattern"]}
    compile_rule(rule)
    gpath = PROJECT_ROOT / (grammar_path or DECODER_CFG["grammar_file"])
    data = json.loads(gpath.read_text())
    if any(r["pattern"] == rule["pattern"] for r in data["rules"]):
        raise ValueError(f"the pattern {rule['pattern']!r} is already a rule")
    data["rules"].append({**rule, "learned_from": cand["example"], "approved": datetime.date.today().isoformat()})
    write_json_atomic(gpath, _grammar_text(data))
    del pending[index]
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return rule


def reject(index, pending_path=None):
    """Drops pending candidate number `index`."""
    pending = load_pending(pending_path)
    cand = pending.pop(index)
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return cand
