"""Learning new sentence patterns from the LLM, with a person's approval (decisions-log M867).

When the rule decoder cannot read an instruction and the LLM can, the planner proposes one candidate pattern: the instruction with its object phrases cut out and replaced by {x} and {y}
("carry the beaker over to the hotplate" -> "carry {x} over to {y}"), stored as a table entry (verbs ["carry"], preps ["over to"]). The candidate is written to DECODER_CFG["pending_file"]. The decoder never reads that file, so nothing is learned until a
person runs tools/instruction_rules.py approve, which prints the dict to paste into DECODER_PATTERNS in src/task_config.py (the config is edited by a person, never by code or the LLM).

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

from src.instruction_decoder import decode, normalize
from src.task_config import DECODER_CFG, DECODER_PATTERNS

PROJECT_ROOT = Path(__file__).resolve().parent.parent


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
        dict or None: {"verbs", "preps", "plan", "example", "x", "y"} (a table entry plus the example); None when the plan is not a plain pick or pick-and-place, a phrase is not found exactly once in the instruction, or the pattern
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
    head, _, tail = pattern.partition("{x}")
    verb = head.strip()
    prep = ""
    if shape == "place":
        mid, _, after = tail.partition("{y}")
        prep, trailing = mid.strip(), after.strip()
        if trailing or not prep:
            return None        # a table entry is verb X preposition Y: words after Y or no preposition do not fit
    elif tail.strip():
        return None            # a pick pattern is verb X: words after X do not fit
    if not verb:
        return None
    entry = {"verbs": [verb], "preps": [prep] if prep else [], "plan": "pick_and_place" if shape == "place" else "pick_only"}
    got = decode(instruction, [entry])
    if got is None or [s_["target"] for s_ in got[0]["segments"] if s_["type"] == "navigation"] != ([x, y] if shape == "place" else [x]):
        return None
    return {**entry, "example": instruction.strip(), "x": x, "y": y}


def load_pending(path=None):
    """The pending candidates: a list of dicts (empty when there is no file)."""
    path = PROJECT_ROOT / (path or DECODER_CFG["pending_file"])
    return json.loads(path.read_text()) if path.is_file() else []


def _same_entry(a, b):
    return a["plan"] == b["plan"] and a["preps"] == b["preps"] and a["verbs"] == b["verbs"]


def record_candidate(candidate, pending_path=None, patterns=None):
    """Adds a candidate to the pending file unless it is already an entry of the pattern table or already pending.

    Returns:
        bool: True when it was added.
    """
    pending = load_pending(pending_path)
    table = DECODER_PATTERNS if patterns is None else patterns
    if any(_same_entry(candidate, e) for e in table) or any(_same_entry(candidate, c) for c in pending):
        return False
    pending.append({**candidate, "proposed": datetime.date.today().isoformat()})
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return True


def approve(index, pending_path=None):
    """Takes pending candidate number `index` out of the pending file and returns the table entry for a person to paste into DECODER_PATTERNS (src/task_config.py). No file of the project changes.

    Returns:
        dict: The entry {"verbs", "preps", "plan"}.

    Raises:
        IndexError: If there is no such candidate.
    """
    pending = load_pending(pending_path)
    cand = pending[index]
    del pending[index]
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return {"verbs": cand["verbs"], "preps": cand["preps"], "plan": cand["plan"]}


def reject(index, pending_path=None):
    """Drops pending candidate number `index`."""
    pending = load_pending(pending_path)
    cand = pending.pop(index)
    write_json_atomic(PROJECT_ROOT / (pending_path or DECODER_CFG["pending_file"]), json.dumps(pending, indent=1) + "\n")
    return cand
