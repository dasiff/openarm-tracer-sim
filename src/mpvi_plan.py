"""The hand-written plan of the test task in the paper's segment format (design plan 8, D4 item 6), (what the planner returns, with the primitive and the object phrases on its manipulation segments).

    plan = BEAKER_ON_HOTPLATE_PLAN                  # what the planner returns (src/mpvi_schemas.Plan)
    plan2 = attach_labels(plan_without_labels, labels)   # a helper for tests that hold the labels apart: puts primitive and objects into the segments

The format is the paper's plus two fields: {"task_name": str, "segments": [{"type": "navigation" | "manipulation", "description": str, "completion_criteria": str, "target": str or None,
"primitive": "pick" | "place" | "other" or None, "objects": [{"phrase", "role"}] or None}]}; `completion_criteria` is an end state, not an action; `target` is given for navigation segments
only, `primitive` and `objects` for manipulation segments only. The tagging of the plan (check, group) is in src/mpvi_postprocess.py.
"""

import copy
from src.task_config import BENCH_ID

BEAKER_ON_HOTPLATE_PLAN = {
    "task_name": "Put the beaker on the hotplate",
    "segments": [
        {"type": "navigation", "description": "Go to the bench with the beaker and the hotplate",
         "completion_criteria": "The robot is standing at the bench in front of the beaker and the hotplate", "target": BENCH_ID},
        {"type": "manipulation", "description": "Pick up the beaker",
         "completion_criteria": "The beaker is held in the gripper", "target": None,
         "primitive": "pick", "objects": [{"phrase": "the beaker", "role": "manipulated"}]},
        {"type": "manipulation", "description": "Place the beaker on the hotplate",
         "completion_criteria": "The beaker is standing on the hotplate and the gripper is open", "target": None,
         "primitive": "place", "objects": [{"phrase": "the beaker", "role": "manipulated"}, {"phrase": "the hotplate", "role": "destination"}]},
    ],
}



def attach_labels(plan, labels):
    """Puts labels into a plan: a deep copy of `plan` whose manipulation segments get their primitive and objects from `labels` (for tests and hand-written plans that keep the two apart).

    Args:
        plan (dict): A plan without primitive and objects on its segments.
        labels (dict): {"labels": [{"index": segment index, "primitive": "pick" | "place" | "other", "objects": [{"phrase", "role"}]}]}.

    Returns:
        dict: The plan with the fields on the segments named in `labels` (a manipulation segment without an entry stays unlabeled, which postprocess() refuses).
    """
    out = copy.deepcopy(plan)
    for lab in labels["labels"]:
        out["segments"][lab["index"]].update(primitive=lab["primitive"], objects=copy.deepcopy(lab["objects"]))
    return out
