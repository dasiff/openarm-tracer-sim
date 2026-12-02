"""Shared task plans for the experiment harnesses (moved 2026-12-02 from experiments/stance_select_test.py, which is deleted)."""

PLAN4 = {"task_name": "Put the beaker on the hotplate", "segments": [
    {"type": "navigation", "description": "Go to the beaker", "completion_criteria": "At the beaker", "target": "the beaker"},
    {"type": "manipulation", "description": "Pick up the beaker", "completion_criteria": "The beaker is held", "target": None, "primitive": "pick", "objects": [{"phrase": "the beaker", "role": "manipulated"}]},
    {"type": "navigation", "description": "Go to the hotplate", "completion_criteria": "At the hotplate", "target": "the hotplate"},
    {"type": "manipulation", "description": "Place the beaker on the hotplate", "completion_criteria": "The beaker is on the hotplate and the gripper is open", "target": None, "primitive": "place",
     "objects": [{"phrase": "the beaker", "role": "manipulated"}, {"phrase": "the hotplate", "role": "destination"}]}]}
