"""The plan's outcome: the record the episode runner reads to end an episode with a RESULT (David, Dec 20, task 2c-i; row M943).

A result is a dict {"result": "success" or "failure", "reason": str, "skipped_steps": list, "failed_steps": list}:
  result        "success": the plan ran to its end (state["finished"]); "failure": the plan stopped at a failed step or a pipeline problem.
  reason        why a failure happened (the orchestrator's failure text); "" for a success.
  skipped_steps list of the steps skipped after a failed pick (row M944): dicts {"segment", "description", "reason"} ("pick of <object> failed after N tries"); empty when none.
                A plan with a skipped step is a failure (the failed pick).
  failed_steps  the reasons of the manipulation steps that failed and were passed over (the plan went on); empty for now when none.
The orchestrator records it in state["result"] (src/orchestrator.py); the episode runner (src/episode_runner.py) turns a finished plan into the episode's
result together with the task's check (the beaker on the hotplate and at rest).
"""

SUCCESS = "success"
FAILURE = "failure"


def make(result, reason="", skipped_steps=(), failed_steps=()):
    """Builds a plan result.

    Args:
        result (str): SUCCESS or FAILURE.
        reason (str): The failure's reason ("" for a success).
        skipped_steps (list): The steps skipped after a failed pick (dicts, row M944); empty when none.
        failed_steps (list of str): The reasons of the passed-over failed steps.

    Returns:
        dict: The plan result (see the module docstring).

    Raises:
        ValueError: If result is neither SUCCESS nor FAILURE.
    """
    if result not in (SUCCESS, FAILURE):
        raise ValueError(f"a plan result is 'success' or 'failure', not {result!r}")
    return {"result": result, "reason": str(reason or ""), "skipped_steps": list(skipped_steps), "failed_steps": list(failed_steps)}
