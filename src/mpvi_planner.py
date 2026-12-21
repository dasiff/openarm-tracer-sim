"""The planner of the MPVI pipeline: one structured Gemini call from the instruction to the plan (design plan 8).

    planner = make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))
    plan = planner("put the beaker on the hotplate")     # a dict in the paper's segment format (src/mpvi_schemas.Plan)

The rule decoder (src/instruction_decoder.py, DECODER_CFG, M866) reads the instruction first; the LLM is called only when the decoder returns None. A plain pick or pick-and-place the LLM planned is also proposed as a candidate pattern in DECODER_CFG["pending_file"]; only a person's approval (tools/instruction_rules.py, then a paste into DECODER_PATTERNS) adds it to the decoder (M867).
When the decoder cannot read it and the LLM call is not
possible (no caller, or a cache miss in cache_only mode) the plan does not start: PlannerError "instruction not decoded by rule: <instruction>".

The reply is enforced by the Plan schema at the provider and validated again here; a reply that does not fit raises PlannerError and the plan does not start. The prompt text is in
src/mpvi_prompts.py (the paper's Appendix D Task Planning Prompt, verbatim: the instruction is its {task_description}; it names no locations, so a navigation target is whatever phrase the LLM writes).
"""

from pydantic import ValidationError

from src.instruction_decoder import decode
from src.instruction_learning import propose_rule, record_candidate
from src.llm_gemini import LLMCacheMiss
from src.mpvi_prompts import PLANNER_PROMPT, fill_prompt
from src.mpvi_schemas import Plan
from src.task_config import DECODER_CFG


class PlannerError(ValueError):
    """The planner's reply is not a valid plan."""


def make_llm_planner(structured_call):
    """Builds the planner on a structured-output call.

    Args:
        structured_call (callable or None): structured_call(prompt, response_model) -> dict (GeminiCaller.bind). None: no LLM path, only the decoder.

    Returns:
        callable: planner(instruction) -> plan dict.
    """
    def planner(instruction):
        if DECODER_CFG["enabled"]:
            decoded = decode(instruction)
            if decoded is not None:
                try:
                    return Plan.model_validate(decoded[0]).model_dump(mode="json")
                except ValidationError as e:
                    raise PlannerError(f"the decoder's plan does not fit the plan schema: {e}") from e
        if structured_call is None:
            raise PlannerError(f"instruction not decoded by rule: {instruction}")
        try:
            reply = structured_call(fill_prompt(PLANNER_PROMPT, task_description=instruction.strip()), Plan)
        except LLMCacheMiss as e:
            if DECODER_CFG["enabled"]:
                raise PlannerError(f"instruction not decoded by rule: {instruction}") from e
            raise
        try:
            plan = Plan.model_validate(reply).model_dump(mode="json")
        except ValidationError as e:
            raise PlannerError(f"the planner's reply does not fit the plan schema: {e}") from e
        if DECODER_CFG["enabled"] and DECODER_CFG["learn"]:
            _propose_rule(instruction, plan)
        return plan
    return planner


def _propose_rule(instruction, plan):
    """Writes a candidate sentence pattern from an LLM plan to the pending file for a person to review (M867); it never changes the pattern table and never stops the plan."""
    try:
        candidate = propose_rule(instruction, plan)
        if candidate is not None and record_candidate(candidate):
            print(f"[planner] candidate pattern {candidate['verbs']} {candidate['preps']} ({candidate['plan']}) waits for approval: python tools/instruction_rules.py list")
    except Exception as e:      # learning is a side job: a failure here must not stop the plan
        print(f"[planner] could not record a candidate rule: {e}")
