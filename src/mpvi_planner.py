"""The planner of the MPVI pipeline: one structured Gemini call from the instruction to the plan (design plan 8).

    planner = make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))
    plan = planner("put the beaker on the hotplate")     # a dict in the paper's segment format (src/mpvi_schemas.Plan)

The rule decoder (src/instruction_decoder.py, DECODER_CFG, M866) reads the instruction first; the LLM is called only when the decoder returns None. When the decoder cannot read it and the LLM call is not
possible (no caller, or a cache miss in cache_only mode) the plan does not start: PlannerError "instruction not decoded by rule: <instruction>".

The reply is enforced by the Plan schema at the provider and validated again here; a reply that does not fit raises PlannerError and the plan does not start. The prompt text is in
src/mpvi_prompts.py (the paper's Appendix D Task Planning Prompt, verbatim: the instruction is its {task_description}; it names no locations, so a navigation target is whatever phrase the LLM writes).
"""

from pydantic import ValidationError

from src.instruction_decoder import decode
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
            return Plan.model_validate(reply).model_dump(mode="json")
        except ValidationError as e:
            raise PlannerError(f"the planner's reply does not fit the plan schema: {e}") from e
    return planner
