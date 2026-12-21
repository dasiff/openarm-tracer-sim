"""
Tests of the rule-based instruction decoder (src/instruction_decoder.py) and its use in the planner and in postprocess() (row M866), plain Python, no simulator, no API.

    python experiments/instruction_decoder_test.py

1. The six example sentences (two phrasings of each of the three patterns) give the plan shape of the decision: place = navigate X, pick up X, navigate Y, place X on Y; pick = navigate X, pick up X.
2. "the beaker" and "beaker" give the same result; case, articles, trailing punctuation and extra spaces do not matter.
3. No-match instructions, an empty object phrase and a missing preposition give None.
4. Plan and labels fit the schema; postprocess() tags them (check on the pick before navigation and on the last step) and takes the decoder's labels.
5. The planner: a decoded instruction never constructs the API client (google.genai.Client is made to fail) and never calls the structured call; an undecodable one stops with
   "instruction not decoded by rule: <instruction>" in cache_only mode; with the decoder disabled the cached LLM reply is used.
"""

import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))

from src import mpvi_planner  # noqa: E402
from src.instruction_decoder import decode  # noqa: E402
from src.llm_gemini import GeminiCaller  # noqa: E402
from src.mpvi_planner import PlannerError, make_llm_planner  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.mpvi_schemas import Plan  # noqa: E402
from src.task_config import LLM_CFG  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}  {detail}")


def shape(plan):
    return [(s["type"], s["target"] if s["type"] == "navigation" else s["primitive"]) for s in plan["segments"]]


PLACE = [("navigation", "beaker"), ("manipulation", "pick"), ("navigation", "hotplate"), ("manipulation", "place")]
PICK = [("navigation", "beaker"), ("manipulation", "pick")]
EXAMPLES = [("Put the beaker on the hotplate", PLACE), ("place the beaker in the hotplate", PLACE), ("Move the beaker to the hotplate", PLACE), ("move beaker onto hotplate", PLACE),
            ("Pick up the beaker", PICK), ("grab the beaker", PICK)]
quiet = lambda *a, **k: None   # noqa: E731


def main():
    print("1. the six examples and the other phrasings")
    for text, want in EXAMPLES:
        out = decode(text)
        check(f"{text!r} gives {len(want)} segments", out is not None and shape(out[0]) == want, "" if out is None else str(shape(out[0])))
    for text, want in [("set the beaker down on the hotplate", PLACE), ("put the beaker in the hotplate", PLACE), ("move the beaker on to the hotplate", PLACE), ("pick the beaker up", PICK),
                       ("pick the beaker", PICK), ("place the beaker on the hotplate", PLACE), ("pick up a beaker", PICK)]:
        out = decode(text)
        check(f"{text!r} is decoded", out is not None and shape(out[0]) == want)
    plan, labels = decode("Put the beaker on the hotplate")
    seg = plan["segments"]
    check("place: segment texts", [s["description"] for s in seg] == ["Navigate to the beaker", "pick up the beaker", "Navigate to the hotplate", "place the beaker on the hotplate"]
          and seg[1]["completion_criteria"] == "the beaker is held by the gripper" and seg[3]["completion_criteria"] == "the beaker is on the hotplate")
    check("place: labels", labels == {"labels": [{"index": 1, "primitive": "pick", "objects": [{"phrase": "the beaker", "role": "manipulated"}]},
                                                  {"index": 3, "primitive": "place", "objects": [{"phrase": "the beaker", "role": "manipulated"}, {"phrase": "the hotplate", "role": "destination"}]}]})
    plan, labels = decode("grab the beaker")
    check("pick: criterion and labels", plan["segments"][1]["completion_criteria"] == "the beaker is held by the gripper" and [l["index"] for l in labels["labels"]] == [1])

    print("2. with and without the article")
    check("'the beaker' and 'beaker' give the same plan", decode("put the beaker on the hotplate")[0]["segments"] == decode("put beaker on hotplate")[0]["segments"])
    check("case, punctuation, spaces and 'a'/'an'", decode("  PUT  a Beaker   on an Hotplate. ")[0]["segments"] == decode("put the beaker on the hotplate")[0]["segments"])

    print("3. no guessing")
    for text in ["", "open the door", "put the beaker", "put on the hotplate", "put the beaker on", "move the beaker", "move to the hotplate", "pick up", "pick up the", "pick", "grab", "the beaker on the hotplate",
                 "stir the beaker", "heat the beaker on the hotplate"]:
        check(f"{text!r} gives None", decode(text) is None)

    print("4. schema and postprocess")
    for text in [e[0] for e in EXAMPLES]:
        plan, labels = decode(text)
        Plan.model_validate(plan)
        stripped = {**plan, "segments": [{k: v for k, v in s.items() if k not in ("primitive", "objects")} if s["type"] == "manipulation" else s for s in plan["segments"]]}
        stripped["segments"] = [{**s, "primitive": None, "objects": None} if s["type"] == "navigation" else s for s in stripped["segments"]]
        log = []
        t = postprocess(stripped, stop_on_disagreement=True, say=log.append, labels=labels)["segments"]
        checks = [s["check"] for s in t]
        check(f"{text!r}: labels attach, no disagreement, pick checked", checks[1] is True and checks[-1] is True and not log, f"checks {checks}")
    t = postprocess(decode("put the beaker on the hotplate")[0], stop_on_disagreement=True, say=quiet)["segments"]
    check("place plan: both manipulation steps checked, groups 0 and 1", [s["check"] for s in t] == [False, True, False, True] and [s.get("group") for s in t if "group" in s] == [0, 1])

    print("5. the planner: no API for a decoded instruction")
    constructed = []
    import google.genai as genai
    real_client = genai.Client

    def boom(*a, **k):
        constructed.append(1)
        raise AssertionError("the API client was constructed")
    genai.Client = boom
    try:
        called = []
        planner = make_llm_planner(lambda *a, **k: called.append(1))
        for text, want in EXAMPLES:
            check(f"planner decodes {text!r} without the LLM", shape(planner(text)) == want and not called)
        caller = GeminiCaller(mode="live")                     # a live caller: if the planner reached it, the client would be built
        planner = make_llm_planner(caller.bind("plan", LLM_CFG["planner_prompt_version"]))
        planner("Put the beaker on the hotplate")
        planner("pick up the beaker")
        check("live caller: no client constructed, no call logged", not constructed and caller.log == [])
        for text in ["open the door", "put the beaker"]:
            try:
                make_llm_planner(GeminiCaller(mode="cache_only").bind("plan", LLM_CFG["planner_prompt_version"]))(text)
                check(f"{text!r} stops (cache_only)", False)
            except PlannerError as e:
                check(f"{text!r} stops (cache_only) with the reason", str(e) == f"instruction not decoded by rule: {text}", str(e))
        try:
            make_llm_planner(None)("open the door")
            check("no LLM path stops", False)
        except PlannerError as e:
            check("no LLM path stops with the reason", "instruction not decoded by rule: open the door" in str(e))
        check("the client was never constructed", not constructed)
        mpvi_planner.DECODER_CFG["enabled"] = False
        try:
            via_llm = make_llm_planner(GeminiCaller(mode="cache_only").bind("plan", LLM_CFG["planner_prompt_version"]))("put the beaker on the hotplate")
            check("decoder disabled: the cached LLM reply is used", via_llm["segments"][0]["description"] == "Navigate to the beaker" and via_llm["segments"][1]["description"] == "Pick up the beaker")
        finally:
            mpvi_planner.DECODER_CFG["enabled"] = True
    finally:
        genai.Client = real_client

    print(f"{sum(results)}/{len(results)} passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
