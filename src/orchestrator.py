"""The orchestrator of the MPVI pipeline (design plan 8): runs the plan's segments in order, checks the tagged ones, stops and reports on a failure.

    policy = make_orchestrator(plan, modules)

`plan` is the TAGGED plan that src/mpvi_postprocess.postprocess() returns (the paper's segments plus the tags index, check, and for manipulation segments primitive, objects, group); the
orchestrator no longer tags anything itself and refuses a manipulation segment without its tags when it is built. It runs each segment on the module of its type: navigation segments on
modules["navigation"], manipulation segments on modules["manipulation"]. The modules, the checker (modules["checker"]), the world model (modules["world"]) and the grounder
(modules["grounder"], src/grounding.py) follow the protocol of src/mpvi_modules.py; the orchestrator knows only that protocol.

Flow of a manipulation segment: when it starts, its primitive must be pick or place (otherwise the plan stops with "no primitive for this step: <description>"); the grounder resolves the
segment's object phrases against the world model (status "grounding" while the operator is asked; a failure stops the plan with the grounder's reason); the manipulation module's start() gets
the segment plus "grounded": {role: entry id} and "instruction" (src/vla_instruction.py: a template filled with the primitive and the grounded entries' names; a phrase that
grounds to nothing stops the step with "instruction cannot be grounded: <phrase>"). The LLM's description stays in the segment and still goes to the checker.

Flow of a manipulation segment: start(segment) once per step; every tick step(obs); whenever the module reports a gripper event ("gripper_closed", "gripper_opened") the checker is
called: for a segment tagged "check" (the last of its unit of consecutive manipulation segments) at the event that ends its primitive (close for a pick, open for a place) the verdict
decides: a failed decisive verdict is handed to the routine (modules["manipulation"]["check_failed"]); for any other event the verdict is only logged. The plan is finished when every
segment is done.

VLA-like manipulation (DECIDED 2026-12-02, David; the paper's E5 rule, design plan 8 D4): a manipulation step is handed to the scripted routine, which stands in for the VLA. The
orchestrator NEVER retries. The routine works until the completion check says done or the step's time limit runs out:
  * a failed check, or a failure inside the routine, is re-attempted BY THE ROUTINE (the failing arm to its zombie pose, then the primitive again from the world as it is now) while
    ROUTINE_CFG reattempt_max allows; when nothing is left to try the routine ends the step early with the reason "gave up" (its error());
  * when the step's time (ORCH_CFG manip_time_limit_s, sim seconds, the re-attempts included) runs out the orchestrator marks the step failed with the reason "time limit";
  * a module WITHOUT check_failed (no routine to take a failed check; DECIDED M436, supersedes M435): a failed decisive check means "not done yet". The module is not told and keeps
    running; the step ends at a later passing decisive check (the module's own done() does not end it while its last check failed), or at its time limit; a module error still fails it;
  * either way the step is marked failed, logged with its step number and reason, and the plan ADVANCES to the next segment. ORCH_CFG operator_on_failure (default False) asks the
    operator instead (skip or abort) when True.
FAILED PICK (M944, David, Dec 20; supersedes M424's "a place runs with an empty hand"): a failed pick (any failure that reaches fail(): the routine's give-up, the time limit, a drop,
a failed check with no routine) is passed to pick_failed(): every later step that names its object is SKIPPED (skip_dependents; state["skipped_steps"] with the reason "pick of <object>
failed after N tries"), the failing arm goes to its home pose (the module's recover(), the zombie pose; state["home_move"]), and the plan goes on with the steps that do not name the
object. A plan whose pick failed ends with result failure. Nothing waits for a human: the home move runs on the module's own time limits (and ORCH_CFG manip_time_limit_s).
skip_dependents(plan_state, object_id, reason) is the hook a lookup failure can call too (not wired to the grounding yet: a grounding failure still stops the plan, see M944).
A navigation step, a grounding failure, a step with no primitive and a planning failure of a manipulation step stop the plan (as before). The contact-based and held-state checks
that refused a pick or a place are gone (the grounding does not look at the hand; D5). The knocked-over state is a labelled stand-in (world model orientation): it is written in the
failure log beside the reason, it blocks nothing. Every failed step is in state["attempts"] with its reason ("gave up", "time limit", or the stop reason).
Note: the clearance and contact aborts of earlier versions (error_kind) had no producer in the code (the manipulation module never set error_kind), so they are removed.

Status (the viewer's status row shows the phase text, the console and the report have the details): each segment is pending, running, checking, done or failed (with the reason).
The phase text is "<segment number>/<count> <NAV|PICK|PLACE>: <the module's phase> [<status>]".

Monitors (modules["monitors"], optional list; src/mpvi_monitors.py): called every tick after the segment's step with the gripper events of the tick; they only log (state["monitors"], the console,
the report) and never fail or stop a step. When a manipulation segment ends, the module's optional end_report() (a place: whether the arm is back at home) is logged as its own line, not as part of the check.

Failures of the other step types are as in the flow above. Every attempt is logged (state["attempts"]: attempt number, outcome, reason, reason_code, the checker's verdict and the
oracle's, the decision). A daily-quota error of the checker (M043) is not a step failure: the plan stops with "checker unavailable: daily quota", logged in state["pipeline_problems"],
episode outcome PIPELINE_PROBLEM. A "dropped" entry of the drop monitor (src/mpvi_monitors.py, M044) fails the current manipulation step like a module error (the routine re-attempts it).

The orchestrator is a command source of src/control_loop.py (the dictionary of src/sequential_policy.py: "step", "status", "resume", "report", "hz"); the episode runner's
policy status gets "handoff" once the navigation segments are done, "error" with the failure reason, and "failure_outcome" PLAN_FAILED. state["finished"] is True once the plan is
done (the task's success check reads it).
"""

import math
import re

from src import plan_result

from src.support import SupportError, check_band, step_support
from src.task_config import OBJECT_SYNONYMS, ORCH_CFG
from src.vla_instruction import InstructionError, build_instruction

CHECK_EVENT = {"pick": "gripper_closed", "place": "gripper_opened"}


class _Option:
    """One choice of the operator's question after a failed step (the operator interface shows describe())."""

    def __init__(self, id, text):
        self.id, self._text = id, text

    def describe(self):
        return self._text


OPTIONS = (_Option("skip", "skip the step (it stays failed, the plan goes on)"), _Option("abort", "abort the plan"))     # no retry option: the routine re-attempts by itself (DECIDED 2026-12-02)
LABEL = {"navigation": "NAV", "pick": "PICK", "place": "PLACE", None: "STEP", "other": "STEP"}


def _plain_name(text):
    """An object's name as the plan gives it, lower case, without its article: "The beaker " -> "beaker"."""
    return re.sub(r"^(the|a|an)(\s+|$)", "", str(text or "").strip().lower()).strip()


def skip_dependents(plan_state, object_id, reason):
    """Skips every later step that names an object (M944, David, Dec 20). A step names it when one of its object phrases is the object's name, or its description has the name as a
    whole word ("Place the beaker on the hotplate" names "beaker"). Each skipped step gets status "skipped" in plan_state["status"] and an entry in plan_state["skipped_steps"]
    ({"segment", "description", "reason"}). The step at plan_state["index"] and the steps before it are never touched.

    Args:
        plan_state (dict): The orchestrator's state: "steps" (the tagged segments), "status" (list), "index" (the current segment), "skipped_steps" (list).
        object_id (str): The object's name as the plan gives it ("beaker"; an article is ignored). The hook for a lookup failure as well as for a failed pick.
        reason (str): Logged with each skipped step (for example "pick of beaker failed after 2 tries").

    Returns:
        list of int: The skipped segment numbers (0-based), in plan order.

    Raises:
        ValueError: If object_id is empty (it would name every step).
    """
    name = _plain_name(object_id)
    if not name:
        raise ValueError("skip_dependents needs the object's name (an empty name would name every step)")
    pattern = re.compile(r"\b" + re.escape(name) + r"\b")
    out = []
    for k in range(plan_state["index"] + 1, len(plan_state["steps"])):
        seg = plan_state["steps"][k]
        names = {_plain_name(o.get("phrase")) for o in seg.get("objects") or []}
        if name in names or pattern.search(seg["description"].lower()):
            plan_state["status"][k] = "skipped"
            plan_state["skipped_steps"].append({"segment": k, "description": seg["description"], "reason": reason})
            out.append(k)
    return out


def _object_of(seg):
    """The name of a segment's manipulated object (its phrase, without the article); the grounded id when the segment has no phrase."""
    phrase = next((o.get("phrase") for o in seg.get("objects") or [] if o.get("role") == "manipulated"), None)
    return _plain_name(phrase) if phrase else str((seg.get("grounded") or {}).get("manipulated", "object"))


def make_orchestrator(plan, modules, cfg=None):
    """Builds the orchestrator as a command source.

    Args:
        plan (dict): The tagged plan (src/mpvi_postprocess.postprocess).
        modules (dict): "navigation", "manipulation" (the module protocol of src/mpvi_modules.py), "checker", "world" and "grounder" (src/grounding.py); optional: "monitors" (they only log),
            "operator" (the operator interface of src/grounding.py, asked after a failed step; absent or not present means the plan stops instead).
        cfg (dict or None): ORCH_CFG ("manip_time_limit_s", "operator_on_failure", "knocked_over_deg"). Defaults to it.

    Returns:
        dict: The policy source (see the module docstring), plus "state": {"steps" (the tagged segments), "status" (list of the segment states), "index", "finished",
        "failure" (str or None), "log" (list of (sim time, text)), "verdicts" (list of the checker's verdicts), "grounded" (list of {segment, role: entry id}), "instructions" (list of {segment, instruction}: the VLA's instruction built from the primitive and the grounded names)}.

    Raises:
        ValueError: If a manipulation segment lacks its tags (primitive, objects, check), or there is no grounder.
    """
    cfg = cfg or ORCH_CFG
    steps = plan["segments"]
    for i, s in enumerate(steps):
        if s["type"] == "manipulation" and any(k not in s for k in ("primitive", "objects", "check")):
            raise ValueError(f"segment {i} ({s['description']!r}) is not tagged: run the plan through postprocess() first")
    if any(s["type"] == "manipulation" for s in steps) and "grounder" not in modules:
        raise ValueError("a plan with manipulation segments needs modules['grounder']")
    if any(s["type"] == "manipulation" for s in steps) and cfg.get("manip_time_limit_s") is None:
        raise ValueError("ORCH_CFG manip_time_limit_s is not set: a manipulation step needs its time limit (set from the measured durations, row M423)")
    n = len(steps)
    S = {"steps": steps, "status": ["pending"] * n, "index": 0, "finished": False, "failure": None, "log": [], "verdicts": [], "grounded": [], "instructions": [], "monitors": [], "skill_end": [], "tick_events": [], "attempt": [1] * len(steps), "attempts": [], "pipeline_problems": [], "last_check": None, "operator": [], "skipped": [], "asking": None, "cur": None, "started": False, "t": 0.0,
         "handoff": not any(s["type"] == "navigation" for s in steps), "failed_steps": [], "failure_log": [], "step_t0": 0.0,
         "result": None,          # result: the plan's outcome (src/plan_result.py; row M943), set when the plan stops or finishes
         "skipped_steps": [], "failed_picks": [], "homing": None, "home_t0": 0.0, "home_move": None}     # M944: the steps skipped after a failed pick, the failed picks, the segment whose failed pick's home move runs (None when none), its record

    # Step 2e-2 (rows M949, M965, M968): the optional perception source (modules["perception"], src/perception/source.py). Without it nothing below changes.
    perception = modules.get("perception")
    S["lost_handled"] = set()          # the labels of lost objects whose later steps are already skipped (row M968)
    S["touched"] = sorted({_plain_name(o.get("phrase")) for seg in steps for o in seg.get("objects") or [] if o.get("phrase")})     # row M967: the objects the plan names (the final looks cover them)
    S["safe_pose"] = None              # {"t0"} while a blocked look's arm move to the safe pose runs (row M965); None otherwise
    S["searched"] = set()             # row M1064: the segments whose neck-only search for unseen objects has run (it runs once per segment)
    S["search"] = None                # row M1064: {"segment", "labels", "t0"} while a neck-only search for the objects of the starting step runs; None otherwise
    S["unfound"] = []                 # row M1065: [{"segment", "phrase", "reason"}] the steps skipped because an object they name was not found (the object recognizer, and the search, found nothing)
    S["warnings"] = []                # row M1065: the warnings the run gave (an unfound object, its skipped steps)

    def say(text):
        S["log"].append((S["t"], text))
        print(f"[orchestrator] t={S['t']:.2f} s: {text}")

    def end_attempt(i, outcome, reason, oracle=None):
        """Logs the end of an attempt of segment i: the checker's verdict and the oracle's beside it (None where there was no deciding check)."""
        v = S["last_check"]
        d = (v or {}).get("details") or {}
        is_oracle = modules["checker"].get("name") == "sim oracle"
        entry = {"segment": i, "attempt": S["attempt"][i], "time": S["t"], "outcome": outcome, "reason": reason, "checker_passed": None if v is None else v["passed"],
                 "vlm_verdict": (d.get("vlm") or {}).get("verdict"), "oracle_passed": oracle if oracle is not None else ((d.get("oracle") or {}).get("passed") if not is_oracle else (None if v is None else v["passed"])),
                 "image_path": (d.get("vlm") or {}).get("image_path"), "decision": None}
        S["attempts"].append(entry)
        return entry

    def finish_plan():
        """The plan has no segment left to run: its result (src/plan_result.py). A failed pick makes the result a failure, whatever the later steps did (M944)."""
        S["finished"] = True
        failed = [f["reason"] for f in S["failed_steps"]]
        if S["failed_picks"]:
            p = S["failed_picks"][0]
            S["result"] = plan_result.make(plan_result.FAILURE, f"segment {p['segment'] + 1}/{n} ({steps[p['segment']]['description']}): {p['reason']}",
                                           skipped_steps=S["skipped_steps"], failed_steps=failed)
        elif S["unfound"]:                                    # row M1065: an object nobody found, its steps were skipped, so the plan does not succeed
            u = S["unfound"][0]
            S["result"] = plan_result.make(plan_result.FAILURE, f"object not found, its steps skipped: {u['phrase']}", skipped_steps=S["skipped_steps"], failed_steps=failed)
        elif S["lost_handled"]:                               # Step 2e-2 (row M968): a lost object's later steps were skipped, so the plan does not succeed
            S["result"] = plan_result.make(plan_result.FAILURE, "lost object, its later steps skipped: " + ", ".join(sorted(S["lost_handled"])),
                                           skipped_steps=S["skipped_steps"], failed_steps=failed)
        else:
            S["result"] = plan_result.make(plan_result.SUCCESS, skipped_steps=S["skipped_steps"], failed_steps=failed)     # row M943; skipped_steps: M944
        say("plan finished" + (f" (steps skipped: {[k + 1 for k in S['skipped']]})" if S["skipped"] else "")
            + (f" (steps skipped after a failed pick: {[s['segment'] + 1 for s in S['skipped_steps']]})" if S["skipped_steps"] else ""))

    def advance_past(i):
        """Moves on after segment i (done, failed, or skipped by the operator). Segments skipped after a failed pick are passed over (M944)."""
        j = i + 1
        while j < n and S["status"][j] == "skipped":
            j += 1
        if j < n:
            S["index"] = j
        else:
            finish_plan()

    def stop_plan(i, reason):
        """The plan stops at a failed step (a navigation or grounding failure, a missing primitive, a planning failure): the step is failed and the plan goes no further."""
        S["status"][i] = "failed"
        S["failure"] = f"segment {i + 1}/{n} ({steps[i]['description']}): {reason}"
        S["result"] = plan_result.make(plan_result.FAILURE, S["failure"], skipped_steps=S["skipped_steps"])   # row M943; the steps skipped after an earlier failed pick are listed (M944)
        say(f"FAILED: {S['failure']}")

    def pipeline_problem(i, problem):
        """A problem of the pipeline, not a failure of the step (for example the checker's daily quota, decisions-log M043): the plan stops at once, no retry, no operator question; it is logged
        in state["pipeline_problems"] and as an attempt with the outcome "pipeline_problem" (kept out of the step failure counts), and the episode outcome is PIPELINE_PROBLEM."""
        S["pipeline_problems"].append({"time": S["t"], "segment": i, "problem": problem})
        end_attempt(i, "pipeline_problem", problem)
        S["last_check"] = None
        S["status"][i] = "failed"
        S["failure"] = f"segment {i + 1}/{n} ({steps[i]['description']}): {problem}"
        S["result"] = plan_result.make(plan_result.FAILURE, S["failure"], skipped_steps=S["skipped_steps"])   # row M943; M944 lists the skipped steps
        S["pipeline_stop"] = True
        say(f"PIPELINE PROBLEM (not a step failure): {S['failure']}")

    def knocked_over_note(seg):
        """LABELLED STAND-IN (no-peeking rule, Part 1): the manipulated object's tilt from its world model orientation, for the failure log only. It blocks nothing."""
        obj = (S["cur"] or {}).get("grounded", {}).get("manipulated") if seg.get("primitive") in ("pick", "place") else None
        if obj is None or modules.get("world") is None:
            return ""
        axis = modules["world"].get(obj).axis
        if axis is None:
            return ""
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(axis[2]) / max(float(sum(float(a) ** 2 for a in axis)) ** 0.5, 1e-9)))))
        return f"; {obj} knocked over (tilt {tilt:.0f} deg, world model STAND-IN)" if tilt > cfg["knocked_over_deg"] else ""

    def fail(reason, kind="module", oracle=None, code=None):
        """A step failed. A manipulation step is marked failed with its reason and the plan advances (VLA-like; no retry here). A navigation step, a grounding failure,
        a missing primitive and a planning failure stop the plan. code: "gave up" (the routine), "time limit" (the orchestrator), or None (the stop reasons)."""
        i = S["index"]
        seg = steps[i]
        entry = end_attempt(i, "failed", reason, oracle)
        entry["reason_code"] = code or kind
        entry["knocked_over"] = knocked_over_note(seg) or None
        S["last_check"] = None
        line = f"step {i + 1}/{n} ({seg['description']}) failed ({kind}{'; ' + code if code else ''}): {reason}{entry['knocked_over'] or ''}"
        S["failure_log"].append(line)                         # every failed step, with its reason (task aa62, Part 4): state["failure_log"]
        say(line)
        if seg["type"] == "manipulation" and kind not in ("grounding", "no_primitive"):
            if cfg.get("operator_on_failure") and modules.get("operator") is not None and modules["operator"].get("present"):
                entry["decision"] = "operator (asked: skip or abort)"
                op = modules["operator"]
                text = f"step {i + 1}/{n} ({seg['description']}) failed: {reason}"
                S["asking"] = {"segment": i, "text": text, "reason": reason, "entry": entry}
                S["status"][i] = "asking_failure"
                op["ask"](text, list(OPTIONS), "failure")
                return
            entry["decision"] = "advance (the plan goes on)"
            S["status"][i] = "failed"
            S["failed_steps"].append({"segment": i, "reason_code": entry["reason_code"], "reason": reason})
            if seg.get("primitive") == "pick":                 # M944: a failed pick skips the steps that name its object, sends the arm home, and does not run the place
                entry["decision"] = "failed pick: skip the steps on its object, arm to home pose (M944)"
                pick_failed(i, reason)
                return
            advance_past(i)
            return
        entry["decision"] = "stop"
        stop_plan(i, reason)

    def pick_failed(i, reason):
        """A failed pick (M944, David, Dec 20; supersedes M424's place-anyway rule): the later steps that name its object are skipped (skip_dependents), the failing arm goes to its
        home pose (the module's recover(), the zombie pose, src/mpvi_modules.py), and the plan goes on with the steps that do not name the object. The home move is the module's own
        steps with their own time limits; home_step() ends it. Without a recover() in the module the home move is not issued (logged, state["home_move"]) and the plan goes on.
        With a perception source, the failed pick also asks for a look at its object (row M949, reason "failed_pick")."""
        obj = _object_of(steps[i])
        mod = modules["manipulation"]
        tries = 1 + len(mod["reattempts"]()) if "reattempts" in mod else 1       # the routine's re-attempts plus the first try
        why = f"pick of {obj} failed after {tries} tries"
        S["failed_picks"].append({"segment": i, "object": obj, "reason": reason, "tries": tries})
        for k in skip_dependents(S, obj, why):
            say(f"segment {k + 1}/{n} ({steps[k]['description']}) skipped: {why}")
        if perception is not None:
            perception.note_pick_failed(obj)
        if "recover" not in mod:
            S["home_move"] = {"segment": i, "started": False, "at_home": False, "error": "the manipulation module has no recover(): no home move"}
            say(f"no home move: {S['home_move']['error']}")
            advance_past(i)
            return
        mod["recover"]()
        err = mod["error"]()
        if err:
            S["home_move"] = {"segment": i, "started": False, "at_home": False, "error": err}
            say(f"the home move could not start: {err}")
            advance_past(i)
            return
        S["home_move"] = {"segment": i, "started": True, "at_home": None, "error": None}
        S["homing"], S["home_t0"] = i, S["t"]
        say("failed pick: the arm goes to its home pose (zombie pose), then the plan goes on")

    def home_step(i, obs):
        """One tick of a failed pick's home move (pick_failed): the manipulation module's own steps. It ends when the module is done (the arm at home), when it fails, or when it runs past
        ORCH_CFG manip_time_limit_s; either way the plan goes on (M944). The recovery's gripper events are not checks and are dropped."""
        mod = modules["manipulation"]
        cmds = mod["step"](obs)
        mod["events"]()
        err = mod["error"]()
        ran_out = S["t"] - S["home_t0"] > cfg["manip_time_limit_s"]
        if not err and not ran_out and not mod["done"]():
            return cmds
        at_home = not err and not ran_out
        reason = err or ("the home move ran past the manipulation time limit" if ran_out else None)
        S["home_move"].update(at_home=at_home, error=reason)
        say("the arm is at its home pose" if at_home else f"the home move did not finish: {reason}")
        S["homing"] = None
        advance_past(i)
        return cmds

    def operator_step(i):
        """Polls the operator's answer to the failed-step question; acts on it when it comes. Returns None (no commands while waiting)."""
        op = modules["operator"]
        k = op["answer"]()
        if k is None:
            return None
        a = S["asking"]
        S["asking"] = None
        choice = OPTIONS[k - 1].id if isinstance(k, int) and 1 <= k <= len(OPTIONS) else None
        S["operator"].append({"time": S["t"], "segment": i, "reason": a["reason"], "answer": k, "choice": choice})
        a["entry"]["operator_choice"] = choice
        say(f"the operator chose {choice or f'an invalid answer {k!r}'} for step {i + 1}/{n}")
        if choice == "skip":
            S["status"][i] = "failed"
            S["skipped"].append(i)
            say(f"segment {i + 1}/{n} skipped by the operator (it stays failed)")
            if steps[i].get("primitive") == "pick":            # M944: a skipped failed pick is handled like any failed pick (its dependents, the home move)
                pick_failed(i, a["reason"])
            else:
                advance_past(i)
        else:
            stop_plan(i, f"{a['reason']} [{'aborted by the operator' if choice == 'abort' else 'invalid operator answer'}]")
        return None

    def label_of(phrase):
        """The catalogue object a plan phrase names (src/task_config OBJECT_SYNONYMS: the object's name, one of its synonyms, or the name as a whole word of the phrase), or None."""
        name = _plain_name(phrase)
        for label, words in OBJECT_SYNONYMS.items():
            if name == label or name in {_plain_name(w) for w in words} or re.search(r"\b" + re.escape(label) + r"\b", name):
                return label
        return None

    def missing_labels(seg):
        """The catalogue objects the step names that the world model has no entry for yet (row M1064). Empty without a world model."""
        world = modules.get("world")
        if world is None:
            return []
        world.refresh()
        ids = {e.id for e in world.entries()}
        out = []
        for o in seg.get("objects") or []:
            lab = label_of(o.get("phrase"))
            if lab is not None and lab not in out and lab not in ids and not any(i.startswith(lab + "_") for i in ids):
                out.append(lab)
        return out

    def unfound(i, seg, r):
        """Row M1065 (David, Dec 25): an object the step names is still unfound (the object recognizer and the neck-only search found nothing): warn, skip this step and every later step that
        names the object, and go on with the rest. The plan's result is then a failure (finish_plan)."""
        phrase = r.get("phrase") or "the object"
        why = f"{phrase}: object not found (not recognized by the object recognizer, nor by the neck-only search)"
        warning = f"WARNING: {why}; step {i + 1}/{n} and the later steps that name it are skipped"
        say(warning)
        S["warnings"].append(warning)
        S["status"][i] = "skipped"
        S["skipped_steps"].append({"segment": i, "description": seg["description"], "reason": why})
        S["unfound"].append({"segment": i, "phrase": phrase, "reason": why})
        for k in skip_dependents(S, phrase, why):
            say(f"segment {k + 1}/{n} ({steps[k]['description']}) skipped: {why}")
        advance_past(i)

    def with_group(seg):
        """The segment with the text of its manipulation group (paper E4, E6): `group_description`, the concatenated descriptions of its group's segments, and `group_completion_criteria`, the final
        segment's criterion. The checker gets it, and the manipulation module's start() (a VLA reads it as the task text)."""
        if seg.get("group") is None:
            return seg
        group = [s for s in steps if s["type"] == "manipulation" and s.get("group") == seg["group"]]
        return {**seg, "group_description": "; ".join(s["description"] for s in group), "group_completion_criteria": group[-1]["completion_criteria"]}

    def module_of(seg):
        return modules["navigation" if seg["type"] == "navigation" else "manipulation"]

    monitors = modules.get("monitors", [])

    def step(obs):
        """One tick: the running segment's step, then the monitors (they only log)."""
        S["tick_events"] = []
        cmds = run_segment(obs)
        if perception is not None:
            perception.set_arm_busy(arm_busy())                   # row M964: the state after this tick's move (a finished plan leaves the arm idle)
        for m in monitors:
            try:
                entries = m["tick"](obs, S["tick_events"], S["cur"])
            except Exception as e:                                  # noqa: BLE001 - a monitor only logs; its own failure is logged and never stops a step
                entries = [{"kind": "monitor_error", "error": f"{type(e).__name__}: {e}"}]
            for entry in entries:
                S["monitors"].append({"monitor": m["name"], **entry})
                deciding = bool(entry.get("decides")) and entry["kind"] == "dropped"
                say(f"[{m['name']}] {entry['kind']}: " + ", ".join(f"{k}={v:.4f}" if isinstance(v, float) else f"{k}={v}" for k, v in entry.items() if k != "kind") + ("" if deciding else " [logged only]"))
                if deciding and not S["failure"] and not S["finished"] and S["status"][S["index"]] in ("running", "checking"):
                    reason = f"the finger opening is {1000 * entry['finger_opening_m']:.1f} mm, it held {1000 * entry['held_width_m']:.1f} mm (the sim oracle's held verdict at that tick, logged beside: {entry['oracle_held']})"
                    seg_m = module_of(S["cur"]) if S["cur"] is not None and S["cur"]["type"] == "manipulation" else None
                    if seg_m is not None and seg_m.get("dropped") is not None:      # a routine takes the drop: it re-picks (row M862), or gives up (its error() says so)
                        seg_m["dropped"](reason)
                        say(f"the object was dropped ({reason}); the routine takes it: {'re-pick' if seg_m['error']() is None else 'gave up'}")
                        S["status"][S["index"]] = "running"
                        return cmds
                    fail(f"the object was dropped: {reason}", "drop", oracle=entry["oracle_held"])
                    return None
        return cmds

    def arm_busy():
        """True while an arm move is under way (Step 2e-2, row M964): a segment grounding, running or checking, a failed pick's home move, or the safe-pose move.
        False once the plan has finished or failed (the arm is then idle: the final look may run, row M967)."""
        if S["finished"] or S["failure"]:
            return False
        return S["homing"] is not None or S["safe_pose"] is not None or S["status"][S["index"]] in ("grounding", "running", "checking", "asking_failure")

    def start_safe_pose():
        """Sends the manipulation arm to its safe pose (the module's recover(), the zombie pose) because a look was blocked by the arm (row M965). Nothing is sent
        without the module's recover(); a failed start is logged. Runs only while the arm is idle."""
        mod = modules["manipulation"]
        if "recover" not in mod:
            say("arm to safe pose: the manipulation module has no recover(); not sent (the look is not tried again)")
            return
        mod["recover"]()
        err = mod["error"]()
        if err:
            say(f"arm to safe pose could not start: {err}")
            return
        S["safe_pose"] = {"t0": S["t"]}
        say("a look is blocked by the arm: the arm goes to its safe pose (zombie pose); the look is tried again after the move")

    def safe_pose_step(obs):
        """One tick of the safe-pose move (row M965): the module's own steps; it ends when the module is done, fails, or runs past manip_time_limit_s."""
        mod = modules["manipulation"]
        cmds = mod["step"](obs)
        mod["events"]()
        err = mod["error"]()
        ran_out = S["t"] - S["safe_pose"]["t0"] > cfg["manip_time_limit_s"]
        if err or ran_out or mod["done"]():
            say("the arm is at its safe pose" if not (err or ran_out) else f"the safe-pose move did not finish: {err or 'it ran past the manipulation time limit'}")
            S["safe_pose"] = None
        return cmds

    def run_segment(obs):
        S["t"] = obs["time"]
        for m in (modules["navigation"], modules["manipulation"]):
            if "observe" in m and (m is modules["navigation"] or S["started"]):
                m["observe"](obs)
        if perception is not None:
            perception.set_arm_busy(arm_busy())                   # row M964: a look waits for the arm to finish its move
            if S["safe_pose"] is None and not arm_busy() and perception.take_arm_to_safe_pose_request():
                start_safe_pose()
        if S["safe_pose"] is not None:
            return safe_pose_step(obs)
        if S["finished"] or S["failure"]:
            return None
        if perception is not None:
            for lab in perception.lost_labels():                  # row M968: a lost object's later steps are skipped, as a failed pick's are (M944)
                if lab not in S["lost_handled"]:
                    S["lost_handled"].add(lab)
                    why = f"{lab} is lost (a clear look found no {lab} on its spot and no sighting near it)"
                    for k in skip_dependents(S, lab, why):
                        say(f"segment {k + 1}/{n} ({steps[k]['description']}) skipped: {why}")
        if S.get("homing") is not None:                       # M944: a failed pick's home move runs before the plan goes on
            return home_step(S["homing"], obs)
        i = S["index"]
        seg = steps[i]
        mod = module_of(seg)
        if seg["type"] == "manipulation" and S["status"][i] in ("running", "checking") and S["t"] - S["step_t0"] > cfg["manip_time_limit_s"]:
            fail(f"the step's time limit ({cfg['manip_time_limit_s']:.1f} s of sim time) ran out", "module", code="time limit")
            return None
        if S["status"][i] == "asking_failure":
            return operator_step(i)
        if S["status"][i] == "searching":                     # row M1064: the neck-only search for the step's unseen objects
            if perception.search_running():
                return None
            S["searched"].add(i)
            found = [lab for lab in S["search"]["labels"] if perception.label_found(lab)]
            say(f"neck-only search done after {S['t'] - S['search']['t0']:.1f} s: found {found or 'nothing'}, not found {[l for l in S['search']['labels'] if l not in found] or 'none'}")
            S["search"] = None
            S["status"][i] = "pending"
        if S["status"][i] == "pending":
            resumed = i in S["searched"]
            if i == 0 and S["attempt"][i] == 1 and not resumed:
                say(f"plan '{plan['task_name']}': " + "; ".join(f"{k + 1}. {s['description']}" for k, s in enumerate(steps)))
            S["started"] = True
            S["last_check"] = None
            if not resumed:
                say(f"segment {i + 1}/{n} " + ("started" if S["attempt"][i] == 1 else f"attempt {S['attempt'][i]} started") + f": {seg['description']} (completion: {seg['completion_criteria']})")
            start_seg = seg
            if seg["type"] == "manipulation":
                if seg["primitive"] not in CHECK_EVENT:
                    fail(f"no primitive for this step: {seg['description']}", "no_primitive")
                    return None
                if perception is not None and i not in S["searched"] and getattr(perception, "begin_search", None) is not None:
                    need = missing_labels(seg)                    # row M1064: an object the step names has no world-model entry yet: look for it with the neck only (no driving)
                    if need:
                        S["search"] = {"segment": i, "labels": need, "t0": S["t"]}
                        S["status"][i] = "searching"
                        perception.begin_search(need, S["t"])
                        say(f"neck-only search for {need} before step {i + 1}/{n} (the robot stays where it is; the neck turns through its allowed range)")
                        return None
                S["status"][i] = "grounding"
                r = modules["grounder"]["begin"](seg)
                if r["state"] == "asking":
                    return None
                start_seg = grounded(seg, r)
                if start_seg is None:
                    return None
            S["status"][i] = "running"
            S["step_t0"] = S["t"]                                 # the step's clock for the time limit (sim seconds, its re-attempts included)
            S["cur"] = start_seg
            mod["start"](with_group(start_seg) if start_seg["type"] == "manipulation" else start_seg)
            if S["status"][i] != "running":                   # the start failed (its failure is already handled: a failed pick goes home, M944)
                return None
            return mod_step(mod, i, obs)
        if S["status"][i] == "grounding":
            r = modules["grounder"]["poll"]()
            if r["state"] == "asking":
                return None
            start_seg = grounded(seg, r)
            if start_seg is None:
                return None
            S["status"][i] = "running"
            S["step_t0"] = S["t"]
            S["cur"] = start_seg
            mod["start"](with_group(start_seg))
            if S["status"][i] != "running":                   # the start failed (see above)
                return None
        return mod_step(mod, i, obs)

    def grounded(seg, r):
        """The segment with its grounded entry ids, or None after stopping the plan on a failed grounding."""
        if r["state"] == "failed":
            if r.get("not_found") and perception is not None and r.get("phrase"):
                unfound(S["index"], seg, r)                       # row M1065: with perception on, an unfound object skips its steps instead of stopping the plan
                return None
            fail(f"instruction cannot be grounded: {r['phrase']}" if r.get("not_found") else r["reason"], "grounding")      # a phrase that names nothing the world model knows (David, 2026-10-23, M169)
            return None
        ids = {role: e.id for role, e in r["resolved"].items()}
        if perception is not None and seg.get("primitive") == "place":
            setter = getattr(perception, "set_place_destination", None)
            if setter is not None:
                setter(ids.get("destination"), ids.get("manipulated"))               # row M996: the plan's destination, by name only; row M1055: with the object this step places
        S["grounded"].append({"segment": S["index"], **ids})
        say(f"grounded: {ids}")
        try:
            text = build_instruction(seg["primitive"], {role: e.name for role, e in r["resolved"].items()})      # the VLA's instruction: a template, the primitive and the grounded names
        except InstructionError as e:
            fail(str(e), "grounding")
            return None
        S["instructions"].append({"segment": S["index"], "instruction": text})
        say(f"instruction: {text!r} (the LLM's description, logged and sent to the checker: {seg['description']!r})")
        extra = {}
        world = modules.get("world")
        if world is not None:                                  # G1 (M174): the surface the step works on, its support chain and the grasp point's height, from the world model
            want = "destination" if seg["primitive"] == "place" else "manipulated"
            phrase = next((o["phrase"] for o in seg.get("objects") or [] if o["role"] == want), None)
            try:
                sup = step_support(world, seg["primitive"], r["resolved"], phrase)
                check_band(sup, phrase)
            except SupportError as e:
                fail(str(e), "grounding")
                return None
            if sup is not None:
                extra = {"surface": sup["surface"], "support_chain": sup["support_chain"], "target_height": sup["target_height"]}
                S.setdefault("supports", []).append({"segment": S["index"], **extra})
                say(f"support: surface {sup['surface']}, chain {sup['support_chain']}, target height {sup['target_height']}")
        return {**seg, "grounded": ids, "instruction": text, **extra}

    def mod_step(mod, i, obs):
        """Steps the running segment's module (the segment with its grounded ids in S["cur"]), handles its gripper events, errors and completion."""
        seg = S["cur"]
        cmds = mod["step"](obs)
        late_pass = False                                        # a passing decisive check after a failed one (DECIDED, M436): the step ends
        for ev in mod["events"]():
            prim = seg.get("primitive")
            decides = False                                      # the gripper events are logged only (row M860, David 2026-12-15): the success check at the end of every pick and place decides
            S["tick_events"].append((ev, seg))
            if decides:
                S["status"][i] = "checking"
            v = modules["checker"]["check"](with_group(seg), ev, obs, decides)
            S["verdicts"].append({"time": S["t"], "segment": i, "event": ev, "decides": decides, **v})
            if decides:
                S["last_check"] = v
            d = v.get("details") or {}
            beside = f" [VLM: {d['vlm']['verdict']}, oracle: {'PASS' if d['oracle']['passed'] else 'FAIL'}, {'agree' if d.get('agree') else 'DISAGREE' if d.get('agree') is False else 'no comparison'}]" if "vlm" in d else ""
            say(f"{ev}: the check says {'PASS' if v['passed'] else 'FAIL'}" + (f" ({v['reason']})" if v["reason"] else "") + beside + ("" if decides else " [logged only]"))
            if decides and not v["passed"]:
                if (v.get("details") or {}).get("pipeline_problem"):
                    pipeline_problem(i, v["details"]["pipeline_problem"])
                    return None
                if seg["type"] == "manipulation" and mod.get("check_failed") is not None:      # a routine that takes failed checks (the scripted one, M420) gets the decisive failure
                    mod["check_failed"](v["reason"])                 # VLA-like: the routine re-attempts it, or gives up (its error() then says so)
                    say(f"the routine takes the failed check: {'re-attempt' if mod['error']() is None else 'gave up'}")
                    S["status"][i] = "running"
                    continue
                if seg["type"] == "manipulation":
                    # no routine to take it (DECIDED, M436, supersedes M435): "not done yet". The module keeps running and is not told; the step ends at a later passing check,
                    # or at its time limit (run_segment marks it failed "time limit"); a module's own error still fails it.
                    S["pending_check"] = i
                    S["status"][i] = "running"
                    say(f"completion check failed, no routine to take it: the step is not done yet; the module keeps running (time limit {cfg['manip_time_limit_s']:.1f} s)")
                    continue
                fail(f"completion check failed: {v['reason']}", "check")
                return None
            if decides:
                if S.get("pending_check") == i:
                    S["pending_check"] = None
                    late_pass = True
                S["status"][i] = "running"
        if mod["error"]():
            err = mod["error"]()
            if seg["type"] == "manipulation":
                fail(err.split("gave up: ", 1)[-1], "module", code="gave up")       # the routine has nothing left to try
            else:
                fail(err, "module")
            return None
        done_now = bool(mod["done"]())
        newly_done = done_now and S.get("done_seen") != (i, True)      # the module reports done now and did not on the step's previous tick
        S["done_seen"] = (i, done_now)
        if seg["type"] == "manipulation" and seg.get("primitive") in CHECK_EVENT and done_now and (S.get("pending_check") != i or newly_done):
            # the success check at the end of every pick and every place (row M860, David 2026-12-15): it decides. It is the check the gripper event would have run
            # (the pick: the beaker is held; the place: on the hotplate and the gripper open). The checker may read the sim's truth (the no-peeking rule: success checks only).
            prim = seg["primitive"]
            v = modules["checker"]["check"](with_group(seg), CHECK_EVENT[prim], obs, True)
            S["verdicts"].append({"time": S["t"], "segment": i, "event": f"end of {prim}", "decides": True, **v})
            S["last_check"] = v
            say(f"end of {prim}: the success check says {'PASS' if v['passed'] else 'FAIL'}" + (f" ({v['reason']})" if v["reason"] else ""))
            if not v["passed"]:
                if (v.get("details") or {}).get("pipeline_problem"):
                    pipeline_problem(i, v["details"]["pipeline_problem"])
                    return None
                if mod.get("check_failed") is not None:          # the scripted routine takes the failed check: it re-attempts, or gives up (its error() says so)
                    mod["check_failed"](v["reason"])
                    say(f"the routine takes the failed check: {'re-attempt' if mod['error']() is None else 'gave up'}")
                    S["status"][i] = "running"
                    return cmds
                # no routine to take it (DECIDED, M436, restored 2026-12-22): "not done yet". The module keeps running and is not told; the end check runs again only when the
                # module newly reports done; the step ends at a passing end check, or at its time limit (run_segment marks it failed "time limit"); a module's own error still fails it.
                S["pending_check"] = i
                S["status"][i] = "running"
                say(f"end of {prim}: the success check failed, no routine to take it: the step is not done yet; the module keeps running (time limit {cfg['manip_time_limit_s']:.1f} s)")
                return cmds
            if S.get("pending_check") == i:                      # a passing end check after a failed one (M436): the step ends below
                S["pending_check"] = None
        pending = S.get("pending_check") == i
        if (mod["done"]() and not pending) or late_pass:
            S["status"][i] = "done"
            end_attempt(i, "done", "")
            say(f"segment {i + 1}/{n} done")
            end = mod["end_report"]() if "end_report" in mod else None
            if end:
                S["skill_end"].append({"time": S["t"], "segment": i, **end})
                say(f"skill ended (not part of any check): arm {'at home' if end['at_home'] else 'NOT at home'}, largest joint error {end['max_joint_error_rad']:.3f} rad [logged only]")
            if seg["type"] == "navigation" and all(s["type"] != "navigation" for s in steps[i + 1:]):
                S["handoff"] = True
            advance_past(i)
        return cmds

    def phase_text():
        if S["finished"]:
            return "PLAN DONE"
        if S.get("homing") is not None:
            return f"{S['homing'] + 1}/{n} PICK: failed, the arm goes to its home pose [failed]"
        i = S["index"]
        seg = steps[i]
        label = LABEL["navigation"] if seg["type"] == "navigation" else LABEL.get(seg["primitive"], "STEP")
        st = S["status"][i]
        if st == "grounding":
            return f"{i + 1}/{n} {label}: {modules['grounder']['phase']()} [{st}]"
        if st == "asking_failure":
            a = S["asking"]
            return f"{i + 1}/{n} {label}: ASK OPERATOR, step failed: {a['reason'][:90]}; " + "; ".join(f"{k + 1}) {o.id}" for k, o in enumerate(OPTIONS)) + f"; checker image {a['entry']['image_path'] or 'none'}"
        return f"{i + 1}/{n} {label}: {module_of(seg)['phase']()} [{st}]" if st != "pending" else f"{i + 1}/{n} {label}: starting"        # the reason is in the console, the report and the policy's error

    def module_now():
        """The module that drives the current segment: "navigation" (the scripted staging) or "manipulation"; None when the plan is done (M264: the
        sag layer reads it to tell the manipulation source's commands from the staging's)."""
        if S["finished"] or S["index"] >= len(steps):
            return None
        return "navigation" if steps[S["index"]]["type"] == "navigation" else "manipulation"

    def status():
        out = {"stage": "ORCHESTRATOR", "phase": phase_text(), "handoff": S["handoff"], "error": S["failure"], "module": module_now()}
        if S["failure"]:
            out["failure_outcome"] = "PIPELINE_PROBLEM" if S.get("pipeline_stop") else "PLAN_FAILED"
        return out

    def resume():
        for m in (modules["navigation"], modules["manipulation"]):
            m["resume"]()

    def report():
        return {"plan": {k: v for k, v in plan.items() if k != "postprocess"}, "segments": [{"description": s["description"], "type": s["type"], "primitive": s.get("primitive"), "check": s["check"], "status": st}
                                          for s, st in zip(steps, S["status"])],
                "finished": S["finished"], "failure": S["failure"], "verdicts": S["verdicts"], "log": S["log"], "grounded": S["grounded"], "monitors": S["monitors"], "skill_end": S["skill_end"],
                "attempts": S["attempts"], "operator": S["operator"], "skipped": S["skipped"], "pipeline_problems": S["pipeline_problems"],
                "skipped_steps": S["skipped_steps"], "failed_picks": S["failed_picks"], "home_move": S["home_move"],
                "grounding_log": modules["grounder"]["log"] if "grounder" in modules else [], "postprocess_log": plan.get("postprocess", {}).get("log", []),
                "navigation": modules["navigation"]["report"](), "manipulation": modules["manipulation"]["report"]()}

    return {"name": "policy", "step": step, "status": status, "resume": resume, "report": report, "hz": lambda: None, "state": S}
