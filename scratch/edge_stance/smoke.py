"""Scratch smoke test (2026-11-10): apply_stance_selection with the edge sampler, with the full check stubbed to FAIL (no MuJoCo full check cost).

Shows the gate, the draws, the scores and the record path; checks the code path end to end before any real run.
"""
import sys, time, json
sys.path.insert(0, ".")
import src.full_check as fcm
from src.task_config import TASK_CFG
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN
from src.mpvi_postprocess import postprocess
from src.stance_select import apply_stance_selection

calls = {"n": 0}
def fake_check(self, stance, points, **kw):
    calls["n"] += 1
    return {"ok": False, "failed": ["smoke"], "reason": "smoke stub", "seconds": {"total": 0.0}, "seed": 0}
fcm.FullCheck.check = fake_check
tagged = postprocess(BEAKER_ON_HOTPLATE_PLAN, False, say=lambda *a, **k: None)
t0 = time.time()
out = apply_stance_selection(tagged, TASK_CFG, say=print)
rec = out["report"]["sampler"]
print("STOP:", out["stop"], "| full checks stubbed:", calls["n"], "| seconds %.1f" % (time.time() - t0))
if rec:
    print("pieces:", [(p["feasible"], round(p["area_m2"], 4), p["rect"]) for p in rec["pieces"]])
    print("batch", rec.get("batch"), "attempts", rec.get("attempts"), "fraction_kept", rec.get("fraction_kept"), "score", rec.get("score"))
    print("gate_failures", rec.get("gate_failures"), rec.get("gate_pairs"), "record", rec.get("record_path"))
