"""Scratch smoke (2026-11-10): the generator through apply_stance_selection, full check stubbed (the 2nd candidate passes), dry-run real."""
import sys, time
sys.path.insert(0, ".")
import src.full_check as fcm
from src.task_config import TASK_CFG
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN
from src.mpvi_postprocess import postprocess
from src.stance_select import apply_stance_selection
calls = {"n": 0}
def fake_check(self, stance, points, **kw):
    calls["n"] += 1
    ok = calls["n"] == 2
    lists = [{"task": 0, "angles": [10]}, {"task": 1, "angles": [0]}]
    return {"ok": ok, "failed": [] if ok else ["smoke"], "reason": "" if ok else "smoke stub", "seconds": {"total": 0.0}, "seed": 0, "task_angle_lists": lists}
fcm.FullCheck.check = fake_check
tagged = postprocess(BEAKER_ON_HOTPLATE_PLAN, False, say=lambda *a, **k: None)
t0 = time.time()
out = apply_stance_selection(tagged, TASK_CFG, say=print)
rec = out["report"]["sampler"]
print("STOP", out["stop"], "| full checks", calls["n"], "| seconds %.1f" % (time.time() - t0))
print("candidates", rec.get("candidates"), "full_passed", rec.get("full_passed"), "dryrun_passed", rec.get("dryrun_passed"))
print("dryrun", {k: out["report"].get("dryrun", {}).get(k) for k in ("ok", "failed", "reason", "seconds")})
