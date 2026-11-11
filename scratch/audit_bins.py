import sys, math, json
sys.path.insert(0, "scratch")
from loosen_lib import *
from src.task_points import path_offsets
from src.task_config import PICK_PLACE_CFG
fc, pts, nonplace = build()
yaw = TASK_CFG["staging_yaw"]
for st in [(0.775, 1.105, yaw, 0.12), STANCE]:
    r = fc.check(st, pts)
    print("CHECK", [round(v, 4) for v in st], r["ok"], r["failed"], "pick_bin", r.get("pick_bin"), flush=True)
    print("CHECK_RESULT", json.dumps({"stance": list(st), "ok": r["ok"], "failed": r["failed"], "pick_bin": r.get("pick_bin"), "reason": r["reason"][:200]}), flush=True)
# the full check's pick points (stance_select.step_target, pose 'skill') for the beaker
pk = [p for p in pts if p.get("path") in ("over", "standoff", "lift", "back")]
for p in pk: print("FULLCHECK_PT", p["path"], [round(v, 4) for v in p["p"]], flush=True)
print("STEP_TARGET_PICK_PTS", json.dumps([{"path": p["path"], "p": [round(v, 4) for v in p["p"]]} for p in pk]), flush=True)
