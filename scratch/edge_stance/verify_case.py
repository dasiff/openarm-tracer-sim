"""Scratch (2026-11-10): one known stance against the current code.

    python scratch/edge_stance/verify_case.py <staging|moved> <x> <y> <heading_deg> <pedestal> <case number> <record folder>

The stance's own full check runs (the same closures as the generator), then its trajectory dry-run (the move logger of run_seed_fixed.py).
If the dry-run fails, the failing tick is rendered (data/diag/verify_case<N>_dryrun_fail_topdown.png). If it passes, the end-to-end run follows
with this stance chosen (the generator is replaced by one that yields it, so the episode runs at exactly this stance).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path("/home/vboxuser/projects/openarm-tracer-sim")
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scratch" / "edge_stance"))
import run_seed_fixed as rsf  # noqa: E402  (its import patches the trajectory dry-run's move with the logger)
import src.edge_sampling as es  # noqa: E402
import demo_video  # noqa: E402
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.stance_select import apply_stance_selection  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from picture import layout_cfg  # noqa: E402

RESULT = {}


def probe(objects, pieces, geom, arm, cfg, check, verify, rec=None, **kw):
    """Stands in for the generator: checks the one stance; dry-runs it; yields it only if the dry-run passes (and the e2e is asked for)."""
    stance = RESULT["stance"]
    r = check(stance)
    RESULT["full"] = {"ok": r["ok"], "reason": r["reason"], "seconds": r["seconds"]}
    if not r["ok"]:
        return iter(())
    v = verify(stance, r.get("raw"))
    RESULT["dryrun"] = {"ok": v["ok"], "failed": v.get("failed"), "reason": v.get("reason"), "seconds": v.get("seconds"),
                        "pick_k": v.get("pick_k"), "place_theta_deg": v.get("place_theta_deg")}
    fails = [m for m in rsf.LOG["moves"] if m.get("ok") is False]
    if fails:
        m = fails[-1]
        last = m["ticks"][-1]
        out = ROOT / "data" / "diag" / f"verify_case{RESULT['case']}_dryrun_fail_topdown.png"
        rsf.render(m["model"], np.array(last["qpos"]), last["pad"], last["ref"], m["target"],
                   f"case {RESULT['case']} ({RESULT['layout']}) | dry-run fail: {m['name']} ({m.get('kind')}) at t {last['t']:.2f} s | err to target {last['err_target_mm']:.1f} mm", out)
        RESULT["fail_picture"] = str(out)
        RESULT["fail_move"] = {k: v for k, v in m.items() if k not in ("ticks", "model")}
    if not v["ok"] or not RESULT.get("e2e"):
        return iter(())
    row = {"draw": 1, "index": 0, "x": stance[0], "y": stance[1], "heading": stance[2], "pedestal": stance[3], "score": 0.0, "weight": 0.0,
           "ok": True, "failed": [], "reason": "", "seconds": r["seconds"], "seed": r.get("seed"), "dryrun": v}
    rec.update(ok=True, chosen=row, draws=[row], candidates=1, full_passed=1, dryrun_passed=1, stop=None)
    return iter([{"stance": stance, "row": row, "raw": r.get("raw"), "dryrun": v}])


def main():
    layout, x, y, hdeg, q, case, record = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6]), sys.argv[7]
    RESULT.update(layout=layout, case=case, stance=(x, y, math.radians(hdeg), q), e2e=True)
    if layout == "staging":
        demo_video.MOVED = TASK_CFG
    es.iter_verified_stances = probe
    try:
        RESULT["episode_rc"] = demo_video.main(__import__("argparse").Namespace(instruction="put the beaker on the hotplate", hz=30, name=layout, no_bridge=False, record_only=record))
    except Exception as e:                                    # noqa: BLE001 - a stance that fails the gate stops the plan here (StanceSelectionError)
        RESULT["stopped"] = f"{type(e).__name__}: {e}"
    (ROOT / "data" / "diag" / f"verify_case{case}_summary.json").write_text(json.dumps(RESULT, indent=1, default=str))
    print("RESULT", json.dumps(RESULT, default=str)[:1500])
    return 0


if __name__ == "__main__":
    sys.exit(main())
