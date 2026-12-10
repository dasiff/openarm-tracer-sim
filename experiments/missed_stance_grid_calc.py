"""Addendum to the missed-stance check (2026-12-10): the grid rows that pass the GRID's own calc (single pedestal, calc_pass in the grid CSV) on the layouts where the
optimizer found no stance. The missed check (missed_stance_check.py) walked only the rows the score accepts; these rows the score may reject for other reasons (view,
camera, voxel, place proxy). Each row gets the real calc rules (stance_calc, M532), and the exact pick and place checks if it passes them.
Output: data/stance_optimizer/missed_grid_calc.json (atomic).
"""

import csv
import gc
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_optimizer as O  # noqa: E402
import stance_optimizer_exact as E  # noqa: E402
import stance_calc as SC  # noqa: E402
import grid_neck as G  # noqa: E402
from src import stance_score as S  # noqa: E402
from src import scratch_state  # noqa: E402

OUT = ROOT / "data" / "stance_optimizer" / "missed_grid_calc.json"
SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"


def main():
    search = {s["layout"]: s for s in json.loads(SEARCH.read_text())["scenes"]}
    none = [l for l, s in search.items() if s["best"] is None]
    res, t0 = [], time.perf_counter()
    for layout in none:
        rows = [r for r in csv.DictReader(open(O.GRIDDIR / f"{layout}.csv")) if r["side"] == "beaker_left" and r["calc_pass"] == "True"]
        if not rows:
            continue
        idx = int(layout.split("_")[-1])
        lj = json.loads((O.GRIDDIR / f"{layout}.json").read_text())
        env = SC.build(lj)
        calc = SC.calc_rules(env)
        tested = []
        for r in rows:
            st = S.Stance(float(r["x"]), float(r["y"]), math.radians(float(r["heading_deg"])), float(r["q"]))
            cf, cd = calc(st)
            rec = {"x": st.x, "y": st.y, "heading_deg": float(r["heading_deg"]), "pedestal": st.pedestal, "spot_type": r["spot_type"], "calc_fails": cf, "calc_detail": cd}
            if not cf:
                ex = E.exact(env, G.stance_of(env, st.x, st.y, st.heading, st.pedestal), idx, 9)
                rec.update(pick_ok=ex["ik"]["ok"], pick_reason=ex["ik"]["reason"], place_ok=ex["place"]["ok"], place_reason=ex["place"]["reason"],
                           both_ok=ex["ik"]["ok"] and ex["place"]["ok"])
            tested.append(rec)
        res.append({"layout": layout, "grid_calc_pass_rows": len(rows), "candidates": tested,
                    "exists": any(t.get("both_ok") for t in tested)})
        print(layout, "grid calc-pass rows", len(rows), "real calc pass", sum(not t["calc_fails"] for t in tested),
              "both pick and place", sum(bool(t.get("both_ok")) for t in tested), flush=True)
        del env, calc
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
    O.write_atomic(OUT, {"scope": "empty layouts: grid rows with the grid's own calc_pass", "layouts": res, "total_seconds": round(time.perf_counter() - t0, 1)})
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
