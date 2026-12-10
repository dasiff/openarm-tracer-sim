"""Missed-stance check (David, 2026-12-10, item 3): for each layout where the optimizer finds NO stance, does a workable single stance exist?

Candidates: the grid rows of the layout (beaker_left; experiments/ grid CSVs from the camera study), scored with score_stance (the score v2 hard rules,
path_in_ok=True as the optimizer, M533 place proxy included). The best-scoring rows are walked in order; each is checked with the real calc rules
(experiments/stance_calc.py, M532) and the first 5 that pass are taken. Each of the 5 gets the exact pick and place checks (stance_optimizer_exact.exact).

Output: data/stance_optimizer/missed.json (atomic). Per layout: "exists" (which candidate passes calc, pick and place), or "none found".
Usage (repository root, through run_capped, CAP_GB=4):
    bash experiments/run_capped.sh <log> nice -n 19 .venv/bin/python experiments/missed_stance_check.py
"""

import csv
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402
import stance_optimizer as O  # noqa: E402  (GRIDDIR, MAPS, write_atomic)
import stance_optimizer_exact as E  # noqa: E402  (exact pick and place)
import stance_calc as SC  # noqa: E402
import grid_neck as G  # noqa: E402
import stance_score_v2 as V2  # noqa: E402
from src import stance_score as S  # noqa: E402
from src import scratch_state  # noqa: E402

OUT = ROOT / "data" / "stance_optimizer" / "missed.json"
SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"
WANT = 5
MAX_CALC_WALK = 300     # calc calls per layout at most (the walk down the score ranking); reported when reached


def scored_rows(lj, arm, maps):
    """Every beaker_left grid row of the layout with its score (no calc), best first. Rows the score rejects are dropped."""
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
    corr = S.world_corridors(scene)
    out = []
    with open(O.GRIDDIR / f"{lj['layout']}.csv") as fh:
        for row in csv.DictReader(fh):
            if row["side"] != "beaker_left":
                continue
            st = S.Stance(float(row["x"]), float(row["y"]), math.radians(float(row["heading_deg"])), float(row["q"]))
            r = S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=maps)
            if r["total"] is None:
                continue
            out.append((float(r["total"]), row, st))
    out.sort(key=lambda z: z[0])
    return out


def main():
    search = {s["layout"]: s for s in json.loads(SEARCH.read_text())["scenes"]}
    none = [l for l, s in search.items() if s["best"] is None]
    maps = V2.load_maps(O.MAPS)
    arm = ST.load_arm()
    res, t0 = [], time.perf_counter()
    for layout in none:
        ts = time.perf_counter()
        idx = int(layout.split("_")[-1])
        lj = json.loads((O.GRIDDIR / f"{layout}.json").read_text())
        ranked = scored_rows(lj, arm, maps)
        t_score = time.perf_counter() - ts
        env = SC.build(lj)
        calc = SC.calc_rules(env)
        tested, calls, reached_cap = [], 0, False
        for rank, (total, row, st) in enumerate(ranked):
            if len(tested) >= WANT:
                break
            if calls >= MAX_CALC_WALK:
                reached_cap = True
                break
            cf, cd = calc(st)
            calls += 1
            if cf:
                continue
            tup = G.stance_of(env, st.x, st.y, st.heading, st.pedestal)
            ex = E.exact(env, tup, idx, 2 + len(tested))
            tested.append({"score_rank": rank, "score_total": total, "x": st.x, "y": st.y,
                           "heading_deg": float(row["heading_deg"]), "pedestal": st.pedestal, "spot_type": row["spot_type"],
                           "calc_detail": cd, "pick_ok": ex["ik"]["ok"], "pick_failed": ex["ik"]["failed"], "pick_reason": ex["ik"]["reason"],
                           "place_ok": ex["place"]["ok"], "place_failed": ex["place"]["failed"], "place_reason": ex["place"]["reason"],
                           "both_ok": ex["ik"]["ok"] and ex["place"]["ok"]})
        winner = next((i for i, t in enumerate(tested) if t["both_ok"]), None)
        status = "exists" if winner is not None else "none found"
        res.append({"layout": layout, "optimizer": "none", "status": status, "winner_index": winner, "candidates_scored": len(ranked),
                    "calc_calls": calls, "walk_cap_reached": reached_cap, "candidates_tested": tested,
                    "seconds_scoring": round(t_score, 1), "seconds_total": round(time.perf_counter() - ts, 1)})
        print(f"{layout}: {status} (scored {len(ranked)}, calc calls {calls}, tested {len(tested)}, winner {winner}) {res[-1]['seconds_total']} s", flush=True)
        del env, calc
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
        O.write_atomic(OUT, {"scope": "layouts with no optimizer stance (search.json, M532/M533 score)", "per_layout_candidates": WANT,
                              "layouts": res, "total_seconds": round(time.perf_counter() - t0, 1)})
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
