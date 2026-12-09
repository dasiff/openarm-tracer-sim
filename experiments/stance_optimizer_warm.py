"""Item 5 (2026-12-09): warm start. From the optimizer's answer (data/stance_optimizer/search.json), both objects are shifted by 1 to 3 cm (a seeded random
direction and length, the same shift for the beaker and the hotplate). The old stance is scored in the shifted scene first; then 2 tight rounds of the
cross-entropy method run around it (30 draws per round, the best 10 % = 3 refit the Gaussian; spread 1 cm in x and y, 2 deg in heading, 1 cm in pedestal).
The best stance of all (old stance included) is the update.

Reported: how far the stance moves (base distance, heading change, pedestal change), whether the old stance still passes, and the time per update (the
corridors of the shifted scene are part of the update; target 0.1 s, M501 PROVISIONAL).

Usage: .venv/bin/python experiments/stance_optimizer_warm.py   (repository root; the maps are loaded once)
"""

import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_optimizer as O  # noqa: E402
import stance_score_study as ST  # noqa: E402
import stance_score_v2 as V2  # noqa: E402
from src import stance_score as S  # noqa: E402

SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"
OUT = ROOT / "data" / "stance_optimizer" / "warm.json"
WARM_CLOUD, WARM_ROUNDS = 30, 2
WARM_SD = np.array([0.01, 0.01, math.radians(2.0), 0.01])


def warm_update(arm, maps, lj, old, shift, seed):
    """One warm update in the shifted scene. Returns (new stance dict, seconds, old stance's total in the shifted scene)."""
    t0 = time.perf_counter()
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"], shift=shift)
    corr = S.world_corridors(scene)
    reg = O.Region(scene, arm)
    rng = np.random.default_rng(seed)

    def score(v):
        st = S.Stance(float(v[0]), float(v[1]), float(v[2]), float(v[3]))
        return S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=maps)

    cands = []
    r_old = score(old)
    old_total = r_old["total"]
    if old_total is not None:
        cands.append((old_total, old))
    mu = np.asarray(old, float)
    cov = np.diag(WARM_SD ** 2)
    k_el = max(1, int(round(O.O["elite_frac"] * WARM_CLOUD)))
    for _ in range(WARM_ROUNDS):
        pts, _d = O.gauss_cloud(reg, rng, mu, cov, WARM_CLOUD)
        feas = []
        for v in pts:
            r = score(v)
            if r["total"] is not None:
                feas.append((r["total"], v))
        cands += feas
        if feas:
            feas.sort(key=lambda z: z[0])
            E = np.array([z[1] for z in feas[:k_el]])
            mu = E.mean(axis=0)
            cov = (np.cov(E.T).reshape(4, 4) if len(E) >= 2 else np.zeros((4, 4))) + np.diag([5e-4 ** 2, 5e-4 ** 2, math.radians(0.05) ** 2, 5e-4 ** 2])   # one elite: floor only (as stance_optimizer.py)
    seconds = time.perf_counter() - t0
    if not cands:
        return None, seconds, old_total
    best = min(cands, key=lambda z: z[0])
    v = best[1]
    return {"x": float(v[0]), "y": float(v[1]), "heading_deg": math.degrees(float(v[2])), "pedestal": float(v[3]), "total": float(best[0])}, seconds, old_total


def main():
    arm = ST.load_arm()
    maps = V2.load_maps(O.MAPS)
    S_ = json.loads(SEARCH.read_text())
    rows = []
    for sc in S_["scenes"]:
        if sc["best"] is None:
            continue
        idx = int(sc["layout"].split("_")[-1])
        rng = np.random.default_rng(900 + idx)
        ang = rng.uniform(0, 2 * math.pi)
        mag = rng.uniform(0.01, 0.03)
        shift = (mag * math.cos(ang), mag * math.sin(ang))
        b = sc["best"]
        old = np.array([b["x"], b["y"], math.radians(b["heading_deg"]), b["pedestal"]])
        lj = {"layout": sc["layout"], "beaker_xy": sc["beaker_xy"], "hotplate_xy": sc["hotplate_xy"]}
        new, secs, old_total = warm_update(arm, maps, lj, old, shift, seed=5000 + idx)
        row = {"layout": sc["layout"], "shift_cm": round(100 * mag, 2), "old_passes_shifted": old_total is not None, "seconds": round(secs, 3)}
        if new is not None:
            dxy = math.hypot(new["x"] - b["x"], new["y"] - b["y"])
            dh = (new["heading_deg"] - b["heading_deg"] + 180.0) % 360.0 - 180.0
            row.update({"moved_cm": round(100 * dxy, 2), "heading_change_deg": round(dh, 2), "pedestal_change_m": round(new["pedestal"] - b["pedestal"], 4),
                        "new_total": new["total"], "old_total_shifted": old_total})
        rows.append(row)
        print(row, flush=True)
    secs = np.array([r["seconds"] for r in rows])
    moved = [r["moved_cm"] for r in rows if "moved_cm" in r]
    summ = {"scenes": len(rows), "old_still_passes_after_shift": sum(r["old_passes_shifted"] for r in rows),
            "updates_found": sum("new_total" in r for r in rows),
            "seconds_median": float(np.median(secs)), "seconds_max": float(np.max(secs)),
            "moved_cm_median": float(np.median(moved)) if moved else None, "moved_cm_max": float(np.max(moved)) if moved else None}
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"settings": {"warm_cloud": WARM_CLOUD, "warm_rounds": WARM_ROUNDS, "warm_sd_xy_m": 0.01, "warm_sd_heading_deg": 2.0,
                                            "warm_sd_pedestal_m": 0.01, "shift_cm": "1 to 3, seeded (900 + layout index)"},
                               "summary": summ, "rows": rows}, indent=1))
    tmp.replace(OUT)
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
