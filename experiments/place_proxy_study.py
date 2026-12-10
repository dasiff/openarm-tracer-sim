"""Place-window proxies (David, 2026-12-09, item 2): which voxel-map proxy best predicts the exact place-window result?

Reference: the exact place results in data/stance_optimizer/exact.json (rank-0 stances: 52, of which 24 pass and 28 fail; fallbacks where run: 49, 20 pass).
Targets: the place targets of each stance (move_targets: above, set_down, release_retreat; the approach direction as in score v2), in the left shoulder frame.
Maps: data/reach_map_ext (the 12 approach-bin maps), voxel rule with the 2 cm and 1 cm margins (voxel_unreachable_share).

Per stance, per approach bin k (0 to 11):
  reach_k(m)  = the smallest reach fraction over the 3 targets at margin m (1 = every voxel within m of the target is reachable; 0 = none)
  all_k(m)    = True when reach_k(m) == 1, i.e. every place target is reachable in bin k with margin m
Proxies (each a number per stance):
  P1  longest run of ADJACENT bins (circular) with all_k(0.02) True
  P2  longest run of adjacent bins with all_k(0.01) True
  P3  count of bins with all_k(0.02) True (not adjacency)
  P4  largest reach_k(0.02) over the bins (a reach fraction)
  P5  the robot-side bin 1 reach_1(0.02) (the bin the current place rule uses; reference only)
Item 2a (place-actual bins): the place window of the reference episode (diagnosis, decision M526) is in bins 10, 11 and 0 (approach yaw near -20 deg).
  P6  longest run of ADJACENT bins with all_k(0.02) True, counting only the place bins PLACE_BINS = (10, 11, 0)
  P7  count of the place bins with all_k(0.02) True (0 to 3)
  P8  largest reach_k(0.02) over the place bins
The place bins are a fixed set (no per-stance window is stored in exact.json and the score cannot compute one cheaply); a window-derived bin set would
need the full place window rerun for each stance (about 25 s each), not done here.
A proxy catches a failure when it is below the threshold t; it wrongly rejects a pass when it is below t for a pass.

Writes data/stance_optimizer/place_proxy.json. Run from the repository root with the venv python (light; no MuJoCo).
"""

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402
import stance_optimizer as O  # noqa: E402
import stance_score_v2 as V2  # noqa: E402
from src import stance_score as S  # noqa: E402

EXACT = ROOT / "data" / "stance_optimizer" / "exact.json"
OUT = ROOT / "data" / "stance_optimizer" / "place_proxy.json"
SIG2, SIG1 = 0.02, 0.01
PLACE_BINS = (10, 11, 0)   # the place window of the reference episode (place_diagnosis_cad.py, M526)


def circ_run(flags):
    """Longest run of True on a circle of 12 bins (0 if none)."""
    n = len(flags)
    if all(flags):
        return n
    best = cur = 0
    for i in range(2 * n):
        if flags[i % n]:
            cur += 1
            best = max(best, min(cur, n))
        else:
            cur = 0
    return best


def proxies(scene, arm, st, maps):
    """The proxy values for one stance (see the module docstring)."""
    d = S._horizontal_dir((st.x, st.y), scene.beaker.centre[:2])
    place = S.move_targets(scene, d)["place"]
    sh = S.shoulder_world(st, arm)
    pts = [S.shoulder_frame(pt, st, sh) for _name, pt in place]
    out = {}
    for label, sig in (("2", SIG2), ("1", SIG1)):
        reach = np.zeros(12)
        for k in range(12):
            reach[k] = min(1.0 - S.voxel_unreachable_share(p, maps[k], sig) for p in pts)
        out[f"reach_{label}"] = reach.tolist()
        out[f"all_{label}"] = [bool(r >= 1.0 - 1e-12) for r in reach]
    out["P1_run_2cm"] = circ_run(out["all_2"])
    out["P2_run_1cm"] = circ_run(out["all_1"])
    out["P3_count_2cm"] = int(sum(out["all_2"]))
    out["P4_max_reach_2cm"] = float(max(out["reach_2"]))
    out["P5_bin1_reach_2cm"] = float(out["reach_2"][1])
    flags = [out["all_2"][k] for k in PLACE_BINS]
    out["P6_run_placebins_2cm"] = circ_run_list(flags, PLACE_BINS)
    out["P7_count_placebins_2cm"] = int(sum(flags))
    out["P8_max_reach_placebins_2cm"] = float(max(out["reach_2"][k] for k in PLACE_BINS))
    return out


def circ_run_list(flags, bins):
    """Longest run of ADJACENT bins (bin k and k+1 mod 12) that are all True, the run counted only over the listed bins."""
    best = cur = 0
    ok = dict(zip(bins, flags))
    for k in range(24):
        b = k % 12
        if b in ok and ok[b]:
            cur += 1
            best = max(best, min(cur, len(bins)))
        else:
            cur = 0
    return best


def evaluate(samples, key, thresholds):
    """For each threshold: failures caught (proxy below t), passes wrongly rejected (proxy below t for a pass)."""
    fails = [s for s in samples if not s["place_ok"]]
    passes = [s for s in samples if s["place_ok"]]
    rows = []
    for t in thresholds:
        caught = sum(1 for s in fails if s["proxy"][key] < t)
        wrong = sum(1 for s in passes if s["proxy"][key] < t)
        rows.append({"threshold": t, "failures_caught": caught, "of_failures": len(fails), "passes_wrongly_rejected": wrong, "of_passes": len(passes)})
    return rows


def main():
    maps = V2.load_maps(O.MAPS)
    arm = ST.load_arm()
    ex = json.loads(EXACT.read_text())["scenes"]
    samples = []
    for sc in ex:
        if not sc["stances"]:
            continue
        lj = json.loads((O.GRIDDIR / f"{sc['layout']}.json").read_text())
        scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
        for rec in sc["stances"]:
            if rec["place_ok"] is None:
                continue
            st = S.Stance(float(rec["x"]), float(rec["y"]), math.radians(float(rec["heading_deg"])), float(rec["pedestal"]))
            samples.append({"layout": sc["layout"], "rank": rec["rank"], "place_ok": bool(rec["place_ok"]), "proxy": proxies(scene, arm, st, maps)})
    keys = ["P1_run_2cm", "P2_run_1cm", "P3_count_2cm", "P4_max_reach_2cm", "P5_bin1_reach_2cm", "P6_run_placebins_2cm", "P7_count_placebins_2cm", "P8_max_reach_placebins_2cm"]
    thresholds = {"P1_run_2cm": [1, 2, 3, 4], "P2_run_1cm": [1, 2, 3, 4], "P3_count_2cm": [1, 2, 3, 4, 5], "P4_max_reach_2cm": [0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
                  "P5_bin1_reach_2cm": [0.5, 0.9, 1.0], "P6_run_placebins_2cm": [1, 2, 3], "P7_count_placebins_2cm": [1, 2, 3], "P8_max_reach_placebins_2cm": [0.5, 0.7, 0.8, 0.9, 1.0]}
    report = {"samples": {"all": len(samples), "rank0": sum(1 for s in samples if s["rank"] == 0), "rank1": sum(1 for s in samples if s["rank"] == 1),
                          "pass_all": sum(s["place_ok"] for s in samples), "fail_all": sum(not s["place_ok"] for s in samples)}, "proxies": {}}
    for subset, sel in (("rank0", lambda s: s["rank"] == 0), ("all_with_fallbacks", lambda s: True)):
        sub = [s for s in samples if sel(s)]
        report["proxies"][subset] = {}
        for k in keys:
            for s in sub:
                s["_v"] = s["proxy"][k]
            report["proxies"][subset][k] = evaluate([{"place_ok": s["place_ok"], "proxy": {k: s["proxy"][k]}} for s in sub], k, thresholds[k])
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps({"report": report, "samples": samples}, indent=1))
    tmp.replace(OUT)
    print(json.dumps(report["samples"]))
    for subset in report["proxies"]:
        print("==", subset)
        for k, rows in report["proxies"][subset].items():
            for r in rows:
                print(f"{k:22s} t={r['threshold']:<5} caught {r['failures_caught']:2d}/{r['of_failures']}  wrongly rejected {r['passes_wrongly_rejected']:2d}/{r['of_passes']}")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
