"""Stance optimizer: cross-entropy method on score v2 (2026-12-09; M527 settings, M528 region, M529 scope; all PROPOSED, David to decide).

Scope (M529): the left arm only. The score and the extended reach maps (data/reach_map_ext) are the left arm's, so the search runs on the grid
layouts with the beaker on the robot's left (beaker_left, 55 of the 110 layouts). The 55 beaker_right layouts are reported as not searched.

Search (per layout): the four numbers (base x, base y, heading, pedestal) are drawn from a Gaussian; a draw outside the region is redrawn; each draw is
scored with score_stance (hard fails drop out); the best 10 % of the cloud refit the Gaussian (mean and covariance); repeat until the spread is small
or max_rounds. Round 1 is the sampler's own draw: heading = the direction from the base to the pick-place midpoint + N(0, 15 deg) (M301), pedestal uniform
in pedestal_range, base x, y over the region.

Region (M528): base in front of the bench's front edge by the sampler margin (0.0301 m, M300); the grasp point and the set-down point within the sampler's reach
limit (0.6654 m, M300) of the left shoulder; pedestal in pedestal_range. Not applied in the region: the heading rule of the sampler (heading_reachable): the score's
own hard rules (approach corridor, elbow, voxel, camera) decide the heading.

Stages (run through experiments/run_capped.sh with the venv python, from the repository root):
    --stage search   the search on every beaker_left layout: data/stance_optimizer/search.json
    --stage grid     the coarse grid's best under the same score: data/stance_optimizer/grid_best.json
    --stage compare  the quality table (optimizer vs grid): data/stance_optimizer/compare.json
"""

import argparse
import csv
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402
import stance_score_v2 as V2  # noqa: E402  (load_maps only)
from src import stance_score as S  # noqa: E402
from src.task_config import BENCH_STANCE_CFG as B  # noqa: E402
from src.task_config import OPTIMIZER_CFG as O  # noqa: E402
from src import scratch_state  # noqa: E402
import stance_calc as SC  # noqa: E402  (M532: the real calc rules, the final ranking only; the grid environment, the layout's world model only)
from src.stance_twins import LayoutTwin  # noqa: E402  (M535: the batched twins, every draw)

GRIDDIR = Path(os.path.expanduser("~/runs/camera_study/neck/grid"))
OUTDIR = ROOT / "data" / "stance_optimizer"
PARTIAL = OUTDIR / "search_m532_partial.jsonl"
MAPS = ROOT / "data" / "reach_map_ext"
PED_LO, PED_HI = (float(v) for v in B["pedestal_range"])
EDGE_M = float(B["sampler_margin_m"])
RMAX = float(B["sampler_r_max_m"])
RAD = math.radians


class Region:
    """The search region of one scene (M528): the front edge, the reach of the grasp and set-down points, the pedestal range."""

    def __init__(self, scene, arm):
        self.arm = arm
        tg = S.move_targets(scene, np.array([0.0, -1.0]))       # the grasp and set-down points do not depend on the approach direction
        self.grasp = np.asarray(tg["pick"][1][1], float)
        self.setdown = np.asarray(tg["place"][1][1], float)
        self.front_y = float(scene.bench.centre[1] + scene.bench.half[1])
        self.half_x = float(scene.bench.half[0])
        self.mid = (self.grasp[:2] + self.setdown[:2]) / 2.0     # the pick-place midpoint (the heading's centre, M300)

    def ok(self, x, y, h, q):
        if not (PED_LO <= q <= PED_HI):
            return False
        if y - self.front_y < EDGE_M:                           # the outward side of the front edge is +y
            return False
        if abs(x) > self.half_x:                                # the edge's extent
            return False
        sh = S.shoulder_world(S.Stance(x, y, h, q), self.arm)
        return bool(np.linalg.norm(sh - self.grasp) <= RMAX and np.linalg.norm(sh - self.setdown) <= RMAX)


def start_cloud(reg, rng, n):
    """Round 1: the sampler's own draw (M301 heading rule, pedestal uniform, base over the region). Returns (cloud, draws)."""
    mx, my = reg.mid
    out, draws = [], 0
    sig = RAD(O["heading_init_sigma_deg"])
    while len(out) < n and draws < 400 * n:
        draws += 1
        x = rng.uniform(-reg.half_x, reg.half_x)
        y = rng.uniform(reg.front_y + EDGE_M, reg.front_y + O["region_y_span_m"])
        q = rng.uniform(PED_LO, PED_HI)
        h = math.atan2(my - y, mx - x) + sig * rng.standard_normal()
        if reg.ok(x, y, h, q):
            out.append((x, y, h, q))
    return np.array(out), draws


def gauss_cloud(reg, rng, mu, cov, n):
    """The next rounds: draws from the Gaussian, redrawn while outside the region. Returns (cloud, draws)."""
    out, draws = [], 0
    while len(out) < n and draws < 200 * n:
        draws += 1
        v = rng.multivariate_normal(mu, cov)
        if reg.ok(*v):
            out.append(v)
    return np.array(out), draws


def search(lj, arm, maps, seed, twin=None, calc=None):
    """The cross-entropy search for one layout. Returns the record (best, fallbacks, rounds, evaluations, timings).
    twin: the cheap batched twins of the calc rules (src/stance_twins.LayoutTwin, M535): applied to EVERY draw; a draw the twins fail is dropped before the score.
    calc: the real calc rules (stance_calc.calc_rules, M532): run only on the final ranking (the best and the fallbacks), never on the draws. None: no calc."""
    t0 = time.perf_counter()
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
    corr = S.world_corridors(scene)
    reg = Region(scene, arm)
    rng = np.random.default_rng(seed)
    n = int(O["cloud_size"])
    k_el = max(1, int(round(O["elite_frac"] * n)))
    xy_t, h_t, q_t = O["stop_sd_xy_m"], RAD(O["stop_sd_heading_deg"]), O["stop_sd_pedestal_m"]
    cloud, draws0 = start_cloud(reg, rng, n)
    feasible = []                                              # (total, x, y, h, q, camera, load, overext)
    rounds, n_eval, n_twin_pass, stop = [], 0, 0, "max_rounds"
    t_twin = t_score = 0.0
    parts = {}
    mu = cov = None
    for rnd in range(1, int(O["max_rounds"]) + 1):
        if rnd == 1:
            pts, draws = cloud, draws0
        else:
            pts, draws = gauss_cloud(reg, rng, mu, cov, n)
        if len(pts) == 0:
            stop = "no draw inside the region"
            break
        raw = pts                                              # the draws before the twins (the fallback mean if the twins reject them all)
        if twin is not None:
            ta = time.perf_counter()
            tv = twin.evaluate(pts[:, 0], pts[:, 1], pts[:, 2], pts[:, 3])
            pts = pts[tv["ok"]]
            t_twin += time.perf_counter() - ta
            for k_, v_ in twin.seconds.items():
                parts[k_] = parts.get(k_, 0.0) + v_
        n_twin_pass += len(pts)
        ts = time.perf_counter()
        rec_round = []
        for v in pts:
            st = S.Stance(float(v[0]), float(v[1]), float(v[2]), float(v[3]))
            r = S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=maps)
            n_eval += 1
            if r["total"] is not None:
                t = r["terms"]
                rec = (float(r["total"]), float(v[0]), float(v[1]), float(v[2]), float(v[3]), float(t["camera"]), float(t["load"]), float(t["overext"]))
                feasible.append(rec)
                rec_round.append(rec)
        t_score += time.perf_counter() - ts
        rec_round.sort(key=lambda z: z[0])
        E = np.array([[z[1], z[2], z[3], z[4]] for z in rec_round[:k_el]])
        if len(E):
            mu = E.mean(axis=0)
            floor = np.diag([5e-4 ** 2, 5e-4 ** 2, RAD(0.05) ** 2, 5e-4 ** 2])
            # one elite has no spread (np.cov gives NaN): the floor alone (fixed 2026-12-09 after a crash in layout_086)
            cov = (np.cov(E.T).reshape(4, 4) if len(E) >= 2 else np.zeros((4, 4))) + floor
        elif mu is not None:
            # no feasible draw this round: widen, capped at the start cloud's spread (xy 0.3 m, heading 45 deg, pedestal 0.1 m)
            cap = np.diag([0.3 ** 2, 0.3 ** 2, RAD(45) ** 2, 0.1 ** 2])
            cov = np.minimum(cov * 2.0, cap)
        else:
            mu = np.array(pts.mean(axis=0)) if len(pts) else np.array(raw.mean(axis=0))
            cov = np.diag([0.05 ** 2, 0.05 ** 2, RAD(15) ** 2, 0.05 ** 2])
        sd = np.sqrt(np.diag(cov)) if cov is not None else np.array([np.inf] * 4)
        best_now = min(feasible)[0] if feasible else None
        rounds.append({"round": rnd, "drawn": int(draws), "twin_pass": int(len(pts)), "feasible": len(rec_round),
                       "best_total": best_now, "sd_xy_m": [float(sd[0]), float(sd[1])], "sd_heading_deg": float(math.degrees(sd[2])),
                       "sd_pedestal_m": float(sd[3]), "mu": None if mu is None else [float(v) for v in mu]})
        if mu is not None and sd[0] < xy_t and sd[1] < xy_t and sd[2] < h_t and sd[3] < q_t:
            stop = "spread below the stop limits"
            break
    # the final ranking: the real calc on the best and the fallbacks (M532, M535). The walk stops after the best and the fallbacks, or the cap.
    fallbacks, n_calc, t_calc, cap_hit = [], 0, 0.0, False
    if feasible:
        ranked = sorted(feasible, key=lambda z: z[0])
        for z in ranked:
            if all(math.hypot(z[1] - f[1], z[2] - f[2]) >= O["fallback_min_xy_m"]
                   or abs(math.degrees(math.remainder(z[3] - f[3], 2 * math.pi))) >= O["fallback_min_heading_deg"] for f in fallbacks):
                if calc is not None:
                    if n_calc >= int(O["final_calc_cap"]):
                        cap_hit = True
                        break
                    tc = time.perf_counter()
                    cf, _cd = calc(S.Stance(z[1], z[2], z[3], z[4]))
                    t_calc += time.perf_counter() - tc
                    n_calc += 1
                    if cf:
                        continue
                fallbacks.append(z)
            if len(fallbacks) >= 1 + int(O["fallbacks"]):
                break
    seconds = time.perf_counter() - t0

    def as_dict(z):
        return {"total": z[0], "x": z[1], "y": z[2], "heading_deg": math.degrees(z[3]), "pedestal": z[4], "camera": z[5], "load": z[6],
                "overext_ratio": z[7]}
    return {"layout": lj["layout"], "side": lj["side"], "skipped": lj.get("skipped"), "beaker_xy": lj["beaker_xy"], "hotplate_xy": lj["hotplate_xy"],
            "best": as_dict(fallbacks[0]) if fallbacks else None, "fallbacks": [as_dict(z) for z in fallbacks[1:]],
            "stop_reason": stop, "rounds": len(rounds), "round_log": rounds, "evaluations": n_eval, "twin_pass_draws": n_twin_pass,
            "feasible_total": len(feasible), "seed": seed, "seconds": round(seconds, 3),
            "seconds_twins": round(t_twin, 3), "seconds_score": round(t_score, 3), "seconds_real_calc": round(t_calc, 3),
            "calc_calls": n_calc, "calc_cap_reached": cap_hit, "seconds_twin_parts": {k_: round(v_, 2) for k_, v_ in parts.items()}}


def write_atomic(path, obj):
    """A dataset file is written to a temporary file, then renamed over the old one (CLAUDE.md rule 4)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1))
    os.replace(tmp, path)


def left_layouts():
    out = []
    for f in sorted(GRIDDIR.glob("layout_*.json")):
        lj = json.loads(f.read_text())
        if lj["side"] == "beaker_left":
            out.append(lj)
    return out


def stage_search(arm, maps, limit):
    lays = left_layouts()[:limit] if limit else left_layouts()
    res = []
    t0 = time.perf_counter()
    # partial results, one line per finished layout: a restart skips them (the seeds are fixed, so a rerun gives the same numbers). The M532 run was
    # killed by the OOM killer once after 5 layouts (2026-12-09); the scratch cache is cleared per layout, as in stance_optimizer_exact.py.
    done = {}
    if PARTIAL.exists():
        for line in PARTIAL.read_text().splitlines():
            if line.strip():
                rr = json.loads(line)
                done[rr["layout"]] = rr
    for lj in lays:
        idx = int(lj["layout"].split("_")[-1])
        if lj["layout"] in done:
            res.append(done[lj["layout"]])
            print(lj["layout"], "from the partial file", flush=True)
            continue
        env = SC.build(lj)
        tb = time.perf_counter()
        twin = LayoutTwin(env, arm)
        build_s = time.perf_counter() - tb
        r = search(lj, arm, maps, seed=int(O["seed_base"]) + idx, twin=twin, calc=SC.calc_rules(env))
        r["seconds_twin_build"] = round(build_s, 2)
        del env, twin
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
        res.append(r)
        with open(PARTIAL, "a") as fh:
            fh.write(json.dumps(r) + "\n")
            fh.flush()
            os.fsync(fh.fileno())
        b = r["best"]
        print(f"{r['layout']} rounds {r['rounds']} evals {r['evaluations']} feasible {r['feasible_total']} "
              + (f"best {b['total']:.4f} at ({b['x']:.3f},{b['y']:.3f}) h {b['heading_deg']:.1f} q {b['pedestal']:.3f}" if b else "no stance")
              + f"  {r['seconds']:.2f} s (real calc {r['calc_calls']} calls, {r['seconds_real_calc']:.1f} s; twins {r['seconds_twins']:.1f} s; score {r['seconds_score']:.1f} s)  stop: {r['stop_reason']}", flush=True)
    out = {"settings": O, "region": {"edge_margin_m": EDGE_M, "reach_max_m": RMAX, "pedestal_range": [PED_LO, PED_HI], "front_edge_y_m": 0.8},
           "scope": "beaker_left layouts (left arm), M529", "maps": str(MAPS), "scenes": res, "total_seconds": round(time.perf_counter() - t0, 1)}
    write_atomic(OUTDIR / "search.json", out)
    PARTIAL.unlink(missing_ok=True)
    print("wrote", OUTDIR / "search.json", f"{out['total_seconds']} s", flush=True)


def grid_best(lj, arm, maps):
    """The coarse grid's best under the same score as the optimizer (M532, M535): every beaker_left grid row of the layout; the twins (every row), then
    the score, then the real calc walk down the ranking for the best overall and the best sampler-spot row. (Rows are the grid's stance candidates.)"""
    scene = ST.scene_for(lj["beaker_xy"], lj["hotplate_xy"])
    corr = S.world_corridors(scene)
    t0 = time.perf_counter()
    rows, sts = [], []
    with open(GRIDDIR / f"{lj['layout']}.csv") as fh:
        for row in csv.DictReader(fh):
            if row["side"] != "beaker_left":
                continue
            rows.append(row)
            sts.append((float(row["x"]), float(row["y"]), math.radians(float(row["heading_deg"])), float(row["q"])))
    env = SC.build(lj)
    twin = LayoutTwin(env, arm)
    calc = SC.calc_rules(env)
    tw = time.perf_counter()
    A = np.array(sts) if sts else np.zeros((0, 4))
    ok = twin.evaluate(A[:, 0], A[:, 1], A[:, 2], A[:, 3])["ok"] if len(A) else np.zeros(0, bool)
    t_twin = time.perf_counter() - tw
    ranked = []
    for k, row in enumerate(rows):
        if not ok[k]:
            continue
        st = S.Stance(*sts[k])
        r = S.score_stance(scene, arm, st, path_in_ok=True, approach_required=True, corr=corr, reach_maps=maps)
        if r["total"] is None:
            continue
        ranked.append((float(r["total"]), row, st, r))
    ranked.sort(key=lambda z: z[0])
    n_calc, t_calc = 0, 0.0

    def first_pass(cands):
        nonlocal n_calc, t_calc
        for total, row, st, r in cands:
            if n_calc >= int(O["final_calc_cap"]):
                return None
            tc = time.perf_counter()
            cf, _cd = calc(st)
            t_calc += time.perf_counter() - tc
            n_calc += 1
            if not cf:
                return {"total": float(total), "x": st.x, "y": st.y, "heading_deg": float(row["heading_deg"]), "pedestal": st.pedestal,
                        "spot_type": row["spot_type"], "camera": float(r["terms"]["camera"]), "load": float(r["terms"]["load"]),
                        "overext_ratio": float(r["terms"]["overext"])}
        return None
    best_all = first_pass(ranked)
    best_samp = first_pass([z for z in ranked if z[1]["spot_type"] == "sampler"])
    del env, twin, calc
    return {"layout": lj["layout"], "grid_beaker_left_rows": len(rows), "twin_pass_rows": int(ok.sum()), "grid_feasible": len(ranked),
            "best_all_spots": best_all, "best_sampler_spots": best_samp, "real_calc_calls": n_calc,
            "seconds_twins": round(t_twin, 3), "seconds_real_calc": round(t_calc, 3), "seconds_total": round(time.perf_counter() - t0, 2)}


def stage_grid(arm, maps, limit):
    lays = left_layouts()[:limit] if limit else left_layouts()
    res = []
    for lj in lays:                                    # the scratch cache is cleared per layout (the grid stage was OOM-killed at 3.5 GB without it, 2026-12-10)
        res.append(grid_best(lj, arm, maps))
        scratch_state._HEAD_SCRATCH.clear()
        gc.collect()
    write_atomic(OUTDIR / "grid_best.json", {"scope": "beaker_left layouts", "scoring": "twins (every row, M535), score_stance path_in_ok=True (v2 hard rules, M533 place proxy), real calc on the best (M532)", "layouts": res})
    print("wrote", OUTDIR / "grid_best.json", flush=True)


def stage_compare():
    s = json.loads((OUTDIR / "search.json").read_text())
    g = {r["layout"]: r for r in json.loads((OUTDIR / "grid_best.json").read_text())["layouts"]}
    rows = []
    for sc in s["scenes"]:
        gb = g[sc["layout"]]
        ob = sc["best"]
        ga = gb["best_all_spots"]["total"] if gb["best_all_spots"] else None
        gs = gb["best_sampler_spots"]["total"] if gb["best_sampler_spots"] else None
        rows.append({"layout": sc["layout"], "optimizer": ob["total"] if ob else None, "grid_all_spots": ga, "grid_sampler_spots": gs,
                     "grid_twin_pass_rows": gb["twin_pass_rows"], "grid_feasible": gb["grid_feasible"],
                     "opt_at_least_as_good_all": (ob is not None and ga is not None and ob["total"] <= ga + 1e-9),
                     "opt_at_least_as_good_sampler": (ob is not None and gs is not None and ob["total"] <= gs + 1e-9),
                     "opt_seconds": sc["seconds"], "opt_evaluations": sc["evaluations"], "grid_build_seconds": gb["seconds_total"]})
    both = [r for r in rows if r["optimizer"] is not None and r["grid_all_spots"] is not None]
    summ = {"scenes": len(rows), "optimizer_found": sum(1 for r in rows if r["optimizer"] is not None),
            "grid_found_all": sum(1 for r in rows if r["grid_all_spots"] is not None),
            "grid_found_sampler": sum(1 for r in rows if r["grid_sampler_spots"] is not None),
            "both_found": len(both),
            "opt_at_least_as_good_all_of_both": sum(1 for r in both if r["opt_at_least_as_good_all"]),
            "opt_at_least_as_good_sampler_of_both": sum(1 for r in rows if r["opt_at_least_as_good_sampler"]),
            "optimizer_only": sum(1 for r in rows if r["optimizer"] is not None and r["grid_all_spots"] is None),
            "grid_only": sum(1 for r in rows if r["optimizer"] is None and r["grid_all_spots"] is not None),
            "neither": sum(1 for r in rows if r["optimizer"] is None and r["grid_all_spots"] is None),
            "median_opt_seconds": float(np.median([r["opt_seconds"] for r in rows])),
            "max_opt_seconds": float(np.max([r["opt_seconds"] for r in rows])),
            "median_opt_evaluations": float(np.median([r["opt_evaluations"] for r in rows]))}
    write_atomic(OUTDIR / "compare.json", {"summary": summ, "rows": rows})
    print(json.dumps(summ, indent=1), flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", default="search", choices=["search", "grid", "compare"])
    ap.add_argument("--limit", type=int, default=0, help="smoke test: the first N beaker_left layouts")
    args = ap.parse_args()
    if args.stage == "compare":
        stage_compare()
        return
    arm = ST.load_arm()
    maps = V2.load_maps(MAPS)
    if args.stage == "search":
        stage_search(arm, maps, args.limit)
    else:
        stage_grid(arm, maps, args.limit)


if __name__ == "__main__":
    main()
