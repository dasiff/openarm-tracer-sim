"""The lean pedestal pass for one layout (task brief section 5; decisions-log M402). One spot per process, run by the batch runner.

  calc      (every checked candidate of the main search, and each spot): the calculated floor (the lowest pedestal height on a 5 mm grid where the
            arms at home clear the scene by home_min_clearance, src/stance_checks.py home_clearance), the reach model's best height (the A8 score
            over the task points, 5 mm grid) and the calculated height = max(best, floor). No simulation of the check itself.
  winner    the winning stance (the accepted candidate; same x, y, heading). Probes, each the normal check (path-in, body, full check, dry run as the
            search does them), with x, y and heading held: the drawn height (reproduction), the calculated floor + 5 mm (lower edge), the top height 0.25 m,
            else 5 halvings between the drawn height and 0.25 m (upper edge), and the calculated height.
  rejected  ONE candidate: the one with the best reach score among those the main search rejected at the full check for home clearance, grasp IK or
            the place window. One probe at its calculated height.

usage: python experiments/layouts30_pedestal.py --layout <index> --spot winner|rejected --folder <layout run folder> --out <json>
The layout run folder holds search/candidates_list.json (written by the main batch's stance search).
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

from src import bench_stance as bs  # noqa: E402
from src.approach_angle import ApproachAngleError, choose_approach_angle, choose_place_angle  # noqa: E402
from src.full_check import FullCheck  # noqa: E402
from src.furniture_map import FurnitureMap  # noqa: E402
from src.mpvi_plan import BEAKER_ON_HOTPLATE_PLAN  # noqa: E402
from src.mpvi_postprocess import postprocess  # noqa: E402
from src.nav_footprint import obstacles_from_model  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.stance_sampling import a8_scores  # noqa: E402
from src.stance_select import _manip_steps, path_in_clear_at, points_at_heading, step_target  # noqa: E402
from src.task_config import BENCH_STANCE_CFG, LAYOUT30_CFG, STANCE_REQUIREMENTS, TASK_CFG  # noqa: E402
from src.trajectory_dryrun import dry_run_stance  # noqa: E402
from src.usable_edges import attach, base_length, furniture_tops, usable_segments  # noqa: E402
from src.world_model import SimGroundTruthSource, WorldModel  # noqa: E402

GRID_M = 0.005                                                  # m: the height grid of the floor, the best height and the probes' steps (brief: 5 mm; 0.005 m grid)
ARM = "left"
MAPS = "data/reach_map"                                          # the maps of the pipeline's stance search (apply_stance_selection's default): the probes must use the same ones


def pedestal_grid():
    lo, hi = LAYOUT30_CFG["pedestal_range"]
    return np.round(np.arange(lo, hi + 1e-9, GRID_M), 4)


def make_env(layout_cfg):
    """The check's environment for one layout: the full check, the task points and the step targets, built as apply_stance_selection builds them."""
    fc = FullCheck(maps=bs.load_maps(MAPS), task_cfg=layout_cfg, maps_dir=MAPS)
    tagged = postprocess(BEAKER_ON_HOTPLATE_PLAN, False)
    segs = tagged["segments"]
    steps = _manip_steps(tagged)
    world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, layout_cfg)])
    world.refresh(fc.scene_data.time)
    obstacles = obstacles_from_model(fc.model, fc.scene_data)
    tops = furniture_tops(obstacles)
    attach(world, tops, usable_segments(tops, obstacles, base_length(fc.model, fc.scene_data)))
    yaw = float(layout_cfg["staging_yaw"])
    g = fc.model.geom("bench_top")
    c, hs = fc.scene_data.geom_xpos[g.id], fc.model.geom_size[g.id]
    n_face, _ = bs.bench_frame(yaw)
    corners = np.array([[c[0] + sx * hs[0], c[1] + sy * hs[1]] for sx in (-1, 1) for sy in (-1, 1)])
    ctx = SimpleNamespace(model=fc.model, data=fc.scene_data, cfg=BENCH_STANCE_CFG, yaw=yaw, near=float((corners @ n_face).min()))
    targets = {i: step_target(ctx, world, segs[i], i) for i in steps}
    pts = [p for i in steps for p in targets[i]["points"]]
    pick_i = next(i for i in steps if targets[i]["primitive"] == "pick")
    place_i = next((i for i in steps if targets[i]["primitive"] == "place"), None)
    task_xyz = [(float(t["xy"][0]), float(t["xy"][1]), float(np.mean(t["z_points"]))) for t in targets.values()]
    path_back = layout_cfg.get("staging_approach_back_m")
    path = None
    if path_back is not None:
        furn = FurnitureMap.from_model(fc.model, mujoco.MjData(fc.model), exclude_bodies=("task_beaker",))
        path = (furn, robot_geometry(fc.model)["footprint"], float(path_back))
    return SimpleNamespace(fc=fc, pts=pts, pick_i=pick_i, place_i=place_i, task_xyz=task_xyz, beaker_xy=layout_cfg["beaker_xy"], path=path,
                           geom=robot_geometry(fc.model), tmin=float(STANCE_REQUIREMENTS["home_min_clearance"]))


def stance_of(env, x, y, heading_rad, q):
    return (float(x), float(y), float(heading_rad), float(q))


def floor_and_best(env, x, y, h):
    """(floor or None, best height, calc height): the calculated floor, the reach model's best height, and max(best, floor)."""
    qs = pedestal_grid()
    floor = None
    for q in qs:
        if env.fc.chk.home_clearance(stance_of(env, x, y, h, q))["arms"] >= env.tmin:
            floor = float(q)
            break
    scores = a8_scores(np.full(len(qs), x), np.full(len(qs), y), qs, h, env.task_xyz, env.geom, ARM)
    best = float(qs[int(np.argmax(scores))])
    calc = best if floor is None else max(best, floor)
    return floor, best, float(calc), float(scores.max())


def reach_score(env, x, y, h, q):
    return float(a8_scores(np.array([x]), np.array([y]), np.array([q]), h, env.task_xyz, env.geom, ARM)[0])


def probe(env, x, y, h, q, seed):
    """One probe: the search's own checks in its order (path-in, body, full check, dry run) at one height. Returns the result dict."""
    t0 = time.perf_counter()
    stance = stance_of(env, x, y, h, q)
    out = {"q": float(q), "passed": False, "failed_at": None, "reason": ""}
    if env.path is not None:
        furn, foot, back = env.path
        if not path_in_clear_at(furn, foot, stance, back, BENCH_STANCE_CFG["path_in_margin_m"], BENCH_STANCE_CFG["path_in_heading_err_deg"]):
            out.update(failed_at="path_in", reason="the creep-in path from the approach spot clips the furniture's base layer")
            return out
    bd, pair = env.fc.clear.body_distance(stance)
    if not bd > env.fc.cfg["body_clearance"]:
        out.update(failed_at="body", reason=f"touches {pair} at {1000 * bd:.1f} mm (limit {1000 * env.fc.cfg['body_clearance']:.1f} mm)")
        return out
    r = env.fc.check(stance, points_at_heading(env.pts, h), seed=seed)
    out["full_check_s"] = round(time.perf_counter() - t0, 1)
    if not r["ok"]:
        out.update(failed_at="full_check", failed=list(r.get("failed", [])), reason=str(r.get("reason", ""))[:300])
        return out
    lists = {int(t["task"]): list(t["angles"]) for t in (r.get("task_angle_lists") or []) if t.get("task") is not None}
    try:
        k = choose_approach_angle(lists[int(env.pick_i)])
        th = choose_place_angle(lists[int(env.place_i)]) if env.place_i is not None and lists.get(int(env.place_i)) else 0.0
    except (KeyError, ApproachAngleError) as e:
        out.update(failed_at="dry_run", reason=f"approach angles missing: {e}")
        return out
    res = dry_run_stance(env.fc.chk, env.fc.model, stance, env.beaker_xy, k, th, trace=False)
    out.update(passed=bool(res["ok"]), failed_at=None if res["ok"] else "dry_run", reason=str(res["reason"])[:300],
               seconds=round(time.perf_counter() - t0, 1))
    return out


def load_candidates(folder):
    return json.loads((Path(folder) / "search" / "candidates_list.json").read_text())


def category(reason):
    """The failing sub-check of a full-check rejection, from its reason text (whole words only)."""
    import re
    r = reason.lower()
    if re.search(r"home[ _]clearance|\bhome\b", r):
        return "home_clearance"
    if re.search(r"\b(ik|grasp|pick)\b", r):
        return "grasp_ik"
    if re.search(r"\bplace\b|place[ _]angle[ _]window", r):
        return "place_window"
    return "other"


def spot_winner(env, cands, rec):
    acc = [c for c in cands["candidates"] if c["status"] == "accepted"]
    if not acc:
        rec.update(error="no accepted candidate")
        return rec
    c = acc[0]
    x, y, h, drawn = c["base_x"], c["base_y"], math.radians(c["heading_deg"]), c["pedestal_m"]
    seed = c["checks"]["full_check"]["seed"]
    floor, best, calc, peak_score = floor_and_best(env, x, y, h)
    rec.update(number=c["number"], x=x, y=y, heading_deg=c["heading_deg"], drawn_m=drawn, floor_m=floor, best_m=best, calc_m=calc, score_peak=peak_score)
    probes = []
    seen = {}

    def P(q, label):
        key = round(float(q), 4)
        if key not in seen:
            r = probe(env, x, y, h, q, seed)
            r["label"] = label
            probes.append(r)
            seen[key] = r
        return seen[key]

    P(drawn, "drawn (reproduction)")
    if floor is not None:
        P(floor + 0.005, "lower edge: floor + 5 mm")
    top = P(0.25, "upper: 0.25 m")
    if top["passed"]:
        upper, fail_above = 0.25, None
        rec["upper_limit"] = "range limit 0.25 m"
    else:
        lo, hi = float(drawn), 0.25
        fail_above = top
        for _ in range(5):
            mid = round((lo + hi) / 2, 4)
            r = P(mid, "upper: halving")
            if r["passed"]:
                lo = mid
            else:
                hi, fail_above = mid, r
        upper = lo
        rec["upper_limit"] = "halving"
    rec.update(upper_m=upper, fail_just_above=None if fail_above is None else {k: fail_above.get(k) for k in ("q", "failed_at", "reason")})
    if calc is not None:
        P(calc, "calculated height")
    rec["probes"] = probes
    rec["lower_edge_pass"] = seen.get(round(floor + 0.005, 4), {}).get("passed") if floor is not None else None
    return rec


def spot_rejected(env, cands, rec):
    elig = []
    for c in cands["candidates"]:
        if c["status"] != "rejected_full_check":
            continue
        reason = c["checks"]["full_check"].get("reason", "")
        cat = category(reason)
        if cat == "other":
            continue
        h = math.radians(c["heading_deg"])
        s = reach_score(env, c["base_x"], c["base_y"], h, c["pedestal_m"])
        elig.append({"number": c["number"], "category": cat, "reach": s, "c": c})
    rec["rejected_candidates_checked"] = [{"number": e["number"], "category": e["category"], "reach": round(e["reach"], 4)} for e in elig]
    if not elig:
        rec.update(error="no rejected candidate for home clearance, grasp IK or place window")
        return rec
    pick = max(elig, key=lambda e: e["reach"])
    c = pick["c"]
    x, y, h = c["base_x"], c["base_y"], math.radians(c["heading_deg"])
    seed = c["checks"]["full_check"]["seed"]
    floor, best, calc, _ = floor_and_best(env, x, y, h)
    r = probe(env, x, y, h, calc, seed)
    r["label"] = "calculated height"
    rec.update(number=c["number"], category=pick["category"], x=x, y=y, heading_deg=c["heading_deg"], drawn_m=c["pedestal_m"], floor_m=floor, best_m=best,
               calc_m=calc, reach=pick["reach"], probes=[r])
    return rec


def calc_all(env, cands):
    rows = []
    for c in cands["candidates"]:
        if c["status"] == "not_checked":
            continue
        h = math.radians(c["heading_deg"])
        floor, best, calc, _ = floor_and_best(env, c["base_x"], c["base_y"], h)
        rows.append({"number": c["number"], "status": c["status"], "drawn_m": c["pedestal_m"], "floor_m": floor, "best_m": best, "calc_m": calc,
                     "drawn_minus_calc_m": round(c["pedestal_m"] - calc, 4)})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True)
    ap.add_argument("--spot", required=True, choices=["winner", "rejected"])
    ap.add_argument("--folder", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--layouts", default=str(PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{LAYOUT30_CFG['seed']}.json"))
    args = ap.parse_args()
    t0 = time.time()
    cfg = copy.deepcopy(TASK_CFG)
    if args.layout != "default":                                  # "default": the scene's own positions (a test on the default-layout search)
        lay = json.loads(Path(args.layouts).read_text())["layouts"][int(args.layout)]
        cfg["beaker_xy"] = (float(lay["beaker_xy"][0]), float(lay["beaker_xy"][1]))
        cfg["hotplate_xy"] = (float(lay["hotplate_xy"][0]), float(lay["hotplate_xy"][1]))
    cands = load_candidates(args.folder)
    env = make_env(cfg)
    import subprocess
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True, text=True).stdout.strip()
    rec = {"layout": args.layout, "spot": args.spot, "code_commit": commit, "sampler_seed": cands.get("sampler_seed"), "started": time.strftime("%Y-%m-%d %H:%M:%S"),
           "setup_s": round(time.time() - t0, 1)}
    if args.spot == "winner":
        rec = spot_winner(env, cands, rec)
        rec["calc_all_candidates"] = calc_all(env, cands)
    else:
        rec = spot_rejected(env, cands, rec)
    rec["probe_wall_s"] = round(time.time() - t0 - rec["setup_s"], 1)
    tmp = Path(args.out + ".tmp")
    tmp.write_text(json.dumps(rec, indent=1, default=float))
    os.replace(tmp, args.out)
    print(f"spot {args.spot} layout {args.layout}: calc {rec.get('calc_m')} probes {len(rec.get('probes', []))} error {rec.get('error')}", flush=True)


if __name__ == "__main__":
    main()
