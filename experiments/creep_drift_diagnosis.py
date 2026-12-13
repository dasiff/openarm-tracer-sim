"""Creep-in drift diagnosis (navigation, creep-drift item; David's brief of 2026-12-12). ORACLE: logs and analysis only.

    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh data/logs/creep_drift/seed<S>_run.log \
        python experiments/creep_drift_diagnosis.py --seed <S> [--tag TAG]

The run is the normal pipeline of experiments/pipeline_pick_place_run.py for one seed (same stance search, same localizer seed, same episode), and it
stops at the first control tick after CREEP_IN (the staging's last phase before DONE). Nothing in src/ or the config is changed: the logs are wrapped
in at run time (ParticleLocalizer methods, the localizer runtime's truth, one passive source that reads the policy phase).

Questions the logs answer (the report's three tests):
  (i)   the lidar sees only the bench legs and the bench top near the bench: the scan-only score is scored on a grid around the truth; the score
        drop per 1 cm toward the bench and along it is logged per update (sharpness), and the scan-only best pose is logged against the truth.
  (ii)  a heading error makes the creep crooked: the true heading error at the creep start against the lateral drift from the creep's start line.
  (iii) the filter trusts odometry over the scan in slow short moves: the posterior shift at each update against the scan-only pull, and the
        scores of the prior, the posterior and the truth on the same scan.

Bench frame: toward = along the chosen stance's heading (the creep direction, toward the bench face); along = 90 degrees left of it.
Goal = the chosen stance (as in pipeline_pick_place_run.py); the stance is the staging pose the creep drives to.

Writes under data/logs/creep_drift/ (git-ignored), through temporary names:
  seed<S>_<tag>_ticks.csv     one row per control tick in CREEP_IN (truth, the reported pose, errors in the bench frame, heading, lateral drift,
                              odometry-only dead reckoning from the creep start)
  seed<S>_<tag>_updates.csv   one row per filter update in CREEP_IN (usable beams, effective particles, beam classes, prior and posterior against
                              the truth at the scan, the scan-only best pose, score ratios and sharpness)
  seed<S>_<tag>_summary.json  the per-seed numbers for the report, and the run's settings
The run folder (episode files and the stance search) is data/logs/creep_drift/seed<S>_<tag>/.
"""

import argparse
import csv
import json
import math
import os
import sys
import time
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from src import base_pose_source, episode_runner, oracle  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.lidar import RANGE  # noqa: E402
from src.localization_map import fixed_geoms  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.odometry import wrap_angle  # noqa: E402
from src.stance_select import StanceSelectionError  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

CATS = ("bench_leg", "bench_top_frame", "mapped_other", "loose", "unmapped")
GRID_HALF_M = 0.10      # m: the scan-only grid is this far either side of the true position (x and y)
GRID_STEP_M = 0.005     # m: grid spacing (41 x 41 poses)
SHARP_STEP_M = 0.01     # m: the sharpness step (score drop for 1 cm toward and along the bench)

CTX = {"model": None, "data": None, "in_creep": False, "scan": None, "corr": None, "updates": [], "runtime": None,
       "cat": None, "d": None, "perp": None, "bt": (0.0, -1.0), "ba": (1.0, 0.0), "t0": None, "t_last": None, "t1": None, "phases_seen": []}


class CreepWindowDone(Exception):
    """Raised by the passive source at the first tick after CREEP_IN: ends the run (the diagnosis needs nothing after it)."""


def frame(vx, vy):
    """A world vector in the BENCH frame: (toward the bench, along the bench), metres. The bench is centred on the origin with its long
    faces at y = +-0.8 m (task_config's world frame), and the robot stands on the +y face: toward the bench is -y, along the bench is +x.
    The bench normal is fixed by the bench, not by the stance heading (the seed 3 stance faces yaw -159 deg)."""
    b, a = CTX["bt"], CTX["ba"]
    return float(vx * b[0] + vy * b[1]), float(vx * a[0] + vy * a[1])


def creep_frame(vx, vy):
    """A world vector in the CREEP frame: (along the creep heading, lateral to it: the perp is 90 degrees left), metres."""
    d, p = CTX["d"], CTX["perp"]
    return float(vx * d[0] + vy * d[1]), float(vx * p[0] + vy * p[1])


def geom_categories(model, fixed):
    """One class per geom for the beam counts: bench legs, bench top and frame rails, other mapped fixed geoms, loose furniture, unmapped."""
    loose = oracle.loose_furniture_geom_mask(model)
    fixed = set(int(g) for g in fixed)
    out = []
    for g in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if loose[g]:
            out.append("loose")
        elif name.startswith("bench_leg"):
            out.append("bench_leg")
        elif name.startswith("bench_"):
            out.append("bench_top_frame")
        elif g in fixed:
            out.append("mapped_other")
        else:
            out.append("unmapped")
    return out


def install_hooks():
    """Wraps the filter's scan, correction and update, and the runtime's maker, for the logs. Behaviour is unchanged."""
    orig_add_scan = ParticleLocalizer.add_scan
    orig_correct = ParticleLocalizer._correct_with_sigma
    orig_maybe = ParticleLocalizer.maybe_update

    def add_scan(self, scan):
        orig_add_scan(self, scan)
        CTX["scan"] = None
        if not CTX["in_creep"]:
            return
        idx = self.beam_index
        ok = self.scan_states[idx] == RANGE
        hit = np.asarray(scan.hit_geom)[idx][ok]
        cats = Counter(CTX["cat"][int(g)] if int(g) >= 0 else "unmapped" for g in hit)
        CTX["scan"] = {"truth": oracle.base_pose(CTX["model"], CTX["data"]), "usable": int(ok.sum()),
                       "cats": {c: int(cats.get(c, 0)) for c in CATS}, "ranges": self.scan_ranges[idx][ok], "angles": self.beam_angles[idx][ok]}

    def correct(self, sigma):
        scan = CTX["scan"] if CTX["in_creep"] else None
        if scan is None or scan["usable"] == 0:
            return orig_correct(self, sigma)
        prior = self.estimate()                     # particles at the scan's pose (after the motion up to the scan)
        used = orig_correct(self, sigma)
        CTX["corr"] = {"prior": prior, "post": self.estimate(), "used": used}
        return used

    def maybe_update(self):
        CTX["corr"] = None
        rec = orig_maybe(self)
        if rec is not None and CTX["in_creep"] and CTX["scan"] is not None:
            CTX["updates"].append(scan_row(self, rec))
        return rec

    def scan_row(self, rec):
        """One update's numbers: beams, particles, the prior and posterior against the truth at the scan, the scan-only grid, the sharpness."""
        sc = CTX["scan"]
        tx, ty, th = sc["truth"]
        row = {"t": float(rec.time), "travelled_m": rec.travelled_m, "trans_m": rec.trans_m, "scan_age_s": rec.scan_age_s,
               "usable": int(rec.usable_beams), "eff": float(rec.effective_particles), "resampled": int(rec.resampled),
               "trigger": "moved" if rec.travelled_m >= float(self.specs["update_after_moved_m"]) else
               ("turned" if rec.turned_rad >= math.radians(float(self.specs["update_after_turned_deg"])) else "stop"),
               "truth_x": tx, "truth_y": ty, "truth_h_deg": math.degrees(th)}
        row.update({f"beams_{c}": sc["cats"][c] for c in CATS})
        corr = CTX["corr"]
        nan = float("nan")
        if corr is None:
            row.update({k: nan for k in ("prior_toward_mm", "prior_along_mm", "post_toward_mm", "post_along_mm", "shift_toward_mm",
                                         "shift_along_mm", "best_toward_mm", "best_along_mm", "best_at_edge", "pull_toward_mm", "pull_along_mm",
                                         "score_prior_over_true", "score_post_over_true", "sharp_toward_drop", "sharp_along_drop")})
            return row
        sigma = float(self.specs["hit_sd_m"])
        ranges, angles = sc["ranges"], sc["angles"]

        def score(x, y, h):
            return float(self.pose_scores(np.array([x]), np.array([y]), np.array([h]), ranges, angles, sigma)[0])

        prior, post = corr["prior"], corr["post"]
        s_true = score(tx, ty, th)
        grid = np.arange(-GRID_HALF_M, GRID_HALF_M + 1e-9, GRID_STEP_M)
        gx, gy = np.meshgrid(tx + grid, ty + grid)
        gs = self.pose_scores(gx.ravel(), gy.ravel(), np.full(gx.size, th), ranges, angles, sigma)
        k = int(np.argmax(gs))
        best_t, best_a = frame(gx.ravel()[k] - tx, gy.ravel()[k] - ty)
        edge = abs(gx.ravel()[k] - tx) >= GRID_HALF_M - 1e-9 or abs(gy.ravel()[k] - ty) >= GRID_HALF_M - 1e-9
        pr_t, pr_a = frame(prior["x_m"] - tx, prior["y_m"] - ty)
        po_t, po_a = frame(post["x_m"] - tx, post["y_m"] - ty)
        pull_t, pull_a = frame(gx.ravel()[k] - prior["x_m"], gy.ravel()[k] - prior["y_m"])
        b, a = CTX["bt"], CTX["ba"]
        sh_t = score(tx + SHARP_STEP_M * b[0], ty + SHARP_STEP_M * b[1], th) / s_true
        sh_a = score(tx + SHARP_STEP_M * a[0], ty + SHARP_STEP_M * a[1], th) / s_true
        row.update({"prior_toward_mm": 1000 * pr_t, "prior_along_mm": 1000 * pr_a, "post_toward_mm": 1000 * po_t, "post_along_mm": 1000 * po_a,
                    "shift_toward_mm": 1000 * (po_t - pr_t), "shift_along_mm": 1000 * (po_a - pr_a),
                    "best_toward_mm": 1000 * best_t, "best_along_mm": 1000 * best_a, "best_at_edge": int(edge),
                    "pull_toward_mm": 1000 * pull_t, "pull_along_mm": 1000 * pull_a,
                    "score_prior_over_true": score(prior["x_m"], prior["y_m"], prior["heading_rad"]) / s_true,
                    "score_post_over_true": score(post["x_m"], post["y_m"], post["heading_rad"]) / s_true,
                    "sharp_toward_drop": 1.0 - sh_t, "sharp_along_drop": 1.0 - sh_a})
        return row

    ParticleLocalizer.add_scan = add_scan
    ParticleLocalizer._correct_with_sigma = correct
    ParticleLocalizer.maybe_update = maybe_update


def make_extra(model, data):
    """The passive source: the policy phase each tick (CREEP_IN window), and the end of the run after CREEP_IN."""
    def step(obs):
        t = float(obs["time"])
        # the orchestrator's status phase is text, e.g. "1/3 NAV: CREEP_IN [running]" (src/orchestrator.py phase_text)
        text = str((obs.get("policy") or {}).get("phase"))
        if len(CTX["phases_seen"]) < 40 and text not in CTX["phases_seen"]:
            CTX["phases_seen"].append(text)
        CTX["in_creep"] = "CREEP_IN" in text
        if CTX["in_creep"]:
            if CTX["t0"] is None:
                CTX["t0"] = t
            CTX["t_last"] = t
        elif CTX["t0"] is not None and CTX["t1"] is None:
            CTX["t1"] = t
            raise CreepWindowDone()
    return {"creep log": {"name": "creep log", "step": step}}


def write_csv(path, rows, columns):
    """Writes the rows through a temporary name (an interrupted write leaves the old file intact)."""
    tmp = str(path) + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(columns)
        for r in rows:
            w.writerow([r[c] for c in columns])
    os.replace(tmp, path)


def tick_rows(runtime, goal, g_yaw):
    """One row per control tick in the CREEP_IN window (runtime rows with truth, the reported pose), plus the odometry-only dead reckoning."""
    rows_all = [r for r in runtime.rows if CTX["t0"] - 1e-9 <= r["t"] <= CTX["t_last"] + 1e-9]
    if not rows_all:
        return []
    gx, gy = goal
    x0, y0, h0 = rows_all[0]["tx"], rows_all[0]["ty"], rows_all[0]["th"]
    ox, oy, oh = x0, y0, h0
    out = []
    for r in rows_all:
        ox += r["odo_forward_m"] * math.cos(oh + 0.5 * r["odo_turn_rad"])
        oy += r["odo_forward_m"] * math.sin(oh + 0.5 * r["odo_turn_rad"])
        oh = wrap_angle(oh + r["odo_turn_rad"])
        tx, ty, th = r["tx"], r["ty"], r["th"]
        et, ea = frame(tx - gx, ty - gy)
        est_t, est_a = frame(r["x"] - gx, r["y"] - gy)
        ot, oa = frame(ox - gx, oy - gy)
        ct, cl = creep_frame(tx - x0, ty - y0)          # travelled along the creep heading, and lateral to it, since the creep start
        gt, gl = creep_frame(tx - gx, ty - gy)          # the true position against the goal line (through the goal, along the creep heading)
        egl = creep_frame(r["x"] - gx, r["y"] - gy)[1]  # the estimate against the same line
        out.append({"t": r["t"], "phase": r["phase"], "true_x": tx, "true_y": ty, "true_h_deg": math.degrees(th),
                    "est_x": r["x"], "est_y": r["y"], "est_h_deg": math.degrees(r["h"]), "sd_xy_mm": 1000 * r["sd_xy_m"],
                    "sd_h_deg": math.degrees(r["sd_heading_rad"]),
                    "true_toward_mm": 1000 * et, "true_along_mm": 1000 * ea, "true_to_goal_mm": 1000 * math.hypot(tx - gx, ty - gy),
                    "est_toward_mm": 1000 * est_t, "est_along_mm": 1000 * est_a, "est_to_goal_mm": 1000 * math.hypot(r["x"] - gx, r["y"] - gy),
                    "est_minus_true_mm": 1000 * r["err_xy_m"], "est_minus_true_heading_deg": r["err_heading_deg"],
                    "heading_err_true_deg": math.degrees(wrap_angle(th - g_yaw)), "heading_err_est_deg": math.degrees(wrap_angle(r["h"] - g_yaw)),
                    "creep_travel_mm": 1000 * ct, "creep_lateral_from_start_mm": 1000 * cl,
                    "true_goal_line_lateral_mm": 1000 * gl, "true_goal_line_along_mm": 1000 * gt, "est_goal_line_lateral_mm": 1000 * egl,
                    "odo_only_toward_mm": 1000 * ot, "odo_only_along_mm": 1000 * oa,
                    "scanned": int(r["scanned"]), "held": int(r["held"])})
    return out


def summarize(tick, upd, g_yaw):
    """The per-seed numbers for the report (see the module docstring)."""
    s = {}
    if not tick:
        return {"error": "no creep ticks"}
    first, last = tick[0], tick[-1]
    s["creep_t0_s"], s["creep_t1_s"] = first["t"], last["t"]
    s["creep_duration_s"] = last["t"] - first["t"]
    s["start_true_to_goal_mm"], s["start_true_toward_mm"], s["start_true_along_mm"] = first["true_to_goal_mm"], first["true_toward_mm"], first["true_along_mm"]
    s["start_est_to_goal_mm"] = first["est_to_goal_mm"]
    s["start_heading_err_deg"] = first["heading_err_true_deg"]
    s["start_heading_err_est_deg"] = first["heading_err_est_deg"]
    s["end_true_to_goal_mm"], s["end_true_toward_mm"], s["end_true_along_mm"] = last["true_to_goal_mm"], last["true_toward_mm"], last["true_along_mm"]
    s["end_est_to_goal_mm"], s["end_est_toward_mm"], s["end_est_along_mm"] = last["est_to_goal_mm"], last["est_toward_mm"], last["est_along_mm"]
    s["end_filter_err_mm"] = last["est_minus_true_mm"]
    s["growth_toward_mm"] = last["true_toward_mm"] - first["true_toward_mm"]
    s["growth_along_mm"] = last["true_along_mm"] - first["true_along_mm"]
    s["end_heading_err_deg"] = last["heading_err_true_deg"]
    s["creep_travel_mm"] = last["creep_travel_mm"]
    s["goal_line_lateral_start_mm"] = first["true_goal_line_lateral_mm"]     # the true offset from the goal line at the creep start (the brief's 9.4 mm)
    s["goal_line_lateral_end_mm"] = last["true_goal_line_lateral_mm"]
    s["lateral_drift_mm"] = last["creep_lateral_from_start_mm"]              # the lateral change over the creep (the crooked-creep test)
    s["lateral_pred_from_start_heading_mm"] = last["creep_travel_mm"] * math.sin(math.radians(first["heading_err_true_deg"]))
    s["end_odo_only_to_goal_mm"] = math.hypot(last["odo_only_toward_mm"], last["odo_only_along_mm"])
    s["end_odo_only_toward_mm"], s["end_odo_only_along_mm"] = last["odo_only_toward_mm"], last["odo_only_along_mm"]
    s["worst_filter_err_mm"] = max(r["est_minus_true_mm"] for r in tick)
    s["worst_true_to_goal_mm"] = max(r["true_to_goal_mm"] for r in tick)
    s["updates"] = len(upd)
    s["updates_by_trigger"] = dict(Counter(u["trigger"] for u in upd))
    if upd:
        usable = np.array([u["usable"] for u in upd], float)
        eff = np.array([u["eff"] for u in upd], float)
        s["usable_median"], s["usable_min"], s["usable_max"] = float(np.median(usable)), int(usable.min()), int(usable.max())
        s["eff_median"], s["eff_min"] = float(np.median(eff)), float(eff.min())
        s["resamples"] = int(sum(u["resampled"] for u in upd))
        tot = max(sum(u["usable"] for u in upd), 1)
        for c in CATS:
            s[f"beam_share_{c}"] = sum(u[f"beams_{c}"] for u in upd) / tot
        s["beam_share_mapped"] = s["beam_share_bench_leg"] + s["beam_share_bench_top_frame"] + s["beam_share_mapped_other"]
        s["beam_share_bench_any"] = s["beam_share_bench_leg"] + s["beam_share_bench_top_frame"]
        ok = [u for u in upd if u["usable"] > 0 and not math.isnan(u["best_toward_mm"])]
        if ok:
            s["scan_best_toward_median_mm"] = float(np.median([abs(u["best_toward_mm"]) for u in ok]))
            s["scan_best_along_median_mm"] = float(np.median([abs(u["best_along_mm"]) for u in ok]))
            s["scan_best_at_edge"] = int(sum(u["best_at_edge"] for u in ok))
            s["sharp_toward_drop_median"] = float(np.median([u["sharp_toward_drop"] for u in ok]))
            s["sharp_along_drop_median"] = float(np.median([u["sharp_along_drop"] for u in ok]))
            s["prior_toward_mm_median_abs"] = float(np.median([abs(u["prior_toward_mm"]) for u in ok]))
            s["prior_along_mm_median_abs"] = float(np.median([abs(u["prior_along_mm"]) for u in ok]))
            s["post_toward_mm_median_abs"] = float(np.median([abs(u["post_toward_mm"]) for u in ok]))
            s["post_along_mm_median_abs"] = float(np.median([abs(u["post_along_mm"]) for u in ok]))
            s["score_post_over_true_median"] = float(np.median([u["score_post_over_true"] for u in ok]))
            s["score_prior_over_true_median"] = float(np.median([u["score_prior_over_true"] for u in ok]))
            # (iii): how much of the scan's pull (best minus prior) the filter's shift (posterior minus prior) took
            num = sum(u["shift_toward_mm"] * u["pull_toward_mm"] + u["shift_along_mm"] * u["pull_along_mm"] for u in ok)
            den = sum(u["pull_toward_mm"] ** 2 + u["pull_along_mm"] ** 2 for u in ok)
            s["shift_over_pull_ratio"] = float(num / den) if den > 0 else float("nan")
            s["pull_abs_sum_mm"] = float(sum(math.hypot(u["pull_toward_mm"], u["pull_along_mm"]) for u in ok))
            s["shift_abs_sum_mm"] = float(sum(math.hypot(u["shift_toward_mm"], u["shift_along_mm"]) for u in ok))
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True, help="the run's seed (as pipeline_pick_place_run.py)")
    ap.add_argument("--tag", default=time.strftime("%Y%m%d_%H%M%S"), help="tag for the output file names (default: a timestamp)")
    ap.add_argument("--out-dir", default=str(PROJECT_ROOT / "data" / "logs" / "creep_drift"))
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"seed{args.seed}_{args.tag}"
    run_dir = out_dir / stem
    run_dir.mkdir(parents=True, exist_ok=True)

    install_hooks()
    orig_make = episode_runner.make_localizer_runtime

    def make_with_truth(model, data, seed=None, level=None, maps=None, truth=None):
        """The same runtime as the episode builds, with the oracle's truth for the log."""
        rt = orig_make(model, data, seed=seed, level=level, maps=maps, truth=lambda: oracle.base_pose(model, data)[:3])
        CTX["runtime"] = rt
        return rt

    episode_runner.make_localizer_runtime = make_with_truth

    sim = load_task(cameras=True)
    CTX["model"], CTX["data"] = sim.model, sim.data
    CTX["cat"] = geom_categories(sim.model, fixed_geoms(sim.model))
    try:
        task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=run_dir / "search", stance_seed=args.seed)
    except StanceSelectionError as e:
        print(f"FAIL  no stance: {e}", flush=True)
        return 1
    task["localizer_seed"] = args.seed
    chosen = (task.get("stance_selection") or {}).get("chosen")
    gx, gy = chosen["xy"] if chosen else TASK_CFG["staging_xy"]
    gyaw = chosen["yaw"] if chosen else TASK_CFG["staging_yaw"]
    CTX["d"] = (math.cos(gyaw), math.sin(gyaw))
    CTX["perp"] = (-math.sin(gyaw), math.cos(gyaw))
    stopped_by = "episode end"
    t_start = time.time()
    try:
        # the control loop prints the CreepWindowDone traceback and ends the loop (control_loop: an exception ends the loop), so the
        # run returns normally; the stop is read from CTX["t1"], not from the exception
        run_episode(task, sim.model, sim.data, out_dir=run_dir, extra_sources=make_extra, stop_after_handoff_s=None)
    except CreepWindowDone:
        pass
    finally:
        episode_runner.make_localizer_runtime = orig_make
    if CTX["t1"] is not None:
        stopped_by = "end of CREEP_IN"

    runtime = CTX["runtime"]
    if runtime is None or CTX["t0"] is None:
        summary = {"seed": args.seed, "tag": args.tag, "error": "no CREEP_IN phase in this run", "stopped_by": stopped_by,
                   "phases_seen": CTX["phases_seen"]}
        (out_dir / f"{stem}_summary.json").write_text(json.dumps(summary, indent=1, default=str))
        print(f"FAIL  no CREEP_IN phase (seed {args.seed}); stopped by {stopped_by}", flush=True)
        return 1

    tick = tick_rows(runtime, (gx, gy), gyaw)
    upd = CTX["updates"]
    tick_cols = list(tick[0].keys())
    write_csv(out_dir / f"{stem}_ticks.csv", tick, tick_cols)
    if upd:
        upd_cols = list(upd[0].keys())
        write_csv(out_dir / f"{stem}_updates.csv", upd, upd_cols)
    summary = summarize(tick, upd, gyaw)
    summary.update({"seed": args.seed, "tag": args.tag, "stopped_by": stopped_by, "wall_s": round(time.time() - t_start, 1),
                    "phases_seen": CTX["phases_seen"],
                    "goal_xy": [float(gx), float(gy)], "goal_yaw_deg": math.degrees(gyaw),
                    "stance_chosen": chosen, "runtime_events": [(round(t, 2), name) for t, name, _ in runtime.events],
                    "filter_seed": runtime.so.loc.seed if getattr(runtime, "so", None) is not None else None})
    tmp = out_dir / f"{stem}_summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=1, default=str))
    os.replace(tmp, out_dir / f"{stem}_summary.json")
    print(json.dumps({k: summary.get(k) for k in ("seed", "creep_duration_s", "start_true_to_goal_mm", "end_true_to_goal_mm",
                                                   "growth_toward_mm", "growth_along_mm", "start_heading_err_deg", "lateral_drift_mm", "goal_line_lateral_start_mm",
                                                   "updates", "usable_median", "beam_share_mapped", "shift_over_pull_ratio")}, default=str), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
