"""DRIVE bias build-up (creep-drift follow-up, task F5; brief of 2026-12-13). ORACLE: logs and analysis only.

    SIM_MAX_JOBS=2 CAP_GB=6 bash experiments/run_capped.sh data/logs/drive_bias/seed<S>_run.log \
        python experiments/drive_bias_buildup.py --seed <S> [--tag TAG]

The run is the normal pipeline of experiments/pipeline_pick_place_run.py for one seed (same as experiments/creep_drift_diagnosis.py, whose hooks
are reused: the scan categories, the scan-only grid and the sharpness). The window is DRIVE instead of CREEP_IN: it starts at the first DRIVE tick
and the run stops at the first CREEP_IN tick. Nothing in src/ or the config is changed.

Questions the logs answer:
  - where in DRIVE the filter's error (estimate minus truth) grows, split into the goal frame (lateral and along the chosen stance heading, which
    is the creep-frame lateral of the creep report) and the bench frame (toward the bench, along it);
  - which DRIVE segment adds it: the segments are runs of the motion label (turn, straight, drive+turn, stop) from the odometry of the runtime rows;
  - for each filter update: the speed, the turn rate, the beams per class and per mapped feature (geom name), the prior and posterior errors, and the
    correction the scan applied (posterior minus prior);
  - per segment: the error change split into the scan corrections (sum of the updates' shifts) and the rest (motion: the odometry the filter
    trusted, against the true motion).

Motion labels (PROVISIONAL, chosen here, not from the source): speed from the odometry of the runtime rows over +-0.25 s; a turn when the yaw rate
is above TURN_RATE_RAD_S; a move when the speed is above MOVE_SPEED_M_S; runs shorter than MIN_RUN_S are merged into the run before them.

Writes under data/logs/drive_bias/ (git-ignored), through temporary names:
  seed<S>_<tag>_ticks.csv      one row per control tick in DRIVE (truth, estimate, errors, speed, turn rate, segment label)
  seed<S>_<tag>_updates.csv    one row per filter update in DRIVE (prior and posterior errors at the scan pose, scan shift, beams, features, motion at the update; est_x/est_y is the reported estimate after the update)
  seed<S>_<tag>_segments.csv   one row per segment (motion run): error at its start and end, scan and motion parts of the change, features
  seed<S>_<tag>_summary.json   the per-seed numbers and settings
The run folder (episode files and the stance search) is data/logs/drive_bias/seed<S>_<tag>/.
"""

import argparse
import json
import math
import os
import re
import sys
import time
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import creep_drift_diagnosis as cdd  # noqa: E402  (also puts the project root on sys.path and sets MUJOCO_GL)

from src import episode_runner, oracle  # noqa: E402
from src.episode_runner import run_episode  # noqa: E402
from src.lidar import RANGE  # noqa: E402
from src.localization_map import fixed_geoms  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.mpvi_pipeline import make_pipeline_task  # noqa: E402
from src.odometry import wrap_angle  # noqa: E402
from src.stance_select import StanceSelectionError  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402

TURN_RATE_RAD_S = 0.05   # rad/s: a yaw rate above this is a turn (PROVISIONAL, chosen here; the DRIVE turns run at 0.3 to 0.4 rad/s)
MOVE_SPEED_M_S = 0.03    # m/s: a speed above this is a move (PROVISIONAL, chosen here; the DRIVE straight runs at about 0.3 m/s)
MIN_RUN_S = 0.3          # s: a motion run shorter than this is merged into the run before it (PROVISIONAL, chosen here)
MOTION_HALF_S = 0.25     # s: the speed and yaw rate at a tick are averaged over +-this window (PROVISIONAL, chosen here)

CTX2 = {"t0": None, "t_last": None, "t1": None, "goal": None, "gyaw": None}
FEAT_BY_T = {}           # update time -> Counter of geom names hit by the usable beams


class DriveWindowDone(Exception):
    """Raised by the passive source at the first CREEP_IN tick (the run needs nothing after DRIVE)."""


PHASE_RE = re.compile(r"\b(DRIVE|CREEP_IN)\b")


def geom_name(model, g):
    """The geom's name, or a placeholder for a beam that hit nothing (-1) or an unnamed geom."""
    if g < 0:
        return "no_hit"
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(g)) or f"geom{int(g)}"


def install_name_hooks():
    """Adds the geom names of the usable beams to the scan record, and the estimate after each update to the update record.
    It wraps the creep diagnosis' hooks (cdd.install_hooks must run first). Behaviour is unchanged."""
    prev_add = ParticleLocalizer.add_scan
    prev_maybe = ParticleLocalizer.maybe_update

    def add_scan(self, scan):
        prev_add(self, scan)
        if cdd.CTX["in_creep"] and cdd.CTX["scan"] is not None:
            idx = self.beam_index
            ok = self.scan_states[idx] == RANGE
            hit = np.asarray(scan.hit_geom)[idx][ok]
            cdd.CTX["scan"]["names"] = Counter(geom_name(cdd.CTX["model"], g) for g in hit)

    def maybe_update(self):
        rec = prev_maybe(self)
        rows = cdd.CTX["updates"]
        if rec is None or not cdd.CTX["in_creep"] or not rows or abs(rows[-1]["t"] - float(rec.time)) > 1e-12:
            return rec
        row = rows[-1]
        tx, ty = row["truth_x"], row["truth_y"]          # the truth at the scan (the scan's pose)
        est = self.estimate()                            # the reported estimate after the motion from the scan to now
        row.update({"est_x": est["x_m"], "est_y": est["y_m"], "est_h_deg": math.degrees(est["heading_rad"])})
        corr = cdd.CTX["corr"]
        # the prior and posterior are both at the scan's pose (the correction's own estimates), so they compare with the scan truth. The reported
        # estimate is after the motion from the scan to now (the filter's later predict step), so it is NOT compared with the scan truth.
        if corr is not None:
            po = corr["post"]
            pr = corr["prior"]
            post = cdd.creep_frame(po["x_m"] - tx, po["y_m"] - ty)
            pri = cdd.creep_frame(pr["x_m"] - tx, pr["y_m"] - ty)
            row.update({"prior_err_goal_lat_mm": 1000 * pri[1], "prior_err_goal_along_mm": 1000 * pri[0],
                        "post_err_goal_lat_mm": 1000 * post[1], "post_err_goal_along_mm": 1000 * post[0],
                        "scan_shift_goal_lat_mm": 1000 * (post[1] - pri[1])})
        else:
            row.update({"prior_err_goal_lat_mm": float("nan"), "prior_err_goal_along_mm": float("nan"),
                        "post_err_goal_lat_mm": float("nan"), "post_err_goal_along_mm": float("nan"),
                        "scan_shift_goal_lat_mm": float("nan")})
        FEAT_BY_T[row["t"]] = cdd.CTX["scan"].get("names", Counter()) if cdd.CTX["scan"] else Counter()
        return rec

    ParticleLocalizer.add_scan = add_scan
    ParticleLocalizer.maybe_update = maybe_update


def make_extra(model, data):
    """The passive source: the policy phase each tick. DRIVE is the window; the first CREEP_IN tick ends the run."""
    def step(obs):
        t = float(obs["time"])
        text = str((obs.get("policy") or {}).get("phase"))
        if len(cdd.CTX["phases_seen"]) < 40 and text not in cdd.CTX["phases_seen"]:
            cdd.CTX["phases_seen"].append(text)
        m = PHASE_RE.search(text)
        name = m.group(1) if m else None
        if name == "CREEP_IN":
            cdd.CTX["in_creep"] = False
            if CTX2["t0"] is not None and CTX2["t1"] is None:
                CTX2["t1"] = t
                raise DriveWindowDone()
            return
        cdd.CTX["in_creep"] = name == "DRIVE"
        if name == "DRIVE":
            if CTX2["t0"] is None:
                CTX2["t0"] = t
            CTX2["t_last"] = t
    return {"drive log": {"name": "drive log", "step": step}}


def motion_at(T, TX, TY, TH, t):
    """Speed (m/s) and yaw rate (rad/s) at time t, from the TRUE pose (oracle) over the +-MOTION_HALF_S window: the displacement and the heading
    change between the window's ends over its length. (The odometry was not used: its forward reading has spikes inside turns.)"""
    lo = int(np.searchsorted(T, t - MOTION_HALF_S, side="left"))
    hi = int(np.searchsorted(T, t + MOTION_HALF_S, side="right")) - 1
    if hi - lo < 2:
        return 0.0, 0.0
    dur = float(T[hi] - T[lo])
    if dur <= 0:
        return 0.0, 0.0
    speed = math.hypot(TX[hi] - TX[lo], TY[hi] - TY[lo]) / dur
    return float(speed), float(wrap_angle(TH[hi] - TH[lo]) / dur)


def label_of(speed, w):
    turning = abs(w) > TURN_RATE_RAD_S
    moving = speed > MOVE_SPEED_M_S
    return {(True, True): "drive+turn", (True, False): "turn", (False, True): "straight", (False, False): "stop"}[(turning, moving)]


def runs_of(labels, times):
    """Contiguous runs of the tick labels as [label, first tick, last tick]; short runs merge into the run before them."""
    runs = []
    for i, lab in enumerate(labels):
        if runs and runs[-1]["label"] == lab:
            runs[-1]["b"] = i
        else:
            runs.append({"label": lab, "a": i, "b": i})
    changed = True
    while changed and len(runs) > 1:
        changed = False
        for k, r in enumerate(runs):
            if times[r["b"]] - times[r["a"]] < MIN_RUN_S:
                if k > 0:
                    runs[k - 1]["b"] = r["b"]
                    del runs[k]
                else:
                    runs[k + 1]["a"] = r["a"]
                    del runs[k]
                changed = True
                break
        j = 1
        while j < len(runs):
            if runs[j]["label"] == runs[j - 1]["label"]:
                runs[j - 1]["b"] = runs[j]["b"]
                del runs[j]
            else:
                j += 1
    return runs


def write_rows(path, rows, columns):
    """Writes through a temporary name (an interrupted write leaves the old file intact)."""
    tmp = str(path) + ".tmp"
    with open(tmp, "w", newline="") as f:
        f.write(",".join(columns) + "\n")
        for r in rows:
            vals = []
            for c in columns:
                v = r.get(c, "")
                vals.append(f"{v:.6g}" if isinstance(v, float) else str(v))
            f.write(",".join(vals) + "\n")
    os.replace(tmp, path)


def analyse(runtime, goal, out_stem_dir, stem):
    """Builds the tick, update and segment tables for the DRIVE window. Returns (ticks, updates, segments, summary_part)."""
    gx, gy = goal
    rows = list(runtime.rows)
    T = np.array([r["t"] for r in rows], float)
    TX = np.array([r["tx"] for r in rows], float)
    TY = np.array([r["ty"] for r in rows], float)
    TH = np.array([r["th"] for r in rows], float)
    win = [r for r in rows if CTX2["t0"] - 1e-9 <= r["t"] <= CTX2["t_last"] + 1e-9]
    ticks = []
    for r in win:
        tx, ty, th = r["tx"], r["ty"], r["th"]
        ex, ey = r["x"] - tx, r["y"] - ty
        e_along, e_lat = cdd.creep_frame(ex, ey)     # creep_frame returns (along the heading, lateral to it)
        e_tow, e_alo = cdd.frame(ex, ey)             # frame returns (toward the bench, along the bench)
        spd, w = motion_at(T, TX, TY, TH, r["t"])
        g_along, g_lat = cdd.creep_frame(tx - gx, ty - gy)
        ticks.append({"t": r["t"], "phase": r["phase"], "label": label_of(spd, w), "speed_m_s": spd, "turn_rate_deg_s": math.degrees(w),
                      "true_x": tx, "true_y": ty, "true_h_deg": math.degrees(th), "est_x": r["x"], "est_y": r["y"],
                      "est_h_deg": math.degrees(r["h"]), "sd_xy_mm": 1000 * r["sd_xy_m"],
                      "err_goal_lat_mm": 1000 * e_lat, "err_goal_along_mm": 1000 * e_along,
                      "err_bench_toward_mm": 1000 * e_tow, "err_bench_along_mm": 1000 * e_alo,
                      "true_goal_lat_mm": 1000 * g_lat, "true_goal_along_mm": 1000 * g_along,
                      "true_to_goal_mm": 1000 * math.hypot(tx - gx, ty - gy), "est_to_goal_mm": 1000 * math.hypot(r["x"] - gx, r["y"] - gy),
                      "heading_err_true_deg": math.degrees(wrap_angle(th - cdd.CTX["gyaw"])) if "gyaw" in cdd.CTX else float("nan"),
                      "scanned": int(r["scanned"]), "held": int(r["held"])})
    tick_t = np.array([k["t"] for k in ticks], float)
    labels = [k["label"] for k in ticks]
    runs = runs_of(labels, tick_t) if ticks else []
    for ri, run in enumerate(runs):
        for i in range(run["a"], run["b"] + 1):
            ticks[i]["seg"] = ri
    # updates: motion at the update, segment, features
    ups = cdd.CTX["updates"]
    for u in ups:
        spd, w = motion_at(T, TX, TY, TH, u["t"])
        u["speed_m_s"] = spd
        u["turn_rate_deg_s"] = math.degrees(w)
        u["label"] = label_of(spd, w)
        i = min(max(int(np.searchsorted(tick_t, u["t"], side="right")) - 1, 0), len(ticks) - 1) if ticks else 0
        u["seg"] = ticks[i]["seg"] if ticks else -1
        names = FEAT_BY_T.get(u["t"], Counter())
        u["features_top"] = ";".join(f"{n}:{c}" for n, c in names.most_common(5))
        u["n_geom_names"] = len(names)
    # segments
    segs = []
    for ri, run in enumerate(runs):
        a, b = run["a"], run["b"]
        seg_ticks = ticks[a:b + 1]
        us = [u for u in ups if u["seg"] == ri]
        feats = Counter()
        for u in us:
            feats.update(FEAT_BY_T.get(u["t"], Counter()))
        steps = [math.hypot(ticks[i + 1]["true_x"] - ticks[i]["true_x"], ticks[i + 1]["true_y"] - ticks[i]["true_y"]) for i in range(a, b)]
        e0, e1 = seg_ticks[0]["err_goal_lat_mm"], seg_ticks[-1]["err_goal_lat_mm"]
        scan = sum(u["scan_shift_goal_lat_mm"] for u in us if not math.isnan(u["scan_shift_goal_lat_mm"]))
        seg = {"seg": ri, "label": run["label"], "t_start": seg_ticks[0]["t"], "t_end": seg_ticks[-1]["t"],
               "duration_s": seg_ticks[-1]["t"] - seg_ticks[0]["t"], "true_path_mm": 1000 * sum(steps),
               "heading_change_deg": math.degrees(wrap_angle(math.radians(seg_ticks[-1]["true_h_deg"] - seg_ticks[0]["true_h_deg"]))),
               "true_x_start": seg_ticks[0]["true_x"], "true_y_start": seg_ticks[0]["true_y"],
               "true_x_end": seg_ticks[-1]["true_x"], "true_y_end": seg_ticks[-1]["true_y"],
               "mean_speed_m_s": float(np.mean([k["speed_m_s"] for k in seg_ticks])),
               "err_goal_lat_start_mm": e0, "err_goal_lat_end_mm": e1, "err_goal_lat_change_mm": e1 - e0,
               "scan_shift_goal_lat_mm": scan, "motion_goal_lat_mm": (e1 - e0) - scan,
               "err_goal_along_change_mm": seg_ticks[-1]["err_goal_along_mm"] - seg_ticks[0]["err_goal_along_mm"],
               "true_goal_lat_change_mm": seg_ticks[-1]["true_goal_lat_mm"] - seg_ticks[0]["true_goal_lat_mm"],
               "n_updates": len(us), "usable_beams": int(sum(u["usable"] for u in us)),
               "top_features": ";".join(f"{n}:{c}" for n, c in feats.most_common(6))}
        for c in ("bench_leg", "bench_top_frame", "mapped_other", "loose", "unmapped"):
            seg[f"beams_{c}"] = int(sum(u[f"beams_{c}"] for u in us))
        segs.append(seg)
    part = {"ticks": len(ticks), "updates": len(ups), "segments": len(segs),
            "err_goal_lat_drive_start_mm": ticks[0]["err_goal_lat_mm"] if ticks else None,
            "err_goal_lat_drive_end_mm": ticks[-1]["err_goal_lat_mm"] if ticks else None,
            "err_goal_along_drive_end_mm": ticks[-1]["err_goal_along_mm"] if ticks else None,
            "err_bench_toward_drive_end_mm": ticks[-1]["err_bench_toward_mm"] if ticks else None,
            "err_bench_along_drive_end_mm": ticks[-1]["err_bench_along_mm"] if ticks else None,
            "err_xy_drive_end_mm": math.hypot(ticks[-1]["est_x"] - ticks[-1]["true_x"], ticks[-1]["est_y"] - ticks[-1]["true_y"]) * 1000 if ticks else None,
            "scan_shift_sum_goal_lat_mm": float(sum(u["scan_shift_goal_lat_mm"] for u in ups if not math.isnan(u["scan_shift_goal_lat_mm"]))),
            "true_goal_lat_drive_start_mm": ticks[0]["true_goal_lat_mm"] if ticks else None,
            "true_goal_lat_drive_end_mm": ticks[-1]["true_goal_lat_mm"] if ticks else None}
    return ticks, ups, segs, part


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, required=True, help="the run's seed (as pipeline_pick_place_run.py)")
    ap.add_argument("--tag", default=time.strftime("%Y%m%d_%H%M%S"), help="tag for the output file names")
    ap.add_argument("--out-dir", default=str(cdd.PROJECT_ROOT / "data" / "logs" / "drive_bias"))
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"seed{args.seed}_{args.tag}"
    run_dir = out_dir / stem
    run_dir.mkdir(parents=True, exist_ok=True)

    cdd.install_hooks()
    install_name_hooks()
    orig_make = episode_runner.make_localizer_runtime

    def make_with_truth(model, data, seed=None, level=None, maps=None, truth=None):
        rt = orig_make(model, data, seed=seed, level=level, maps=maps, truth=lambda: oracle.base_pose(model, data)[:3])
        cdd.CTX["runtime"] = rt
        return rt

    episode_runner.make_localizer_runtime = make_with_truth

    sim = load_task(cameras=True)
    cdd.CTX["model"], cdd.CTX["data"] = sim.model, sim.data
    cdd.CTX["cat"] = cdd.geom_categories(sim.model, fixed_geoms(sim.model))
    try:
        task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=run_dir / "search", stance_seed=args.seed)
    except StanceSelectionError as e:
        print(f"FAIL  no stance: {e}", flush=True)
        return 1
    task["localizer_seed"] = args.seed
    chosen = (task.get("stance_selection") or {}).get("chosen")
    gx, gy = chosen["xy"] if chosen else TASK_CFG["staging_xy"]
    gyaw = chosen["yaw"] if chosen else TASK_CFG["staging_yaw"]
    cdd.CTX["d"] = (math.cos(gyaw), math.sin(gyaw))
    cdd.CTX["perp"] = (-math.sin(gyaw), math.cos(gyaw))
    cdd.CTX["gyaw"] = gyaw
    CTX2["goal"], CTX2["gyaw"] = (gx, gy), gyaw
    stopped_by = "episode end"
    t_start = time.time()
    try:
        run_episode(task, sim.model, sim.data, out_dir=run_dir, extra_sources=make_extra, stop_after_handoff_s=None)
    except DriveWindowDone:
        pass
    finally:
        episode_runner.make_localizer_runtime = orig_make
    if CTX2["t1"] is not None:
        stopped_by = "first CREEP_IN tick"

    runtime = cdd.CTX["runtime"]
    if runtime is None or CTX2["t0"] is None:
        summary = {"seed": args.seed, "tag": args.tag, "error": "no DRIVE phase in this run", "stopped_by": stopped_by,
                   "phases_seen": cdd.CTX["phases_seen"]}
        (out_dir / f"{stem}_summary.json").write_text(json.dumps(summary, indent=1, default=str))
        print(f"FAIL  no DRIVE phase (seed {args.seed}); stopped by {stopped_by}", flush=True)
        return 1

    ticks, ups, segs, part = analyse(runtime, (gx, gy), out_dir, stem)
    tick_cols = ["t", "phase", "label", "seg", "speed_m_s", "turn_rate_deg_s", "true_x", "true_y", "true_h_deg", "est_x", "est_y", "est_h_deg",
                 "sd_xy_mm", "err_goal_lat_mm", "err_goal_along_mm", "err_bench_toward_mm", "err_bench_along_mm", "true_goal_lat_mm",
                 "true_goal_along_mm", "true_to_goal_mm", "est_to_goal_mm", "heading_err_true_deg", "scanned", "held"]
    upd_cols = ["t", "trigger", "label", "seg", "speed_m_s", "turn_rate_deg_s", "travelled_m", "trans_m", "scan_age_s", "usable", "eff",
                "resampled", "truth_x", "truth_y", "truth_h_deg", "est_x", "est_y", "est_h_deg",
                "prior_err_goal_lat_mm", "post_err_goal_lat_mm", "scan_shift_goal_lat_mm", "prior_err_goal_along_mm", "post_err_goal_along_mm",
                "beams_bench_leg", "beams_bench_top_frame", "beams_mapped_other", "beams_loose", "beams_unmapped", "features_top",
                "prior_toward_mm", "prior_along_mm", "post_toward_mm", "post_along_mm", "best_toward_mm", "best_along_mm", "best_at_edge",
                "pull_toward_mm", "pull_along_mm", "score_prior_over_true", "score_post_over_true", "sharp_toward_drop", "sharp_along_drop"]
    seg_cols = list(segs[0].keys()) if segs else ["seg"]
    write_rows(out_dir / f"{stem}_ticks.csv", ticks, tick_cols)
    write_rows(out_dir / f"{stem}_updates.csv", ups, upd_cols)
    write_rows(out_dir / f"{stem}_segments.csv", segs, seg_cols)
    summary = {"seed": args.seed, "tag": args.tag, "stopped_by": stopped_by, "wall_s": round(time.time() - t_start, 1),
               "phases_seen": cdd.CTX["phases_seen"], "drive_t0_s": CTX2["t0"], "drive_t_last_s": CTX2["t_last"],
               "goal_xy": [float(gx), float(gy)], "goal_yaw_deg": math.degrees(gyaw), "stance_chosen": chosen,
               "runtime_events": [(round(t, 2), name) for t, name, _ in runtime.events],
               "settings": {"TURN_RATE_RAD_S": TURN_RATE_RAD_S, "MOVE_SPEED_M_S": MOVE_SPEED_M_S, "MIN_RUN_S": MIN_RUN_S,
                            "MOTION_HALF_S": MOTION_HALF_S, "cdd_GRID_HALF_M": cdd.GRID_HALF_M, "cdd_GRID_STEP_M": cdd.GRID_STEP_M},
               **part}
    tmp = out_dir / f"{stem}_summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=1, default=str))
    os.replace(tmp, out_dir / f"{stem}_summary.json")
    print(json.dumps({k: summary.get(k) for k in ("seed", "drive_t0_s", "drive_t_last_s", "err_goal_lat_drive_start_mm",
                                                   "err_goal_lat_drive_end_mm", "scan_shift_sum_goal_lat_mm", "updates", "segments")}, default=str),
          flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
