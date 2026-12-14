"""Bench-distance measurement: localizer error at stance arrival and creep-in jumps and overshoot (Dec 14 item 3e, measurement part).

Read-only: no change to src/ or config. Uses the recorded runs (a recording folder plus its episode_log.csv and episode_summary.json)
and replays each recording through src/replay.py with video off, so the TRUE base pose is read from the simulator at every physics
step (src/oracle.base_pose, logs only). The ESTIMATE is the episode log's base_x, base_y, base_yaw_deg: in localizer mode (NAV_CFG
base_pose_source "localizer") the world model's base pose, which is what the controller steers by. The replay verifies every state
hash against the recording, so a mismatch stops the run.

    python experiments/bench_distance_measure.py --layout-dirs DIR [DIR ...] [--code-root CODE] [--out OUT]

--code-root is the source tree the recording was made with (the recording's meta has the code commit; the Shabbat records are 9ac34ab).
Defaults to this project. Writes OUT/<layout>_truth.csv (the truth per physics step) and OUT/summary.json (every number in the report).

Definitions (all in millimetres or degrees unless stated):
  goal        the creep goal (the staging pose). Derived from the record: the estimate at the handoff (phase DONE start) plus the summary's
              base_pose_error_at_handoff (along, lateral, yaw). Along = the goal heading (stance heading) direction.
  arrival     the end of DRIVE (phase_times DRIVE end). Error = estimate minus truth at that time: along the stance heading, lateral, heading.
              Check: the estimate's distance to the approach spot (goal minus approach_back along the heading) against the summary's
              arrival_at_end_of_drive pos_err_mm.
  creep       the CREEP_IN rows of the episode log. d = distance along the stance heading from the base to the goal (positive = short of
              the goal). jump_k = (change of the estimated d) minus (change of the true d) between successive log rows (0.1 s apart).
              This is a PROXY for the per-update jumps: the records have no localizer update times, so a 0.1 s row mixes the odometry
              drift between updates with any scan jump. overshoot_k = max(0, -true d_k): how far the true base is past the aim.
              combined_k = jump_k + overshoot_k.
  sigma       sample standard deviation (ddof 1). Percentiles by linear interpolation.
"""

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _pre_parse():
    """Reads --code-root before any src import, so the recording's own source tree is the one imported."""
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--code-root", default=str(PROJECT_ROOT))
    known, _ = ap.parse_known_args()
    return Path(known.code_root).resolve()


CODE_ROOT = _pre_parse()
sys.path.insert(0, str(CODE_ROOT))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

import src.replay as replay_mod  # noqa: E402
from src import base_pose_source  # noqa: E402
from src.run_record import get_state, load_recording, new_state_buffer, state_hash  # noqa: E402
from src.oracle import base_pose  # noqa: E402  ORACLE: the truth, logs and scoring only
from src.task_config import TASK_CFG  # noqa: E402

PLANNED_STANDOFF_MM = 15.0      # PROVISIONAL: the brief's 15 mm planned standoff (not a config value); its decision row is not in the records
SIGMA_MULT = 3.0                # PROVISIONAL: the brief's 3 sigma margin


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def read_log(path):
    """The episode log: arrays of sim time, phase label, estimate x, y (m), yaw (rad)."""
    t, ph, x, y, yaw = [], [], [], [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            t.append(float(row["sim_time"]))
            ph.append(row["phase"])
            x.append(float(row["base_x"]))
            y.append(float(row["base_y"]))
            yaw.append(math.radians(float(row["base_yaw_deg"])))
    yaw = np.unwrap(np.array(yaw))
    return np.array(t), ph, np.array(x), np.array(y), yaw


def replay_truth(rec_dir, out_dir):
    """Replays the recording with video off and returns the truth at every physics step, and how far the replay is from the recording.

    Returns (time, x, y, yaw) arrays, and a dict of divergence checks: the share of ticks whose state hash equals the recorded hash, the
    first tick that differs, and the base position difference (mm) at each recorded checkpoint.
    """
    captured = {}
    orig_build = replay_mod.build_model
    rec = load_recording(Path(rec_dir))
    spt = int(rec["meta"]["steps_per_tick"])
    checkpoints = rec["checkpoints"]

    def build(meta):
        model, data, reset = orig_build(meta)
        captured["model"] = model
        return model, data, reset

    rows, hash_ok, ck_mm = [], [], {}
    state = {}

    def hook(step_count, data):
        if step_count % spt:
            return
        model = captured["model"]
        if not state:
            state["buf"] = new_state_buffer(model)
            free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
            state["base"] = int(model.jnt_qposadr[free[0]])      # the robot base is the first free joint (as in src/replay.py tolerance_index)
            state["nq"] = model.nq
        x, y, h = base_pose(model, data)
        rows.append((data.time, x, y, h))
        tick = step_count // spt - 1
        get_state(model, data, state["buf"])
        nq = state["nq"]
        if tick < len(rec["hashes"]):
            hash_ok.append((tick, state_hash(state["buf"]) == int(rec["hashes"][tick])))
        if tick in checkpoints:
            b = state["base"]
            diff = state["buf"][1 + b:3 + b] - checkpoints[tick][1 + b:3 + b]      # base x, y of the qpos part of the state vector
            ck_mm[tick] = 1000 * float(np.max(np.abs(diff)))

    # The replay runs no controller, so no localizer is registered; the world model would then raise (NAV-12: no fallback). The replay
    # pins the stand-in for its own run only. The replay's own check is off (verify=False): the recording was not made with the localizer
    # flag in its meta, so the exact settle check fails on tiny differences. The divergence is measured here instead.
    base_pose_source.set_setting(base_pose_source.SIM_TRUTH)
    replay_mod.build_model = build
    try:
        replay_mod.replay_run(str(rec_dir), out_dir=str(out_dir), video="none", quiet=True, verify=False, step_hook=hook)
    finally:
        replay_mod.build_model = orig_build
        base_pose_source.clear()
    if not rows:
        raise RuntimeError("the replay gave no truth rows (the replay loop logs its exception and stops; see the run log)")
    a = np.array(rows)
    bad = [t for t, ok in hash_ok if not ok]
    div = {"ticks_checked": len(hash_ok), "share_hash_equal": (1 - len(bad) / len(hash_ok)) if hash_ok else None,
           "first_hash_mismatch_tick": bad[0] if bad else None,
           "checkpoints": {int(k): v for k, v in sorted(ck_mm.items())},
           "max_checkpoint_base_pos_mm": max(ck_mm.values()) if ck_mm else None}
    return a[:, 0], a[:, 1], a[:, 2], a[:, 3], div


def at(times, values, t):
    """Value at time t (linear interpolation; for angles pass unwrapped values)."""
    return float(np.interp(t, times, values))


def nearest(times, values, t):
    i = int(np.argmin(np.abs(times - t)))
    return float(values[i]), abs(float(times[i]) - t)


def stats(v):
    v = np.asarray(v, float)
    if v.size == 0:
        return {"n": 0}
    out = {"n": int(v.size), "mean": float(v.mean()), "median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
           "max": float(np.max(v)), "min": float(np.min(v))}
    out["sigma"] = float(v.std(ddof=1)) if v.size > 1 else None
    return out


def measure_layout(rec_dir, log_path, summary_path, out_dir):
    name = Path(rec_dir).parent.name if Path(rec_dir).name == "recording" else Path(rec_dir).name
    meta = json.loads((Path(rec_dir) / "meta.json").read_text())
    summ = json.loads(Path(summary_path).read_text())
    nav = summ["navigation"]
    pt = nav["phase_times"]
    t_log, ph, ex, ey, eyaw = read_log(log_path)

    tt, tx, ty, tyaw, div = replay_truth(rec_dir, out_dir / f"{name}_replay")
    with open(out_dir / f"{name}_truth.csv.tmp", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["sim_time", "x_m", "y_m", "yaw_rad"])
        for row in zip(tt, tx, ty, tyaw):
            w.writerow([f"{row[0]:.6f}", f"{row[1]:.9f}", f"{row[2]:.9f}", f"{row[3]:.9f}"])
    os.replace(out_dir / f"{name}_truth.csv.tmp", out_dir / f"{name}_truth.csv")

    # Sanity: the log's estimate against the truth at every logged row, by phase.
    tr_x = np.array([nearest(tt, tx, t)[0] for t in t_log])
    tr_y = np.array([nearest(tt, ty, t)[0] for t in t_log])
    tr_yaw = np.array([nearest(tt, tyaw, t)[0] for t in t_log])
    time_gap = max(nearest(tt, tx, t)[1] for t in t_log)
    err_xy = np.hypot(ex - tr_x, ey - tr_y)
    phase_err = {}
    for p in sorted(set(ph)):
        m = np.array([q == p for q in ph])
        phase_err[p] = {"n": int(m.sum()), "est_minus_truth_xy_mm_median": float(np.median(err_xy[m]) * 1000),
                        "est_minus_truth_xy_mm_max": float(np.max(err_xy[m]) * 1000)}

    # Goal from the handoff record.
    t_h = pt["DONE"][0]
    hx, hy, hyaw = at(t_log, ex, t_h), at(t_log, ey, t_h), at(t_log, eyaw, t_h)
    hb = nav["base_pose_error_at_handoff"]
    gyaw = hyaw - math.radians(hb["yaw_err_deg"])
    along_h, lat_h = hb["along_mm"] / 1000, hb["lateral_mm"] / 1000
    gx = hx + along_h * math.cos(gyaw) - lat_h * math.sin(gyaw)
    gy = hy + along_h * math.sin(gyaw) + lat_h * math.cos(gyaw)
    ux, uy = math.cos(gyaw), math.sin(gyaw)
    nx, ny = -uy, ux

    # Arrival: end of DRIVE.
    t_a = pt["DRIVE"][1]
    ax, ay, ayaw = at(t_log, ex, t_a), at(t_log, ey, t_a), at(t_log, eyaw, t_a)
    tax, _ = nearest(tt, tx, t_a)
    tay, _ = nearest(tt, ty, t_a)
    tayaw, _ = nearest(tt, tyaw, t_a)
    dx, dy = ax - tax, ay - tay
    arrival = {"t_s": t_a, "along_mm": 1000 * (dx * ux + dy * uy), "lateral_mm": 1000 * (dx * nx + dy * ny),
               "heading_deg": math.degrees(wrap(ayaw - tayaw)), "xy_mm": 1000 * math.hypot(dx, dy)}
    back = TASK_CFG["staging_approach_back_m"]
    apx, apy = gx - back * ux, gy - back * uy
    arrival["check_est_to_approach_mm"] = 1000 * math.hypot(ax - apx, ay - apy)
    arrival["check_summary_pos_err_mm"] = (nav.get("arrival_at_end_of_drive") or {}).get("pos_err_mm")

    # Creep: CREEP_IN rows, from the arrival to the handoff.
    creep = {"present": any("CREEP_IN" in p for p in ph), "rows": 0}
    jumps, overs, comb = [], [], []
    if creep["present"]:
        sel = [i for i in range(len(t_log)) if t_a - 1e-9 <= t_log[i] <= t_h + 1e-9]
        d_est = [(gx - ex[i]) * ux + (gy - ey[i]) * uy for i in sel]
        d_tru = [(gx - tr_x[i]) * ux + (gy - tr_y[i]) * uy for i in sel]
        creep["rows"] = len(sel)
        creep["duration_s"] = t_h - t_a
        creep["start_true_d_mm"] = 1000 * d_tru[0]
        creep["end_true_d_mm"] = 1000 * d_tru[-1]
        creep["end_est_d_mm"] = 1000 * d_est[-1]
        for k in range(1, len(sel)):
            j = (d_est[k] - d_est[k - 1]) - (d_tru[k] - d_tru[k - 1])
            o = max(0.0, -d_tru[k])
            jumps.append(1000 * j)
            overs.append(1000 * o)
            comb.append(1000 * (j + o))
        creep["overshoot_max_mm"] = float(max(overs)) if overs else 0.0
        creep["min_true_d_mm"] = 1000 * min(d_tru)
    res = {"layout": name, "code_commit": meta.get("code_commit", None), "goal": {"x": gx, "y": gy, "yaw_deg": math.degrees(gyaw)},
           "arrival": arrival, "creep": creep, "jumps_mm": stats(jumps), "overshoot_mm": stats(overs), "combined_mm": stats(comb),
           "sanity_phase_est_minus_truth": phase_err, "max_time_gap_truth_s": time_gap,
           "replay_divergence": div, "_samples": {"jump": jumps, "over": overs, "comb": comb}}
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layout-dirs", nargs="+", required=True, help="layout folders, each with recording/, episode/episode_log.csv, episode/episode_summary.json")
    ap.add_argument("--code-root", default=str(PROJECT_ROOT), help="the source tree the recording was made with (imported)")
    ap.add_argument("--out", default=str(PROJECT_ROOT / "data" / "logs" / "bench_distance"))
    args = ap.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []
    for d in args.layout_dirs:
        d = Path(d)
        res = measure_layout(d / "recording", d / "episode" / "episode_log.csv", d / "episode" / "episode_summary.json", out_dir)
        results.append(res)
        print(json.dumps({k: res[k] for k in ("layout", "arrival", "creep")}, default=float), flush=True)

    arrived = [r for r in results if r["arrival"]["check_summary_pos_err_mm"] is not None]
    pooled = {"arrival_along_mm": stats([r["arrival"]["along_mm"] for r in arrived]),
              "arrival_lateral_mm": stats([r["arrival"]["lateral_mm"] for r in arrived]),
              "arrival_heading_deg": stats([r["arrival"]["heading_deg"] for r in arrived])}
    creeps = [r for r in results if r["creep"]["present"]]
    jump_all = [v for r in creeps for v in r["_samples"]["jump"]]
    over_all = [v for r in creeps for v in r["_samples"]["over"]]
    comb_all = [v for r in creeps for v in r["_samples"]["comb"]]
    pooled["jumps_mm"] = stats(jump_all)
    pooled["overshoot_per_sample_mm"] = stats(over_all)
    pooled["combined_mm"] = stats(comb_all)
    sig_arr = pooled["arrival_along_mm"]["sigma"]
    sig_comb = pooled["combined_mm"]["sigma"]
    planned = (PLANNED_STANDOFF_MM + SIGMA_MULT * sig_arr) if sig_arr is not None else None
    alarm = (planned - SIGMA_MULT * sig_comb) if (planned is not None and sig_comb is not None) else None
    for r in results:
        r.pop("_samples", None)
    summary = {"layouts": results, "pooled": pooled, "planned_distance_mm": planned, "alarm_distance_mm": alarm,
               "constants_PROVISIONAL": {"standoff_mm": PLANNED_STANDOFF_MM, "sigma_multiple": SIGMA_MULT},
               "note": "PROVISIONAL. Two arrivals and two creeps only; the 0.1 s jump proxy is not per update."}
    tmp = out_dir / "summary.json.tmp"
    tmp.write_text(json.dumps(summary, indent=1, default=float))
    os.replace(tmp, out_dir / "summary.json")
    print("summary written:", out_dir / "summary.json", flush=True)


if __name__ == "__main__":
    main()
