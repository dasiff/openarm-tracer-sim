"""Arm lag at PLACE OVER: a per-tick chain of the arm targets through the command bridge, for one pipeline episode (follow-up of Shabbat job 12).

Run (headless, one job at a time under the memory cap; see experiments/run_capped.sh):
    SIM_MAX_JOBS=2 CAP_GB=4 bash experiments/run_capped.sh <log> \
        python experiments/arm_lag_diagnosis.py --seed 1 --out data/logs/arm_lag/<stamp>_seed1_beaker
    ... --remove-at 74.9   the no-beaker condition: at that sim time (PLACE OVER starts at 74.9 s in seed 1, job 12 log) the
                           beaker is moved far away and the held-mass ramp reads 0 from then on (the arm carries no beaker weight).
Analysis of the written CSV (no simulator):
    python experiments/arm_lag_diagnosis.py --analyze <out folder>

What is logged, every control tick (150 Hz), in <out>/tick.csv (wide: one row per tick). Per arm (left, right) and joint j = 1..7, the
columns are suffixed with L1..L7 or R1..R7:
    src_   the source's arm target (the latest one, after the safety filter, before the sag trim and the bridge) (rad)
    tgt_   the bridge's accepted target after the buffer clamp (rad; the sag trim is already in it)
    out_   the bridge's command (its output: moved by the uniform shrink at 50 Hz, held between updates) (rad)
    meas_  the measured joint angle (rad)
    sag_   the sag trim's correction dq of that joint (rad)
    tau_   the gravity feedforward torque on that joint, all of it (N m)
    tauh_  the part of tau_ that is the held beaker's weight (N m); tau_ minus tauh_ is the arm's own gravity
    qfrc_  the actuator's force on that joint (data.qfrc_actuator, N m); the servo's force range is in the meta file
    lim_   the measured angle's distance to the joint's hard limit (rad, the smaller of the two sides)
    buf_   the bridge target's distance to its buffer edge (rad; 0 or less = the buffer clamp is holding it)
Per arm, the same chain in pad distances (mm, the pad centre from the hand's forward kinematics, the arm's own joints only):
    pad_src_meas_  pad at the source target against the pad at the measured joints (the whole lag)
    pad_src_tgt_   pad at the source target against the pad at the bridge target (the buffer clamp)
    pad_tgt_out_   pad at the bridge target against the pad at the bridge output (the bridge's rate limit and shrink)
    pad_out_meas_  pad at the bridge output against the pad at the measured joints (the tracking lag)
Per tick, not per arm: shr (the bridge's uniform shrink factor at this tick, 1 = none), shr_rule ("speed", "step" or ""), susp (1 when the
bridge is suspended for the tracking error), held_L / held_R (the held mass read this tick, kg), beaker_x/y/z (m, the beaker's bottom centre).
The phase is not in the loop, so the analysis joins it from the run's episode_log.csv (its time step is 0.1 s).

Also written: <out>/meta.json (joint ranges, buffer edges, servo gains, force ranges, the gravity columns' order) and <out>/summary.json.

Nothing in src/ or the config is changed: the hook is the loop's own diagnostic hook (cfg["tick_dump"], passed here as loop_cfg), read only.
The no-beaker condition patches one function of src/held_mass_ramp (mass_at), only inside this script's process.
"""

import argparse
import csv
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

SIDES = ("left", "right")
TAG = {"left": "L", "right": "R"}
JOINTS = range(1, 8)
PER_JOINT = ("src", "tgt", "out", "meas", "sag", "tau", "tauh", "qfrc", "lim", "buf")
PER_ARM_PAD = ("pad_src_meas", "pad_src_tgt", "pad_tgt_out", "pad_out_meas")
PHASES_OF_INTEREST = ("PLACE: OVER", "PLACE: DOWN", "PLACE: OPEN", "PLACE: BACK", "PLACE: LIFT", "PLACE: HOME", "PICK: OVER")


def columns():
    cols = ["time", "frame"]
    for s in SIDES:
        t = TAG[s]
        for k in PER_JOINT:
            for j in JOINTS:
                cols.append(f"{k}_{t}{j}")
        cols += [f"{k}_{t}" for k in PER_ARM_PAD]
    cols += ["shr", "shr_rule", "susp", "held_L", "held_R", "beaker_x", "beaker_y", "beaker_z"]   # shr_rule: 0 none, 1 speed, 2 step
    return cols


def run_episode_job(args):
    import mujoco

    from src import held_mass_ramp
    from src.bridge_clamp import buffer_limits
    from src.episode_runner import run_episode
    from src.mpvi_pipeline import make_pipeline_task
    from src.task_beaker_hotplate import load_task
    from src.task_config import TASK_CFG

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sim = load_task(cameras=True)
    model, data = sim.model, sim.data
    # The drop monitor is off in the no-beaker condition only: with the beaker moved away the fingers close on nothing, the monitor decides "dropped"
    # at 74.96 s and the plan ends before OVER runs (first attempt, 05:19: PLAN DONE at 75.0 s). Beaker-kept runs keep it on.
    task = make_pipeline_task(task_cfg=TASK_CFG, run_dir=out / "search", stance_seed=args.seed, drop_monitor=args.remove_at is None)
    task["localizer_seed"] = args.seed

    # ---- static tables (set once, from the model) ----
    arm_act = {s: [int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{s}_joint{i}_ctrl")) for i in JOINTS] for s in SIDES}
    arm_jnt = {s: [int(model.actuator_trnid[a, 0]) for a in arm_act[s]] for s in SIDES}
    arm_qadr = {s: [int(model.jnt_qposadr[j]) for j in arm_jnt[s]] for s in SIDES}
    arm_dof = {s: [int(model.jnt_dofadr[j]) for j in arm_jnt[s]] for s in SIDES}
    hard_lo = {s: np.array([model.jnt_range[j][0] for j in arm_jnt[s]]) for s in SIDES}
    hard_hi = {s: np.array([model.jnt_range[j][1] for j in arm_jnt[s]]) for s in SIDES}
    buf = {s: buffer_limits(hard_lo[s], hard_hi[s]) for s in SIDES}
    force_range = {s: np.array([model.actuator_forcerange[a] for a in arm_act[s]]) for s in SIDES}
    kp = {s: np.array([model.actuator_gainprm[a, 0] for a in arm_act[s]]) for s in SIDES}
    kv = {s: np.array([model.actuator_biasprm[a, 2] for a in arm_act[s]]) for s in SIDES}
    beaker_body = model.body("task_beaker").id
    beaker_qadr = int(model.jnt_qposadr[model.body_jntadr[beaker_body]])
    beaker_dof = int(model.jnt_dofadr[model.body_jntadr[beaker_body]])
    meta = {"joint_range_lo": {s: hard_lo[s].tolist() for s in SIDES}, "joint_range_hi": {s: hard_hi[s].tolist() for s in SIDES},
            "buffer_lo": {s: buf[s][0].tolist() for s in SIDES}, "buffer_hi": {s: buf[s][1].tolist() for s in SIDES},
            "servo_kp": {s: kp[s].tolist() for s in SIDES}, "servo_kv": {s: kv[s].tolist() for s in SIDES},
            "force_range": {s: force_range[s].tolist() for s in SIDES}, "columns": columns(),
            "remove_at_s": args.remove_at, "seed": args.seed}
    tcp_of, pad_of = {}, {}
    for s in SIDES:
        tcp_of[s] = int(model.body(f"openarm_{s}_hand_tcp").id)
    scratch = mujoco.MjData(model)

    def pad_point(s, q):
        """Pad centre (world) of arm s with joints q (7 values) and the rest of the state as in data."""
        scratch.qpos[:] = data.qpos
        scratch.qpos[arm_qadr[s]] = q
        mujoco.mj_kinematics(model, scratch)
        return scratch.xpos[tcp_of[s]] + scratch.xmat[tcp_of[s]].reshape(3, 3) @ pad_vec[s]

    from src.gripper_geometry import gripper_frame
    pad_vec = {s: np.asarray(gripper_frame(model, s)["pad_center_in_tcp"], float) for s in SIDES}

    # ---- the no-beaker condition: the held mass reads 0 from the removal time on, and the beaker is moved far away ----
    state = {"removed": False, "t_remove": args.remove_at}
    if args.remove_at is not None:
        orig_mass_at = held_mass_ramp.mass_at

        def mass_at_no_beaker(m, side, t):
            if state["removed"] or (state["t_remove"] is not None and t >= state["t_remove"]):
                return 0.0
            return orig_mass_at(m, side, t)

        held_mass_ramp.mass_at = mass_at_no_beaker

    from src.gravity_ff import held_mass as held_mass_of

    cols = columns()
    fh = open(out / "tick.csv", "w", newline="")
    writer = csv.writer(fh)
    writer.writerow(cols)
    n_rows = [0]

    def hook(frame, d):
        if d.get("bridge") is None or d.get("gff") is None:
            return
        t = float(data.time)
        if args.remove_at is not None and not state["removed"] and t >= args.remove_at:
            state["removed"] = True
            qa = beaker_qadr
            data.qpos[qa:qa + 3] = [-8.0, -8.0, 0.2]
            data.qpos[qa + 3:qa + 7] = [1.0, 0.0, 0.0, 0.0]
            data.qvel[beaker_dof:beaker_dof + 6] = 0.0
            mujoco.mj_forward(model, data)
            print(f"[arm_lag] t={t:.3f} s: beaker moved to (-8, -8, 0.2) and the held mass set to 0 (no-beaker condition)", flush=True)
        bridge, sag, gff = d["bridge"], d["sag"], d["gff"]
        sag_held = d.get("sag_held") or {}
        row = [f"{t:.6f}", frame]
        tau_all = np.asarray(gff.tau, float)
        tau_arm_only = np.asarray(gff.torques_arm_only(data), float)
        tau_held_all = tau_all - tau_arm_only
        # gravity ids: left arm 0..6, left gripper 7, right arm 8..14, right gripper 15 (the order of the feedforward's ids)
        for i, s in enumerate(SIDES):
            t_ = TAG[s]
            base_idx = 8 * i
            src = np.asarray(sag_held.get(s, [np.nan] * 7), float)
            tgt = np.asarray(bridge["target"].get(s, [np.nan] * 7), float) if bridge["target"].get(s) is not None else np.full(7, np.nan)
            out_q = np.asarray(bridge["cmd"][s], float) if bridge.get("cmd") is not None else np.full(7, np.nan)
            meas = np.asarray([data.qpos[qa] for qa in arm_qadr[s]], float)
            sagdq = np.asarray(sag[s].dq, float)
            q_lim = np.minimum(meas - hard_lo[s], hard_hi[s] - meas)
            q_buf = np.minimum(tgt - buf[s][0], buf[s][1] - tgt)
            qfrc = np.array([data.qfrc_actuator[dof] for dof in arm_dof[s]])
            per = {"src": src, "tgt": tgt, "out": out_q, "meas": meas, "sag": sagdq, "tau": tau_all[base_idx:base_idx + 7],
                   "tauh": tau_held_all[base_idx:base_idx + 7], "qfrc": qfrc, "lim": q_lim, "buf": q_buf}
            for k in PER_JOINT:
                row += [f"{v:.7g}" for v in per[k]]
            if np.all(np.isfinite(src)) and np.all(np.isfinite(out_q)) and np.all(np.isfinite(tgt)):
                p_src, p_tgt, p_out, p_meas = pad_point(s, src), pad_point(s, tgt), pad_point(s, out_q), pad_point(s, meas)
                pads = [1000 * np.linalg.norm(p_src - p_meas), 1000 * np.linalg.norm(p_src - p_tgt),
                        1000 * np.linalg.norm(p_tgt - p_out), 1000 * np.linalg.norm(p_out - p_meas)]
            else:
                pads = [float("nan")] * 4
            row += [f"{v:.4f}" for v in pads]
        last = bridge["shrink_log"][-1] if bridge.get("shrink_log") else None
        if last is not None and last["tick"] == frame:
            row += [f"{last['factor']:.6f}", {"speed": 1, "step": 2}.get(last["rule"], 0)]
        else:
            row += ["1", 0]
        row += [int(bool(bridge.get("suspended"))), f"{held_mass_of(model, 'left'):.4f}", f"{held_mass_of(model, 'right'):.4f}"]
        row += [f"{v:.6f}" for v in data.xpos[beaker_body]]
        writer.writerow(row)
        n_rows[0] += 1
        if n_rows[0] % 3000 == 0:
            fh.flush()

    print(f"[arm_lag] seed {args.seed}, beaker {'removed at ' + str(args.remove_at) + ' s' if args.remove_at is not None else 'kept'}: start", flush=True)
    summary = run_episode(task, model, data, out_dir=out, stop_after_handoff_s=None, loop_cfg={"tick_dump": hook})
    fh.close()
    with open(out / "meta.json", "w") as f:
        json.dump(meta, f, indent=1)
    res = {"seed": args.seed, "remove_at_s": args.remove_at, "outcome": summary.get("outcome"), "ticks": n_rows[0],
           "handoff_time_s": summary.get("handoff_time")}
    with open(out / "summary.json", "w") as f:
        json.dump(res, f, indent=1, default=str)
    print(json.dumps(res, default=str), flush=True)
    return summary.get("outcome") == "SUCCESS"


# ---------------------------------------------------------------------------------------------------------------------------------
# Analysis (numpy only)
# ---------------------------------------------------------------------------------------------------------------------------------

def load_phases(folder):
    """(time, phase) rows from episode_log.csv: the phase name without the 'n/3' prefix and the '[running]' tag."""
    rows = []
    with open(Path(folder) / "episode_log.csv") as f:
        r = csv.DictReader(f)
        for line in r:
            m = re.search(r"((?:PICK|PLACE|NAV): [A-Z_ ]+?)\s*(?:\[|$)", line["phase"].strip())
            rows.append((float(line["sim_time"]), m.group(1).strip() if m else line["phase"].strip()))
    return rows


def phase_of(times, rows):
    """The phase at each tick time: the last log row at or before it (the log step is 0.1 s)."""
    lt = np.array([r[0] for r in rows])
    idx = np.searchsorted(lt, times, side="right") - 1
    names = np.array([r[1] for r in rows] + ["before log"], dtype=object)
    idx = np.where(idx < 0, len(rows), idx)
    return names[idx]


def analyze(folder):
    folder = Path(folder)
    meta = json.load(open(folder / "meta.json"))
    data = np.genfromtxt(folder / "tick.csv", delimiter=",", names=True, dtype=float)
    t = data["time"]
    ph = phase_of(t, load_phases(folder))
    out = {"folder": str(folder), "seed": meta["seed"], "remove_at_s": meta["remove_at_s"], "phases": {}}
    print(f"## {folder.name}  (seed {meta['seed']}, beaker removed at {meta['remove_at_s']})")
    for phase in PHASES_OF_INTEREST:
        m = ph == phase
        if not m.any():
            continue
        t0, t1 = float(t[m][0]), float(t[m][-1])
        print(f"\n### {phase}: {t0:.2f} to {t1:.2f} s ({t1 - t0:.2f} s, {int(m.sum())} ticks)")
        prow = {"t0": t0, "t1": t1, "arms": {}}
        for s in SIDES:
            T = TAG[s]
            arm = {}
            pads = {k: data[f"{k}_{T}"][m] for k in PER_ARM_PAD}
            arm["pad_mm"] = {k: {"max": float(np.nanmax(v)), "end": float(v[-1])} for k, v in pads.items()}
            print(f"- {s} arm, pad distance (mm), max / end: " + ", ".join(
                f"{k} {arm['pad_mm'][k]['max']:.1f} / {arm['pad_mm'][k]['end']:.1f}" for k in PER_ARM_PAD))
            rows = []
            for j in JOINTS:
                g = lambda k: data[f"{k}_{T}{j}"][m]  # noqa: E731
                src, tgt, out_q, meas = g("src"), g("tgt"), g("out"), g("meas")
                gap = src - meas
                kmax = int(np.nanargmax(np.abs(gap)))
                # the closing speed after the command stops: the measured joint against time while the bridge output is still (< 0.005 rad/s)
                tt = t[m]
                dt = float(np.median(np.diff(tt))) if len(tt) > 2 else 1.0 / 150
                w = 15                                              # the bridge output's speed over 0.1 s either side (it moves in 50 Hz steps)
                pad_out = np.pad(out_q, w, mode="edge")
                dout = (pad_out[2 * w:] - pad_out[:-2 * w]) / (2 * w * dt)
                still = (np.abs(dout) < 0.005) & (np.abs(src - meas) > 0.01) & (np.arange(len(tt)) >= kmax)
                speed = float("nan")
                if still.sum() > 5:
                    idx = np.where(still)[0]
                    speed = float(np.polyfit(tt[idx], meas[idx], 1)[0])
                shr = data["shr"][m]                                   # the shrink is one global column (not per arm)
                qf = g("qfrc")
                fr = np.asarray(meta["force_range"][s])[j - 1]
                sat = int(np.sum((qf >= 0.98 * fr[1]) | (qf <= 0.98 * fr[0]))) if fr[1] > fr[0] else -1   # -1: no force range in the model
                rec = {"gap_max_rad": float(gap[kmax]), "gap_max_t": float(tt[kmax]), "gap_end_rad": float(gap[-1]),
                       "src_tgt_max_rad": float(np.nanmax(np.abs(src - tgt))), "clamp_ticks": int(np.sum(g("buf") <= 1e-9)),
                       "tgt_out_max_rad": float(np.nanmax(np.abs(tgt - out_q))), "out_meas_max_rad": float(np.nanmax(np.abs(out_q - meas))),
                       "shrink_min": float(np.min(shr)), "shrink_ticks": int(np.sum(shr < 1.0)),
                       "close_speed_rad_s": speed, "tau_mean_Nm": float(np.mean(g("tau"))), "tau_max_Nm": float(np.max(np.abs(g("tau")))),
                       "tauh_max_Nm": float(np.max(np.abs(g("tauh")))), "qfrc_max_Nm": float(np.max(np.abs(qf))),
                       "range_Nm": [float(fr[0]), float(fr[1])], "sat_ticks": sat, "sag_max_rad": float(np.max(np.abs(g("sag")))),
                       "lim_min_mrad": float(1000 * np.min(g("lim"))), "buf_min_mrad": float(1000 * np.min(g("buf")))}
                arm[f"J{j}"] = rec
                rows.append((j, rec))
            print("  | joint | gap max (rad) at t | gap end | src-tgt max | clamp ticks | tgt-out max | out-meas max | shrink min (ticks) | "
                  "close speed (rad/s) | qfrc max / range (Nm) | sat ticks | tau mean / max (Nm) | held part max (Nm) | sag max | limit min (mrad) | buffer min (mrad) |")
            print("  |---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
            for j, r in rows:
                print(f"  | {j} | {r['gap_max_rad']:+.3f} at {r['gap_max_t']:.2f} | {r['gap_end_rad']:+.3f} | {r['src_tgt_max_rad']:.3f} | {r['clamp_ticks']} | "
                      f"{r['tgt_out_max_rad']:.3f} | {r['out_meas_max_rad']:.3f} | {r['shrink_min']:.3f} ({r['shrink_ticks']}) | {r['close_speed_rad_s']:+.3f} | "
                      f"{r['qfrc_max_Nm']:.1f} / [{r['range_Nm'][0]:.0f}, {r['range_Nm'][1]:.0f}] | {r['sat_ticks']} | {r['tau_mean_Nm']:+.2f} / {r['tau_max_Nm']:.2f} | "
                      f"{r['tauh_max_Nm']:.2f} | {r['sag_max_rad']:.3f} | {r['lim_min_mrad']:.2f} | {r['buf_min_mrad']:.1f} |")
            prow["arms"][s] = arm
        out["phases"][phase] = prow
    with open(folder / "analysis.json", "w") as f:
        json.dump(out, f, indent=1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int)
    ap.add_argument("--out", help="the run folder (created); tick.csv, meta.json, summary.json and the episode files go here")
    ap.add_argument("--remove-at", type=float, default=None, help="no-beaker condition: the sim time (s) at which the beaker is moved away")
    ap.add_argument("--analyze", help="a run folder: print the tables and write analysis.json (no simulator)")
    args = ap.parse_args()
    if args.analyze:
        analyze(args.analyze)
        return True
    if args.seed is None or not args.out:
        ap.error("--seed and --out are needed for a run")
    return run_episode_job(args)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
