"""Per-tick trace of one pipeline episode on the moved or the default layout (the drop diagnosis, 2026-11-30). Logging only.

    MUJOCO_GL=egl python experiments/drop_trace.py --layout moved|default --out DIR [--sampler-seed N] [--fullcheck-seed N]

Writes DIR/trace.csv (one row per control tick) and DIR/meta.json (layout, seeds, the chosen stance, the outcome, the tick count).

The first 14 columns are the earlier trace's columns, with the same names and formats, so a held run's old columns can be compared
byte for byte with an earlier file. Two of them are kept as they were, although they are wrong: `status` and `current` are blank
(the trace read the pipeline state only after the episode), and `F_fingers_N` is 0 (its finger geoms are not the ones that touch the beaker;
see `beaker_touch` for who does). The columns after them are new: the segment status, the normal and tangential force of each
fingertip body on the beaker, every body that touches the beaker, and the arm's contacts with the bench and the pedestal.

Seeds: `--sampler-seed` is passed as make_pipeline_task(stance_seed=...) to the stance search's sampler (None: the clock);
`--fullcheck-seed` pins the full check's random starts (FULLCHECK_CFG seed_pin, in this process only). Without them the seeds come
from the clock, as in the tests.
"""

import argparse
import csv
import json
import os
import sys
import tempfile
import time as _time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "experiments"))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

OLD_COLUMNS = ["t", "tick", "status", "current", "grip_cmd", "fing_j1", "fing_j2", "F_fingers_N", "F_beaker_total_N",
               "beaker_x", "beaker_y", "beaker_z", "beaker_tilt_deg", "arm_err_max_rad"]
NEW_COLUMNS = ["segment_status", "fA_normal_N", "fA_tangential_N", "fB_normal_N", "fB_tangential_N", "beaker_touch", "arm_contacts",
               "left_q1", "left_q2", "left_q3", "left_q4", "left_q5", "left_q6", "left_q7", "hand_tcp_x", "hand_tcp_y", "hand_tcp_z", "pedestal_m",
               "track_err_j1", "track_err_j2", "track_err_j3", "track_err_j4", "track_err_j5", "track_err_j6", "track_err_j7",
               "live_load_N", "applied_tau_j1", "applied_tau_j2", "applied_tau_j3", "applied_tau_j4", "applied_tau_j5", "applied_tau_j6", "applied_tau_j7"]
FINGER_BODIES = {"fA": "openarm_left_left_finger", "fB": "openarm_left_right_finger"}          # the two finger bodies of the left gripper
ARM_GROUPS = {"forearm": ["openarm_left_link3", "openarm_left_link4"], "wrist": ["openarm_left_link5", "openarm_left_link6", "openarm_left_link7"],
              "hand": ["openarm_left_hand", "openarm_left_left_finger", "openarm_left_right_finger"]}
SURFACES = ["bench", "task_hotplate", "pedestal_top", "pedestal_base"]


def make_trace(m, d, task_holder):
    """The logging source: one row per control tick, read from the simulation (never written to it)."""
    bid = m.body("task_beaker").id
    beaker_geoms = set(g for g in range(m.ngeom) if m.geom_bodyid[g] == bid)
    fing_bodies = {m.body("openarm_left_left_finger").id, m.body("openarm_left_right_finger").id}
    fing_geoms = set(g for g in range(m.ngeom) if m.geom_bodyid[g] in fing_bodies)
    body_of = {g: int(m.geom_bodyid[g]) for g in range(m.ngeom)}
    name_of = {i: m.body(i).name for i in range(m.nbody)}
    fingA = set(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(FINGER_BODIES["fA"]).id)
    fingB = set(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(FINGER_BODIES["fB"]).id)
    group_geoms = {grp: set(g for g in range(m.ngeom) if m.geom_bodyid[g] in {m.body(n).id for n in names}) for grp, names in ARM_GROUPS.items()}
    surf_geoms = {s: set(g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(s).id) for s in SURFACES}
    fj = {n: m.joint(n).qposadr[0] for n in ["openarm_left_finger_joint1", "openarm_left_finger_joint2"]}
    grip_act = m.actuator("left_gripper_ctrl").id
    hand_tcp_id = m.body("openarm_left_hand_tcp").id                 # the hand's tool centre point (the place pose is set on it)
    from src.gravity_ff import ArmGravityFeedforward                 # 2026-11-30: the live load (logging) needs the arm's own gravity model
    from src.weight_estimate import live_held_weight
    gff_left = ArmGravityFeedforward.from_model(m, sides=("left",))
    ped_q = int(m.jnt_qposadr[m.actuator("pedestal_lift").trnid[0]])  # the pedestal's height joint
    arm = [(m.actuator(f"left_joint{i}_ctrl").id, m.joint(f"openarm_left_joint{i}").qposadr[0]) for i in range(1, 8)]
    rows = []
    f6 = np.zeros(6)

    def step(obs):
        task = task_holder.get("task")
        st = task["pipeline"]["orchestrator"]["state"] if task else {}
        f_fing = 0.0
        f_beaker = 0.0
        per_fing = {"fA": [0.0, 0.0], "fB": [0.0, 0.0]}
        touch = {}
        arm_c = {}
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            on_beaker = g1 in beaker_geoms or g2 in beaker_geoms
            if on_beaker:
                mujoco.mj_contactForce(m, d, i, f6)
                f_beaker += abs(f6[0])
                other = g2 if g1 in beaker_geoms else g1
                if other in fing_geoms:
                    f_fing += abs(f6[0])
                if other in fingA:
                    per_fing["fA"][0] += abs(f6[0]); per_fing["fA"][1] += float(np.hypot(f6[1], f6[2]))
                if other in fingB:
                    per_fing["fB"][0] += abs(f6[0]); per_fing["fB"][1] += float(np.hypot(f6[1], f6[2]))
                ob = name_of[body_of[other]]
                touch[ob] = touch.get(ob, 0.0) + abs(f6[0])
            else:
                for grp, gs in group_geoms.items():
                    for surf, ss in surf_geoms.items():
                        if (g1 in gs and g2 in ss) or (g2 in gs and g1 in ss):
                            mujoco.mj_contactForce(m, d, i, f6)
                            arm_c[(grp, surf)] = arm_c.get((grp, surf), 0.0) + abs(f6[0])
        R = d.xmat[bid].reshape(3, 3)
        tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
        err = max(abs(d.ctrl[a] - d.qpos[q]) for a, q in arm)
        hand = d.xpos[hand_tcp_id]
        pose = {f"left_q{i + 1}": round(float(d.qpos[q]), 5) for i, (_, q) in enumerate(arm)}
        pose.update({"hand_tcp_x": round(float(hand[0]), 4), "hand_tcp_y": round(float(hand[1]), 4), "hand_tcp_z": round(float(hand[2]), 4),
                     "pedestal_m": round(float(d.qpos[ped_q]), 5)})
        # 2026-11-30 (logging): the live load the landing rule uses (joint torques and angles only) and the applied joint torques
        pose["live_load_N"] = round(float(live_held_weight(m, d, gff_left, "left", np.asarray(d.actuator_force, float))), 3)   # a logging script: reads the efforts itself
        # 2026-11-30 (item 4): the tracking error the controller has, commanded minus measured, after removing the feedforward offset (ctrl - q - tau_ff / kp)
        tau_ff = np.asarray(gff_left.torques(d), float)[:7]
        for i, (aid, qadr_) in enumerate(arm):
            pose[f"track_err_j{i + 1}"] = round(float(d.ctrl[aid] - d.qpos[qadr_] - tau_ff[i] / gff_left.kp[i]), 5)
        for i, (aid, _) in enumerate(arm):
            pose[f"applied_tau_j{i + 1}"] = round(float(d.actuator_force[aid]), 3)
        row = {"t": round(float(d.time), 4), "tick": obs.get("tick") if isinstance(obs, dict) else None,
               "status": "", "current": "",                                   # kept blank as before (see the module docstring)
               "grip_cmd": round(float(d.ctrl[grip_act]), 5), "fing_j1": round(float(d.qpos[fj["openarm_left_finger_joint1"]]), 5),
               "fing_j2": round(float(d.qpos[fj["openarm_left_finger_joint2"]]), 5), "F_fingers_N": round(f_fing, 3), "F_beaker_total_N": round(f_beaker, 3),
               "beaker_x": round(float(d.xpos[bid][0]), 4), "beaker_y": round(float(d.xpos[bid][1]), 4), "beaker_z": round(float(d.xpos[bid][2]), 4),
               "beaker_tilt_deg": round(tilt, 2), "arm_err_max_rad": round(float(err), 4),
               "segment_status": "|".join(str(x) for x in st.get("status", [])) if st else "",
               "fA_normal_N": round(per_fing["fA"][0], 3), "fA_tangential_N": round(per_fing["fA"][1], 3),
               "fB_normal_N": round(per_fing["fB"][0], 3), "fB_tangential_N": round(per_fing["fB"][1], 3),
               "beaker_touch": ";".join(f"{k}:{v:.3f}" for k, v in sorted(touch.items())),
               "arm_contacts": ";".join(f"{g}>{s}:{v:.3f}" for (g, s), v in sorted(arm_c.items()))}
        row.update(pose)
        rows.append(row)
        return None

    return {"name": "trace", "step": step}, rows


def forced_stance_search(stance):
    """A replacement for src/stance_select.py's iter_verified_stances (this process only, for the one-case diagnosis): the given stance
    is the only candidate. It goes through the same body check, full check and dry run as a drawn one; if any fails, nothing is yielded
    and the selection stops (so no episode runs)."""
    def forced(objects, pieces, geom, arm, cfg, check, verify, gate=None, seed=None, say=print, record_dir=None, base_metric=None, point_labels=None, rec=None):
        rec.update(seed=None, arm=arm, batch=1, attempts=1, cap_hit=False, ok=False, stop=None, chosen=None, draws=[], score={"min": 0.0, "median": 0.0, "max": 0.0, "zero_fraction": 0.0},
                   candidates=1, full_passed=0, dryrun_passed=0, gate_failures=0, gate_pairs={}, gate_rows=[], fraction_kept=1.0)
        if gate is not None:
            g_ok, g_pair, g_dist = gate(stance_forced)
            if not g_ok:
                rec["stop"] = f"the forced stance touches {g_pair} at {1000 * g_dist:.1f} mm"
                say(f"[forced] body check FAIL: {rec['stop']}")
                return
        r = check(stance_forced)
        row = {"draw": 1, "index": -1, "x": stance_forced[0], "y": stance_forced[1], "heading": stance_forced[2], "pedestal": stance_forced[3], "score": 0.0,
               "weight": 0.0, "ok": bool(r["ok"]), "failed": list(r.get("failed", [])), "reason": str(r.get("reason", "")), "seconds": r.get("seconds"), "seed": r.get("seed"), "dryrun": None}
        rec["draws"].append(row)
        say(f"[forced] full check {'PASS' if r['ok'] else 'FAIL'} ({r.get('seconds')}) reason: {row['reason']}")
        if not r["ok"]:
            return
        rec["full_passed"] = 1
        v = verify(stance_forced, r.get("raw"))
        row["dryrun"] = v
        say(f"[forced] dry run {'PASS' if v['ok'] else 'FAIL'} {v.get('reason', '')}")
        if not v["ok"]:
            return
        rec["dryrun_passed"] = 1
        rec["chosen"] = {"score": 0.0, "draw": 1}
        rec["ok"] = True
        yield {"stance": stance_forced, "raw": r.get("raw"), "dryrun": v, "score": 0.0}
    return forced


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", required=True, choices=["moved", "default"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--sampler-seed", type=int, default=None)
    ap.add_argument("--fullcheck-seed", type=int, default=None)
    ap.add_argument("--only-blocked-cue", action="store_true", help="TEST: the load cue is disabled, so the blocked cue alone can land the beaker")
    ap.add_argument("--only-load-cue", action="store_true", help="TEST: the blocked cue is disabled, so the load cue alone can land the beaker")
    ap.add_argument("--landing-ramp-out-s", type=float, default=None, help="TEST: the held-mass ramp-out that starts at landing (default: the config value)")
    ap.add_argument("--safety-filter", choices=["off", "shadow", "on"], default="on", help="the loop's safety filter mode (default on, as the loop)")
    ap.add_argument("--keep-recording", action="store_true", help="copy the episode recording (its chunks, with the arm torques and the held-load flag) into OUT/recording")
    ap.add_argument("--force-stance", nargs=4, type=float, metavar=("X", "Y", "YAW", "PEDESTAL"), default=None,
                    help="one-case diagnosis: the stance is given, not drawn (its full check and dry run must pass)")
    a = ap.parse_args()
    from src.task_config import PICK_PLACE_CFG as _PPC
    if a.landing_ramp_out_s is not None:
        _PPC["landing_ramp_out_s"] = a.landing_ramp_out_s
    if a.only_blocked_cue:
        _PPC["landing_load_cue"] = False
    if a.only_load_cue:
        _PPC["landing_blocked_cue"] = False
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    global stance_forced
    if a.force_stance:
        stance_forced = tuple(a.force_stance)
        import src.edge_sampling as _es                          # apply_stance_selection imports iter_verified_stances from here, at call time
        _es.iter_verified_stances = forced_stance_search(stance_forced)

    from src.task_config import TASK_CFG, FULLCHECK_CFG
    cfg = TASK_CFG if a.layout == "default" else {**TASK_CFG, "beaker_xy": (TASK_CFG["beaker_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["beaker_xy"][1]),
                                                  "hotplate_xy": (TASK_CFG["hotplate_xy"][0] + TASK_CFG["moved_shift_x_m"], TASK_CFG["hotplate_xy"][1])}
    if a.fullcheck_seed is not None:                               # this process only: every computed full check uses this seed
        FULLCHECK_CFG["seed_pin"] = int(a.fullcheck_seed)

    from src.episode_runner import run_episode
    from src.mpvi_pipeline import make_pipeline_task
    from src.task_beaker_hotplate import load_task
    from plans import PLAN4

    try:
        task = make_pipeline_task(PLAN4, task_cfg=cfg, stance_seed=a.sampler_seed)
    except Exception as e:                                       # e.g. the forced stance fails its full check: no episode runs
        (out / "meta.json").write_text(json.dumps({"layout": a.layout, "force_stance": a.force_stance, "selection_error": f"{type(e).__name__}: {e}"}, indent=1))
        print("SELECTION STOPPED", f"{type(e).__name__}: {e}")
        return
    sim = load_task(cfg, cameras=True)
    holder = {"task": task}                                       # the segment status is read from the live task during the run
    scratch = Path(tempfile.mkdtemp(prefix="drop_trace_"))
    trace_src = {}

    def extra(m, d):
        src, rows = make_trace(m, d, holder)
        trace_src["rows"] = rows
        return {"trace": src}

    ep = run_episode(task, sim.model, sim.data, out_dir=scratch / "episode", record_dir=scratch / "recording", extra_sources=extra,
                     loop_cfg={"safety_filter_mode": a.safety_filter})
    rows = trace_src["rows"]
    with open(out / "trace.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=OLD_COLUMNS + NEW_COLUMNS)
        w.writeheader()
        w.writerows(rows)
    sel = (task.get("stance_selection") or {}).get("runs", [{}])[0] if task.get("stance_selection") else {}
    if a.keep_recording and (scratch / "recording").exists():
        import shutil
        shutil.copytree(scratch / "recording", out / "recording", dirs_exist_ok=True)
    rec_meta = scratch / "recording" / "meta.json"
    if rec_meta.exists():                                         # the run record's metadata (it carries the stance search's seeds, M354)
        (out / "recording_meta.json").write_text(rec_meta.read_text())
    meta = {"layout": a.layout, "sampler_seed_pinned": a.sampler_seed, "fullcheck_seed_pinned": a.fullcheck_seed, "force_stance": a.force_stance,
            "chosen_stance": sel.get("stance"), "outcome": ep["outcome"], "status": task["pipeline"]["orchestrator"]["state"].get("status"),
            "ticks": len(rows), "trace": str(out / "trace.csv")}
    (out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
    print("OUTCOME", ep["outcome"], "STATUS", meta["status"], "ROWS", len(rows), "->", out / "trace.csv")


if __name__ == "__main__":
    main()
