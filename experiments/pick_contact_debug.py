"""One-off debug of the seed-3 pick (perception on, truth grasp, row M861): the finger pads against the beaker from 84 s to 89 s.

Read-only: it wraps the pipeline run (experiments/pipeline_pick_place_run.py) and adds one extra source that reads the simulator each
control tick. It changes no physics and no run output except its own file. Run it the same way as the pipeline run:

    bash experiments/run_capped.sh <log> .venv/bin/python experiments/pick_contact_debug.py --seed 3 --out data/pick_end_20261215/s3_debug --perception

Writes <out>/pick_contacts.csv: one row per control tick in the window, with the beaker's pose and tilt, each finger pad's horizontal
distance from the beaker's axis and its height above the beaker's base, the number and normal force of the contacts between the beaker
and each finger, and the list of those contacts (finger geom, beaker wall, normal force, contact point).
"""
import csv
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import experiments.pipeline_pick_place_run as P  # noqa: E402
from src.mpvi_modules import TRACE  # noqa: E402  (read-only: the routine's own trace)
from src.sag_layer import SAG_TRACE  # noqa: E402  (read-only: the sag correction)
from src.control_loop import SERVO_LOG, BRIDGE_ACCEPTED_LOG, BRIDGE_TAKE, BRIDGE_TRACE, CMD_CHAIN  # noqa: E402  (read-only: the gravity offset the loop applied this tick; the bridge's output before the sag trim)

T0_S, T1_S = 81.0, 89.0      # s: the window (the seed-3 log: CLOSE at 85.54 s, UP at 86.55 s, the drop at 87.12 s)
PADS = {"pad_a": "openarm_left_left_finger_collision", "pad_b": "openarm_left_right_finger_collision"}


def make_debug(model, data, out_path):
    """The extra source: a per-tick reader of the simulator that writes its rows once the window is over."""
    pad_geoms = {k: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name) for k, name in PADS.items()}
    beaker_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "task_beaker")
    beaker_site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "beaker_base")
    beaker_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body}
    ctrl_ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"left_joint{i}_ctrl") for i in range(1, 8)]   # read-only: the actuators' control values
    rows = []
    state = {"written": False}
    force6 = np.zeros(6)

    def geom_name(g):
        return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"

    def step(obs):
        t = float(obs["time"])
        if T0_S <= t <= T1_S:
            base = np.array(data.site_xpos[beaker_site])
            zax = data.xmat[beaker_body].reshape(3, 3)[:, 2]
            row = {"t": round(t, 3), "beaker_x": round(float(base[0]), 4), "beaker_y": round(float(base[1]), 4),
                   "beaker_z": round(float(base[2]), 4), "tilt_deg": round(float(np.degrees(np.arccos(np.clip(zax[2], -1.0, 1.0)))), 2)}
            for k, g in pad_geoms.items():
                p = np.array(data.geom_xpos[g])
                row[f"{k}_dist_from_axis_mm"] = round(1000.0 * float(np.linalg.norm(p[:2] - base[:2])), 2)
                row[f"{k}_z_above_base_mm"] = round(1000.0 * float(p[2] - base[2]), 2)
            contacts = []
            per_pad = {k: 0.0 for k in pad_geoms}
            for i in range(data.ncon):
                c = data.contact[i]
                if c.geom1 in beaker_geoms:
                    wall, other = c.geom1, c.geom2
                elif c.geom2 in beaker_geoms:
                    wall, other = c.geom2, c.geom1
                else:
                    continue
                mujoco.mj_contactForce(model, data, i, force6)
                for k, g in pad_geoms.items():
                    if other == g:
                        per_pad[k] += float(force6[0])
                contacts.append(f"{geom_name(other)}<->{geom_name(wall)} fn={force6[0]:.2f}N at ({c.pos[0]:.4f},{c.pos[1]:.4f},{c.pos[2]:.4f})")
            for k in pad_geoms:
                row[f"{k}_normal_N"] = round(per_pad[k], 3)
            row["n_beaker_contacts"] = len(contacts)
            row["contacts"] = " | ".join(contacts)
            # the routine's own trace of the left arm (read-only): the waypoint's label, the reference pad position, the measured pad, the error, the sag correction
            tr = TRACE.get("left") or {}
            row["routine_label"] = tr.get("label")
            for key in ("ref", "meas"):
                v = tr.get(key)
                for k2, ax in zip(("x", "y", "z"), range(3)):
                    row[f"routine_{key}_{k2}"] = None if v is None else round(float(v[ax]), 5)
            row["routine_err_mm"] = None if tr.get("err") is None else round(1000.0 * float(tr["err"]), 2)
            row["routine_frozen"] = tr.get("frozen")
            # the IK's own frame error this tick (mink's 6-vector before the step, logged as is; c0-2 and c3-5 are the two halves)
            ike = tr.get("ik_err")
            for i in range(6):
                row[f"ik_err_c{i}"] = None if ike is None else round(float(ike[i]), 6)
            row["ik_pos_norm_mm"] = None if ike is None else round(1000.0 * float(np.linalg.norm(ike[:3])), 2)
            row["ik_rot_norm_deg"] = None if ike is None else round(float(np.degrees(np.linalg.norm(ike[3:]))), 3)
            # the pad centre the IK's own model gives for the command it sent (before this tick's step), and its distance from the measured pad
            ikp = tr.get("ik_pad")
            for k2, ax in zip(("x", "y", "z"), range(3)):
                row[f"ik_pad_{k2}"] = None if ikp is None else round(float(ikp[ax]), 5)
            meas_p = tr.get("meas")
            row["ik_pad_minus_meas_mm"] = None if (ikp is None or meas_p is None) else round(1000.0 * float(np.linalg.norm(np.asarray(ikp) - np.asarray(meas_p))), 2)
            # the same tick from the live simulator and from the routine's scratch state, and the IK's own TCP (logging only)
            for key in ("live_pad", "live_tcp", "scratch_tcp", "ik_tcp", "live_base", "scratch_base"):
                v = tr.get(key)
                for k2, ax in zip(("x", "y", "z"), range(3)):
                    row[f"{key}_{k2}"] = None if v is None else round(float(v[ax]), 5)
            lt, st_ = tr.get("live_tcp"), tr.get("scratch_tcp")
            row["live_minus_scratch_tcp_mm"] = None if (lt is None or st_ is None) else round(1000.0 * float(np.linalg.norm(np.asarray(lt) - np.asarray(st_))), 2)
            it = tr.get("ik_tcp")
            row["ik_minus_live_tcp_mm"] = None if (it is None or lt is None) else round(1000.0 * float(np.linalg.norm(np.asarray(it) - np.asarray(lt))), 2)
            # the IK's command before and after this tick's step, the measured joints and the actuator control (7 each; logging only)
            for key in ("q_pre", "q_post", "sensed_q", "ctrl_q"):
                v = tr.get(key)
                for i in range(7):
                    row[f"{key}_j{i+1}"] = None if v is None else round(float(v[i]), 5)
            lb, sb = tr.get("live_base"), tr.get("scratch_base")
            row["live_minus_scratch_base_mm"] = None if (lb is None or sb is None) else round(1000.0 * float(np.linalg.norm(np.asarray(lb) - np.asarray(sb))), 2)
            sag = SAG_TRACE.get("left") or {}
            corr = sag.get("p")
            for k2, ax in zip(("x", "y", "z"), range(3)):
                row[f"sag_corr_{k2}_mm"] = None if corr is None else round(1000.0 * float(corr[ax]), 3)
            for i in range(7):
                row[f"ctrl_left_joint{i+1}"] = round(float(data.ctrl[ctrl_ids[i]]), 5)
            ff = SERVO_LOG.get("tau_ff")
            for i in range(7):
                row[f"ff_off_left_joint{i+1}_rad"] = None if ff is None else round(float(ff[i]), 5)
            # the joint-space sag trim added to the source's targets, and the bridge's output it starts from (both read-only)
            sq = sag.get("q")
            bl = BRIDGE_ACCEPTED_LOG.get("limited_L")
            for i in range(7):
                row[f"sag_trim_left_joint{i+1}_rad"] = None if sq is None else round(float(sq[i]), 5)
                row[f"bridge_left_joint{i+1}_rad"] = None if bl is None else round(float(bl[i]), 5)
            rows.append(row)
        if t > T1_S and not state["written"]:
            state["written"] = True
            tmp = f"{out_path}.tmp"
            with open(tmp, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["t"])
                w.writeheader()
                w.writerows(rows)
            Path(tmp).replace(out_path)
            print(f"[pick_contact_debug] wrote {len(rows)} rows to {out_path}", flush=True)
            # the bridge trace in the same window (read-only): the source's target, the buffered target, the bridge's target and its command before each update
            brows = []
            for tt, s, q, qc in BRIDGE_TAKE:
                if T0_S <= tt <= T1_S:
                    r_ = {"t": round(tt, 4), "kind": "take", "side": s, "factor": None, "rule": None}
                    for i in range(7):
                        r_[f"src_j{i+1}"] = round(float(q[i]), 5)
                        r_[f"buf_j{i+1}"] = round(float(qc[i]), 5)
                        r_[f"tgt_j{i+1}"] = None
                        r_[f"before_j{i+1}"] = None
                    brows.append(r_)
            for tt, s, tgt, before, fac, rule in BRIDGE_TRACE:
                if T0_S <= tt <= T1_S:
                    r_ = {"t": round(tt, 4), "kind": "update", "side": s, "factor": round(fac, 5), "rule": rule}
                    for i in range(7):
                        r_[f"src_j{i+1}"] = None
                        r_[f"buf_j{i+1}"] = None
                        r_[f"tgt_j{i+1}"] = round(float(tgt[i]), 5)
                        r_[f"before_j{i+1}"] = round(float(before[i]), 5)
                    brows.append(r_)
            btmp = out_path.with_name("bridge_trace.csv.tmp")
            with open(btmp, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(brows[0].keys()) if brows else ["t"])
                w.writeheader()
                w.writerows(brows)
            btmp.replace(out_path.with_name("bridge_trace.csv"))
            print(f"[pick_contact_debug] wrote {len(brows)} bridge rows", flush=True)
            # every arm target at each stage between the sources and the sag layer, in the window (logging only)
            crows = []
            for tt, s, stage, src_name, q, rel in CMD_CHAIN:
                if T0_S <= tt <= T1_S:
                    r_ = {"t": round(tt, 4), "side": s, "stage": stage, "source": src_name, "relax_active": rel}
                    for i in range(7):
                        r_[f"j{i+1}"] = round(float(q[i]), 5)
                    crows.append(r_)
            ctmp = out_path.with_name("chain.csv.tmp")
            with open(ctmp, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(crows[0].keys()) if crows else ["t", "side"])
                w.writeheader()
                w.writerows(crows)
            ctmp.replace(out_path.with_name("chain.csv"))
            print(f"[pick_contact_debug] wrote {len(crows)} chain rows", flush=True)
            # every call of the sag layer in the window: the targets in, the command out, the dq and the previous command (logging only)
            from src.sag_layer import SAG_IO
            srows = []
            for e_ in SAG_IO:
                if T0_S <= e_["t"] <= T1_S:
                    r_ = {"t": round(e_["t"], 4), "side": e_["side"]}
                    for i in range(7):
                        r_[f"q_in_j{i+1}"] = round(float(e_["q_in"][i]), 5)
                        r_[f"q_out_j{i+1}"] = round(float(e_["q_out"][i]), 5)
                        r_[f"dq_j{i+1}"] = round(float(e_["dq"][i]), 5)
                        r_[f"prev_j{i+1}"] = None if e_["prev"] is None else round(float(e_["prev"][i]), 5)
                    srows.append(r_)
            stmp = out_path.with_name("sag_io.csv.tmp")
            with open(stmp, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(srows[0].keys()) if srows else ["t", "side"])
                w.writeheader()
                w.writerows(srows)
            stmp.replace(out_path.with_name("sag_io.csv"))
            print(f"[pick_contact_debug] wrote {len(srows)} sag rows", flush=True)
            # every write to the IK's command made outside its step (the reset at a skill start, the speed cap, ...), in the window and the ones with no clock
            from src.mink_arm import RESEED_LOG
            rrows = []
            for e_ in RESEED_LOG:
                if e_["t"] is None or T0_S <= e_["t"] <= T1_S:
                    r_ = {"t": None if e_["t"] is None else round(float(e_["t"]), 4), "where": e_["where"]}
                    for i in range(7):
                        r_[f"before_j{i+1}"] = None if e_["before"] is None else round(float(e_["before"][i]), 5)
                        r_[f"after_j{i+1}"] = round(float(e_["after"][i]), 5)
                    rrows.append(r_)
            rtmp = out_path.with_name("reseed_log.csv.tmp")
            with open(rtmp, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rrows[0].keys()) if rrows else ["t", "where"])
                w.writeheader()
                w.writerows(rrows)
            rtmp.replace(out_path.with_name("reseed_log.csv"))
            print(f"[pick_contact_debug] wrote {len(rrows)} reseed rows", flush=True)
        return None

    return {"name": "pick debug", "step": step}


def main():
    orig_run_episode = P.run_episode

    def run_with_debug(task, model, data, out_dir, extra_sources, **kw):
        def both(m, d):
            sources = dict(extra_sources(m, d))
            sources["pick debug"] = make_debug(m, d, Path(out_dir) / "pick_contacts.csv")
            return sources
        return orig_run_episode(task, model, data, out_dir=out_dir, extra_sources=both, **kw)

    P.run_episode = run_with_debug
    return P.main()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
