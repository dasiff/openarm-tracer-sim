"""Blocked arm, then release (head-to-head item 3, SF-139, 2026-11-26). Test and analysis only; no source change.

Warm-up (1.5 s, not measured): both arms are driven to the home pose with the gravity offset, and the physics runs, so the free base settles
on its spawn (the loop does the same, control_loop warmup_s). The settled left pose is the test's home pose.

Phase 1 (held, --hold-s seconds): the left arm's measured joints are held still at that pose (pinned again after each physics step, as
cmd_heldstill in climb_static.py holds them). The bridge is emulated (sag_solver_free_test.BridgeEmu). The source target is unreachable:
home plus a constant +0.01 rad on joint 3 (--unreachable), or a zero-mean sweep of joints 1 and 2 (the control).
Phase 2 (release, --after-s seconds): the left arm is no longer pinned; the physics runs and the arm moves toward the target.

Both arms get the loop's control at every tick: the bridge output (left) or the home pose (right), plus the gravity offset tau_ff / kp (the
nominal copy of the model, as the loop does). The right arm stays at home in both phases.

Reported (per run, JSON): the largest correction |C_p| (mm) and |C_r| (mrad) in phase 1, its value 2 s before the end of phase 1, whether it
still grows in the last 2 s of phase 1, the clip ticks (|C_p| at 40 mm or |C_r| at 100 mrad, the hand clip of PICK_PLACE_CFG); after the release:
the hand error (pad of REF minus pad of the measured left joints, mm), the largest overshoot past the target (mm, along the direction of the
move), the time the hand stays more than 1 mm past the target, and the clip ticks.

    python experiments/sag_blocked_arm.py --rule measure|nudge --correction on|off [--unreachable] [--hold-s 10] [--after-s 10] --out PREFIX
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import mujoco
from scipy.spatial.transform import Rotation
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "experiments"))

NOMINAL = 1.0 / 150.0
WARMUP_S = 1.5


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--rule", required=True, choices=["measure", "nudge"])
    ap.add_argument("--correction", required=True, choices=["on", "off"])
    ap.add_argument("--unreachable", action="store_true")
    ap.add_argument("--hold-s", type=float, default=10.0)
    ap.add_argument("--after-s", type=float, default=10.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)

    from src.task_config import SAG_LAYER_CFG, PICK_PLACE_CFG, TASK_CFG
    SAG_LAYER_CFG["rule"] = a.rule
    SAG_LAYER_CFG["enabled"] = a.correction == "on"
    clip_pos = float(PICK_PLACE_CFG["sag_max_m"])
    clip_rot = float(PICK_PLACE_CFG["sag_max_rad"])

    from experiments_loader import load
    from src import gravity_ff
    from src.robot_helpers import arm_ids
    from src.bridge_clamp import buffer_limits
    from src.sag_layer import SagLayer
    import sag_solver_free_test as T_

    model, data = load()
    gff = gravity_ff.ArmGravityFeedforward.from_model(model)
    ids = arm_ids(model, "left")
    idr = arm_ids(model, "right")
    qadr = np.asarray(ids["qadr"])
    qadr_r = np.asarray(idr["qadr"])
    jnt = np.asarray(ids["jnt"])
    acts = np.array([[i for i in range(model.nu) if model.actuator_trnid[i, 0] == j][0] for j in jnt])
    acts_r = np.array([[i for i in range(model.nu) if model.actuator_trnid[i, 0] == j][0] for j in idr["jnt"]])
    steps = int(round(NOMINAL / model.opt.timestep))

    # warm-up: both arms driven to home with the gravity offset; the free base settles; the settled left pose is the test's home
    HOME0 = np.asarray(TASK_CFG["home_q_left"], float)
    HOME_R0 = np.asarray(TASK_CFG["home_q_right"], float)
    data.qpos[qadr] = HOME0
    data.qpos[qadr_r] = HOME_R0
    mujoco.mj_forward(model, data)
    for _ in range(int(round(WARMUP_S / NOMINAL))):
        off = gff.torques(data) / gff.kp
        data.ctrl[acts] = HOME0 + off[0:7]
        data.ctrl[acts_r] = HOME_R0 + off[8:15]
        for _s in range(steps):
            mujoco.mj_step(model, data)
    HOME = np.asarray(data.qpos[qadr], float).copy()
    HOME_R = np.asarray(data.qpos[qadr_r], float).copy()

    layer = SagLayer(model, data, "left", HOME)
    lo, hi = buffer_limits(model.jnt_range[jnt, 0], model.jnt_range[jnt, 1])
    emu = T_.BridgeEmu(HOME, lo, hi)
    n_hold = int(round(a.hold_s / NOMINAL))
    n_after = int(round(a.after_s / NOMINAL))

    rec = {"t": [], "phase": [], "cp": [], "cr": [], "err_mm": [], "err_mrad": [], "pad_meas": [], "pad_ref": []}
    for k in range(n_hold + n_after):
        t = k * NOMINAL
        held = k < n_hold
        if a.unreachable:
            src = HOME + np.array([0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0])      # the constant unreachable offset on joint 3 (rad)
        else:
            src = HOME + np.array([0.03 * np.sin(0.05 * k), 0.02 * np.cos(0.05 * k), 0, 0, 0, 0, 0])
        cmd = layer.correct(src, data, t, NOMINAL)
        emu.take(cmd)
        if k % 3 == 0:
            emu.update()
            layer.observe(emu.out, t, False)
        off = gff.torques(data) / gff.kp                                  # both arms' gravity offsets at this pose (left 0-6, right 8-14)
        data.ctrl[acts] = emu.out + off[0:7]
        data.ctrl[acts_r] = HOME_R + off[8:15]
        layer.set_applied_offset(off[0:7])
        for _s in range(steps):
            mujoco.mj_step(model, data)
        if held:                                                          # the hold: the left arm stays at its pose (pinned after the step)
            data.qpos[qadr] = HOME
            data.qvel[np.asarray(ids["vadr"])] = 0.0
            mujoco.mj_forward(model, data)
        # records (after the tick): the hand error against REF (the layer's stored reference) and the correction
        q_meas = np.asarray(data.qpos[qadr], float)
        ref = layer.refs[-1][1] if layer.refs else q_meas
        pad_m, R_m = layer.arm.pad_pose(data)
        pad_r, R_r = layer._pose(data.qpos, np.asarray(ref, float))
        rot = np.linalg.norm(Rotation.from_matrix(R_m.T @ R_r).as_rotvec())
        rec["t"].append(t)
        rec["phase"].append("hold" if held else "release")
        rec["cp"].append(float(np.linalg.norm(layer.C["p"])))
        rec["cr"].append(float(np.linalg.norm(layer.C["r"])))
        rec["err_mm"].append(float(1e3 * np.linalg.norm(pad_r - pad_m)))
        rec["err_mrad"].append(float(1e3 * rot))
        rec["pad_meas"].append(pad_m.tolist())
        rec["pad_ref"].append(pad_r.tolist())

    t = np.asarray(rec["t"])
    ph = np.asarray(rec["phase"])
    cp, cr = np.asarray(rec["cp"]), np.asarray(rec["cr"])
    err = np.asarray(rec["err_mm"])
    hold = ph == "hold"
    rel = ph == "release"
    n_h = int(hold.sum())
    back = int(round(2.0 / NOMINAL))
    res = {"rule": a.rule, "correction": a.correction, "unreachable": a.unreachable, "hold_s": a.hold_s, "after_s": a.after_s,
           "clip_pos_mm": 1e3 * clip_pos, "clip_rot_mrad": 1e3 * clip_rot}
    res["hold_max_cp_mm"] = round(1e3 * cp[hold].max(), 3)
    res["hold_max_cr_mrad"] = round(1e3 * cr[hold].max(), 3)
    res["hold_cp_end_mm"] = round(1e3 * cp[n_h - 1], 3)
    res["hold_cr_end_mrad"] = round(1e3 * cr[n_h - 1], 3)
    if n_h > back:
        res["hold_cp_2s_before_end_mm"] = round(1e3 * cp[n_h - 1 - back], 3)
        res["hold_grows_in_last_2s"] = bool(cp[n_h - back:n_h].max() > cp[n_h - 1 - back] * 1.05 + 1e-6)
    res["hold_clip_ticks"] = int(np.sum((cp[hold] >= 0.999 * clip_pos) | (cr[hold] >= 0.999 * clip_rot)))
    res["hold_err_end_mm"] = round(float(err[n_h - 1]), 3)
    if rel.any():
        pad_m = np.asarray(rec["pad_meas"])
        pad_r = np.asarray(rec["pad_ref"])
        tgt = pad_r[-1]                                                  # the reference at the end of the run (the target)
        start = pad_m[n_h]
        u = tgt - start
        nu_ = float(np.linalg.norm(u))
        u = u / nu_ if nu_ > 1e-9 else np.array([0.0, 0.0, 1.0])
        past = (pad_m[rel] - tgt) @ u                                     # positive = past the target, along the direction of the move
        res["release_target_move_mm"] = round(1e3 * nu_, 3)
        res["release_overshoot_mm"] = round(1e3 * max(0.0, float(past.max())), 3)
        res["release_time_over_1mm_s"] = round(float((past > 1e-3).sum()) * NOMINAL, 3)
        res["release_err_max_mm"] = round(float(err[rel].max()), 3)
        res["release_err_end_mm"] = round(float(err[-1]), 3)
        res["release_cp_max_mm"] = round(1e3 * cp[rel].max(), 3)
        res["release_cp_end_mm"] = round(1e3 * cp[-1], 3)
        res["release_clip_ticks"] = int(np.sum((cp[rel] >= 0.999 * clip_pos) | (cr[rel] >= 0.999 * clip_rot)))
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez(str(out) + ".npz", t=t, phase=ph, cp=cp, cr=cr, err_mm=err, err_mrad=np.asarray(rec["err_mrad"]))
    tmp = Path(str(out) + ".json.tmp")
    tmp.write_text(json.dumps(res, indent=1))
    tmp.replace(Path(str(out) + ".json"))
    print(json.dumps(res), flush=True)


if __name__ == "__main__":
    main(sys.argv[1:])
