"""Item 4.1 (Dec 15 run, braking constants): the left arm's achievable deceleration and jerk in the sim, per joint and at the hand.

    CAP_GB=4 bash experiments/run_capped.sh <log> python experiments/arm_decel_measure.py --out data/logs/arm_decel/<stamp>
    (add --summarize to rebuild the tables from the saved JSON without a simulator)

Method (what is modelled, what is not):
  - Bare robot (RobotSimulator default: models/robot/combined_robot.xml). No beaker, no scene objects, no contacts. The base is held
    still each physics step (base_control.apply_base_velocity with zero velocity), as the loop does for a stopped base.
  - The arm's targets are written to data.ctrl the way the control loop writes them: the bridge's 50 Hz samples (the target reached at
    each 20 ms bridge sample, linearly interpolated between samples per 750 Hz physics step), each target clipped to the joint range,
    plus the gravity feedforward tau_ff / kp (src/gravity_ff.py), recomputed once per 150 Hz tick from the simulator's own pose.
    The right arm is held at its home pose; the grippers at their default ctrl (0). The held beaker (0.2 kg) is NOT in the model.
  - A move runs every joint of its pattern at a constant joint speed for STOP_AFTER_S (0.5 s), then the target is frozen at a bridge
    sample: a stop command. Patterns: one joint alone (0.3 rad/s, each of the 7 joints); joints 1 to 4 together and all 7 together,
    at 0.3 and 0.5 rad/s (0.5 rad/s = the bridge's joint cap).
  - Tool point = the left link 7 body origin (the filter's tool point; BRAKING tool_offset_local_m is zero).
  - Speed, acceleration and jerk are finite differences at the 150 Hz control tick (the rate the filter sees: the primary number). The
    same at 750 Hz physics (the sharpest the servo does, reference only) and the filter's 5-tick acceleration window are reported too.
  - Peak deceleration: the largest slowing of the hand's speed (or of one joint's speed along its move) in the WATCH_S (0.3 s) after the
    stop command. Peak jerk: the largest |da/dt| in the same window. Joints: rad/s^2 and rad/s^3; hand: m/s^2 and m/s^3.
Limits: one stop command per move (a step stop, the hardest command the bridge can send: a smooth ramp needs less). Joint-move
directions are chosen by the room in the range. Poses: the zombie (home) pose and the PLACE OVER pose of seed 1 (left joints at
t = 74.0 s of 20261214_1810_seed1, from its tick.csv). Controller delays beyond the 50 Hz bridge are not modelled. These are sim numbers.
"""

import argparse
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT_ROOT = HERE.parent
sys.path.insert(0, str(PROJECT_ROOT))
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from src import task_config as tc  # noqa: E402
from src.base_control import apply_base_velocity, find_base_dof  # noqa: E402
from src.gravity_ff import ArmGravityFeedforward  # noqa: E402
from src.simulator import RobotSimulator  # noqa: E402

SIDE = "left"
TICK_HZ = 150.0            # control tick (the filter's tick)
BRIDGE_HZ = 50.0           # command bridge rate (COMMAND_BRIDGE_CFG rate_hz)
SETTLE_S = 1.0             # s: hold the start pose with the feedforward before the move
STOP_AFTER_S = 0.5         # s: the move lasts this long, then the stop command
WATCH_S = 0.3              # s: window after the stop in which the peak decel and jerk are taken
TAIL_S = 0.4               # s: recorded after the stop command (the window lies inside it)
WINDOW_TICKS = 5           # the filter's acceleration window (braking.ACCEL_WINDOW_TICKS)
JOINT_SPEED = 0.3          # rad/s: the typical joint speed
FAST_JOINT_SPEED = 0.5     # rad/s: the bridge's joint cap (COMMAND_BRIDGE_CFG max_joint_velocity_rad_s)
# PLACE OVER pose of seed 1: left joints at t = 74.0 s (first PLACE: OVER row), data/logs/filter_hold/20261214_1810_seed1/tick.csv (meas_L1..7)
PLACE_OVER_Q = (0.08044, -0.63576, 0.07264, 1.67919, -0.60639, -0.40452, -0.01753)

PATTERNS = [   # (name, joints moved together (1-based), joint speed rad/s)
    ("hand_prox_0.3", (1, 2, 3, 4), JOINT_SPEED),
    ("hand_prox_0.5", (1, 2, 3, 4), FAST_JOINT_SPEED),
    ("hand_all_0.3", (1, 2, 3, 4, 5, 6, 7), JOINT_SPEED),
    ("hand_all_0.5", (1, 2, 3, 4, 5, 6, 7), FAST_JOINT_SPEED),
]


def poses():
    return {"zombie": tuple(float(v) for v in tc.TASK_CFG["home_q_left"]), "place_over_seed1": PLACE_OVER_Q}


class Rig:
    def __init__(self):
        self.sim = RobotSimulator()
        self.model, self.data = self.sim.model, self.sim.data
        m = self.model
        jid = [m.joint(f"openarm_{SIDE}_joint{i}").id for i in range(1, 8)]
        self.qadr = np.array([m.jnt_qposadr[j] for j in jid])
        self.dadr = np.array([m.jnt_dofadr[j] for j in jid])
        self.lo = np.array([m.jnt_range[j][0] for j in jid])
        self.hi = np.array([m.jnt_range[j][1] for j in jid])
        self.tool_body = m.body(f"openarm_{SIDE}_link7").id
        self.gff = ArmGravityFeedforward.from_model(m)              # ids: left arm 7, left gripper, right arm 7, right gripper
        assert list(self.gff.ids[:7]) == [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{SIDE}_joint{i}_ctrl") for i in range(1, 8)]
        self.right_home = np.array([v for v in tc.TASK_CFG["home_q_right"]], float)
        self.base_dof = find_base_dof(m)
        self.steps_per_tick = int(round(1.0 / (TICK_HZ * m.opt.timestep)))
        self.phys_hz = 1.0 / m.opt.timestep

    def start(self, q0):
        """Reset, left arm at q0, right arm at home, then hold for SETTLE_S with the feedforward (the arm is still at the end)."""
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        d.qpos[self.qadr] = q0
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        for _ in range(int(round(SETTLE_S * TICK_HZ))):
            self.tick(lambda t: np.asarray(q0, float))

    def tick(self, target_fn, record=None):
        """One 150 Hz control tick. The feedforward is read once at the tick start (as the loop does); the left targets follow
        target_fn(t) per physics step. record(t, q_left, tool_xyz) is called after every physics step if given."""
        m, d = self.model, self.data
        ff = self.gff.torques(d) / self.gff.kp                       # one tau_ff / kp per tick, held for its steps
        ids = self.gff.ids
        for _ in range(self.steps_per_tick):
            base = np.zeros(len(ids))
            base[:7] = target_fn(d.time)                              # left arm target (clipped below, as the loop does)
            base[8:15] = self.right_home                              # right arm held at home
            # grippers (ids 7 and 15): ctrl 0, as the simulator's default
            d.ctrl[ids] = np.clip(base, self.gff.lo, self.gff.hi) + ff
            apply_base_velocity(d, self.base_dof, 0.0, 0.0, 0.0)     # base held still
            mujoco.mj_step(m, d)
            if record is not None:
                record(d.time, d.qpos[self.qadr].copy(), d.xpos[self.tool_body].copy())


def run_move(rig, q0, joints, speed):
    """Settle at q0, run the joints at speed (rad/s; the sign follows the room in the range), stop after STOP_AFTER_S. Returns the
    physics-step record."""
    q0 = np.asarray(q0, float)
    rig.start(q0)
    vel = np.zeros(7)
    for j in joints:
        room_up = rig.hi[j - 1] - q0[j - 1]
        room_dn = q0[j - 1] - rig.lo[j - 1]
        sign = 1.0 if room_up >= room_dn else -1.0
        if (sign > 0 and room_up < speed * STOP_AFTER_S + 0.02) or (sign < 0 and room_dn < speed * STOP_AFTER_S + 0.02):
            sign = -sign
        vel[j - 1] = sign * speed
    t_move = rig.data.time
    t_stop = t_move + STOP_AFTER_S
    t_end = t_stop + TAIL_S
    n_b = int(round((t_end - t_move) * BRIDGE_HZ)) + 2
    bridge_t = t_move + np.arange(n_b) / BRIDGE_HZ                    # the bridge samples (50 Hz)
    rel = np.minimum(np.maximum(bridge_t - t_move, 0.0), STOP_AFTER_S)
    cmd = np.clip(q0[None, :] + vel[None, :] * rel[:, None], rig.lo, rig.hi)

    def target_fn(t):
        return np.array([np.interp(t, bridge_t, cmd[:, i]) for i in range(7)])

    times, qs, ps = [], [], []

    def rec(t, q, p):
        times.append(t)
        qs.append(q)
        ps.append(p)

    n_ticks = int(round((t_end - rig.data.time) * TICK_HZ))
    for _ in range(n_ticks):
        rig.tick(target_fn, record=rec)
    return {"t": np.asarray(times), "q": np.asarray(qs), "p": np.asarray(ps), "t_stop": t_stop, "vel": vel, "joints": list(joints), "speed": speed}


def decel_jerk(t, x, h, t_stop, sign=None):
    """Speed and its change from samples x sampled every h seconds at times t: x (N,) gives the signed speed sign * dx/dt (a joint);
    x (N, 3) gives the speed magnitude |dx/dt| (the hand). Returns the peak deceleration (positive, m/s^2 or rad/s^2), the peak |jerk|,
    the pre-stop cruise speed, and the decel of the filter's 5-tick window, all within WATCH_S after the stop command."""
    if x.ndim == 1:
        v = (np.diff(x) / h) * (1.0 if sign is None else sign)
    else:
        v = np.linalg.norm(np.diff(x, axis=0), axis=1) / h
    a = np.diff(v) / h
    j = np.diff(a) / h
    tv, ta, tj = t[1:], t[2:], t[3:]
    w_a = (ta > t_stop) & (ta <= t_stop + WATCH_S)
    w_j = (tj > t_stop - h) & (tj <= t_stop + WATCH_S)
    cruise = v[(tv > t_stop - 0.2) & (tv <= t_stop)]
    dec = float(-a[w_a].min()) if w_a.any() else float("nan")
    jk = float(np.abs(j[w_j]).max()) if w_j.any() else float("nan")
    a5 = (v[WINDOW_TICKS:] - v[:-WINDOW_TICKS]) / (WINDOW_TICKS * h)
    t5 = t[1 + WINDOW_TICKS:]
    w5 = (t5 > t_stop) & (t5 <= t_stop + WATCH_S)
    dec5 = float(-a5[w5].min()) if w5.any() else float("nan")
    return {"peak_decel": dec, "peak_jerk": jk, "cruise": float(np.mean(cruise)) if cruise.size else float("nan"), "decel_5tick": dec5}


def analyse(run, rig):
    t, q, p, t_stop = run["t"], run["q"], run["p"], run["t_stop"]
    spt = rig.steps_per_tick
    idx = np.arange(spt - 1, len(t), spt)                              # the 150 Hz tick samples (last physics step of each tick)
    hT, hP = spt / rig.phys_hz, 1.0 / rig.phys_hz
    out = {"hand": {"tick": decel_jerk(t[idx], p[idx], hT, t_stop), "phys": decel_jerk(t, p, hP, t_stop)}, "joints": {}}
    for j in run["joints"]:
        k = j - 1
        sg = float(np.sign(run["vel"][k]))
        out["joints"][f"J{j}"] = {"tick": decel_jerk(t[idx], q[idx, k], hT, t_stop, sign=sg),
                                  "phys": decel_jerk(t, q[:, k], hP, t_stop, sign=sg)}
    return out


def run_all(poses_dict):
    rig = Rig()
    results = []
    for pname, q0 in poses_dict.items():
        for j in range(1, 8):
            run = run_move(rig, q0, [j], JOINT_SPEED)
            a = analyse(run, rig)
            results.append({"pose": pname, "run": f"J{j}", "kind": "joint", "speed": JOINT_SPEED, **a})
            print(pname, f"J{j}", a["joints"][f"J{j}"]["tick"], flush=True)
        for name, js, sp in PATTERNS:
            run = run_move(rig, q0, list(js), sp)
            a = analyse(run, rig)
            results.append({"pose": pname, "run": name, "kind": "hand", "speed": sp, **a})
            print(pname, name, a["hand"]["tick"], flush=True)
    return results


def summarise(results):
    rows = []
    for r in results:
        if r["kind"] == "hand":
            k = r["hand"]
            rows.append(f"| {r['pose']} | {r['run']} | hand (tool point) | {k['tick']['cruise']:.3f} m/s | {k['tick']['peak_decel']:.2f} | "
                        f"{k['tick']['peak_jerk']:.1f} | {k['tick']['decel_5tick']:.2f} | {k['phys']['peak_decel']:.2f} | {k['phys']['peak_jerk']:.1f} |")
        else:
            k = r["joints"][r["run"]]
            rows.append(f"| {r['pose']} | {r['run']} | joint | {abs(k['tick']['cruise']):.3f} rad/s | {k['tick']['peak_decel']:.2f} | "
                        f"{k['tick']['peak_jerk']:.1f} | {k['tick']['decel_5tick']:.2f} | {k['phys']['peak_decel']:.2f} | {k['phys']['peak_jerk']:.1f} |")
    lines = ["| pose | run | what | cruise | peak decel 150 Hz | peak jerk 150 Hz | decel 5-tick 150 Hz | peak decel 750 Hz | peak jerk 750 Hz |",
             "|---|---|---|---|---|---|---|---|---|"] + rows
    hand = [r for r in results if r["kind"] == "hand"]
    hd = [r["hand"]["tick"]["peak_decel"] for r in hand]
    hj = [r["hand"]["tick"]["peak_jerk"] for r in hand]
    summ = {"hand_decel_150_min": float(np.nanmin(hd)), "hand_decel_150_median": float(np.nanmedian(hd)), "hand_decel_150_max": float(np.nanmax(hd)),
            "hand_jerk_150_min": float(np.nanmin(hj)), "hand_jerk_150_median": float(np.nanmedian(hj)), "hand_jerk_150_max": float(np.nanmax(hj)),
            "hand_decel_750_min": float(np.nanmin([r["hand"]["phys"]["peak_decel"] for r in hand])),
            "hand_jerk_750_min": float(np.nanmin([r["hand"]["phys"]["peak_jerk"] for r in hand]))}
    return lines, summ


def write_atomic(path, text):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="output folder (created)")
    ap.add_argument("--summarize", action="store_true", help="rebuild the tables from <out>/measure.json only")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if args.summarize:
        results = json.loads((out / "measure.json").read_text())["results"]
    else:
        results = run_all(poses())
        write_atomic(out / "measure.json", json.dumps({"results": results, "poses": {k: list(v) for k, v in poses().items()}}, indent=1))
    lines, summ = summarise(results)
    write_atomic(out / "measure_table.md", "\n".join(lines) + "\n")
    write_atomic(out / "summary.json", json.dumps(summ, indent=1))
    print("\n".join(lines))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
