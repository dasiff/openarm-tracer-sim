"""Read only: the elbow height the guard computes (ElbowGuard.elbow_z, its own code path) and the model's forward kinematics (xanchor of joint 4),
for both arms, at logged ticks of the guard-on probe; and at the guard-off probe's grasp pose."""
import csv, math, sys
import numpy as np
import mujoco
sys.path.insert(0, "/home/vboxuser/projects/openarm-tracer-sim")
from src.task_beaker_hotplate import load_task
from src.robot_helpers import arm_ids
from src.elbow_guard import ElbowGuard
from src.task_config import ELBOW_GUARD_CFG
sim = load_task(cameras=False)
m, d = sim.model, sim.data
bj = m.joint("base_float").qposadr[0]
pj = int(m.jnt_qposadr[m.joint("pedestal_joint").id])
qadr = {s: arm_ids(m, s)["qadr"] for s in ("left", "right")}
guard = ElbowGuard(m, ("left", "right"), qadr, pj)
MIN = ELBOW_GUARD_CFG["min_joint_z_m"]
def load_ep(path):
    return list(csv.DictReader(open(path)))
def at(ep, t):
    return min(ep, key=lambda r: abs(float(r["sim_time"]) - t))
def pose_qpos(e, which):
    q = d.qpos.copy()
    yaw = math.radians(float(e["base_yaw_deg"]))
    q[bj:bj + 2] = [float(e["base_x"]), float(e["base_y"])]
    q[bj + 2] = 0.1527                                  # the settled base height (the probe log: "Settled at z=0.1527"), not the XML start height
    q[bj + 3:bj + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    return q
def arm_q(e, side, kind):
    pre = "left" if side == "left" else "right"
    if kind == "meas":
        return np.array([float(e[f"{pre}_joint{j+1}"]) for j in range(7)])
    return np.array([float(e[f"cmd_{pre}_joint{j+1}"]) for j in range(7)])
def report(label, e, ped_cmd):
    qpos = pose_qpos(e, "meas")
    ped_meas = float(e["pedestal_m"])
    out = {}
    for side in ("left", "right"):
        for kind in ("meas", "cmd"):
            q = arm_q(e, side, kind)
            qpos_s = qpos.copy()
            qpos_s[qadr[side]] = arm_q(e, side, "meas")          # the rest of the state: measured
            g_cmd_ped = guard.elbow_z(qpos_s, side, q, ped_cmd)  # guard's own code path, command pedestal
            g_meas_ped = guard.elbow_z(qpos_s, side, q, ped_meas)
            d.qpos[:] = qpos_s
            d.qpos[qadr[side]] = q
            d.qpos[pj] = ped_cmd
            mujoco.mj_forward(m, d)
            fk = float(d.xanchor[m.joint(f"openarm_{side}_joint4").id][2])
            out[(side, kind)] = (g_cmd_ped, g_meas_ped, fk)
    print(f"{label}: t={float(e['sim_time']):.2f} pedestal measured {ped_meas:.4f} command {ped_cmd:.4f} (guard min {MIN})")
    for side in ("left", "right"):
        for kind in ("meas", "cmd"):
            g1, g2, fk = out[(side, kind)]
            print(f"   {side:5s} joints={kind:4s}: guard(elbow_z, ped cmd) {g1:.4f} m | guard(ped measured) {g2:.4f} m | model FK (xanchor joint4) {fk:.4f} m | guard-FK {1000*(g1-fk):+.3f} mm | clamp? {'YES' if g1 < MIN else 'no'}")
ep_on = load_ep("data/logs/in_probe_20261108/episode/episode_log.csv")
for t in (67.39, 67.65, 68.65):
    e = at(ep_on, t)
    report("GUARD ON probe", e, float(e["cmd_pedestal"]))
ep_off = load_ep("data/logs/guardoff_probe_20261108/episode/episode_log.csv")
rows_off = list(csv.DictReader(open("data/logs/guardoff_probe_20261108/in_probe.csv")))
down_end = [r for r in rows_off if r["phase"].startswith("2/3 PICK: DOWN")][-1]
e = at(ep_off, float(down_end["t"]))
print("GUARD OFF probe at DOWN end (grasp pose), pad z", round(float(down_end["pad_z"]), 4))
report("GUARD OFF probe", e, float(e["cmd_pedestal"]))
lows = []
for r in ep_off:
    t = float(r["sim_time"])
    if 67.65 <= t <= 71.4:
        lows.append(float(r["left_joint1"]) if False else t)
# minimum guard-metric elbow height over the DOWN window of the guard-off run (measured joints, command pedestal)
mins = []
for r in ep_off:
    t = float(r["sim_time"])
    if 67.65 <= t <= 71.4 and int(float(t) * 100) % 25 == 0:
        qpos = pose_qpos(r, "meas"); qpos[qadr["left"]] = arm_q(r, "left", "meas")
        mins.append((guard.elbow_z(qpos, "left", arm_q(r, "left", "meas"), float(r["cmd_pedestal"])), t))
print("GUARD OFF DOWN window, lowest left elbow (guard metric, measured joints):", round(min(mins)[0], 4), "at t", round(min(mins)[1], 2))
