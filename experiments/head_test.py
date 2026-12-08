"""
Targeted test of the torso camera's pan-tilt neck (camera-head task, neck geometry of David's 2026-12-07 numbers, built 2026-12-08; PROVISIONAL, sim only).
Values: robot_specs.HEAD_CFG and EAGLE_BODY_SPECS (rows M456 to M462).

    MUJOCO_GL=egl python experiments/head_test.py

a. Limits: pan -90 to +90 deg; tilt 0 (camera level) to 82 deg BELOW LEVEL (David: "at least level", "65 deg down" as the joint reading +17); a command outside them is refused.
b. Home pose: the working pose (pan 0, tilt 33 deg, so the camera looks 50 deg below level) is held with no control loop: from the model's own
   start, the encoders read the working pose after 2 s with no command (0.1 deg).
c. Camera pose from the encoder readings matches the simulator's true camera pose within 1 mm and 0.1 deg at five pan / tilt settings
   (the readings are the joint angles rounded to 4096 counts per turn, so the match is set by that rounding).
d. A commanded move respects the speed limit: the setpoint's peak speed is at most 60 deg/s, and the real joints' peak speed is at most
   60 deg/s plus 5 % (the servo lags the setpoint).
e. Mass: the neck's parts weigh the CAD record's total (servos 0.023 kg each; printed and aluminium parts from their volumes; camera 0.25 kg placeholder; row M465).
f. The optical centre is fixed on the tilt part: in the tilt part's own frame the camera position does not change while the head pans and tilts
   (1 mm at most).
g. The camera's axes (torso frame): at the working pose the forward direction is 50 deg below level; at tilt zero it is 17 deg below level; at
   tilt -17 it is level; at pan 20 / tilt 40 the forward direction is where it should be (0.1 deg each).
h. No neck box overlaps the plate at the tilt range's ends (pan 0): the plate against the tilt bracket and the camera box (distances at least 0).

Exit code 0 if every check passes. Writes nothing under data/.
"""

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import head as H                     # noqa: E402
from src import robot_specs as rs             # noqa: E402
from src.simulator import RobotSimulator      # noqa: E402

DT = rs.SIMULATION_TIMESTEP
HOME_TILT = rs.HEAD_CFG["home_tilt_below_level_deg"]          # degrees below level (50)
HOME_JOINT = H.tilt_joint_from_below_level(HOME_TILT)          # the tilt joint reads this at the working pose (33)
TILT_RANGE = rs.HEAD_CFG["tilt_below_level_range_deg"]        # degrees below level (0 to 82)
def below(rd):
    """Pan and tilt readings (deg) with the tilt joint shown as degrees below level."""
    return [float(rd[0]), H.tilt_below_level_from_joint(float(rd[1]))]


def dof_adr(model):
    """The head joints' velocity addresses (pan, tilt): qvel is indexed by degree of freedom, not by qpos."""
    jp, jt, _, _ = H.head_ids(model)
    return int(model.jnt_dofadr[jp]), int(model.jnt_dofadr[jt])


def settle(sim, ctrl_fn, seconds):
    """Steps the physics for `seconds`, writing the head's servo ctrl from `ctrl_fn()` before every step. Returns the peak joint speed (deg/s)."""
    m, d = sim.model, sim.data
    pan_a, tilt_a = H.head_ids(m)[2], H.head_ids(m)[3]
    vp, vt = dof_adr(m)
    peak = 0.0
    for _ in range(int(round(seconds / DT))):
        ctrl_pan, ctrl_tilt = ctrl_fn()
        d.ctrl[pan_a], d.ctrl[tilt_a] = ctrl_pan, ctrl_tilt
        mujoco.mj_step(m, d)
        peak = max(peak, abs(d.qvel[vp]), abs(d.qvel[vt]))
    return np.degrees(peak)


def new_sim():
    return RobotSimulator(cameras=rs.CAMERA_SPECS, pedestal_lift=rs.PEDESTAL_SPECS, face=False, battery=True)


def main():
    results = []
    sim = new_sim()
    m, d = sim.model, sim.data
    cam = m.camera("eagle_cam").id
    jp, jt, ap_id, at_id = H.head_ids(m)
    d.ctrl[m.actuator(rs.PEDESTAL_SPECS["actuator_name"]).id] = rs.PEDESTAL_SPECS["target_height"]    # the pedestal holds its default height (ctrl 0 would lower it)

    # a. joint ranges and limits
    print("a. joint ranges and limits")
    rp, rt = np.degrees(m.jnt_range[jp]), np.degrees(m.jnt_range[jt])
    rt_below = [H.tilt_below_level_from_joint(x) for x in rt]
    ok_a = np.allclose(rp, rs.HEAD_CFG["pan_range_deg"], atol=1e-6) and np.allclose(rt_below, TILT_RANGE, atol=1e-6)
    ctl = H.HeadController()
    refused = 0
    for bad in ((0.0, 83.0), (0.0, -1.0), (91.0, 0.0), (-91.0, 0.0)):
        try:
            ctl.command(*bad)
        except ValueError:
            refused += 1
    ok_a = ok_a and refused == 4
    print(f"   pan range {rp.round(3).tolist()} deg, tilt range {np.round(rt_below, 3).tolist()} deg below level; out-of-range commands refused: {refused} of 4")
    results.append(("a ranges and limits", ok_a))

    # b. home pose
    print("b. home pose")
    home_ref = np.degrees([m.qpos0[m.jnt_qposadr[jp]], m.qpos0[m.jnt_qposadr[jt]]])
    settle(sim, lambda: (0.0, 0.0), 2.0)              # no command: the servos are at zero offset (the working pose)
    rd = np.degrees(H.read_encoders(m, d))
    ok_b = np.allclose(home_ref, [0.0, HOME_JOINT], atol=1e-9) and abs(rd[0]) < 0.1 and abs(rd[1] - HOME_JOINT) < 0.1
    print(f"   model reference (qpos0) pan {home_ref[0]:.3f}, tilt {H.tilt_below_level_from_joint(home_ref[1]):.3f} deg below level; after 2 s with no command, encoders read pan {rd[0]:.3f}, tilt {H.tilt_below_level_from_joint(rd[1]):.3f} deg below level")
    results.append(("b home pose held with no command", ok_b))

    # c. camera pose from readings vs the simulator's true pose; f. the optical centre stays on the tilt part
    print("c. camera pose from encoder readings vs the simulator's true camera pose")
    settings = [(0.0, HOME_TILT), (-45.0, 37.0), (35.0, 9.0), (-80.0, 79.0), (70.0, 57.0)]     # (pan deg, tilt deg below level)
    worst_mm, worst_deg = 0.0, 0.0
    in_tilt = []
    tilt_body = m.body("head_tilt").id
    ctl = H.HeadController()                          # one controller for all settings: each move starts where the last one ended
    for pan_deg, tilt_deg in settings:
        ctl.command(pan_deg, tilt_deg)
        ticks = int(np.ceil((ctl._dur + 1.0) / DT))
        for _ in range(ticks):
            ctl.advance(DT)
            d.ctrl[ap_id], d.ctrl[at_id] = ctl.servo_ctrl()
            mujoco.mj_step(m, d)
        mujoco.mj_forward(m, d)
        pos_r, R_r = H.camera_state(m, d)                 # from the readings, through the model
        pos_t, R_t = d.cam_xpos[cam].copy(), d.cam_xmat[cam].reshape(3, 3).copy()    # the simulator's truth (test only)
        mm = 1000.0 * float(np.linalg.norm(pos_r - pos_t))
        ang = np.degrees(np.arccos(np.clip((np.trace(R_r.T @ R_t) - 1.0) / 2.0, -1.0, 1.0)))
        worst_mm, worst_deg = max(worst_mm, mm), max(worst_deg, ang)
        Rt_, pt_ = d.xmat[tilt_body].reshape(3, 3), d.xpos[tilt_body]
        in_tilt.append(Rt_.T @ (pos_r - pt_))          # the camera in the tilt part's frame: the head's own motion only
        print(f"   pan {pan_deg:6.1f}, tilt {tilt_deg:5.1f} deg below level: readings {np.round(below(np.degrees(H.read_encoders(m, d))), 3).tolist()}, "
              f"position error {mm:.4f} mm, axes error {ang:.4f} deg")
    ok_c = worst_mm <= 1.0 and worst_deg <= 0.1
    results.append((f"c camera pose from readings within 1 mm / 0.1 deg (worst {worst_mm:.4f} mm, {worst_deg:.4f} deg)", ok_c))
    spread = 1000.0 * float(np.max(np.linalg.norm(np.array(in_tilt) - in_tilt[0], axis=1)))
    print(f"   f. camera position in the tilt part's frame across the five settings: spread {spread:.4f} mm (the optical centre is fixed on the tilt part)")
    results.append(("f camera position fixed on the tilt part while panning and tilting (1 mm)", spread <= 1.0))

    # g. the camera's axes in the torso frame
    print("g. camera axes in the torso frame (forward = the optical axis, up = the image's up)")
    sim3 = new_sim()
    m3, d3 = sim3.model, sim3.data
    torso = m3.body("openarm_body_link0").id
    jp3, jt3, _, _ = H.head_ids(m3)

    def fwd_at(pan_deg, tilt_below_deg):
        """The camera's forward direction in the torso frame at a pose (kinematics only); the tilt in degrees below level."""
        d3.qpos[m3.jnt_qposadr[jp3]], d3.qpos[m3.jnt_qposadr[jt3]] = np.radians(pan_deg), np.radians(H.tilt_joint_from_below_level(tilt_below_deg))
        mujoco.mj_forward(m3, d3)
        _, R = H.camera_state(m3, d3)
        Rt = d3.xmat[torso].reshape(3, 3)
        return Rt.T @ (-R[:, 2])

    def elevation(v):
        return math.degrees(math.asin(max(-1.0, min(1.0, -v[2]))))

    e_home = elevation(fwd_at(0.0, HOME_TILT))
    e_zero = elevation(fwd_at(0.0, 17.0))
    e_level = elevation(fwd_at(0.0, 0.0))
    print(f"   forward elevation below level: working pose (tilt {HOME_TILT:g}) {e_home:.3f} deg; tilt 17 {e_zero:.3f} deg; tilt 0 {e_level:.3f} deg")
    results.append(("g1 working pose: camera 50 deg below level (0.1 deg)", abs(e_home - 50.0) <= 0.1))
    results.append(("g2 tilt 17 deg below level: camera 17 deg below level (0.1 deg)", abs(e_zero - 17.0) <= 0.1))
    results.append(("g3 tilt 0 deg below level: camera level (0.1 deg)", abs(e_level) <= 0.1))
    fwd_p = fwd_at(20.0, 57.0)
    el = math.radians(57.0)
    psi = math.radians(rs.HEAD_CFG["tilt_subassembly_yaw_deg"])     # the tilt subassembly's yaw (row M465): the camera at pan 0 is yawed by it
    d0 = np.array([math.cos(el) * math.cos(psi), math.cos(el) * math.sin(psi), -math.sin(el)])
    pan_r = math.radians(20.0)
    want = np.array([math.cos(pan_r) * d0[0] - math.sin(pan_r) * d0[1], math.sin(pan_r) * d0[0] + math.cos(pan_r) * d0[1], d0[2]])
    ang_p = float(np.degrees(np.arccos(np.clip(np.dot(fwd_p, want), -1.0, 1.0))))
    print(f"   pan 20, tilt 57 deg below level: forward {np.round(fwd_p, 4).tolist()}, expected {np.round(want, 4).tolist()}, off by {ang_p:.3f} deg")
    results.append(("g4 pan 20 / tilt 57 below level: forward where it should be (0.1 deg)", ang_p <= 0.1))

    # d. commanded move: setpoint peak and real joint peak
    print("d. commanded move and the speed limit")
    H_home = H.HeadController()
    H_home.command(-90.0, 7.0)                        # from the working pose to the far corner (tilt 7 deg below level): the largest move
    setp_prev = H_home.setpoint.copy()
    setp_peak = 0.0
    sim2 = new_sim()
    m2, d2 = sim2.model, sim2.data
    d2.ctrl[m2.actuator(rs.PEDESTAL_SPECS["actuator_name"]).id] = rs.PEDESTAL_SPECS["target_height"]
    settle(sim2, lambda: (0.0, 0.0), 1.0)
    real_peak = 0.0
    for _ in range(int(np.ceil((H_home._dur + 1.0) / DT))):
        sp = H_home.advance(DT)
        setp_peak = max(setp_peak, float(np.max(np.abs(sp - setp_prev))) / DT)
        setp_prev = sp
        d2.ctrl[H.head_ids(m2)[2]], d2.ctrl[H.head_ids(m2)[3]] = H_home.servo_ctrl()
        mujoco.mj_step(m2, d2)
        vp2, vt2 = dof_adr(m2)
        real_peak = max(real_peak, abs(d2.qvel[vp2]), abs(d2.qvel[vt2]))
    setp_deg, real_deg = np.degrees(setp_peak), np.degrees(real_peak)
    ok_d = setp_deg <= rs.HEAD_CFG["speed_limit_deg_s"] * 1.001 and real_deg <= rs.HEAD_CFG["speed_limit_deg_s"] * 1.05
    print(f"   move pan 0 -> -90, tilt {HOME_TILT:g} -> 7 deg below level (duration {H_home._dur:.3f} s): setpoint peak {setp_deg:.2f} deg/s, "
          f"real joint peak {real_deg:.2f} deg/s (limit {rs.HEAD_CFG['speed_limit_deg_s']:.0f})")
    results.append(("d move respects the speed limit", ok_d))

    # e. mass
    print("e. mass")
    mass = float(m.body("head_bracket").subtreemass[0])
    want_mass = sum(sol["mass_kg"] for sol in H.neck_cad(rs.HEAD_CFG)["solids"])     # the CAD record's masses (row M465)
    ok_e = abs(mass - want_mass) < 1e-6
    print(f"   the neck's parts together: {mass:.4f} kg (the CAD record's masses: {want_mass:.4f} kg)")
    results.append((f"e mass {want_mass:.4f} kg (CAD parts; servos 0.023 kg each; camera placeholder 0.25 kg)", ok_e))

    # h. the neck's boxes at the tilt range's ends (the plate against the tilt parts), pan 0
    print("h. plate against the tilt parts at the tilt range's ends (pan 0)")
    dh = mujoco.MjData(m)
    dmin = []
    for tilt in TILT_RANGE:
        dh.qpos[:] = d.qpos[:]
        dh.qpos[m.jnt_qposadr[jp]], dh.qpos[m.jnt_qposadr[jt]] = 0.0, math.radians(H.tilt_joint_from_below_level(tilt))
        mujoco.mj_forward(m, dh)
        dists = {n: mujoco.mj_geomDistance(m, dh, m.geom("head_bracket_plate").id, m.geom(n).id, 0.5, None) * 1000.0
                 for n in ("head_tilt_bracket", "eagle_cam_body_box")}
        dmin.append(min(dists.values()))
        print(f"   tilt {tilt:6.1f} deg below level: plate to tilt bracket {dists['head_tilt_bracket']:.2f} mm, plate to camera box {dists['eagle_cam_body_box']:.2f} mm")
    results.append((f"h plate clear of the tilt parts at the tilt range's ends (worst {min(dmin):.2f} mm)", min(dmin) >= 0.0))

    print()
    for name, ok in results:
        print(("PASS " if ok else "FAIL ") + name)
    passed = all(ok for _, ok in results)
    print("HEAD TEST", "PASS" if passed else "FAIL")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
