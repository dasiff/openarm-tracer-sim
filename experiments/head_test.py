"""
Targeted test of the torso camera's bracket and pan-tilt head (camera-head task, DECIDED by David 2026-12-07; PROVISIONAL, sim only).
Values: robot_specs.HEAD_CFG (rows M436 to M442).

    MUJOCO_GL=egl python experiments/head_test.py

a. Joint ranges and limits: pan -90 to +90 deg, tilt -10 (above level) to +65 deg (below level); a command outside them is refused.
b. Home pose: the working pose (pan 0, tilt 50 deg down) is held with no control loop, from the model's own start (no servo command) and after a
   settle with the controller; the joints' reference is the working pose.
c. Camera pose from the encoder readings matches the simulator's true camera pose within 1 mm and 0.1 deg at five pan / tilt settings
   (the readings are the joint angles rounded to 4096 counts per turn, so the match is set by that rounding).
d. A commanded move respects the speed limit: the setpoint's peak speed is at most 60 deg/s, and the real joints' peak speed is at most
   60 deg/s plus 5 % (the servo lags the setpoint).
e. Mass: the bracket and the head together weigh 0.80 kg (the camera included).
f. The optical centre is on the pan and tilt axes: in the bracket's own frame (the torso link) the camera position does not change while the head
   pans and tilts (1 mm at most).
g. The camera's axes (torso frame): at the working pose the forward direction is 50 deg below level and the forward and image-up directions match
   the old fixed camera's (0.1 deg each); at pan 20 / tilt 40 the forward direction is where it should be (0.1 deg). (The tilt link carries the
   working tilt in its orientation: 2026-12-07 fix; before it the camera was level at the working reading.)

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


def dof_adr(model):
    """The head joints' velocity addresses (pan, tilt): qvel is indexed by degree of freedom, not by qpos."""
    jp, jt, _, _ = H.head_ids(model)
    return int(model.jnt_dofadr[jp]), int(model.jnt_dofadr[jt])


def settle(sim, ctrl_fn, seconds):
    """Steps the physics for `seconds`, writing the head's servo ctrl from `ctrl_fn()` before every step. Returns the peak joint speed (deg/s) and the setpoints."""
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


def main():
    results = []
    sim = RobotSimulator(cameras=rs.CAMERA_SPECS, pedestal_lift=rs.PEDESTAL_SPECS, face=False, battery=True)
    m, d = sim.model, sim.data
    cam = m.camera("eagle_cam").id
    jp, jt, ap_id, at_id = H.head_ids(m)
    d.ctrl[m.actuator(rs.PEDESTAL_SPECS["actuator_name"]).id] = rs.PEDESTAL_SPECS["target_height"]    # the pedestal holds its default height (ctrl 0 would lower it)

    # a. joint ranges and limits
    print("a. joint ranges and limits")
    rp, rt = np.degrees(m.jnt_range[jp]), np.degrees(m.jnt_range[jt])
    ok_a = np.allclose(rp, rs.HEAD_CFG["pan_range_deg"], atol=1e-6) and np.allclose(rt, rs.HEAD_CFG["tilt_range_deg"], atol=1e-6)
    ctl = H.HeadController()
    refused = 0
    for bad in ((0.0, 66.0), (0.0, -11.0), (91.0, 0.0), (-91.0, 0.0)):
        try:
            ctl.command(*bad)
        except ValueError:
            refused += 1
    ok_a = ok_a and refused == 4
    print(f"   pan range {rp.round(3).tolist()} deg, tilt range {rt.round(3).tolist()} deg (tilt positive = down); out-of-range commands refused: {refused} of 4")
    results.append(("a ranges and limits", ok_a))

    # b. home pose
    print("b. home pose")
    home_ref = np.degrees([m.qpos0[m.jnt_qposadr[jp]], m.qpos0[m.jnt_qposadr[jt]]])
    settle(sim, lambda: (0.0, 0.0), 2.0)              # no command: the servos are at zero offset (the working pose)
    rd = np.degrees(H.read_encoders(m, d))
    ok_b1 = np.allclose(home_ref, [0.0, 50.0], atol=1e-9) and abs(rd[0]) < 0.1 and abs(rd[1] - 50.0) < 0.1
    print(f"   model reference (qpos0) pan {home_ref[0]:.3f}, tilt {home_ref[1]:.3f} deg; after 2 s with no command, encoders read pan {rd[0]:.3f}, tilt {rd[1]:.3f} deg")
    results.append(("b home pose held with no command", ok_b1))

    # c. camera pose from readings vs the simulator's true pose; the optical centre stays put (f)
    print("c. camera pose from encoder readings vs the simulator's true camera pose")
    settings = [(0.0, 50.0), (-45.0, 20.0), (35.0, -8.0), (-80.0, 62.0), (70.0, 40.0)]
    worst_mm, worst_deg = 0.0, 0.0
    positions = []
    bracket = m.body("head_bracket").id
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
        Rb, pb = d.xmat[bracket].reshape(3, 3), d.xpos[bracket]
        positions.append(Rb.T @ (pos_r - pb))          # the camera in the bracket's frame: the head's own motion only
        print(f"   pan {pan_deg:6.1f}, tilt {tilt_deg:5.1f} deg: readings {np.degrees(H.read_encoders(m, d)).round(3).tolist()}, "
              f"position error {mm:.4f} mm, axes error {ang:.4f} deg")
    ok_c = worst_mm <= 1.0 and worst_deg <= 0.1
    results.append((f"c camera pose from readings within 1 mm / 0.1 deg (worst {worst_mm:.4f} mm, {worst_deg:.4f} deg)", ok_c))
    spread = 1000.0 * float(np.max(np.linalg.norm(np.array(positions) - positions[0], axis=1)))
    print(f"   f. camera position in the bracket frame across the five settings: spread {spread:.4f} mm (the optical centre stays on the axes)")
    results.append(("f camera position fixed while panning and tilting (1 mm)", spread <= 1.0))

    # g. the camera's axes in the torso frame (the absolute pitch: the bug of 2026-12-07 was a camera level at the working reading)
    print("g. camera axes in the torso frame (forward = the optical axis, up = the image's up)")
    sim3 = RobotSimulator(cameras=rs.CAMERA_SPECS, pedestal_lift=rs.PEDESTAL_SPECS, face=False, battery=True)
    m3, d3 = sim3.model, sim3.data
    torso = m3.body("openarm_body_link0").id
    jp3, jt3, _, _ = H.head_ids(m3)

    def axes_at(pan_deg, tilt_deg):
        """The camera's forward and image-up directions in the torso frame at a pose (kinematics only)."""
        d3.qpos[m3.jnt_qposadr[jp3]], d3.qpos[m3.jnt_qposadr[jt3]] = np.radians(pan_deg), np.radians(tilt_deg)
        mujoco.mj_forward(m3, d3)
        _, R = H.camera_state(m3, d3)
        Rt = d3.xmat[torso].reshape(3, 3)
        return Rt.T @ (-R[:, 2]), Rt.T @ R[:, 1]

    def angle_deg(a, b):
        return float(np.degrees(np.arccos(np.clip(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b), -1.0, 1.0))))

    # The old fixed camera (EAGLE_MOUNT, pitch 50 deg below the horizontal, facing straight forward, no roll; M166; the committed model before 2026-12-07).
    OLD_PITCH = math.radians(50.0)
    old_fwd = np.array([math.cos(OLD_PITCH), 0.0, -math.sin(OLD_PITCH)])
    old_up = np.array([math.sin(OLD_PITCH), 0.0, math.cos(OLD_PITCH)])
    fwd_home, up_home = axes_at(0.0, 50.0)
    elev = math.degrees(math.asin(max(-1.0, min(1.0, -fwd_home[2]))))
    ang_fwd, ang_up = angle_deg(fwd_home, old_fwd), angle_deg(up_home, old_up)
    print(f"   working pose (pan 0, tilt 50): forward elevation {elev:.3f} deg below level; forward vs the old camera {ang_fwd:.3f} deg; image-up vs the old camera {ang_up:.3f} deg")
    results.append(("g1 working pose: camera 50 deg below level (0.1 deg)", abs(elev - 50.0) <= 0.1))
    results.append(("g2 working pose: forward matches the old fixed camera (0.1 deg)", ang_fwd <= 0.1))
    results.append(("g3 working pose: image-up matches the old fixed camera (0.1 deg)", ang_up <= 0.1))
    fwd_p, _ = axes_at(20.0, 40.0)
    want = np.array([math.cos(math.radians(40.0)) * math.cos(math.radians(20.0)), math.cos(math.radians(40.0)) * math.sin(math.radians(20.0)),
                     -math.sin(math.radians(40.0))])     # pan turns the forward direction toward the left (+y, the pan axis is +z); tilt 40 deg down
    ang_p = angle_deg(fwd_p, want)
    print(f"   pan 20, tilt 40: forward {np.round(fwd_p, 4).tolist()}, expected {np.round(want, 4).tolist()}, off by {ang_p:.3f} deg")
    results.append(("g4 pan 20 / tilt 40: forward where it should be (0.1 deg)", ang_p <= 0.1))

    # d. commanded move: setpoint peak and real joint peak
    print("d. commanded move and the speed limit")
    H_home = H.HeadController()
    H_home.command(-90.0, -10.0)                      # from the working pose to the far corner: the largest move
    setp_prev = H_home.setpoint.copy()
    setp_peak = 0.0
    sim2 = RobotSimulator(cameras=rs.CAMERA_SPECS, pedestal_lift=rs.PEDESTAL_SPECS, face=False, battery=True)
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
    print(f"   move pan 0 -> -90, tilt 50 -> -10 deg (duration {H_home._dur:.3f} s): setpoint peak {setp_deg:.2f} deg/s, "
          f"real joint peak {real_deg:.2f} deg/s (limit {rs.HEAD_CFG['speed_limit_deg_s']:.0f})")
    results.append(("d move respects the speed limit", ok_d))

    # e. mass
    print("e. mass")
    mass = float(m.body("head_bracket").subtreemass[0])
    ok_e = abs(mass - 0.80) < 1e-6
    print(f"   bracket, head and camera together: {mass:.4f} kg (target 0.80)")
    results.append(("e mass 0.80 kg", ok_e))

    print()
    for name, ok in results:
        print(("PASS " if ok else "FAIL ") + name)
    passed = all(ok for _, ok in results)
    print("HEAD TEST", "PASS" if passed else "FAIL")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
