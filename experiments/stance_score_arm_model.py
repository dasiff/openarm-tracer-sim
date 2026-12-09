"""Writes data/stance_score/arm_model.json: the left arm, the resting arms, the eagle camera and the base footprint for the stance score
(src/stance_score.py), read from the robot model by kinematics only (no physics). Conventions as the stance sampler uses them:
the shoulder is the link-0 mount (src/arm_kinematics.shoulder_origin, through src/stance_finder.robot_geometry); the pedestal
rises the torso one to one (lift_factor).

The score module reads only this file. Run through experiments/run_capped.sh (about 2 GB peak).
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src import robot_specs  # noqa: E402
from src.safety_filter.robot_model import load_robot_only_model  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.task_config import TASK_CFG, STANCE_SCORE_CFG  # noqa: E402

OUT = ROOT / "data" / "stance_score" / "arm_model.json"
HAND_LEN_M = None          # wrist to tool point: measured below (openarm_left_hand_tcp at the home pose)
SHAPES = ROOT / "data" / "safety_filter" / "robot_shapes.json"   # the approved arm shapes (source of truth; not the rebuild output)


def fk(m, q_left, q_right):
    """Joint anchors (base-relative, pedestal at 0) of the arms at the given joint vectors."""
    d = mujoco.MjData(m)
    for jn in robot_specs.PEDESTAL_SPECS["joints"]:
        d.qpos[m.joint(jn).qposadr[0]] = 0.0
    for side, q in (("left", q_left), ("right", q_right)):
        for j in range(7):
            d.qpos[m.joint(f"openarm_{side}_joint{j + 1}").qposadr[0]] = q[j]
    mujoco.mj_forward(m, d)
    base = d.xpos[m.body("base_link").id].copy()
    out = {}
    for side in ("left", "right"):
        out[side] = {2: d.xanchor[m.joint(f"openarm_{side}_joint2").id] - base,
                     4: d.xanchor[m.joint(f"openarm_{side}_joint4").id] - base,
                     6: d.xanchor[m.joint(f"openarm_{side}_joint6").id] - base}
    out["eagle"] = d.xpos[m.body("eagle_cam_body").id] - base
    return out


def approved_radii():
    """The largest radius of the approved left-arm capsules of each segment (upper arm = segment "upper_arm", forearm = "forearm")."""
    shapes = json.loads(SHAPES.read_text())["shapes"]
    out = {}
    for seg in ("upper_arm", "forearm"):
        rs = [s["radius"] for s in shapes if s.get("arm") == "left" and s.get("kind") == "capsule" and s.get("segment") == seg]
        out[seg] = max(rs)
    return out


def hand_half_width(m):
    """The hand's half-width for the approach corridor (M493): the largest distance from the approach line through the pad centre to any
    gripper collision vertex, with the fingers at both ends of their travel (the corridor must clear the hand in either finger state)."""
    from src.gripper_geometry import gripper_frame, _geom_vertices_world
    from src.robot_helpers import arm_ids
    fr = gripper_frame(m, "left")
    a, pc = fr["approach_axis"], fr["pad_center_in_tcp"]
    fj = arm_ids(m, "left")["finger_jnt"]
    tcp = m.body("openarm_left_hand_tcp").id
    best = 0.0
    for opening in (0.0, float(fr["finger_open_max"])):
        d = mujoco.MjData(m)
        for j in fj:
            d.qpos[m.jnt_qposadr[j]] = opening
        mujoco.mj_forward(m, d)
        Rt, pt = d.xmat[tcp].reshape(3, 3), d.xpos[tcp]
        for g in ("hand_collision", "left_finger_collision", "right_finger_collision"):
            V = _geom_vertices_world(m, d, m.geom("openarm_left_" + g).id)
            Vt = (V - pt) @ Rt                                  # tool point frame
            rel = Vt - pc
            along = rel @ a
            radial = np.linalg.norm(rel - np.outer(along, a), axis=1)
            best = max(best, float(radial.max()))
    return best


def fingertip_span(m, opening):
    """The distance between the two finger pads' inner faces (metres) with both fingers at `opening` (the slide joint value), measured along
    the closing axis from the gripper model (src/gripper_geometry: the pad patch of each finger, its inner face along the closing axis)."""
    from src.gripper_geometry import gripper_frame, _geom_vertices_world
    from src.robot_helpers import arm_ids
    fr = gripper_frame(m, "left")
    tol = 0.001                                                    # the same pad patch tolerance as gripper_frame
    fj = arm_ids(m, "left")["finger_jnt"]
    d = mujoco.MjData(m)
    for j in fj:
        d.qpos[m.jnt_qposadr[j]] = opening
    mujoco.mj_forward(m, d)
    a1, a2 = d.xaxis[fj[0]].copy(), d.xaxis[fj[1]].copy()
    e_c = (a2 - a1) / np.linalg.norm(a2 - a1)
    faces = []
    for j, inn in zip(fj, (-a1, -a2)):
        body = int(m.jnt_bodyid[j])
        geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body and (m.geom_contype[g] or m.geom_conaffinity[g])]
        V = np.concatenate([_geom_vertices_world(m, d, g) for g in geoms])
        proj = V @ inn
        P = V[proj >= proj.max() - tol]
        faces.append(float(np.mean(P @ e_c)))
    return abs(faces[1] - faces[0]), fr


def main():
    m = load_robot_only_model()
    radii = approved_radii()
    hand_w = hand_half_width(m)
    # the corridor's hand half-width (M514, David 2026-12-09): half the open fingertip span from the gripper model
    fmax = float(__import__("src.gripper_geometry", fromlist=["gripper_frame"]).gripper_frame(m, "left")["finger_open_max"])
    span0, _ = fingertip_span(m, 0.0)
    span_max, _ = fingertip_span(m, fmax)
    print(f"fingertip span: opening 0 -> {span0:.5f} m, opening {fmax:.4f} -> {span_max:.5f} m; palm-plate radial {hand_w:.5f} m", flush=True)
    hand_half = 0.5 * max(span0, span_max)                         # the open state is the wider one (the larger value)
    G = robot_geometry(m)
    base_z = float(G["base_z"])
    zero = fk(m, [0.0] * 7, [0.0] * 7)
    home = fk(m, TASK_CFG["home_q_left"], TASK_CFG["home_q_right"])
    sh_t = G["shoulder"]["left"]                                     # torso frame, the link-0 mount
    mount_base = np.array([sh_t[0], sh_t[1], G["torso_z0"] + sh_t[2]])   # base-relative (the torso frame's origin is the base origin in x, y)
    elbow0 = zero["left"][4]
    wrist0 = zero["left"][6]
    upper = float(np.linalg.norm(elbow0 - mount_base))
    # the tool point (openarm_left_hand_tcp, where the grasp is) at the home pose: its distance from the wrist and from the elbow
    d = mujoco.MjData(m)
    for jn in robot_specs.PEDESTAL_SPECS["joints"]:
        d.qpos[m.joint(jn).qposadr[0]] = 0.0
    for j, v in enumerate(TASK_CFG["home_q_left"]):
        d.qpos[m.joint(f"openarm_left_joint{j + 1}").qposadr[0]] = v
    mujoco.mj_forward(m, d)
    tcp = d.xpos[m.body("openarm_left_hand_tcp").id] - d.xpos[m.body("base_link").id]
    hand_len = float(np.linalg.norm(tcp - home["left"][6]))
    fore = float(np.linalg.norm(tcp - home["left"][4]))            # elbow to tool point, at the home pose (the forearm bends with the wrist; approximation)
    footprint = G["footprint"]
    half = [float(np.abs(footprint[:, 0]).max()), float(np.abs(footprint[:, 1]).max())]

    def seg_list(pose, side):
        sign = 1.0 if side == "left" else -1.0                       # the right mount is mirrored in y
        mount = np.array([mount_base[0], sign * mount_base[1], mount_base[2]])
        e = pose[side][4]
        w = pose[side][6]
        return [([*mount.tolist()], [*e.tolist()], radii["upper_arm"]), ([*e.tolist()], [*w.tolist()], radii["forearm"])]

    rest = []
    for side in ("left", "right"):
        for p0, p1, r in seg_list(home, side):
            rest.append([[p0[0], p0[1], p0[2] + base_z], [p1[0], p1[1], p1[2] + base_z], r])

    doc = {
        "schema": 1,
        "written_by": "experiments/stance_score_arm_model.py",
        "robot_model": "src/safety_filter/robot_model.load_robot_only_model",
        "frame": "base frame at pedestal 0; z is height above the floor (base_z added)",
        "base_z": base_z,
        "torso_z0": float(G["torso_z0"]),
        "lift_factor": float(G["lift_factor"]),
        "shoulder_base": [float(mount_base[0]), float(mount_base[1]), float(mount_base[2] + base_z)],
        "upper_len": upper,
        "fore_len": fore,
        "hand_len": hand_len,
        "arm_radius_upper": radii["upper_arm"],
        "arm_radius_fore": radii["forearm"],
        "hand_half_width_m": hand_half,
        "hand_fingertip_span_open_m": span_max,
        "hand_fingertip_span_closed_m": span0,
        "palm_plate_radial_m": hand_w,
        "rest_segments": rest,
        "cam_base": [float(zero["eagle"][0]), float(zero["eagle"][1]), float(zero["eagle"][2] + base_z)],
        "base_half": half,
        "notes": ["shoulder = link-0 mount (arm_kinematics.shoulder_origin)", "upper arm: mount to elbow at the zero pose; forearm: elbow to tool point at the home pose (approximation); hand_len: wrist to tool point at the home pose",
                  "rest segments at the home pose (TASK_CFG home_q_*), mount to elbow to wrist",
                  "eagle camera = eagle_cam_body origin (about 3 cm from the optical centre; PROVISIONAL)",
                  "base_half = the footprint's half sizes (circle through the corners is used by the score)", "arm radii = the largest approved left capsule radius per segment (data/safety_filter/robot_shapes.json)", "hand_half_width_m from the gripper collision geoms (src/gripper_geometry)"],
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    tmp.replace(OUT)
    print(f"wrote {OUT}: hand_half_width {hand_half:.5f} radii {radii} upper {upper:.4f} fore {fore:.4f} shoulder {doc['shoulder_base']} cam {doc['cam_base']} base_half {half}")


if __name__ == "__main__":
    main()
