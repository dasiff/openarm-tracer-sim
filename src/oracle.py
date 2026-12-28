"""The ORACLE door (no-peeking rule, DECIDED 2026-12-02): the exact simulator check that decides pick and place completion for now.

ORACLE: stands in for the VLM completion checker. Gemini is used only for MPVI planning (once, before the episode). The VLM checker
(src/mpvi_vlm.py) stays in the code, unplugged.

The robot's control decisions may not depend on anything here, EXCEPT the success check (the completion verdict at a gripper event). The
contact-based holding (contact_held_side) is for success checks and logs only; the robot's own "am I holding it?" is the finger rule
(src/holding.py, src/open_catch.py, through the world model's held_by).

Contents:
    make_oracle_checker: the completion checker: a pick is "held" (finger travel between the closed and the open limits and the beaker's
        middle near the pad centre); a place is "on the hotplate and the gripper open" (the success check's footprint, height and upright tests).
    ContactHeldOracle: the contact-based "held by which hand" (both finger geoms of one hand touch the beaker). Oracle and logs only.
    beaker_free_qadr, beaker_qpos: the beaker's qpos, for the monitors and the episode log (task aa62 Part 4; ORACLE, logs only).
    beaker_position, camera_pose: the true beaker position and the true eagle camera pose, for the perception log's ORACLE columns (logs only).
    body_position: the true position of a scene body by name, for the kinds log's ORACLE columns (row M723, logs only).
"""

import math

import mujoco
import numpy as np

from src import robot_sensors as rs
from src.robot_helpers import arm_ids
from src.task_config import PICK_PLACE_CFG, SUCCESS_CFG, TASK_CFG


class ContactHeldOracle:
    """The contact-based holding answer: which hand's two finger geoms both touch the beaker. ORACLE: never a robot decision.

    Args:
        model (mujoco.MjModel): The task model.
        beaker_body (int): The beaker's body id.
    """

    def __init__(self, model, beaker_body):
        """Looks up the beaker's geoms and the finger geoms of both hands."""
        self.beaker_geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == beaker_body}
        self.fingers = {}
        for side in ("left", "right"):
            ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"openarm_{side}_{name}") for name in ("left_finger_collision", "right_finger_collision")]
            self.fingers[side] = {g for g in ids if g >= 0}

    def held_by(self, data):
        """Returns "left", "right" or None, from the live contacts. ORACLE (success checks and logs only).

        Args:
            data (mujoco.MjData): The live state (its contact list).
        """
        touching = {side: set() for side in self.fingers}
        for i in range(data.ncon):
            c = data.contact[i]
            for g_f, g_b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if g_b in self.beaker_geoms:
                    for side, fingers in self.fingers.items():
                        if g_f in fingers:
                            touching[side].add(g_f)
        for side, got in touching.items():
            if self.fingers[side] and got == self.fingers[side]:
                return side
        return None


def make_oracle_checker(model, data, world, pad_pose, side="left", task_cfg=TASK_CFG, success_cfg=SUCCESS_CFG, cfg=PICK_PLACE_CFG):
    """Builds the completion checker that reads the simulator's true state. ORACLE: stands in for the VLM completion checker.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): The live state (read only through the sensors and the success check).
        world (WorldModel): The world model (object poses come from it).
        pad_pose (callable): () -> (position, rotation) of the gripper's pad centre.
        side (str): The gripper's arm. Defaults to "left".
        task_cfg (dict): TASK_CFG, for the open finger travel. Defaults to it.
        success_cfg (dict): SUCCESS_CFG for the on-the-hotplate check. Defaults to it.
        cfg (dict): PICK_PLACE_CFG. Defaults to it.

    Returns:
        dict: {"name": "sim oracle", "check": check(segment, event, obs, decides) -> {"passed", "reason", "details"}}. A pick is checked as "the beaker is held": the fingers
        between the closed and the open travel and the beaker's middle within 2 cm of the pad centre; a place as "standing on the hotplate and the gripper open": the success
        check's footprint, height and upright tests (not the at-rest one: the check runs at the moment of the release) and the fingers open.
    """
    f1 = arm_ids(model, side)["finger_jnt"][0]
    fq = int(model.jnt_qposadr[f1])
    open_g = task_cfg.get("finger_open", 0.044)

    def check(segment, event, obs, decides=False):
        travel = rs.joint_angle(data, fq)                                  # sensed finger travel
        if segment["primitive"] == "pick":
            obj = segment["grounded"]["manipulated"]
            # the beaker's TRUE base (the success check may read truth, the no-peeking rule; row M860). The world model is the perception estimate when perception is on,
            # and it sits about 5 cm off a held beaker, so the check used to fail successful grasps (seed 1, 2026-12-15).
            b = beaker_position(model, data).copy() if obj == "beaker" else world.object_pose(obj)["position"].copy()
            b[2] += 0.5 * world.object_height(obj)
            p, _ = pad_pose()
            d = float(np.linalg.norm(b - p))
            lo, hi = cfg["held_travel_range_m"]
            ok = lo <= travel <= hi and d < 0.02
            return {"passed": bool(ok), "reason": "" if ok else f"the beaker is not held: finger travel {1000 * travel:.1f} mm, beaker {1000 * d:.0f} mm from the pad centre",
                    "details": {"finger_travel_m": travel, "beaker_to_pad_m": d}}
        ok_fp, diag = check_success(model, data, success_cfg)              # ORACLE: the exact success check
        on_plate = all(diag[k]["ok"] for k in ("a_xy_in_footprint", "b_height", "c_upright"))
        opened = travel >= open_g - 0.003
        ok = on_plate and opened
        why = [] if on_plate else [f"the beaker is not standing on the hotplate ({ {k: v for k, v in diag.items() if not v['ok']} })"]
        if not opened:
            why.append(f"the gripper is not open (finger travel {1000 * travel:.1f} mm)")
        return {"passed": bool(ok), "reason": "; ".join(why), "details": {"finger_travel_m": travel, "success_diag": diag}}

    return {"name": "sim oracle", "label": "ORACLE: stands in for the VLM completion checker", "check": check}


def beaker_free_qadr(model):
    """ORACLE (monitors and logs only): the start address in qpos of the beaker's free joint (the same number for every caller).

    Args:
        model (mujoco.MjModel): The task model.

    Returns:
        int: The index of the beaker's first qpos entry (x, y, z, then the quaternion).
    """
    return int(model.jnt_qposadr[model.joint("task_beaker_free").id])


def beaker_qpos(data, adr, n):
    """ORACLE (monitors and logs only): a copy of n entries of the live qpos from adr (the beaker's free joint, see beaker_free_qadr).

    Args:
        data (mujoco.MjData): The live state (read here, for the monitors and the episode log only).
        adr (int): The first index.
        n (int): How many entries.

    Returns:
        numpy.ndarray: The n entries, copied.
    """
    return data.qpos[adr:adr + n].copy()


def contact_count(data):
    """ORACLE (logs only): how many contacts the live state has. Read here, for the logs (task aa62 Part 4)."""
    return int(data.ncon)


def contact_at(data, i):
    """ORACLE (logs only): the i-th live contact (geom1, geom2, dist, frame, and the rest of the contact record). Read here, for the logs."""
    return data.contact[i]


def contact_geoms(data):
    """ORACLE (logs only): the live contacts' two geom ids and penetration distances, as arrays of the current count (copies). Read here, for
    the logs and the robot's contact log (task aa62 Part 4).

    Returns:
        tuple: (geom1 (n,), geom2 (n,), dist (n,)) as numpy arrays, n = the live contact count.
    """
    n = int(data.ncon)
    return np.array(data.contact.geom1[:n]), np.array(data.contact.geom2[:n]), np.array(data.contact.dist[:n])


def contact_force(model, data, i, out):
    """ORACLE (logs only): the force and torque of the i-th live contact, written into `out` (6 numbers, contact frame). Returns `out`."""
    mujoco.mj_contactForce(model, data, i, out)
    return out


def joint_anchor(data, joint_id):
    """ORACLE (logs only): the live position of a joint's anchor point (world, metres), a copy. Read here for the elbow clearance log (task aa62 harness leftovers, Part 3);
    never a robot decision (the elbow guard reads the robot's own kinematics through its own door)."""
    return np.array(data.xanchor[joint_id], float)


def base_pose(model, data):
    """ORACLE (logs and scoring only, navigation stage 3): the true pose of the robot base: x and y (metres, world) and the heading (radians, about +z).
    The base body is "base_link" (the same body the lidar and the odometry use). Read here for the odometry log and the odometry tests; the odometry
    sensor itself reads the base in src/odometry.py. Never a robot decision."""
    body = model.body("base_link").id
    rot = np.asarray(data.xmat[body], float).reshape(3, 3)
    return float(data.xpos[body][0]), float(data.xpos[body][1]), float(np.arctan2(rot[1, 0], rot[0, 0]))


def body_position(model, data, body):
    """ORACLE (the kinds log's ORACLE columns only; row M723): the true position (world, m) of a scene body by name (its body origin). Never a robot decision."""
    return np.array(data.body(body).xpos, dtype=float)


def beaker_position(model, data):
    """ORACLE (the perception log's chart and the tests of the stand-in only; design plan section 18.5): the true beaker base position, world (m).
    Read from the beaker_base site; never a robot decision."""
    return np.array(data.site("beaker_base").xpos, dtype=float)


def hotplate_top_position(model, data):
    """ORACLE, the scripted pick and place's stand-in for the VLA only: the true centre of the hotplate's top face, world (m).

    Read from the hotplate_top site (the same site the simulator-truth world-model source reads). Never used by the world model, the locator or the safety filter."""
    return np.array(data.site("hotplate_top").xpos, dtype=float)


def camera_pose(model, data, camera="eagle_cam"):
    """ORACLE (the perception log's chart and the stand-in's frames only; design plan section 18.8): the TRUE camera position (world, m) and its
    axes (3x3, columns are the camera's x, y and z in the world). Read from the camera's cam_xpos and cam_xmat, so data must have its kinematics up to date.
    Never a robot decision: the robot's camera pose is the believed one (src/perception/camera_frames.py)."""
    c = model.camera(camera).id
    return np.array(data.cam_xpos[c], dtype=float), np.array(data.cam_xmat[c], dtype=float).reshape(3, 3)


def loose_furniture_geom_mask(model):
    """ORACLE (logs and tests only, navigation stage 4): True for each geom that belongs to loose furniture (the bodies the localization map leaves
    out: free-jointed, not the robot, not a task object). Used to count the beams that hit loose furniture (a beam the map cannot explain)."""
    from src.localization_map import _under_any, loose_furniture_bodies
    loose = set(loose_furniture_bodies(model))
    return np.array([_under_any(model, model.geom_bodyid[g], loose) for g in range(model.ngeom)], dtype=bool)


def geom_gap(model, data, g, b, limit, buf):
    """ORACLE (logs only): the distance between two live geoms (MuJoCo's geom distance, metres, negative when they penetrate), looked up to `limit` metres; `buf` receives the
    closest points (6 numbers). Read here for the elbow clearance log (task aa62 harness leftovers, Part 3); never a robot decision."""
    return mujoco.mj_geomDistance(model, data, g, b, limit, buf)


def check_success(model, data, cfg=SUCCESS_CFG):
    """ORACLE: checks whether the beaker is standing on the hotplate top and at rest (the judge of the episode, and the place verdict of
    the oracle door, which the orchestrator acts on: a robot decision input, left here; task aa62 Part 4).

    Checks whether the beaker is standing on the hotplate top and at rest.

    All of: (a) beaker_base xy inside the hotplate top footprint minus a margin, (b) beaker_base z within
    height_tol of hotplate_top z, (c) the beaker's z axis within upright_max_deg of world z, (d) linear speed
    below speed_max.

    Args:
        model (mujoco.MjModel): The task model.
        data (mujoco.MjData): Its current data.
        cfg (dict): Success configuration with the keys "beaker_site", "hotplate_site", "hotplate_plate_geom", "beaker_body",
            "footprint_margin" (m), "height_tol" (m), "upright_max_deg" (degrees) and "speed_max" (m/s). Defaults to
            task_config.SUCCESS_CFG.

    Returns:
        tuple: (success, diagnostics). success (bool) is True if all four conditions hold. diagnostics (dict) has one entry per
        condition, each a dict with "ok" (bool) and the measured value with its limit:
            "a_xy_in_footprint": "offset_xy_m" (beaker base x, y in the hotplate top frame, metres) and "allowed_half_extent_m"
                (half extent of the top plate less the margin, metres).
            "b_height": "dz_m" (beaker base height above the hotplate top, metres) and "tol_m".
            "c_upright": "tilt_deg" (angle between the beaker's z axis and world z, degrees) and "max_deg".
            "d_at_rest": "speed_m_s" (linear speed of the beaker's free joint, metres per second) and "max_m_s".
    """
    base = data.site(cfg["beaker_site"]).xpos
    top = data.site(cfg["hotplate_site"])
    top_pos, top_R = top.xpos, top.xmat.reshape(3, 3)
    half = model.geom_size[model.geom(cfg["hotplate_plate_geom"]).id][:2] - cfg["footprint_margin"]
    local = top_R.T @ (base - top_pos)                       # beaker_base in the hotplate top frame
    dz = float(base[2] - top_pos[2])
    body = model.body(cfg["beaker_body"])
    z_axis = data.xmat[body.id].reshape(3, 3)[:, 2]
    tilt = math.degrees(math.acos(float(np.clip(z_axis[2], -1.0, 1.0))))
    speed = float(np.linalg.norm(data.qvel[model.joint("task_beaker_free").dofadr[0]:][:3]))
    diag = {
        "a_xy_in_footprint": {"ok": bool(np.all(np.abs(local[:2]) <= half)), "offset_xy_m": local[:2].round(4).tolist(),
                              "allowed_half_extent_m": half.round(4).tolist()},
        "b_height": {"ok": abs(dz) <= cfg["height_tol"], "dz_m": round(dz, 4), "tol_m": cfg["height_tol"]},
        "c_upright": {"ok": tilt <= cfg["upright_max_deg"], "tilt_deg": round(tilt, 1), "max_deg": cfg["upright_max_deg"]},
        "d_at_rest": {"ok": speed < cfg["speed_max"], "speed_m_s": round(speed, 4), "max_m_s": cfg["speed_max"]},
    }
    return all(v["ok"] for v in diag.values()), diag
