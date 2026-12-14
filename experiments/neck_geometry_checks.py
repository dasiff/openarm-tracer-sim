"""Neck geometry checks (Dec 14 run, item 3g2c). Geometry only: forward kinematics and distances, no stepping, no episode.

Item 1, pan body vs shoulder mounts: the kinematic chain of each shape's body (joints on the path to the common ancestor), and the
filter's gap (src/safety_filter/touch.py gap_between on the filter's own shapes) over pan -90..90 (1 deg), tilt 0..82 (5 deg), 200 random
arm, pedestal, base and finger states, and over a full 360 deg turn. Radial bound: the pan part's farthest point from the pan axis and the
shoulder shape's nearest point to it give a gap lower bound valid for every pan angle.

Item 2, filter shapes vs CAD meshes at the worst poses: MuJoCo mesh distance (mj_geomDistance; the convex collision hulls, as
experiments/neck_fixed_sweep.py does) between the camera hull and the arm link meshes, next to the filter's gap at the same pose. Padding of
each filter shape against the mesh vertices of its own geoms (box half sizes vs mesh extent in the box frame; capsule radius vs the mesh
vertices assigned to it).

Reuses placed_from_arrays from experiments/neck_shoulder_sweep.py (the p3g2-neck-wiring branch's sweep). The neck CAD record is
assets/neck/neck_cad.json (src/head.py neck_cad). Writes data/camera_head/neck_geometry_checks.json (git-ignored, atomic).

    MUJOCO_GL=egl python experiments/neck_geometry_checks.py   (through experiments/run_capped.sh)
"""
import json
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src import head as H                                              # noqa: E402
from src import robot_specs                                            # noqa: E402
from src.head import neck_cad                                          # noqa: E402
from src.safety_filter import config as sf_cfg                         # noqa: E402
from src.safety_filter.robot_model import shared_robot_only_model      # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState           # noqa: E402
from src.safety_filter.touch import gap_between                        # noqa: E402
from src.task_config import TASK_CFG                                   # noqa: E402
from neck_shoulder_sweep import placed_from_arrays                     # noqa: E402

SHAPES = ROOT / "data" / "safety_filter" / "robot_shapes.json"
OUT = ROOT / "data" / "camera_head" / "neck_geometry_checks.json"
PAN_GRID = np.arange(-90.0, 90.0 + 1e-9, 1.0)
TILT_GRID = np.append(np.arange(0.0, 82.0, 5.0), 82.0)
FULL_TURN = np.arange(0.0, 360.0, 0.5)
N_ARM = 200                 # random joint states (item 1)
K_PER = 20                  # random (pan, tilt) pairs per random state
MARGIN_M = sf_cfg.MARGINS["robot_robot_m"]
SIDES = ("left", "right")
PAN_PART, SHOULDER = "head_pan_part", {"left": "left_shoulder_mount", "right": "right_shoulder_mount"}
WORST = {"left": (31.0, 82.0), "right": (-52.0, 82.0)}      # (pan deg, tilt deg below level) from the sweep report
OBJ = mujoco.mjtObj
rng = np.random.default_rng(0)


def mm(x):
    return round(float(x) * 1000.0, 3)


def setup():
    m = shared_robot_only_model()
    rs = RobotShapes(m, SHAPES, use_never_close=False)
    ids = {sp["id"]: k for k, sp in enumerate(rs.specs)}
    pan_adr = int(m.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(m.joint(H.TILT_JOINT).qposadr[0])
    return m, rs, ids, pan_adr, tilt_adr


def zombie(**over):
    base = dict(base_xyz=(0.0, 0.0, 0.0), pedestal_m=float(TASK_CFG["pedestal_q"]),
                q_left=tuple(float(v) for v in TASK_CFG["home_q_left"]), q_right=tuple(float(v) for v in TASK_CFG["home_q_right"]))
    base.update(over)
    return RobotState(**base)


def placed_at(rs, pan_adr, tilt_adr, state, pan_deg, tilt_deg):
    """The filter's placed shapes with the arms, pedestal and base from the state and the neck at (pan, tilt below level)."""
    rs.set_state(state)
    rs.data.qpos[pan_adr] = np.radians(pan_deg)
    rs.data.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tilt_deg))
    mujoco.mj_kinematics(rs.model, rs.data)
    A, B, C, Rw = rs.place_arrays()
    return placed_from_arrays(rs, A, B, C, Rw)


def fgap(pl, ids, a, b):
    return float(gap_between(pl[ids[a]], pl[ids[b]])[0])


# ---------------------------------------------------------------- item 1 (a): the chain
def chain_to(m, body_id, stop_id):
    """Bodies and joints from body_id up to (not including) stop_id."""
    out, b = [], body_id
    while b != stop_id and b > 0:
        jn = []
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            jn.append({"joint": mujoco.mj_id2name(m, OBJ.mjOBJ_JOINT, j), "type": mujoco.mjtJoint(m.jnt_type[j]).name,
                       "axis": [round(float(v), 6) for v in m.jnt_axis[j]], "range": [round(float(v), 4) for v in m.jnt_range[j]]})
        out.append({"body": mujoco.mj_id2name(m, OBJ.mjOBJ_BODY, b), "joints": jn})
        b = int(m.body_parentid[b])
    return out


def item1_chain(m, rs, ids):
    res = {}
    frames = {"pan_part_frame": rs.specs[ids[PAN_PART]]["frame"], **{f"{s}_shoulder_frame": rs.specs[ids[SHOULDER[s]]]["frame"] for s in SIDES}}
    bid = {k: mujoco.mj_name2id(m, OBJ.mjOBJ_BODY, v) for k, v in frames.items()}
    lca_rows = {}
    for key in ("left_shoulder_frame", "right_shoulder_frame"):
        a, b = bid["pan_part_frame"], bid[key]
        anc_a = []
        x = a
        while x > 0:
            anc_a.append(x)
            x = int(m.body_parentid[x])
        anc_a.append(0)
        x = b
        lca = None
        while x >= 0:
            if x in anc_a:
                lca = x
                break
            if x == 0:
                break
            x = int(m.body_parentid[x])
        lca_name = mujoco.mj_id2name(m, OBJ.mjOBJ_BODY, lca)
        pa = chain_to(m, a, lca)
        pb = chain_to(m, b, lca)
        lca_rows[key] = {"common_ancestor": lca_name, "path_pan_part": pa, "path_shoulder": pb,
                         "joints_pan_part": [j["joint"] for bb in pa for j in bb["joints"]],
                         "joints_shoulder": [j["joint"] for bb in pb for j in bb["joints"]]}
    res["frames"] = frames
    res["paths"] = lca_rows
    # the shapes' geoms and which body each geom is attached to
    geom_rows = {}
    for sid in (PAN_PART, SHOULDER["left"], SHOULDER["right"]):
        sp = rs.specs[ids[sid]]
        geom_rows[sid] = [{"geom": g, "body": mujoco.mj_id2name(m, OBJ.mjOBJ_BODY, int(m.geom_bodyid[mujoco.mj_name2id(m, OBJ.mjOBJ_GEOM, g)]))}
                          for g in sp["geoms"]]
    res["geoms"] = geom_rows
    return res


# ---------------------------------------------------------------- item 1 (b): numeric
def random_state(rs, m):
    st = {}
    for s in SIDES:
        jids = rs._joint[s]
        st[f"q_{s}"] = tuple(float(rng.uniform(m.jnt_range[j][0], m.jnt_range[j][1])) for j in jids)
        fjs = rs._finger[s]
        st[f"finger_{s}"] = float(rng.uniform(m.jnt_range[fjs[0]][0], m.jnt_range[fjs[0]][1]))
    ped = m.joint("pedestal_joint").range
    return st, ped


def item1_numeric(m, rs, ids, pan_adr, tilt_adr):
    out = {}
    ped_lo, ped_hi = float(m.joint("pedestal_joint").range[0]), float(m.joint("pedestal_joint").range[1])
    zs = zombie()
    grid = {s: np.zeros((len(PAN_GRID), len(TILT_GRID))) for s in SIDES}
    for ip, pn in enumerate(PAN_GRID):
        for it, tl in enumerate(TILT_GRID):
            pl = placed_at(rs, pan_adr, tilt_adr, zs, pn, tl)
            for s in SIDES:
                grid[s][ip, it] = fgap(pl, ids, PAN_PART, SHOULDER[s])
    out["grid_zombie"] = {}
    for s in SIDES:
        g = grid[s]
        per_pan_tilt_range = g.max(axis=1) - g.min(axis=1)
        out["grid_zombie"][s] = {
            "min_mm": mm(g.min()), "min_at_pan": float(PAN_GRID[np.unravel_index(g.argmin(), g.shape)[0]]),
            "min_at_tilt": float(TILT_GRID[np.unravel_index(g.argmin(), g.shape)[1]]),
            "max_mm": mm(g.max()), "max_at_pan": float(PAN_GRID[np.unravel_index(g.argmax(), g.shape)[0]]),
            "max_spread_over_tilt_mm": mm(per_pan_tilt_range.max()),
            "min_mm_per_tilt": {f"{t:g}": mm(g[:, it].min()) for it, t in enumerate(TILT_GRID) if t in (0.0, 50.0, 82.0)},
        }
    # random states: arms, pedestal (both ends and random), base pose, fingers; each with K random (pan, tilt) pairs
    dev = {s: 0.0 for s in SIDES}
    n_eval = 0
    for i in range(N_ARM):
        st, _ = random_state(rs, m)
        quat = rng.normal(size=4)
        quat = quat / np.linalg.norm(quat)
        ped = (ped_lo, ped_hi, float(rng.uniform(ped_lo, ped_hi)))[i % 3]
        state = zombie(q_left=st["q_left"], q_right=st["q_right"], finger_left=st["finger_left"], finger_right=st["finger_right"],
                       pedestal_m=ped, base_xyz=tuple(float(v) for v in rng.uniform(-1.0, 1.0, 3)),
                       base_quat=tuple(float(v) for v in quat))
        for _ in range(K_PER):
            ip = int(rng.integers(len(PAN_GRID)))
            it = int(rng.integers(len(TILT_GRID)))
            pl = placed_at(rs, pan_adr, tilt_adr, state, PAN_GRID[ip], TILT_GRID[it])
            for s in SIDES:
                dev[s] = max(dev[s], abs(fgap(pl, ids, PAN_PART, SHOULDER[s]) - grid[s][ip, 0]))
            n_eval += 1
    out["random_states"] = {"states": N_ARM, "pairs_checked": n_eval, "arm_joint_ranges": "model jnt_range, uniform",
                            "pedestal": "min, max, uniform (rotating)", "base": "xyz in +-1 m, random unit quaternion",
                            "max_deviation_from_pan_only_value_mm": {s: mm(dev[s]) for s in SIDES}}
    # full turn (beyond the pan range), at the zombie pose, tilt 0 and 82
    turn = {}
    for s in SIDES:
        turn[s] = {}
        for tl in (0.0, 82.0):
            vals = []
            for pn in FULL_TURN:
                pl = placed_at(rs, pan_adr, tilt_adr, zs, pn, tl)
                vals.append(fgap(pl, ids, PAN_PART, SHOULDER[s]))
            vals = np.array(vals)
            inrange = (FULL_TURN >= -90.0) & (FULL_TURN <= 90.0)
            wrapped = np.where(FULL_TURN > 180.0, FULL_TURN - 360.0, FULL_TURN)
            pr = (wrapped >= -90.0) & (wrapped <= 90.0)
            k_all, k_rng = int(vals.argmin()), int(np.where(pr)[0][vals[pr].argmin()])
            turn[s][f"tilt_{tl:g}"] = {
                "full_turn_min_mm": mm(vals.min()), "full_turn_min_at_pan": float(wrapped[k_all]),
                "pan_range_min_mm": mm(vals[pr].min()), "pan_range_min_at_pan": float(wrapped[k_rng]),
                "outside_pan_range_min_mm": mm(vals[~pr].min()) if (~pr).any() else None,
            }
    out["full_turn_zombie"] = turn
    return out, grid


def radial_bound(rs, m, ids, pan_adr, tilt_adr):
    """Gap lower bound from the pan axis: the pan part's farthest point from the axis (R_P, a box: its corners) and the shoulder
    shape's nearest point to the axis (rho_min of its core segment). |p - s| >= |rho(p) - rho(s)| for any p, s, so the gap is at least
    rho_min(core) - R_P - r for every pan angle and tilt (the pan part is fixed to head_pan, which only pans)."""
    zs = zombie()
    pl = placed_at(rs, pan_adr, tilt_adr, zs, 0.0, 0.0)
    hb = mujoco.mj_name2id(m, OBJ.mjOBJ_BODY, "head_bracket")
    rs.set_state(zs)
    mujoco.mj_kinematics(m, rs.data)
    O = rs.data.xpos[hb].copy()
    ax = rs.data.xmat[hb].reshape(3, 3)[:, :2]               # the bracket's x and y axes; the pan axis is its z axis through O
    def rho(p):
        d = np.asarray(p) - O
        return np.sqrt((d @ ax[:, 0]) ** 2 + (d @ ax[:, 1]) ** 2)
    P = pl[ids[PAN_PART]]
    corners = np.array([P.centre + P.rot @ (np.array([sx, sy, sz]) * P.half) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    R_P = float(rho(corners).max())
    res = {"pan_part_R_P_mm_from_axis": mm(R_P), "pan_axis": "head_bracket z axis through the neck origin (src/head.py add_head)"}
    for s in SIDES:
        S = pl[ids[SHOULDER[s]]]
        t = np.linspace(0.0, 1.0, 2001)[:, None]
        seg = S.a + t * (S.b - S.a)
        rho_min = float(rho(seg).min())
        bound = rho_min - R_P - float(S.r)
        res[s] = {"shoulder_shape": SHOULDER[s], "shoulder_nearest_rho_mm": mm(rho_min), "capsule_radius_mm": mm(S.r),
                  "bound_mm_any_pan_any_tilt": mm(bound)}
    return res


# ---------------------------------------------------------------- mesh geoms
def label_geom_ids(m, names):
    out = []
    for n in names:
        g = mujoco.mj_name2id(m, OBJ.mjOBJ_GEOM, n)
        if g < 0:
            raise SystemExit(f"geom not in the model: {n}")
        out.append(g)
    return out


def arm_geoms(rs, m, side):
    """Every collision geom of the filter's shapes of one arm (frame, geoms), with the shape ids."""
    rows = {}
    for sp in rs.specs:
        if sp["arm"] == side:
            for g in sp["geoms"]:
                rows.setdefault(g, []).append(sp["id"])
    return rows


def mesh_dist(m, d, ga, gb):
    fromto = np.zeros(6)
    dist = mujoco.mj_geomDistance(m, d, ga, gb, 0.5, fromto)
    return float(dist), fromto[:3].copy(), fromto[3:].copy()


def item1_mesh(m, rs, pan_adr, tilt_adr, ids):
    """Mesh distance (mj_geomDistance on the convex hulls) between head_pan_part's hulls and each shoulder mount's collision mesh."""
    rec = neck_cad()
    d = mujoco.MjData(m)
    res = {}
    zs = zombie()
    for s in SIDES:
        pan_geoms = label_geom_ids(m, rec["filter_boxes"][PAN_PART]["solids"])
        sh_geoms = label_geom_ids(m, [f"openarm_{s}_link0_collision"])
        grid = np.zeros((len(PAN_GRID), len(TILT_GRID)))
        for ip, pn in enumerate(PAN_GRID):
            for it, tl in enumerate(TILT_GRID):
                rs.set_state(zs)
                d.qpos[:] = rs.data.qpos
                d.qpos[pan_adr] = np.radians(pn)
                d.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tl))
                mujoco.mj_kinematics(m, d)
                grid[ip, it] = min(mesh_dist(m, d, a, b)[0] for a in pan_geoms for b in sh_geoms)
        turn = []
        for pn in FULL_TURN:
            for tl in (0.0, 82.0):
                rs.set_state(zs)
                d.qpos[:] = rs.data.qpos
                d.qpos[pan_adr] = np.radians(pn)
                d.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tl))
                mujoco.mj_kinematics(m, d)
                turn.append((min(mesh_dist(m, d, a, b)[0] for a in pan_geoms for b in sh_geoms), pn, tl))
        tv = min(turn)
        i, j = np.unravel_index(grid.argmin(), grid.shape)
        res[s] = {"grid_min_mm": mm(grid.min()), "grid_min_at_pan": float(PAN_GRID[i]), "grid_min_at_tilt": float(TILT_GRID[j]),
                  "full_turn_min_mm": mm(tv[0]), "full_turn_min_at": {"pan": float(tv[1]), "tilt": tv[2]},
                  "min_mm_per_tilt": {f"{t:g}": mm(grid[:, k].min()) for k, t in enumerate(TILT_GRID) if t in (0.0, 50.0, 82.0)}}
    return res


# ---------------------------------------------------------------- item 2
def worst_pose_check(m, rs, ids, pan_adr, tilt_adr):
    rec = neck_cad()
    d = mujoco.MjData(m)
    cam_geoms = label_geom_ids(m, rec["filter_boxes"]["eagle_cam_body_box"]["solids"])
    out = {}
    for s in SIDES:
        pan_deg, tilt = WORST[s]
        zs = zombie()
        pl = placed_at(rs, pan_adr, tilt_adr, zs, pan_deg, tilt)
        rs.set_state(zs)
        d.qpos[:] = rs.data.qpos
        d.qpos[pan_adr] = np.radians(pan_deg)
        d.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tilt))
        mujoco.mj_kinematics(m, d)
        arm = arm_geoms(rs, m, s)
        best = None
        for gname, shape_ids in arm.items():
            g = mujoco.mj_name2id(m, OBJ.mjOBJ_GEOM, gname)
            for c in cam_geoms:
                dist, p_cam, p_arm = mesh_dist(m, d, c, g)
                if best is None or dist < best["_raw"]:
                    best = {"_raw": dist, "mesh_mm": mm(dist), "arm_geom": gname, "arm_body": mujoco.mj_id2name(m, OBJ.mjOBJ_BODY, int(m.geom_bodyid[g])),
                            "cam_geom": mujoco.mj_id2name(m, OBJ.mjOBJ_GEOM, c), "p_arm_world": p_arm.round(5).tolist(),
                            "p_cam_world": p_cam.round(5).tolist(), "shape_ids_of_geom": shape_ids, "_p_arm": p_arm}
        # which filter capsule of that arm is nearest the closest point on the arm mesh
        near = []
        for sp in rs.specs:
            if sp["arm"] != s or sp["kind"] != "capsule" or best["arm_geom"] not in sp["geoms"]:
                continue
            k = ids[sp["id"]]
            cap = pl[k]
            ab = cap.b - cap.a
            t = np.clip(np.dot(best["_p_arm"] - cap.a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
            near.append((float(np.linalg.norm(best["_p_arm"] - (cap.a + t * ab)) - cap.r), sp["id"]))
        del best["_p_arm"], best["_raw"]
        best["nearest_capsule_by_gap"] = sorted(near)[0][1] if near else None
        fg = {}
        for sp in rs.specs:
            if sp["arm"] == s and sp["id"] != "" and sp["part"] in ("link1", "link2", "shoulder_mount", "link3", "link0"):
                fg[sp["id"]] = mm(fgap(pl, ids, "eagle_cam_body_box", sp["id"]))
        fg_sorted = sorted(fg.items(), key=lambda kv: kv[1])
        # mesh distance of the camera hull to each arm link group, to see which link the closest approach is on
        per_link, bulge = {}, {}
        for gname, shape_ids in arm.items():
            g = mujoco.mj_name2id(m, OBJ.mjOBJ_GEOM, gname)
            hits = [mesh_dist(m, d, c, g) for c in cam_geoms]
            hit = min(hits, key=lambda h: h[0])
            per_link[gname] = hit[0]
            if gname in ("openarm_%s_link0_collision" % s, "openarm_%s_link1_collision" % s, "openarm_%s_link2_collision" % s):
                # the capsules of this arm group, at the mesh's closest point on the group: distance to each segment minus radius
                fr = [sp for sp in rs.specs if sp["arm"] == s and gname in sp["geoms"]]
                fb = mujoco.mj_name2id(m, OBJ.mjOBJ_BODY, fr[0]["frame"])
                pl_loc = (d.xmat[fb].reshape(3, 3).T @ (hit[2] - d.xpos[fb]))
                rows = []
                for sp in fr:
                    if sp["kind"] != "capsule":
                        continue
                    e0, e1 = np.asarray(sp["ends_local"][0], float), np.asarray(sp["ends_local"][1], float)
                    t0, t1 = sp.get("t_range", [0.0, 1.0])
                    A, Bp = e0 + t0 * (e1 - e0), e0 + t1 * (e1 - e0)
                    ab = Bp - A
                    t = np.clip(((pl_loc - A) @ ab) / max(float(ab @ ab), 1e-18), 0.0, 1.0)
                    dseg = float(np.linalg.norm(pl_loc - (A + t * ab)))
                    rows.append({"capsule": sp["id"], "dist_to_segment_mm": mm(dseg), "radius_mm": mm(sp["radius"]),
                                 "dist_minus_radius_mm": mm(dseg - sp["radius"])})
                bulge[gname] = {"mesh_closest_point_in_frame_mm": [mm(x) for x in pl_loc], "capsules": rows}
        out[s] = {"pose": {"pan_deg": pan_deg, "tilt_below_level_deg": tilt, "arms": "zombie", "pedestal_m": float(TASK_CFG["pedestal_q"])},
                  "mesh_closest": best,
                  "mesh_min_per_arm_geom_mm": {k: mm(v) for k, v in sorted(per_link.items(), key=lambda kv: kv[1])},
                  "capsule_check_at_mesh_closest_point": bulge,
                  "filter_gap_eagle_vs_arm_shapes_mm": dict(fg_sorted[:6]),
                  ("filter_gap_eagle_vs_left_link1_2_mm" if s == "left" else "filter_gap_eagle_vs_right_link2_mm"):
                      mm(fgap(pl, ids, "eagle_cam_body_box", "left_link1_2" if s == "left" else "right_link2"))}
    return out


def padding_table(m, rs, ids, pan_adr, tilt_adr, shape_ids):
    """Padding of each filter shape against the vertices of its own geoms (in the shape's frame).
    Box: per axis, half size minus the largest |coordinate| of the mesh vertices along that box axis.
    Capsule group (shapes sharing the same geoms): each vertex goes to the capsule it is nearest to (distance to its segment minus
    radius); padding = radius minus the largest segment distance of its vertices; 'uncovered' = largest (distance - radius) over all
    vertices of the group (above 0: the mesh sticks out of the capsules)."""
    zs = zombie()
    pl = placed_at(rs, pan_adr, tilt_adr, zs, 0.0, 0.0)
    rs.set_state(zs)
    d = rs.data
    mujoco.mj_kinematics(m, d)

    def verts(geoms, frame_b):
        V = []
        for g in geoms:
            gid = mujoco.mj_name2id(m, OBJ.mjOBJ_GEOM, g)
            mid = int(m.geom_dataid[gid])
            if mid < 0:
                raise SystemExit(f"geom {g} has no mesh")
            va, vn = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
            v = m.mesh_vert[va:va + vn]
            Rg = d.geom_xmat[gid].reshape(3, 3)
            w = d.geom_xpos[gid] + v @ Rg.T
            Rf = d.xmat[frame_b].reshape(3, 3)
            V.append((w - d.xpos[frame_b]) @ Rf)              # the frame's coordinates (rotation transpose)
        return np.vstack(V)

    rows = {}
    done = set()
    for sid in shape_ids:
        sp = rs.specs[ids[sid]]
        if sid in done:
            continue
        fb = int(mujoco.mj_name2id(m, OBJ.mjOBJ_BODY, sp["frame"]))
        if sp["kind"] == "box":
            V = verts(sp["geoms"], fb)
            C = np.asarray(sp["center_local"], float)
            Rl = np.zeros(9)
            mujoco.mju_quat2Mat(Rl, np.asarray(sp["quat_local"], float))
            Rl = Rl.reshape(3, 3)
            U = (V - C) @ Rl                                  # coordinates along the box axes
            ext = np.abs(U).max(axis=0)
            pad = np.asarray(sp["half"], float) - ext
            rows[sid] = {"kind": "box", "frame": sp["frame"], "geoms": sp["geoms"], "half_mm": [mm(x) for x in sp["half"]],
                         "mesh_extent_mm": [mm(x) for x in ext], "padding_mm_per_axis": [mm(x) for x in pad]}
            done.add(sid)
        else:
            group = [x["id"] for x in rs.specs if x["kind"] == "capsule" and x["geoms"] == sp["geoms"]]
            V = verts(sp["geoms"], fb)
            caps = []
            for g2 in group:
                c = rs.specs[ids[g2]]
                e0, e1 = np.asarray(c["ends_local"][0], float), np.asarray(c["ends_local"][1], float)
                t0, t1 = c.get("t_range", [0.0, 1.0])
                caps.append((g2, e0 + t0 * (e1 - e0), e0 + t1 * (e1 - e0), float(c["radius"])))
            def seg_dist(P, A, B):
                ab = B - A
                t = np.clip(((P - A) @ ab) / max(float(ab @ ab), 1e-18), 0.0, 1.0)
                return np.linalg.norm(P - (A + t[:, None] * ab), axis=1)
            D = np.stack([seg_dist(V, A, B) for _, A, B, _ in caps], axis=1)
            G = D - np.array([r for *_, r in caps])[None, :]
            assign = G.argmin(axis=1)
            uncovered = float(G.min(axis=1).max())
            for k, (g2, A, B, r) in enumerate(caps):
                mine = D[assign == k, k]
                need = float(mine.max()) if mine.size else 0.0
                rows[g2] = {"kind": "capsule", "frame": sp["frame"], "geoms": sp["geoms"], "radius_mm": mm(r),
                            "vertices_assigned": int(mine.size), "needed_radius_mm": mm(need), "padding_mm": mm(r - need),
                            "t_range": sp.get("t_range", None), "group_uncovered_depth_mm": mm(uncovered)}
                done.add(g2)
    return rows


def item2_padding(m, rs, ids, pan_adr, tilt_adr):
    shapes = ["eagle_cam_body_box", "head_pan_part", "head_tilt_bracket"]
    for s in SIDES:
        shapes += [x["id"] for x in rs.specs if x["arm"] == s and x["part"] in ("link1", "link2", "shoulder_mount")]
    return padding_table(m, rs, ids, pan_adr, tilt_adr, shapes)


def main():
    m, rs, ids, pan_adr, tilt_adr = setup()
    print("item 1a: chain")
    chains = item1_chain(m, rs, ids)
    for key, row in chains["paths"].items():
        print(f"  {key}: common ancestor {row['common_ancestor']}; joints on pan-part path {row['joints_pan_part']}; "
              f"on shoulder path {row['joints_shoulder']}")
    print("item 1b: numeric gap over pan, tilt, random arm/pedestal/base states")
    num, grid = item1_numeric(m, rs, ids, pan_adr, tilt_adr)
    for s in SIDES:
        g = num["grid_zombie"][s]
        print(f"  {s}: pan-grid min {g['min_mm']} mm at pan {g['min_at_pan']:+.0f} tilt {g['min_at_tilt']:g}; max {g['max_mm']} mm; "
              f"tilt spread at any pan {g['max_spread_over_tilt_mm']} mm")
        print(f"    random states: max deviation from the pan-only value {num['random_states']['max_deviation_from_pan_only_value_mm'][s]} mm")
        t = num["full_turn_zombie"][s]
        for k, v in t.items():
            print(f"    full turn {k}: min {v['full_turn_min_mm']} mm at pan {v['full_turn_min_at_pan']:+.1f}; pan-range min "
                  f"{v['pan_range_min_mm']} mm at {v['pan_range_min_at_pan']:+.1f}; outside pan range min {v['outside_pan_range_min_mm']}")
    rb = radial_bound(rs, m, ids, pan_adr, tilt_adr)
    delta = np.radians(0.5)                  # half of the 1 deg pan grid: the largest distance from a grid pan to the nearest grid pan
    rb["half_step_lipschitz"] = {"half_step_deg": 0.5, "filter_grid_min_mm": num["grid_zombie"]["left"]["min_mm"],
                                 "filter_bound_mm_all_pan": mm(num["grid_zombie"]["left"]["min_mm"] / 1000.0 - rb["pan_part_R_P_mm_from_axis"] / 1000.0 * delta)}
    print(f"  radial: R_P {rb['pan_part_R_P_mm_from_axis']} mm; bounds {rb['left']['bound_mm_any_pan_any_tilt']} / "
          f"{rb['right']['bound_mm_any_pan_any_tilt']} mm")
    print("item 1c: mesh distance, head_pan_part hulls vs shoulder mount collision mesh")
    mesh1 = item1_mesh(m, rs, pan_adr, tilt_adr, ids)
    for s in SIDES:
        print(f"  {s}: grid min {mesh1[s]['grid_min_mm']} mm at pan {mesh1[s]['grid_min_at_pan']:+.0f} tilt {mesh1[s]['grid_min_at_tilt']:g}; "
              f"full turn min {mesh1[s]['full_turn_min_mm']} mm at {mesh1[s]['full_turn_min_at']}")
    print("item 2a: worst poses, mesh vs filter")
    w = worst_pose_check(m, rs, ids, pan_adr, tilt_adr)
    for s in SIDES:
        c = w[s]["mesh_closest"]
        fk = "filter_gap_eagle_vs_left_link1_2_mm" if s == "left" else "filter_gap_eagle_vs_right_link2_mm"
        print(f"  {s} pan {WORST[s][0]:+.0f} tilt {WORST[s][1]:g}: mesh {c['mesh_mm']} mm ({c['cam_geom']} | {c['arm_geom']}), "
              f"nearest capsule {c['nearest_capsule_by_gap']}; filter gap eagle vs that pair {w[s][fk]} mm")
    print("item 2b: padding of each filter shape against its mesh vertices")
    pad = item2_padding(m, rs, ids, pan_adr, tilt_adr)
    for k, v in pad.items():
        print(f"  {k}: {v}")
    # what the live filter sees for the neck: RobotState has no neck angles, so RobotShapes.set_state leaves the neck at qpos0
    rs.set_state(zombie())
    live = {"qpos0_pan_deg": round(float(np.degrees(m.qpos0[pan_adr])), 4),
            "qpos0_tilt_joint_deg": round(float(np.degrees(m.qpos0[tilt_adr])), 4),
            "qpos0_tilt_below_level_deg": round(float(np.degrees(m.qpos0[tilt_adr])) + float(robot_specs.HEAD_CFG["camera_pitch_deg"]), 4)}
    A_, B_, C_, R_ = rs.place_arrays()
    pl_live = placed_from_arrays(rs, A_, B_, C_, R_)
    live["filter_gap_eagle_vs_left_link1_2_mm"] = mm(fgap(pl_live, ids, "eagle_cam_body_box", "left_link1_2"))
    live["filter_gap_eagle_vs_right_link2_mm"] = mm(fgap(pl_live, ids, "eagle_cam_body_box", "right_link2"))
    live["filter_gap_pan_part_vs_left_shoulder_mm"] = mm(fgap(pl_live, ids, PAN_PART, "left_shoulder_mount"))
    print(f"live filter neck (qpos0): {live}")
    # mesh pose sweep at the worst tilt, to see whether the mesh ever touches
    doc = {"filter": {"shapes": str(SHAPES.relative_to(ROOT)), "margin_mm": mm(MARGIN_M), "never_close_note":
                      "the merged list (robot_shapes.json never_close_pairs) holds head_pan_part vs both shoulder mounts (source decided)"},
           "grid": {"pan_deg": [-90, 90, 1], "tilt_below_level_deg": TILT_GRID.tolist(), "full_turn_step_deg": 0.5},
           "item1_chain": chains, "item1_numeric": num, "item1_radial_bound": rb, "item1_mesh": mesh1,
           "item2_worst_pose": w, "item2_padding": pad,
           "random": {"states": N_ARM, "pairs_per_state": K_PER, "seed": 0}, "live_filter_neck": live}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=1, default=float) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, OUT)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
