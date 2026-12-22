"""Bench stance support for the sampler: the inverse-reach region helpers (after the grid-search removal, M370) (David 2026-10-23, step 3 part C, decisions-log M170 to M172; replaces the measured bench rectangle).

    maps = load_maps("data/reach_map")                                        # {(side, bin): ReachMap}, with the files' stamps
    sweep = creep_blocked(furniture, footprint, yaw, back_m)                   # the creep-in path sweep (the sampler's path-in check)

The robot faces the bench: its heading is fixed, perpendicular to the bench edge, so the base frame has x towards the bench and y along it (to the left). Everything below is in that frame or in the
"bench frame" (n = the direction the robot faces, t = n turned 90 degrees to the left).

Region (C2b). For one arm, an object's depth from the bench edge and the heights of its grasp-band points, the region is a stack (one array per pedestal command) over the floor spots (1 cm) of the base
origin, written as (b, o): b = how far ahead of the base the object is, o = how far to the left. A cell holds the number of bench-approach bins (BENCH_STANCE_CFG["approach_bins"]) in which at least one
grasp-band height is reachable at that spot (the reach map of that arm and bin, looked up in the shoulder frame at the pedestal height), when the eagle camera sees the target with the framing margin
(STANCE_REQUIREMENTS["view_min_margin"], the grasp-band's lowest and highest point both), else 0. It depends only on the object relative to the base, so sliding the object along the bench slides the
region; it is cached by (arm, depth, heights, bench_open, the maps' stamps, the robot and camera numbers). Array lookups only: no IK, no simulation.
Two of the three geometry filters of the spec are NOT in the cached region (they depend on where along the bench the spot is): the base footprint against the bench legs, walls and other furniture and the
zombie pose's 40 mm clearance to the bench are applied in the overlay by `extra_blocked` (the stance finder's FurnitureMap.blocked and HomeClearanceMap.clear_mask, built by the pipeline); the result
for a cell is the same (M172).

Obstacle filter (C2c, plan time, not cached): other objects are vertical cylinders (position, radius, z range) grown by a margin. For a cell, a pedestal height and a bin, the arm's swept volume is the chain
shoulder -> pre-grasp point -> grasp point thickened by the arm's radius; a bin whose chain meets any cylinder is removed from that cell (the count only goes down).



Contents:
    load_maps, bench_frame, camera_poses, pedestal_commands, creep_blocked, robot_silhouettes, gripper_view_ok, box_surface_samples, cylinder_surface_samples.
"""

import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

from src.head import camera_state, posed_data
from src.reach_map import load_map
from src.task_config import BENCH_STANCE_CFG, PICK_PLACE_CFG, STANCE_CFG, STANCE_REQUIREMENTS

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def load_maps(path, sides=("left", "right")):
    """The finished reach maps of a folder: {(side, bin): ReachMap}, one per file, not merged; `maps_stamp(maps, arm)` of the result tells which build they are.

    Args:
        path (str or Path): The folder.
        sides (tuple of str): Which arms to load. Defaults to both.

    Raises:
        FileNotFoundError: If the folder does not exist, or holds no map file of the requested arms (before 2026-12-22 both gave an empty dict, and a search with no maps found
            "0 candidates" without saying why).
    """
    if not Path(path).is_dir():
        raise FileNotFoundError(f"reach map folder {path!r} does not exist: the maps are built by experiments/reach_map_build.py (about 63 min) or restored from a copy (the folder is data/reach_map)")
    files = sorted(p for s in sides for p in Path(path).glob(f"{s}_bin*.npz"))
    if not files:
        raise FileNotFoundError(f"reach map folder {path!r} has no map file for {tuple(sides)} (expected {sides[0]}_bin0.npz and so on): the maps are built by experiments/reach_map_build.py (about 63 min) or restored from a copy")
    maps = {}
    for f in files:
        rm = load_map(f)
        rm.stamp = str(np.load(f)["stamp"])
        maps[(rm.side, rm.bin)] = rm
    return maps


def bench_frame(yaw):
    """The bench frame for a robot heading that faces the bench: (n, t): n the heading's unit vector, t it turned 90 degrees to the left (world xy)."""
    return np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])


def camera_poses(model, qs, camera="eagle_cam", chk=None, ref_stance=None, cache_dir=None):
    """The eagle camera's pose in the base frame for each pedestal command (the camera is fixed to the torso, so only the pedestal moves it).

    Args:
        model (mujoco.MjModel): The compiled model.
        qs (iterable of float): The pedestal commands.
        camera (str): The camera name. Defaults to "eagle_cam".
        chk (src.stance_checks.StanceChecks or None): With it (and ref_stance), the robot's silhouettes ("sil", see robot_silhouettes) and the grippers-in-view flags ("grip", gripper_view_ok) are added.
        ref_stance (tuple or None): (x, y, yaw) where the silhouettes are rendered. Defaults to None.
        cache_dir (str or Path or None): Where the silhouettes are kept.

    Returns:
        dict: {"qs", "pos" (nq, 3), "R" (nq, 3, 3) (camera axes in the base frame), "W", "H" (pixels), "fovy" (degrees)}, plus "sil" (bool (nq, H, W)) and "grip" (bool (nq,)) when chk is given.
    """
    import mujoco
    from src import robot_specs
    d = mujoco.MjData(model)
    root, c = model.body("base_link").id, model.camera(camera).id
    pos, R = [], []
    for q in qs:
        for jn in robot_specs.PEDESTAL_SPECS["joints"]:
            d.qpos[model.joint(jn).qposadr[0]] = float(q)
        mujoco.mj_kinematics(model, d)
        mujoco.mj_camlight(model, d)
        Rb, pb = d.xmat[root].reshape(3, 3), d.xpos[root]
        cp, cR = camera_state(model, d)                 # the camera from the head's readings (the head at its working pose), through the model
        pos.append(Rb.T @ (cp - pb))
        R.append(Rb.T @ cR)
    W, H = [float(v) for v in model.cam_resolution[c]]
    out = {"qs": [float(q) for q in qs], "pos": np.array(pos), "R": np.array(R), "W": W, "H": H, "fovy": float(model.cam_fovy[c])}
    if chk is not None:
        out["sil"] = robot_silhouettes(model, chk, qs, ref_stance, camera, cache_dir)
        out["grip"] = gripper_view_ok(chk, qs, ref_stance)
        out["arm_pts"] = arm_points(model, chk)
    return out


def pedestal_commands(cfg=BENCH_STANCE_CFG):
    """The pedestal commands searched, metres (BENCH_STANCE_CFG["pedestal_range"] every "pedestal_step")."""
    lo, hi = cfg["pedestal_range"]
    return [round(float(v), 6) for v in np.arange(lo, hi + 1e-9, cfg["pedestal_step"])]


def _shift(B, dy, dx):
    """B shifted so that out[iy, ix] = B[iy + dy, ix + dx] (False outside)."""
    out = np.zeros_like(B)
    ny, nx = B.shape
    ys, xs = slice(max(0, -dy), min(ny, ny - dy)), slice(max(0, -dx), min(nx, nx - dx))
    yd, xd = slice(max(0, dy), min(ny, ny + dy)), slice(max(0, dx), min(nx, nx + dx))
    out[ys, xs] = B[yd, xd]
    return out


def creep_blocked(furniture, footprint, yaw, back_m, margin_m=0.01, heading_err_deg=1.0):
    """H2: the base positions from which the creep-in path to the stance is not clear: the stance is where the path ends, the path is a straight line of length back_m from the approach spot behind it (the robot
    faces the bench along it); the base footprint, grown by the stopping error (margin_m, and the heading +- heading_err_deg), swept along it must stay clear of the furniture map's BASE layer (bench legs, walls).

    Args:
        furniture (src.furniture_map.FurnitureMap): The scene's furniture map.
        footprint (numpy.ndarray): The base footprint (K, 2), base frame.
        yaw (float): The heading (facing the bench).
        back_m (float): The creep-in distance, metres (TASK_CFG["staging_approach_back_m"]).
        margin_m, heading_err_deg (float): The stopping error the corridor is widened by.

    Returns:
        numpy.ndarray: Bool, the grid of the furniture map: True where the creep-in path ending at that cell clips something.
    """
    ring = margin_m * np.array([[math.cos(a), math.sin(a)] for a in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
    pts = (np.asarray(footprint, float)[:, None, :] + ring[None]).reshape(-1, 2)
    from scipy.spatial import ConvexHull
    grown = pts[ConvexHull(pts).vertices]
    out = np.zeros(furniture.shape, bool)
    steps = int(math.ceil(back_m / furniture.res))
    for th in (yaw - math.radians(heading_err_deg), yaw, yaw + math.radians(heading_err_deg)):
        c, s = math.cos(th), math.sin(th)
        B = furniture._grow("base", grown @ np.array([[c, s], [-s, c]]))
        for k in range(steps + 1):
            d = min(k * furniture.res, back_m)
            # the footprint is at the cell minus d along the heading when the robot has crept d metres of the way
            dx, dy = int(round(-d * math.cos(yaw) / furniture.res)), int(round(-d * math.sin(yaw) / furniture.res))
            out |= _shift(B, dy, dx)
    return out


def robot_silhouettes(model, chk, qs, stance_xy_yaw, camera="eagle_cam", cache_dir=None, say=print):
    """The robot's silhouette in the eagle image at the zombie pose for each pedestal command (F3): bool (nq, H, W), True where a robot geom is the nearest surface.

    The camera is fixed to the torso, so for a given pedestal command the robot looks the same from the camera wherever the base stands (F0c, checked by experiments/f0_silhouette_check.py);
    the mask is the union of two renders at one stance: the robot alone (every geom that is not under base_link made fully transparent) and the robot in the scene (the picture the occlusion measure of src/stance_checks.py sees; the two differ by about 2.5 % of the arm pixels where the arm and the bench are nearly at the same depth, F0).

    Args:
        model (mujoco.MjModel): The compiled model (with the eagle camera).
        chk (src.stance_checks.StanceChecks): Places the robot at a stance with both arms at home.
        qs (iterable of float): The pedestal commands.
        stance_xy_yaw (tuple): (x, y, yaw) where the robot is placed for the renders (any stance gives the same silhouette).
        camera (str): The camera. Defaults to "eagle_cam".
        cache_dir (str or Path or None): A folder to keep the masks in (an npz named by a hash of the camera pose and the home pose); None: not cached.
        say (callable): Progress lines.

    Returns:
        numpy.ndarray: Bool (nq, H, W).
    """
    import copy
    import mujoco
    qs = [float(q) for q in qs]
    c = model.camera(camera).id
    chk.place((*stance_xy_yaw, qs[0]))
    key = hashlib.sha256(json.dumps({"qs": [round(q, 5) for q in qs], "home": np.round(np.concatenate([np.asarray(chk.home[k], float) for k in ("left", "right")]), 5).tolist(), "fov": float(model.cam_fovy[c]),
                                      "res": [int(v) for v in model.cam_resolution[c]], "pos": np.round(model.cam_pos[c], 5).tolist(), "quat": np.round(model.cam_quat[c], 5).tolist(),
                                      "ngeom": int(model.ngeom)}).encode()).hexdigest()[:20]
    path = None if cache_dir is None else Path(cache_dir) / f"silhouette_{key}.npz"
    if path is not None and path.exists():
        try:
            z = np.load(path)
            return np.unpackbits(z["mask"], axis=-1)[..., :int(z["w"])].astype(bool)
        except Exception as e:
            say(f"[bench_stance] silhouette cache unreadable ({e}); rendering again")
    root = model.body("base_link").id

    def under_root(b):
        while b > 0:
            if b == root:
                return True
            b = int(model.body_parentid[b])
        return False

    m2 = copy.copy(model)
    keep = np.array([under_root(int(model.geom_bodyid[g])) for g in range(model.ngeom)])
    m2.geom_rgba = model.geom_rgba.copy()
    m2.geom_rgba[~keep, 3] = 0.0
    W, H = [int(v) for v in model.cam_resolution[c]]
    out = np.zeros((len(qs), H, W), bool)
    for mod in (m2, model):                                  # the robot alone, and the robot in the scene (the finder's own picture): the union, so a pixel either shows counts
        r = mujoco.Renderer(mod, H, W)
        r.enable_segmentation_rendering()
        try:
            for i, q in enumerate(qs):
                chk.place((*stance_xy_yaw, q))
                r.update_scene(posed_data(mod, chk.d), camera=camera)        # the camera at the head's readings (src/head.py)
                seg = r.render()
                gid = np.where(seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[:, :, 0], -1)
                out[i] |= (gid >= 0) & keep[np.clip(gid, 0, model.ngeom - 1)]
        finally:
            r.close()
    if path is not None:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp.npz")
        np.savez_compressed(tmp, mask=np.packbits(out, axis=-1), w=W)
        tmp.replace(path)
    return out


def arm_points(model, chk, max_points=500, sample_margin=0.003):
    """Points on the surface of both arms at the zombie pose, in the base frame (base at the origin, yaw 0, pedestal command 0; z the world height with the base resting), thinned to at most max_points
    (the stance finder's HomeClearanceMap takes the same points)."""
    from src.home_clearance_map import _decimate, surface_samples
    chk.place((0.0, 0.0, 0.0, 0.0))
    pts = np.concatenate([surface_samples(model, chk.d, g) for g in chk.arm_geoms])
    cell = 0.01
    P = _decimate(pts, cell)
    while len(P) > max_points:
        cell *= 1.25
        P = _decimate(pts, cell)
    return P


def gripper_view_ok(chk, qs, stance_xy_yaw, margin=STANCE_REQUIREMENTS["view_min_margin"]):
    """Per pedestal command: both grippers (tool point, hand, finger tips) at home are inside the fixed view with the margin (bool (nq,)). They ride with the torso, so the stance does not matter."""
    out = []
    for q in qs:
        mg = chk.view_margin((*stance_xy_yaw, float(q)))["margins"]
        out.append(min(v for k, v in mg.items() if "gripper" in k) >= margin - 1e-9)
    return np.array(out)


def box_surface_samples(corners, n=7):
    """Points spread over the surface of the axis-aligned box that holds `corners` ((8, 3) world points): n x n on each of the 6 faces."""
    lo, hi = np.min(corners, axis=0), np.max(corners, axis=0)
    g = np.linspace(0.0, 1.0, n)
    A, B = np.meshgrid(g, g)
    A, B = A.ravel(), B.ravel()
    pts = []
    for ax in range(3):
        o1, o2 = [i for i in range(3) if i != ax]
        for side in (lo[ax], hi[ax]):
            P = np.zeros((len(A), 3))
            P[:, ax], P[:, o1], P[:, o2] = side, lo[o1] + A * (hi[o1] - lo[o1]), lo[o2] + B * (hi[o2] - lo[o2])
            pts.append(P)
    return np.concatenate(pts)


def cylinder_surface_samples(xy, radius, z0, z1, n_ang=24, n_z=7):
    """Points over a vertical cylinder's side and its top disc (world), centre xy, from z0 to z1."""
    a = np.linspace(0, 2 * math.pi, n_ang, endpoint=False)
    side = np.array([[xy[0] + radius * math.cos(t), xy[1] + radius * math.sin(t), z] for z in np.linspace(z0, z1, n_z) for t in a])
    top = np.array([[xy[0] + r * math.cos(t), xy[1] + r * math.sin(t), z1] for r in (0.0, 0.5 * radius) for t in a])
    return np.concatenate([side, top])

