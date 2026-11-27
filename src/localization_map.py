"""The localization map: a horizontal slice of the fixed scene at the lidar's scan plane, with a distance-lookup grid (navigation stage 2).

Design plan section 13.1 (the two-maps rule); decision row M345. The particle filter (a later stage) compares each lidar scan with this
map, as AMCL does: a beam's predicted range is found by stepping along it until it reaches an occupied cell, and the stored distance lets
it measure how far a scan point is from the nearest obstacle.

Two maps, two jobs (design plan 13.1):
  * The planner grid (src/nav_grid.py, 5 cm cells, the A* planner) is for collision-free paths. It is not changed by this module.
  * This module's map is one slice at the lidar's scan plane height (LIDAR_SPECS and the model, as src/lidar.py). It holds only what
    the lidar can see. The bench is open underneath, so it appears as its legs only.

Build: from the scene file, never from the running simulation. The loose furniture (the lab stool, the waste bin, the rolling cart, the fire
extinguisher and the other free-jointed objects) starts at its scene-file pose; physics then settles it once onto the floor or the bench
(settled_start_state, a copy of the model with the robot's collisions off, so the robot does not hit anything while the furniture comes to
rest). The map stands for the one-time mapping drive, so it shows the furniture where it rests. The fixed scene's geoms are tested exactly at
the plane height, cell by cell: a cell is occupied when its centre lies inside a primitive geom (box, cylinder, capsule or sphere). The plane
height comes from the model alone: the base's rest height (its lowest contact sphere, base_rest_height) plus the lidar's mount. The robot and the
task objects (bodies named task_* and pour_ball_*) are left out. The same containment test is used by experiments/lidar_slice_picture.py.

Arrays (rows are y, columns are x; cell (iy, ix) has its centre at x0 + (ix + 0.5) * cell, y0 + (iy + 0.5) * cell):
  state     uint8: OUTSIDE (0) outside the room's interior and not occupied; FREE (1); OCCUPIED (2).
  distance  float32, metres: from the cell centre to the nearest occupied cell centre (exact Euclidean distance transform, no cap);
            0 on occupied cells.
  start_mask bool: the self-orientation start mask (design plan 13.1). A cell is in it when it is FREE in the slice and its distance
            value is at least the base's half-width (read from the model: base_half_width). Deliberately generous: it ignores the bench
            top and everything else above the scan plane, so a robot parked with its base under the bench top still has its true spot
            among the first guesses. The A* planner grid (src/nav_grid.py) is not used for it.

Cache: data/localization_map/localization_map.npz (path from LOCALIZATION_MAP_SPECS). It holds a staleness key, a SHA-256 over the version,
the cell size, the margin, the slice height, the room, the base half-width and the geometry of every fixed geom. A cache whose key differs
is rebuilt.
"""

import hashlib
import json
import math
import os
import time
from pathlib import Path

import mujoco
import numpy as np
from scipy import ndimage

from src import robot_specs
from src.lidar import robot_geom_mask

ROOT = Path(__file__).resolve().parents[1]
VERSION = "localization_map_v4"  # changing this string forces a rebuild of every cache
OUTSIDE, FREE, OCCUPIED = 0, 1, 2
GEOM_PLANE, GEOM_SPHERE, GEOM_CAPSULE, GEOM_CYLINDER, GEOM_BOX = 0, 2, 3, 5, 6
TASK_BODY_PREFIXES = ("task_", "pour_ball_")  # bodies a task places or moves: the beakers, the hotplate, the pour balls (src/pour_scene.BALL_PREFIX)
EXCLUDED_GEOM_PREFIXES = ("fc_slot",)  # object slots, as src/nav_footprint.obstacles_from_model
BASE_BODY = "base_link"  # the robot base body (its free joint is "base_float")
CHASSIS_GEOM = "base_link_geom"  # the base's chassis mesh: the base footprint the start mask's half-width is read from
_SIGNS = np.array([[a, b, c] for a in (-1.0, 1.0) for b in (-1.0, 1.0) for c in (-1.0, 1.0)])


def inside_primitive(kind, size, local):
    """Says which points lie inside a primitive geom: the exact test used for every cell.

    Args:
        kind (int): The geom's MuJoCo type: GEOM_BOX, GEOM_CYLINDER, GEOM_CAPSULE or GEOM_SPHERE.
        size (numpy.ndarray): The geom's size as MuJoCo stores it (box: half sizes; cylinder and capsule: radius, half length; sphere: radius).
        local (numpy.ndarray): (N, 3) points in the geom's own frame, metres.

    Returns:
        numpy.ndarray: Boolean, N values.
    """
    if kind == GEOM_BOX:
        return np.all(np.abs(local) <= size, axis=1)
    if kind == GEOM_SPHERE:
        return np.linalg.norm(local, axis=1) <= size[0]
    if kind == GEOM_CYLINDER:
        return (np.hypot(local[:, 0], local[:, 1]) <= size[0]) & (np.abs(local[:, 2]) <= size[1])
    zc = np.clip(local[:, 2], -size[1], size[1])  # capsule: a segment of half length size[1] along z, radius size[0]
    return np.linalg.norm(local - np.stack([np.zeros_like(zc), np.zeros_like(zc), zc], axis=1), axis=1) <= size[0]


def _is_task_body(model, body):
    """True when the body, or a body above it, is a task object (its name starts with one of TASK_BODY_PREFIXES)."""
    b = int(body)
    while b > 0:
        if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b).startswith(TASK_BODY_PREFIXES):
            return True
        b = int(model.body_parentid[b])
    return False


def fixed_geoms(model):
    """The ids of the fixed scene's geoms the lidar can see: not the robot, not a plane, not a task object or an object slot.

    The scene's furniture (the lab stool, the waste bin, the rolling cart, the fire extinguisher, the cabinet and its doors) is kept:
    it has free or hinge joints in the model, but no task moves it, and the lidar sees it. Task objects are the bodies named in
    TASK_BODY_PREFIXES (the beakers, the hotplate, the pour balls).

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        list of int: The geom ids, in model order.
    """
    robot = robot_geom_mask(model)
    out = []
    for g in range(model.ngeom):
        if robot[g] or int(model.geom_type[g]) == GEOM_PLANE:
            continue
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if name.startswith(EXCLUDED_GEOM_PREFIXES) or _is_task_body(model, model.geom_bodyid[g]):
            continue
        out.append(g)
    return out


def room_bounds(model, data):
    """The room's interior: the inside faces of the four walls (geoms wall_w, wall_e, wall_s, wall_n), and the walls' outside faces.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): Its data (the walls are fixed, so their positions are the model's).

    Returns:
        tuple: (xmin, xmax, ymin, ymax) of the interior, and (ox0, ox1, oy0, oy1) of the walls' outside faces, metres.
    """
    def box(name):
        g = model.geom(name).id
        return data.geom_xpos[g], model.geom_size[g]
    (pw, sw), (pe, se), (ps, ss), (pn, sn) = box("wall_w"), box("wall_e"), box("wall_s"), box("wall_n")
    inner = (pw[0] + sw[0], pe[0] - se[0], ps[1] + ss[1], pn[1] - sn[1])
    outer = (pw[0] - sw[0], pe[0] + se[0], ps[1] - ss[1], pn[1] + sn[1])
    return inner, outer


def start_state(model):
    """The scene file's starting state: a data object with the model's qpos0 and its kinematics (no physics). The running simulation is not used.

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        mujoco.MjData: Its geom and body poses are the starting positions of the scene file (free-jointed objects included, unsettled).
    """
    d = mujoco.MjData(model)
    d.qpos[:] = model.qpos0
    mujoco.mj_kinematics(model, d)
    return d


def settled_start_state(model, seconds=1.0):
    """The loose furniture at rest: the scene file's pose, then physics for `seconds` with the robot's collisions off, in a copy of the model.

    The copy is made by saving the model to a temporary binary file and loading it back, so the model the simulation runs on is not changed.
    Only the loose objects move in the copy (the robot is kept out of contact, and the fixed scene does not move). Deterministic for a given model.

    Args:
        model (mujoco.MjModel): The compiled model.
        seconds (float): Physics time to let the loose objects come to rest, seconds. Defaults to 1.0 (the furniture is at rest after about 0.4 s).

    Returns:
        mujoco.MjData: Data of the copy, with the poses of every geom at rest.
    """
    tmp = ROOT / robot_specs.LOCALIZATION_MAP_SPECS["cache_dir"] / "_settle_copy.mjb"
    tmp.parent.mkdir(parents=True, exist_ok=True)
    mujoco.mj_saveModel(model, str(tmp), None)
    try:
        copy = mujoco.MjModel.from_binary_path(str(tmp))
    finally:
        tmp.unlink(missing_ok=True)
    robot = robot_geom_mask(copy)
    copy.geom_contype[robot] = 0
    copy.geom_conaffinity[robot] = 0
    d = mujoco.MjData(copy)
    d.qpos[:] = copy.qpos0
    mujoco.mj_forward(copy, d)
    while d.time < seconds:
        mujoco.mj_step(copy, d)
    return d, copy


def base_rest_height(model):
    """The height of the base origin above the floor when the robot stands on its wheels and casters, metres, from the model.

    It is minus the lowest of the base's contact spheres (the geoms named contact_* on base_link, in the base frame): the spheres sit on the
    floor, so this is the rest height, with no running state involved.

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        float: The rest height, metres (0.1527 for this robot).
    """
    base = model.body(BASE_BODY).id
    lowest = None
    for g in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if int(model.geom_bodyid[g]) == base and name.startswith("contact_") and int(model.geom_type[g]) == GEOM_SPHERE:
            bottom = float(model.geom_pos[g][2] - model.geom_size[g][0])
            lowest = bottom if lowest is None else min(lowest, bottom)
    if lowest is None:
        raise ValueError("no contact_* sphere on the base: cannot read the rest height from the model")
    return -lowest


def loose_furniture(model):
    """The loose objects of the scene (free-jointed, not the robot, not a task object) and their starting positions in the scene file.

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        list of dict: {"body", "start_xyz_m", "start_quat_wxyz"} from model.qpos0, in model order.
    """
    robot_bodies = set()
    base = model.body("base_link").id
    for b in range(1, model.nbody):
        x = b
        while x > 0:
            if x == base:
                robot_bodies.add(b)
                break
            x = int(model.body_parentid[x])
    out = []
    for b in range(1, model.nbody):
        if b in robot_bodies or _is_task_body(model, b) or int(model.body_jntnum[b]) == 0:
            continue
        for j in range(int(model.body_jntadr[b]), int(model.body_jntadr[b]) + int(model.body_jntnum[b])):
            if int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
                a = int(model.jnt_qposadr[j])
                out.append({"body": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b),
                            "start_xyz_m": [float(v) for v in model.qpos0[a:a + 3]],
                            "start_quat_wxyz": [float(v) for v in model.qpos0[a + 3:a + 7]]})
    return out


def plane_height(model, specs=None):
    """The scan plane's height above the floor, metres: the base's rest height plus the lidar's mount height (as src/lidar.py makes it).

    It depends on the model only (not on the running simulation), so the plane does not move when the robot does.
    """
    from src.lidar import deck_mount
    specs = robot_specs.LIDAR_SPECS if specs is None else specs
    offset, _, _ = deck_mount(model, specs["mount_height_above_deck_m"])
    return float(base_rest_height(model) + offset[2])


def slice_occupancy(model, data, geom_ids, z, xs, ys):
    """Which cells of the grid have their centre inside one of the given geoms at height z.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): Its data (the geoms' world poses).
        geom_ids (iterable of int): The geoms to test.
        z (float): The plane's height, metres.
        xs (numpy.ndarray): The cell-centre x values (columns), metres, increasing.
        ys (numpy.ndarray): The cell-centre y values (rows), metres, increasing.

    Returns:
        numpy.ndarray: Boolean (len(ys), len(xs)), True where a cell centre is inside a geom. Geoms that do not reach z are skipped.
    """
    out = np.zeros((len(ys), len(xs)), dtype=bool)
    for g in geom_ids:
        centre = data.geom_xpos[g]
        rot = data.geom_xmat[g].reshape(3, 3)
        corners = centre + (model.geom_aabb[g, :3] + _SIGNS * model.geom_aabb[g, 3:]) @ rot.T
        if not (corners[:, 2].min() <= z <= corners[:, 2].max()):
            continue
        i0 = int(np.searchsorted(xs, corners[:, 0].min(), side="left"))
        i1 = int(np.searchsorted(xs, corners[:, 0].max(), side="right"))
        j0 = int(np.searchsorted(ys, corners[:, 1].min(), side="left"))
        j1 = int(np.searchsorted(ys, corners[:, 1].max(), side="right"))
        if i1 <= i0 or j1 <= j0:
            continue
        gx, gy = np.meshgrid(xs[i0:i1], ys[j0:j1])
        points = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)], axis=1) - centre
        inside = inside_primitive(int(model.geom_type[g]), model.geom_size[g], points @ rot)
        out[j0:j1, i0:i1] |= inside.reshape(gx.shape)
    return out


def base_half_width(model):
    """Half the base's smaller horizontal side, metres, read from the chassis mesh's bounding box in the base frame (not typed in).

    Args:
        model (mujoco.MjModel): The compiled model.

    Returns:
        tuple: (half_width_m, source): the value, and a dict saying where it came from (the geom, the two sides, the rule).
    """
    g = model.geom(CHASSIS_GEOM).id
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.geom_quat[g])
    rot = rot.reshape(3, 3)
    corners = model.geom_pos[g] + (model.geom_aabb[g, :3] + _SIGNS * model.geom_aabb[g, 3:]) @ rot.T
    extent = corners.max(axis=0) - corners.min(axis=0)
    half = float(min(extent[0], extent[1]) / 2.0)
    return half, {"geom": CHASSIS_GEOM, "x_side_m": float(extent[0]), "y_side_m": float(extent[1]),
                  "rule": "half of the smaller horizontal side of the chassis bounding box, in the base frame (model geom_aabb, geom_pos, geom_quat)"}


def _staleness_key(model, start, specs, geom_ids, z, inner, outer, half_width):
    """The SHA-256 of everything the maps depend on, including the loose furniture's starting positions; a cache with another key is rebuilt.

    Args:
        model (mujoco.MjModel): The compiled model.
        start (mujoco.MjData): The starting state (start_state), whose geom poses are hashed.
        specs (dict): LOCALIZATION_MAP_SPECS.
        geom_ids (list of int): The fixed geoms (their starting poses are hashed).
        z (float): The slice height, metres.
        inner, outer (tuple): The room's inside and outside faces, metres.
        half_width (float): The base's half-width, metres.
    """
    from src.run_record import model_hash
    h = hashlib.sha256()
    h.update(json.dumps({"version": VERSION, "model_sha256": model_hash(model), "cell_m": specs["cell_m"], "margin_m": specs["margin_m"],
                         "slice_z_m": round(z, 12), "room_inner": [round(v, 12) for v in inner],
                         "walls_outer": [round(v, 12) for v in outer], "base_half_width_m": round(half_width, 12),
                         "loose_furniture_start": loose_furniture(model)}, sort_keys=True).encode())
    for g in geom_ids:
        h.update((mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").encode())
        h.update(np.array([int(model.geom_type[g])], dtype=np.int64).tobytes())
        h.update(np.ascontiguousarray(model.geom_size[g], dtype=np.float64).tobytes())
        h.update(np.ascontiguousarray(start.geom_xpos[g], dtype=np.float64).tobytes())
        h.update(np.ascontiguousarray(start.geom_xmat[g], dtype=np.float64).tobytes())
    return h.hexdigest()


def _grid_axes(outer, margin, cell):
    """The cell-centre axes of the map: the walls' outside faces plus the margin, in whole cells."""
    x0, x1 = outer[0] - margin, outer[1] + margin
    y0, y1 = outer[2] - margin, outer[3] + margin
    nx = int(round((x1 - x0) / cell))
    ny = int(round((y1 - y0) / cell))
    xs = x0 + (np.arange(nx) + 0.5) * cell
    ys = y0 + (np.arange(ny) + 0.5) * cell
    return xs, ys, (x0, y0)


def build_localization_map(model, specs=None):
    """Builds the grids from the scene file (no cache). The running simulation is not read.

    Args:
        model (mujoco.MjModel): The compiled model with the robot and the scene.
        specs (dict or None): LOCALIZATION_MAP_SPECS. Defaults to robot_specs.LOCALIZATION_MAP_SPECS.

    Returns:
        dict: "state", "distance", "start_mask" (the arrays), and "meta": version, x0, y0, cell_m, shape, slice_z_m, room_inner,
        walls_outer, base_half_width_m, base_half_width_source, loose_furniture_start, fixed_geoms (count), key, build_s.
    """
    specs = dict(robot_specs.LOCALIZATION_MAP_SPECS if specs is None else specs)
    t0 = time.time()
    cell = float(specs["cell_m"])
    start = start_state(model)  # the scene-file poses: the key is taken from these, so it needs no physics
    z = plane_height(model)
    inner, outer = room_bounds(model, start)
    half_width, half_source = base_half_width(model)
    xs, ys, (x0, y0) = _grid_axes(outer, specs["margin_m"], cell)
    geoms = fixed_geoms(model)
    key = _staleness_key(model, start, specs, geoms, z, inner, outer, half_width)
    rest, _copy = settled_start_state(model)  # the loose furniture at rest, for the grids
    occupied = slice_occupancy(model, rest, geoms, z, xs, ys)
    X, Y = np.meshgrid(xs, ys)
    in_room = (X > inner[0]) & (X < inner[1]) & (Y > inner[2]) & (Y < inner[3])
    state = np.where(occupied, OCCUPIED, np.where(in_room, FREE, OUTSIDE)).astype(np.uint8)
    distance = ndimage.distance_transform_edt(~occupied) * cell
    start_mask = (state == FREE) & (distance >= half_width)
    return {"state": state, "distance": distance.astype(np.float32), "start_mask": start_mask,
            "meta": {"version": VERSION, "x0": float(x0), "y0": float(y0), "cell_m": cell, "shape": [int(s) for s in state.shape],
                     "slice_z_m": float(z), "room_inner": [float(v) for v in inner], "walls_outer": [float(v) for v in outer],
                     "base_half_width_m": half_width, "base_half_width_source": half_source,
                     "loose_furniture_start": loose_furniture(model),
                     "fixed_geoms": len(geoms), "key": key, "build_s": round(time.time() - t0, 3)}}


def cache_path(specs=None):
    """The cache file's path: LOCALIZATION_MAP_SPECS["cache_dir"] under the project root, file localization_map.npz."""
    specs = robot_specs.LOCALIZATION_MAP_SPECS if specs is None else specs
    return ROOT / specs["cache_dir"] / "localization_map.npz"


def _save(path, maps):
    """Writes the maps to a temporary file and renames it over the old one (an interrupted write leaves the old file intact)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.stem + ".tmp.npz")
    np.savez_compressed(tmp, state=maps["state"], distance=maps["distance"], start_mask=maps["start_mask"], meta=np.array(json.dumps(maps["meta"])))
    os.replace(tmp, path)


def _load(path):
    """Reads a cache file written by _save(); returns None for a file in another layout (an older version), which is then rebuilt."""
    try:
        with np.load(path) as f:
            return {"state": f["state"], "distance": f["distance"], "start_mask": f["start_mask"], "meta": json.loads(str(f["meta"]))}
    except KeyError:
        return None


def load_or_build_localization_map(model, data=None, specs=None, cache_dir=None):
    """Returns the maps from the cache when its staleness key matches the scene file; otherwise builds them and writes the cache.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData or None): Not used. The maps come from the scene file, never from the running state; the parameter is kept so
            that callers can pass the simulation's data without the maps depending on it.
        specs (dict or None): LOCALIZATION_MAP_SPECS (a test may pass a changed copy). Defaults to the config.
        cache_dir (str or Path or None): Folder for the cache. Defaults to specs["cache_dir"] under the project root.

    Returns:
        tuple: (maps, source, seconds): maps as build_localization_map returns them, source "cache" or "built", and the seconds it took.
    """
    specs = dict(robot_specs.LOCALIZATION_MAP_SPECS if specs is None else specs)
    path = (ROOT / specs["cache_dir"] if cache_dir is None else Path(cache_dir)) / "localization_map.npz"
    t0 = time.time()
    if path.exists():
        cached = _load(path)
        if cached is not None and cached["meta"].get("key") == build_key_only(model, specs):
            return cached, "cache", round(time.time() - t0, 3)
    maps = build_localization_map(model, specs)
    _save(path, maps)
    return maps, "built", round(time.time() - t0, 3)


def build_key_only(model, specs=None):
    """The staleness key the scene file and the specs give (computed without building the grids and without physics)."""
    specs = dict(robot_specs.LOCALIZATION_MAP_SPECS if specs is None else specs)
    start = start_state(model)
    z = plane_height(model)
    inner, outer = room_bounds(model, start)
    half_width, _ = base_half_width(model)
    return _staleness_key(model, start, specs, fixed_geoms(model), z, inner, outer, half_width)


def cell_of(maps, xy):
    """The (ix, iy) of a world point and whether it lies on the grid."""
    ix = int(math.floor((xy[0] - maps["meta"]["x0"]) / maps["meta"]["cell_m"]))
    iy = int(math.floor((xy[1] - maps["meta"]["y0"]) / maps["meta"]["cell_m"]))
    ny, nx = maps["meta"]["shape"]
    return ix, iy, (0 <= ix < nx and 0 <= iy < ny)


def predict_ranges(maps, origin, directions, max_range, step=0.002):
    """The range each beam would read in this map: the distance to the first occupied cell along it, stepping `step` metres at a time.

    Args:
        maps (dict): The localization maps.
        origin (numpy.ndarray): (2,) the lidar's world x, y, metres.
        directions (numpy.ndarray): (N, 2) unit horizontal directions.
        max_range (float): Beams are followed this far, metres.
        step (float): The stepping distance, metres. Defaults to 2 mm.

    Returns:
        numpy.ndarray: (N,) the predicted ranges, NaN where no occupied cell is reached within max_range.
    """
    steps = np.arange(step, max_range + step / 2, step)
    pts = origin[None, None, :] + directions[:, None, :] * steps[None, :, None]  # (N, S, 2)
    m = maps["meta"]
    ix = np.floor((pts[..., 0] - m["x0"]) / m["cell_m"]).astype(int)
    iy = np.floor((pts[..., 1] - m["y0"]) / m["cell_m"]).astype(int)
    ny, nx = m["shape"]
    on = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    occ = np.zeros(ix.shape, dtype=bool)
    occ[on] = maps["state"][iy[on], ix[on]] == OCCUPIED
    first = np.argmax(occ, axis=1)
    hit = occ[np.arange(occ.shape[0]), first]
    return np.where(hit, steps[first], np.nan)


def endpoint_distances(maps, origin, directions, ranges):
    """The distance-grid value at each beam's endpoint: the lookup the particle filter makes (AMCL's lidar matching).

    The beam is not traced through the map. Its end is origin + direction * range, and the value read there is the distance from that point's
    cell to the nearest occupied cell (the stored distance grid). A beam without a range (NaN) gives NaN; an endpoint off the grid gives inf.

    Args:
        maps (dict): The localization maps.
        origin (numpy.ndarray): (2,) the lidar's world x, y, metres.
        directions (numpy.ndarray): (N, 2) unit horizontal directions.
        ranges (numpy.ndarray): (N,) the measured ranges, metres (NaN where there is none).

    Returns:
        numpy.ndarray: (N,) distance values, metres.
    """
    m = maps["meta"]
    out = np.full(len(ranges), np.nan)
    ok = np.isfinite(ranges)
    ends = origin[None, :] + directions[ok] * ranges[ok][:, None]
    ix = np.floor((ends[:, 0] - m["x0"]) / m["cell_m"]).astype(int)
    iy = np.floor((ends[:, 1] - m["y0"]) / m["cell_m"]).astype(int)
    ny, nx = m["shape"]
    on = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    vals = np.full(ends.shape[0], np.inf)
    vals[on] = maps["distance"][iy[on], ix[on]]
    out[ok] = vals
    return out
