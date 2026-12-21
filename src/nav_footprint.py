"""The robot's outline from above for the navigation core, derived from the compiled model (overnight queue stage 2; navigation proposal N4).

    fp = robot_footprint(model, data, pedestal_q)       # {"polygon": (K, 2) base frame, "r_in", "r_out", "h_top"}

The outline is the convex hull, seen from above, of the surface of every collision geom of the robot (the base, the battery, the pedestal and torso, the camera box, both arms and hands at the zombie pose with the
fingers open) with the pedestal at the drive height; `h_top` is the highest point above the floor. The inscribed radius is the smallest distance from the base origin to an edge of the polygon and the
circumscribed radius the largest distance to a vertex. Today's staging drives with the arms at the zombie pose at `TASK_CFG["pedestal_q"]`.

Contents:
    robot_footprint, obstacles_from_model, planner_obstacles.
"""

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

from src.task_config import BEAKER_BODY, HOTPLATE_BODY
from src.home_clearance_map import surface_samples
from src.nav_grid import footprint_radii
from src.stance_checks import StanceChecks
from src.stance_finder import robot_geometry


def robot_footprint(model, data, pedestal_q, spacing=0.02):
    """The footprint polygon, radii and height of the robot at a pedestal command.

    Args:
        model (mujoco.MjModel): The compiled model (with the camera body and the battery).
        data (mujoco.MjData): Its data (any state).
        pedestal_q (float): The drive pedestal command, metres.
        spacing (float): The surface sample spacing, metres. Defaults to 0.02.

    Returns:
        dict: "polygon" ((K, 2) the convex outline in the base frame, x forward, y left, metres), "r_in", "r_out" (metres), "h_top" (the robot's top above the floor, metres).
    """
    chk = StanceChecks(model, data, robot_geometry(model)["base_z"])
    chk.place((0.0, 0.0, 0.0, float(pedestal_q)))
    d = chk.d
    root = model.body("base_link").id

    def under(b):
        while b > 0:
            if b == root:
                return True
            b = int(model.body_parentid[b])
        return False
    pts = [surface_samples(model, d, g, spacing) for g in range(model.ngeom)
           if (model.geom_contype[g] or model.geom_conaffinity[g]) and under(int(model.geom_bodyid[g]))]
    P = np.concatenate(pts)
    hull = ConvexHull(P[:, :2])
    poly = P[hull.vertices, :2]
    r_in, r_out = footprint_radii(poly)
    return {"polygon": poly, "r_in": r_in, "r_out": r_out, "h_top": float(P[:, 2].max())}


def obstacles_from_model(model, data, exclude_bodies=(BEAKER_BODY, HOTPLATE_BODY), exclude_geom_prefix="fc_slot", spacing=0.05):
    """The scene's static collidable geoms as navigation obstacles: the convex hull from above of each geom's surface and the heights it spans.

    The room's walls, the bench top and legs and the other furniture; the robot, the objects on the bench (the hotplate and the beaker stand inside the bench's outline), the floor plane and the object
    slots are left out. The ground-truth stand-in for the map (found = "map") until the world model's own obstacle entries are fed by a sensor.

    Args:
        model (mujoco.MjModel): The compiled model.
        data (mujoco.MjData): Its data after a kinematics pass.
        exclude_bodies (tuple of str): Bodies that are objects, not obstacles.
        exclude_geom_prefix (str): Geoms whose names start with this are object slots.
        spacing (float): The surface sample spacing, metres. Defaults to 0.05.

    Returns:
        list of dict: {"id", "outline" ((K, 2) world xy, counter-clockwise hull), "height_range" ((z_low, z_high)), "found": "map"}.
    """
    root = model.body("base_link").id
    skip = {model.body(n).id for n in exclude_bodies if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) >= 0}

    def under(b, targets):
        while b > 0:
            if b in targets:
                return True
            b = int(model.body_parentid[b])
        return False
    out = []
    for g in range(model.ngeom):
        if not (model.geom_contype[g] or model.geom_conaffinity[g]) or int(model.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_PLANE):
            continue
        b = int(model.geom_bodyid[g])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if under(b, {root}) or under(b, skip) or name.startswith(exclude_geom_prefix):
            continue
        P = surface_samples(model, data, g, spacing)
        if len(P) < 3:
            continue
        hull = ConvexHull(P[:, :2])
        out.append({"id": name or f"geom{g}", "outline": P[hull.vertices, :2], "height_range": (float(P[:, 2].min()), float(P[:, 2].max())), "found": "map"})
    return out


def planner_obstacles(fixture_map, world, cfg):
    """The obstacles the route planner plans around (navigation proposal N2; decision NAV-14): the lab map's fixtures plus the loose furniture the world model holds.

    The fixed scene comes from the stored lab map (src/fixture_map.py, data/safety_filter/lab_map.json), not from the simulator. A box fixture gives its exact outline (its eight corners seen
    from above) and its exact height range. A cylinder fixture (shape "cylinder" in the map) gives a regular polygon with cfg["planner_cylinder_sides"] sides whose edges touch the circle from
    outside, so the obstacle is never smaller than the cylinder. The loose furniture comes from the world model's "furniture" entries, with the outline and height range the world model gives
    them. The world model's fixtures (the bench, the hotplate) are not read; a furniture entry whose id is a map fixture's name is dropped as a duplicate.
    Not in this function: the lidar near-field stop (N2's safety layer), and furniture no sensor has seen (the world model is sim truth until perception, stage 7).

    Args:
        fixture_map (FixtureMap): The lab map's fixtures (names, centre, half, rot, shape).
        world (WorldModel): The world model; only its furniture entries are read. A furniture entry with no outline or height range raises ValueError (it is not dropped silently).
        cfg (dict): NAV_CFG; uses "planner_cylinder_sides".

    Returns:
        list of dict: {"id", "outline" ((K, 2) world xy, counter-clockwise), "height_range" ((z_low, z_high), metres), "found": "map" for a fixture, "world_model" for a furniture entry}.
    """
    sides = int(cfg["planner_cylinder_sides"])
    names = set(fixture_map.names())
    out = []
    for name in fixture_map.names():
        centre, rot = np.asarray(fixture_map.centre(name), float), np.asarray(fixture_map.rot(name), float)
        if fixture_map.shape(name) == "cylinder":
            radius, half_h = (float(v) for v in np.asarray(fixture_map.half(name), float)[:2])
            out.append(_cylinder_outline(name, centre, rot, radius, half_h, sides))
        else:
            out.append(_box_outline(name, centre, rot, np.asarray(fixture_map.half(name), float)))
    for e in world.entries(kind="furniture"):
        if e.id in names:
            continue
        if e.outline is None or e.height_range is None:
            raise ValueError(f"furniture entry {e.id!r} has no outline or height range; the route planner cannot place it")
        out.append({"id": e.id, "outline": np.asarray(e.outline, float), "height_range": (float(e.height_range[0]), float(e.height_range[1])), "found": "world_model"})
    return out


def _box_outline(name, centre, rot, half):
    """A box fixture as a planner obstacle: the convex hull of its eight corners seen from above (exact for a box) and its exact z range (the rotated box's z half extent is the sum of |R[2, j]| * half_j)."""
    signs = np.array([[sx, sy, sz] for sx in (-1.0, 1.0) for sy in (-1.0, 1.0) for sz in (-1.0, 1.0)])
    corners = centre + (signs * half) @ rot.T
    hull = ConvexHull(corners[:, :2])
    dz = float(np.abs(rot[2]) @ half)
    return {"id": name, "outline": corners[hull.vertices, :2], "height_range": (float(centre[2] - dz), float(centre[2] + dz)), "found": "map"}


def _cylinder_outline(name, centre, rot, radius, half_h, sides):
    """An upright cylinder fixture as a planner obstacle: a regular polygon with `sides` corners on the circle of radius radius / cos(pi / sides), so its edges touch the cylinder's
    circle from outside (the polygon contains the circle and the inscribed polygon of the same circle). Its z range is the centre height plus or minus the half height."""
    if abs(abs(rot[2, 2]) - 1.0) > 1e-6:
        raise ValueError(f"cylinder fixture {name!r} is not upright (its axis is not the z axis)")
    ang = 2.0 * np.pi * np.arange(sides) / sides
    r_corner = radius / np.cos(np.pi / sides)
    outline = centre[:2] + r_corner * np.column_stack([np.cos(ang), np.sin(ang)])
    return {"id": name, "outline": outline, "height_range": (float(centre[2] - half_h), float(centre[2] + half_h)), "found": "map"}
