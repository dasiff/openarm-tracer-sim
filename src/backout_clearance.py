"""Backout clearance: how high the held beaker must lift before a backout move.

After a failed place lowering with the beaker still held, the hand lifts straight up, retreats level,
then goes home along a straight line. This module decides how high the hand must lift so the bottom
of the held beaker stays above everything the route passes over, each object's margin included.
Pure geometry: no simulator and no mujoco import. Objects are src.safety_filter.world.WorldObject;
only boxes and cylinders count (any other shape is skipped).
"""

import itertools

import numpy as np


def _cross(origin, first, second):
    """Returns the z part of the cross product of two 2D vectors from origin.

    The sign tells which side of the line origin-first the second point is on.
    """
    return (first[0] - origin[0]) * (second[1] - origin[1]) - (first[1] - origin[1]) * (second[0] - origin[0])


def _half_hull(sorted_points):
    """Returns one monotone-chain half of a convex hull, keeping only left turns."""
    chain = []
    for point in sorted_points:
        while len(chain) >= 2 and _cross(chain[-2], chain[-1], point) <= 0.0:
            chain.pop()
        chain.append(point)
    return chain


def _convex_hull(points):
    """Returns the counter-clockwise convex hull of 2D points.

    Args:
      points: Iterable of (x, y) pairs, metres.

    Returns:
      (N, 2) float array of hull vertices in counter-clockwise order.
    """
    unique_sorted = sorted({(float(x), float(y)) for x, y in points})
    if len(unique_sorted) <= 2:
        return np.array(unique_sorted, dtype=float)
    lower = _half_hull(unique_sorted)
    upper = _half_hull(unique_sorted[::-1])
    return np.array(lower[:-1] + upper[:-1], dtype=float)


def footprints_of(objects):
    """Returns the horizontal footprint and top height of each box and cylinder.

    Args:
      objects: Iterable of WorldObject (src.safety_filter.world). Other shapes are skipped.

    Returns:
      List of dicts, one per box or cylinder, with keys: "id" (str), "top_z" (float, highest
      world z, metres), "sd" (float, position_sd_m), "allowed_contact" (bool, True for an
      allowed-contact surface such as the hotplate), "circle" (None or (centre x, centre y,
      radius)) and "polygon" (None or a counter-clockwise (N, 2) convex polygon).
    """
    footprints = []
    for obj in objects:
        allowed_contact = bool(getattr(obj, "allowed_contact", False))
        if obj.shape == "box":
            rotation = obj.rot_matrix()
            half_sizes = np.asarray(obj.size, dtype=float)
            centre = np.asarray(obj.centre, dtype=float)
            corners = [centre + rotation @ (half_sizes * np.array(signs))
                       for signs in itertools.product((-1.0, 1.0), repeat=3)]
            corners = np.array(corners)
            footprints.append({"id": obj.id, "top_z": float(corners[:, 2].max()), "sd": float(obj.position_sd_m),
                               "allowed_contact": allowed_contact,
                               "circle": None, "polygon": _convex_hull(corners[:, :2])})
        elif obj.shape == "cylinder":
            rotation = obj.rot_matrix()
            radius, half_height = obj.size
            tilt = float(np.sqrt(max(0.0, 1.0 - rotation[2, 2] ** 2)))
            top_z = obj.centre[2] + half_height * abs(rotation[2, 2]) + radius * tilt
            circle = (float(obj.centre[0]), float(obj.centre[1]), float(radius + half_height * tilt))
            footprints.append({"id": obj.id, "top_z": float(top_z), "sd": float(obj.position_sd_m),
                               "allowed_contact": allowed_contact, "circle": circle, "polygon": None})
    return footprints


def _point_in_convex_polygon(polygon, point):
    """Returns True when a 2D point is inside or on a convex polygon (CCW)."""
    edges = zip(polygon, np.roll(polygon, -1, axis=0))
    return all(_cross(edge_start, edge_end, point) >= 0.0 for edge_start, edge_end in edges)


def _point_to_segment_distance(point, segment_start, segment_end):
    """Returns the distance from a 2D point to a straight segment, metres."""
    direction = segment_end - segment_start
    length_squared = float(np.dot(direction, direction))
    if length_squared == 0.0:
        return float(np.linalg.norm(point - segment_start))
    fraction = float(np.clip(np.dot(point - segment_start, direction) / length_squared, 0.0, 1.0))
    closest_point = segment_start + fraction * direction
    return float(np.linalg.norm(point - closest_point))


def _segments_cross(first_start, first_end, second_start, second_end):
    """Returns True when two 2D segments cross at a point strictly inside both."""
    side_1 = _cross(second_start, second_end, first_start)
    side_2 = _cross(second_start, second_end, first_end)
    side_3 = _cross(first_start, first_end, second_start)
    side_4 = _cross(first_start, first_end, second_end)
    return side_1 * side_2 < 0.0 and side_3 * side_4 < 0.0


def distance_to_footprint(footprint, xy):
    """Returns the horizontal distance from a point to a footprint, 0 inside.

    Args:
      footprint: One dict from footprints_of.
      xy: (2,) horizontal point, metres.

    Returns:
      Distance in metres; 0.0 when the point is inside or on the footprint.
    """
    point = np.asarray(xy, dtype=float)
    if footprint["circle"] is not None:
        centre_x, centre_y, radius = footprint["circle"]
        return float(max(0.0, np.linalg.norm(point - np.array([centre_x, centre_y])) - radius))
    polygon = footprint["polygon"]
    if _point_in_convex_polygon(polygon, point):
        return 0.0
    edges = zip(polygon, np.roll(polygon, -1, axis=0))
    return float(min(_point_to_segment_distance(point, edge_start, edge_end) for edge_start, edge_end in edges))


def segment_distance_to_footprint(footprint, start_xy, end_xy):
    """Returns the shortest horizontal distance between a segment and a footprint.

    Args:
      footprint: One dict from footprints_of.
      start_xy: (2,) first end of the segment, metres.
      end_xy: (2,) second end of the segment, metres.

    Returns:
      Distance in metres; 0.0 when the segment touches or overlaps the footprint. A zero-length
      segment is treated as a point.
    """
    start = np.asarray(start_xy, dtype=float)
    end = np.asarray(end_xy, dtype=float)
    if footprint["circle"] is not None:
        centre_x, centre_y, radius = footprint["circle"]
        centre = np.array([centre_x, centre_y])
        return float(max(0.0, _point_to_segment_distance(centre, start, end) - radius))
    polygon = footprint["polygon"]
    if _point_in_convex_polygon(polygon, start) or _point_in_convex_polygon(polygon, end):
        return 0.0
    edges = zip(polygon, np.roll(polygon, -1, axis=0))
    if any(_segments_cross(start, end, edge_start, edge_end) for edge_start, edge_end in edges):
        return 0.0
    candidates = [distance_to_footprint(footprint, start), distance_to_footprint(footprint, end)]
    candidates += [_point_to_segment_distance(vertex, start, end) for vertex in polygon]
    return float(min(candidates))


def margin_of(footprint, base_margin_m, sd_factor, surface_margin_m):
    """Returns one object's clearance margin, by the safety filter's rule.

    An allowed-contact surface (the hotplate) gets the fixed surface margin with no standard
    deviation term. Any other object gets a margin that grows with its position uncertainty.
    When surface_margin_m is None, every object gets that full margin, the allowed-contact
    ones included.

    Args:
      footprint: One dict from footprints_of.
      base_margin_m: Fixed margin added to every other object, metres.
      sd_factor: Multiplier on the object's position standard deviation (unitless).
      surface_margin_m: Margin of an allowed-contact surface, metres (float), or None: every
        object then gets the full margin, the allowed-contact ones included.

    Returns:
      Margin in metres: surface_margin_m when it is a number and footprint["allowed_contact"] is
      True, else base_margin_m + sd_factor * footprint["sd"].
    """
    if surface_margin_m is not None and footprint["allowed_contact"]:
        return float(surface_margin_m)
    return float(base_margin_m + sd_factor * footprint["sd"])


def plan_backout(start, back_xy, home, grip_offset_m, swept_radius_m, footprints,
                 base_margin_m, surface_margin_m, sd_factor, n_samples):
    """Finds the lift height and checks the backout route over all objects.

    The route is: start, straight up to (start xy, z_up), level to (back_xy, z_up), then a straight
    line to home. The beaker's bottom is the hand z minus grip_offset_m. An object is reached when
    the beaker's swept disc (swept_radius_m plus its margin) touches it horizontally; then the beaker
    bottom must clear the object's top plus its margin.

    The home position itself is checked against every object. A home position below an object's
    clearance does not stop the search: the lift the other checks need is still computed, and the
    largest shortfall over all objects is reported.

    Args:
      start: (3,) hand (pad centre) position now, metres.
      back_xy: (2,) xy of the level retreat point, metres.
      home: (3,) hand home position, metres.
      grip_offset_m: Height of the pad centre above the beaker's bottom, metres.
      swept_radius_m: Radius of the disc the beaker sweeps around the hand's xy, metres.
      footprints: List of dicts from footprints_of.
      base_margin_m: Fixed clearance margin for every object that is not an allowed-contact
        surface, metres.
      surface_margin_m: Margin of an allowed-contact surface, metres (float), or None to give
        every object the full margin, the allowed-contact ones included.
      sd_factor: Multiplier on each object's position standard deviation (unitless).
      n_samples: Number of equal steps along the descending home segment (int, at least 1).

    Returns:
      Dict with keys: "ok" (bool), "z_up" (float, lift height, metres; the start height when
      no lift is needed; when not ok, the lift the other checks need, which may be above the
      start height), "route" (list of four (3,) arrays: start, lift point, retreat point,
      home; None when not ok), "binding" (id of the object that set z_up, or, when not ok, the
      id of the object with the largest home shortfall; None when no object sets it), "reason"
      (text, empty when ok), and "home_shortfall_m" (float, metres: how far the home position is
      below the clearance over the binding object; 0.0 when ok).
    """
    start = np.array(start, dtype=float)
    back_xy = np.asarray(back_xy, dtype=float)
    home = np.asarray(home, dtype=float)
    required_z = float(start[2])
    binding_id = None
    largest_shortfall_m, shortfall_id, shortfall_needed_z = 0.0, None, None
    for footprint in footprints:
        margin_m = margin_of(footprint, base_margin_m, sd_factor, surface_margin_m)
        reach_m = swept_radius_m + margin_m
        needed_z = footprint["top_z"] + margin_m + grip_offset_m
        level_reached = (distance_to_footprint(footprint, start[:2]) <= reach_m
                         or segment_distance_to_footprint(footprint, start[:2], back_xy) <= reach_m)
        if level_reached and needed_z > required_z:
            required_z, binding_id = needed_z, footprint["id"]
        for sample_index in range(n_samples + 1):
            fraction = sample_index / n_samples
            sample_xy = back_xy + fraction * (home[:2] - back_xy)
            if distance_to_footprint(footprint, sample_xy) > reach_m:
                continue
            if sample_index == n_samples:
                if home[2] < needed_z:
                    shortfall_m = needed_z - home[2]
                    if shortfall_m > largest_shortfall_m:
                        largest_shortfall_m, shortfall_id, shortfall_needed_z = shortfall_m, footprint["id"], needed_z
                continue
            lift_needed_z = (needed_z - fraction * home[2]) / (1.0 - fraction)
            if lift_needed_z > required_z:
                required_z, binding_id = lift_needed_z, footprint["id"]
    if largest_shortfall_m > 0.0:
        return {"ok": False, "z_up": float(required_z), "route": None, "binding": shortfall_id,
                "reason": (f"the home position is below the clearance over {shortfall_id} "
                           f"({home[2]:.3f} m < {shortfall_needed_z:.3f} m)"),
                "home_shortfall_m": float(largest_shortfall_m)}
    lift_point = np.array([start[0], start[1], required_z])
    retreat_point = np.array([back_xy[0], back_xy[1], required_z])
    route = [start, lift_point, retreat_point, np.array(home, dtype=float)]
    return {"ok": True, "z_up": required_z, "route": route, "binding": binding_id, "reason": "",
            "home_shortfall_m": 0.0}


def route_clearance(route, grip_offset_m, swept_radius_m, footprints, base_margin_m, surface_margin_m,
                    sd_factor, n_samples):
    """Returns the smallest beaker clearance on a route, and its object's id.

    Clearance at a sample is (beaker bottom z) minus (object top z + margin), counted only where the
    beaker's swept disc (swept_radius_m plus the margin) reaches the object horizontally. A negative
    value is a violation.

    Args:
      route: List of (3,) points joined by straight segments, metres.
      grip_offset_m: Height of the pad centre above the beaker's bottom, metres.
      swept_radius_m: Radius of the disc the beaker sweeps around the hand's xy, metres.
      footprints: List of dicts from footprints_of.
      base_margin_m: Fixed clearance margin for every object that is not an allowed-contact
        surface, metres.
      surface_margin_m: Margin of an allowed-contact surface, metres (float), or None to give
        every object the full margin, the allowed-contact ones included.
      sd_factor: Multiplier on each object's position standard deviation (unitless).
      n_samples: Number of equal steps per segment; each segment is sampled at n_samples + 1
        points, both ends included (int, at least 1).

    Returns:
      Tuple (clearance_m, object_id): the smallest clearance in metres and the id of the object
      that gave it. (inf, None) when no sample is near any object.
    """
    points = np.asarray(route, dtype=float)
    segments = list(zip(points[:-1], points[1:])) or [(points[0], points[0])]
    smallest_m, smallest_id = float("inf"), None
    for segment_start, segment_end in segments:
        for sample_index in range(n_samples + 1):
            point = segment_start + (sample_index / n_samples) * (segment_end - segment_start)
            clearance_m, object_id = _point_clearance(point, grip_offset_m, swept_radius_m, footprints,
                                                      base_margin_m, surface_margin_m, sd_factor)
            if clearance_m < smallest_m:
                smallest_m, smallest_id = clearance_m, object_id
    return float(smallest_m), smallest_id


def _point_clearance(point, grip_offset_m, swept_radius_m, footprints, base_margin_m, surface_margin_m,
                     sd_factor):
    """Returns the smallest beaker clearance at one 3D point, and its object's id.

    Only the footprints the beaker's swept disc reaches count; the clearance is the beaker bottom
    (point z minus grip_offset_m) minus the object's top plus its margin.

    Args:
      point: (3,) hand (pad centre) position, metres.
      grip_offset_m: Height of the pad centre above the beaker's bottom, metres.
      swept_radius_m: Radius of the disc the beaker sweeps around the hand's xy, metres.
      footprints: List of dicts from footprints_of.
      base_margin_m: Fixed clearance margin for every object that is not an allowed-contact
        surface, metres.
      surface_margin_m: Margin of an allowed-contact surface, metres (float), or None.
      sd_factor: Multiplier on each object's position standard deviation (unitless).

    Returns:
      Tuple (clearance_m, object_id): the smallest clearance in metres over the footprints in
      reach, and the id of the object that gave it. (inf, None) when no footprint is in reach.
    """
    smallest_m, smallest_id = float("inf"), None
    for footprint in footprints:
        margin_m = margin_of(footprint, base_margin_m, sd_factor, surface_margin_m)
        if distance_to_footprint(footprint, point[:2]) > swept_radius_m + margin_m:
            continue
        clearance_m = (point[2] - grip_offset_m) - (footprint["top_z"] + margin_m)
        if clearance_m < smallest_m:
            smallest_m, smallest_id = clearance_m, footprint["id"]
    return smallest_m, smallest_id


def lagged_route_clearance(segment_solutions, pad_position_fn, grip_offset_m, swept_radius_m, footprints,
                           base_margin_m, surface_margin_m, sd_factor, n_samples):
    """Returns the smallest beaker clearance over every joint-space chord of each segment.

    When the arm lags its commanded pose, it moves in a straight line in JOINT space from where it is
    to where it is commanded, not along the straight line in space. The worst case is the arm
    anywhere on a segment while the command is already further on, so every chord between two
    solutions of the same segment is checked. A chord is sampled at n_samples + 1 joint vectors,
    both ends included, and the pad position is taken at each one.

    Args:
      segment_solutions: List of arrays, one per segment; each has shape (m, joint_count): the
        arm's joint solution at m equally spaced poses of that one segment, in order along it.
      pad_position_fn: Callable taking one joint vector (array) and returning the pad centre,
        (3,) array, metres, in the world.
      grip_offset_m: Height of the pad centre above the beaker's bottom, metres.
      swept_radius_m: Radius of the disc the beaker sweeps around the hand's xy, metres.
      footprints: List of dicts from footprints_of.
      base_margin_m: Fixed clearance margin for every object that is not an allowed-contact
        surface, metres.
      surface_margin_m: Margin of an allowed-contact surface, metres (float), or None to give
        every object the full margin, the allowed-contact ones included.
      sd_factor: Multiplier on each object's position standard deviation (unitless).
      n_samples: Number of equal steps per chord; each chord is sampled at n_samples + 1 joint
        vectors, both ends included (int, at least 1).

    Returns:
      Dict with keys: "clearance_m" (float, metres; inf when nothing is near), "object_id" (str,
      or None), "segment" (int index into segment_solutions, or None), "from_row" and "to_row"
      (ints, the two rows of the worst chord, or None), and "unchecked_chords" (int: chords skipped
      because one of their ends contains a NaN).
    """
    smallest_m, smallest_id = float("inf"), None
    smallest_segment, smallest_from_row, smallest_to_row = None, None, None
    unchecked_chords = 0
    for segment_index, solutions in enumerate(segment_solutions):
        rows = np.asarray(solutions, dtype=float)
        for row_a, row_b in itertools.combinations(range(len(rows)), 2):
            if np.isnan(rows[row_a]).any() or np.isnan(rows[row_b]).any():
                unchecked_chords += 1
                continue
            for step_index in range(n_samples + 1):
                joints = rows[row_a] + (step_index / n_samples) * (rows[row_b] - rows[row_a])
                point = np.asarray(pad_position_fn(joints), dtype=float)
                clearance_m, object_id = _point_clearance(point, grip_offset_m, swept_radius_m, footprints,
                                                          base_margin_m, surface_margin_m, sd_factor)
                if clearance_m < smallest_m:
                    smallest_m, smallest_id = clearance_m, object_id
                    smallest_segment, smallest_from_row, smallest_to_row = segment_index, row_a, row_b
    return {"clearance_m": float(smallest_m), "object_id": smallest_id, "segment": smallest_segment,
            "from_row": smallest_from_row, "to_row": smallest_to_row, "unchecked_chords": unchecked_chords}
