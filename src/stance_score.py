"""Heuristic stance score for the left arm: one beaker picked and placed on one hotplate, one stance (design_plan.md section 19;
decision rows M487 to M501). PROVISIONAL numbers (src/task_config.py STANCE_SCORE_CFG).

Standalone: this module reads no simulator and no data file. The caller gives the object boxes, the arm model and the stance.
Nothing calls it from the pipeline yet (section 19: NOT WIRED INTO THE ROBOT).

Frames: world (metres, z up). A stance is the base's (x, y), its heading (radians, base x axis in the world) and the pedestal height.
ArmModel offsets are in the base frame at pedestal 0 and are rotated by the heading.

Score v2 (David 2026-12-09, decision row M519). Hard rules rule a stance out; the costs of the stances that pass are added with equal weights:
  HARD  base room     footprint clears the obstacles by the margin, and the path in is clear (given by the caller)
  HARD  approach      corridor clear for the pick and for the place (world_corridors; the hand half-width is the palm radius, M518)
  HARD  elbow         per target, one of the 12 elbow positions clears the obstacles by the margin
  HARD  voxel         every reach-map voxel within voxel_sigma_m (2 cm) of each PICK target is reachable in its approach bin (M516, pick only M523; needs reach_maps)
  HARD  max reach     every target within arm_max_reach_m (0.745 m, the kinematic max under the grasp rules; M840, replaces 0.663 m, M515)
  HARD  over-extension every target within overext_frac x arm_max_reach_m (overext_frac 1.0 since M842: no separate limit)
  HARD  elbow         (as above; beyond the two-link sum the forearm keeps its length and the upper arm stretches: M843)
  HARD  camera        above camera_max_hidden (40 %, M496, back in v2 by decision e, M524); the cost is the worst object's hidden share
  COST  load          held weight x horizontal shoulder-to-hand distance at the place targets / (planning mass x lever)
  COST  reach pref    soft: 0 up to reach_soft_start_m (0.65 m), linear to 1 at arm_max_reach_m (0.745 m); the largest target distance (M841)
  total = camera + load + reach pref (equal weights, M519). Diagnostic only (not in the total): the largest target distance as a share of max reach, the elbow clearance cost, the corridor clearance cost.
  Removed in v2: the smooth reach score (M511 soft cost), the continuity term, the elbow and corridor clearance costs as costs.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from src.task_config import GRASP_MAP_CFG, STANCE_REQUIREMENTS, STANCE_SCORE_CFG as C

N_SEG_SAMPLES = 65            # points along each segment for the distance test (about 5 mm spacing on a 0.3 m arm segment)
N_RAY_SAMPLES = 48            # points along each camera ray that are tested against the occluders


@dataclass(frozen=True)
class Box:
    """An axis-aligned box in the world: centre and half sizes (metres)."""
    name: str
    centre: tuple
    half: tuple


@dataclass(frozen=True)
class ArmModel:
    """The left arm and the camera, as offsets from the base (the caller measures them; this module measures nothing).

    shoulder_base: shoulder position in the base frame at pedestal 0 (x, y, z).
    upper_len, fore_len: shoulder to elbow, elbow to grasp point (metres).
    arm_radius_upper, arm_radius_fore: the upper-arm and forearm capsules' radii (metres; the largest approved capsule per segment).
    rest_segments: resting-pose arm capsules in the base frame, as ((p0, p1, radius), ...) (the camera's occluders).
    cam_base: the torso camera's optical centre in the base frame at pedestal 0 (x, y, z); it rises with the pedestal.
    base_half: the base footprint's half sizes (x, y) in the base frame.
    """
    shoulder_base: tuple
    upper_len: float
    fore_len: float
    arm_radius_upper: float
    arm_radius_fore: float
    rest_segments: tuple
    cam_base: tuple
    base_half: tuple
    pedestal_slope: float = 1.0
    hand_len: float = 0.10       # m: the wrist sits this far before the grasp point; the forearm capsule ends at the wrist, not the hand (measured by kinematics)


@dataclass(frozen=True)
class Stance:
    x: float
    y: float
    heading: float          # radians
    pedestal: float         # metres


@dataclass(frozen=True)
class Scene:
    """The world the stance is scored in. beaker and hotplate are the manipulated objects; bench is the bench top (its front edge is
    part of the box); others are any other obstacles. hand_half and the grasp fraction are from the pipeline's pick settings."""
    beaker: Box
    hotplate: Box
    bench: Box
    others: tuple = ()
    grasp_frac: float = 0.525     # the grasp height as a fraction of the beaker's height (PICK_PLACE_CFG grasp_height_frac)
    standoff_m: float = 0.08      # the pre-grasp standoff (metres, horizontal)
    lift_m: float = 0.10          # the lift and above heights (ABOVE_M)
    held_kg: float = None         # the held weight; None uses the planning value


# ---------- geometry ----------

def _unit(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 0 else v


def box_distance(points, box):
    """Distance from each point (N, 3) to the box (0 inside)."""
    c = np.asarray(box.centre, float)
    h = np.asarray(box.half, float)
    d = np.abs(np.atleast_2d(points) - c) - h
    return np.linalg.norm(np.maximum(d, 0.0), axis=1)


def segment_box_distance(p0, p1, box, n=N_SEG_SAMPLES):
    """The smallest distance from the segment p0-p1 to the box (metres, sampled along the segment)."""
    t = np.linspace(0.0, 1.0, n)[:, None]
    pts = np.asarray(p0, float) + t * (np.asarray(p1, float) - np.asarray(p0, float))
    return float(box_distance(pts, box).min())


def capsule_clearance(p0, p1, radius, boxes):
    """The clearance from a capsule to the nearest box (metres; negative means touching or inside by the sampling)."""
    if not boxes:
        return math.inf
    return min(segment_box_distance(p0, p1, b) for b in boxes) - radius


def inflated_signed_distance(points, box, side, up, down):
    """Signed distance (metres, negative inside) from points (N, 3) to the box grown by `side` sideways (x and y), `up` above and `down` below
    (the corridor's asymmetric widening, M512). Exact for the box: outside the rectangle the distance is to the nearest point of it."""
    c = np.asarray(box.centre, float)
    h = np.asarray(box.half, float)
    lo = c - h - np.array([side, side, down])
    hi = c + h + np.array([side, side, up])
    m, e = 0.5 * (lo + hi), 0.5 * (hi - lo)
    q = np.abs(np.atleast_2d(points) - m) - e
    return np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)


def segment_inflated_distance(p0, p1, box, side, up, down, n=N_SEG_SAMPLES):
    """The smallest signed distance from the segment p0-p1 to the asymmetrically grown box (metres; see inflated_signed_distance)."""
    t = np.linspace(0.0, 1.0, n)[:, None]
    pts = np.asarray(p0, float) + t * (np.asarray(p1, float) - np.asarray(p0, float))
    return float(inflated_signed_distance(pts, box, side, up, down).min())


@dataclass(frozen=True)
class VoxelMap:
    """One approach bin's reach map (M513). reached[i, j, k] is True where the voxel with index (i, j, k) is reachable; the voxel centre is
    origin + (index + 0.5) * voxel, in the shoulder frame (x forward, y left, z up, metres). Read from data/reach_map by the caller."""
    reached: np.ndarray
    origin: tuple
    voxel: float


def elbow_circle(shoulder, hand, upper, fore, n=12):
    """The n elbow positions around the circle fixed by shoulder and hand (metres, (n, 3)); None when the hand is out of reach."""
    s = np.asarray(shoulder, float)
    h = np.asarray(hand, float)
    axis = h - s
    d = float(np.linalg.norm(axis))
    if d > upper + fore or d < abs(upper - fore) or d == 0.0:
        return None
    u = axis / d
    a = (upper * upper - fore * fore + d * d) / (2.0 * d)       # distance from the shoulder along the axis to the circle's plane
    r = math.sqrt(max(upper * upper - a * a, 0.0))
    ref = np.array([0.0, 0.0, 1.0]) if abs(u[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = _unit(np.cross(u, ref))
    e2 = np.cross(u, e1)
    centre = s + a * u
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return centre + r * (np.cos(ang)[:, None] * e1 + np.sin(ang)[:, None] * e2)


def clearance_cost(clearance, margin, full):
    """The clearance cost shape (M497): 0 at or above full, linear to 1 at the margin; None below the margin (hard fail)."""
    if clearance < margin:
        return None
    if clearance >= full:
        return 0.0
    return (full - clearance) / (full - margin)


def _rect_distance(c1, h1, c2, h2):
    d = np.maximum(np.abs(np.asarray(c1) - np.asarray(c2)) - (np.asarray(h1) + np.asarray(h2)), 0.0)
    return float(np.linalg.norm(d))


# ---------- placement ----------

def base_pose(stance):
    """The base's rotation (2x2) and origin in the world."""
    c, s = math.cos(stance.heading), math.sin(stance.heading)
    return np.array([[c, -s], [s, c]]), np.array([stance.x, stance.y])


def to_world_xy(stance, offset_xy):
    R, o = base_pose(stance)
    return o + R @ np.asarray(offset_xy, float)


def shoulder_world(stance, arm):
    sb = np.asarray(arm.shoulder_base, float)
    xy = to_world_xy(stance, sb[:2])
    return np.array([xy[0], xy[1], stance.pedestal * arm.pedestal_slope + sb[2]])


def camera_world(stance, arm):
    cb = np.asarray(arm.cam_base, float)
    xy = to_world_xy(stance, cb[:2])
    return np.array([xy[0], xy[1], stance.pedestal * arm.pedestal_slope + cb[2]])


# ---------- targets (M489) ----------

def move_targets(scene, approach_dir_xy):
    """The hand points of the two moves (world). approach_dir_xy: unit horizontal direction from the object toward the base (the
    pre-grasp and retreat stand off along it). Returns {"pick": [...], "place": [...]} with (name, point) pairs."""
    b, p = scene.beaker, scene.hotplate
    bot = b.centre[2] - b.half[2]
    grasp = np.array([b.centre[0], b.centre[1], bot + scene.grasp_frac * 2 * b.half[2]])
    d = np.asarray(approach_dir_xy, float)
    pre = grasp - np.array([d[0], d[1], 0.0]) * scene.standoff_m          # on the robot's side of the beaker (d points from the base to it)
    lift = grasp + np.array([0.0, 0.0, scene.lift_m])
    plate_top = p.centre[2] + p.half[2]
    # the beaker stands on the plate: its grasp point sits at the same fraction of its height as in the pick
    setdown = np.array([p.centre[0], p.centre[1], plate_top + scene.grasp_frac * 2 * b.half[2]])
    above = setdown + np.array([0.0, 0.0, scene.lift_m])
    retreat = setdown - np.array([d[0], d[1], 0.0]) * scene.standoff_m + np.array([0.0, 0.0, scene.lift_m])   # back toward the robot, and up
    return {"pick": [("pre_grasp", pre), ("grasp", grasp), ("lift", lift)],
            "place": [("above", above), ("set_down", setdown), ("release_retreat", retreat)]}


def _horizontal_dir(stance_xy, target_xy):
    v = np.asarray(target_xy, float) - np.asarray(stance_xy, float)
    return _unit(v) if np.linalg.norm(v) > 0 else np.array([1.0, 0.0])


# ---------- the terms ----------

def reach_terms(shoulder, points, frac=None):
    """Per-target distances from the shoulder, and the two hard reach rules of score v2 (no cost term; M515, M517): the max reach (arm_max_reach_m), and the
    over-extension limit (frac x max reach; frac defaults to overext_frac). Returns (distances, first failing reason or None)."""
    X = C["overext_frac"] if frac is None else frac
    limit = C["arm_max_reach_m"]
    dists, fail = [], None
    for name, pt in points:
        dist = float(np.linalg.norm(np.asarray(pt) - shoulder))
        dists.append(dist)
        if fail is None and dist > limit:
            fail = f"reach: {name} is {dist:.3f} m from the shoulder, beyond the measured max reach {limit} m"
        elif fail is None and dist > X * limit:
            fail = f"overext: {name} is {dist:.3f} m from the shoulder, beyond {100 * X:.0f} % of the max reach ({X * limit:.3f} m)"
    return dists, fail


def capsule_clearances(P0, P1, radius, boxes):
    """capsule_clearance for M capsules at once (P0, P1: (M, 3)); the same sampling and the same minimum, so the same numbers, in one array."""
    P0 = np.asarray(P0, float)
    P1 = np.asarray(P1, float)
    if not boxes:
        return np.full(len(P0), math.inf)
    t = np.linspace(0.0, 1.0, N_SEG_SAMPLES)[None, :, None]
    pts = P0[:, None, :] + t * (P1 - P0)[:, None, :]              # (M, samples, 3)
    best = np.full(len(P0), math.inf)
    for b in boxes:
        c = np.asarray(b.centre, float)
        h = np.asarray(b.half, float)
        d = np.maximum(np.abs(pts - c) - h, 0.0)
        best = np.minimum(best, np.linalg.norm(d, axis=2).min(axis=1))
    return best - radius


def elbow_lengths(arm, dist):
    """The two lengths of the elbow circle for a hand at dist (m) from the shoulder. Inside the two-link sum (upper_len + fore_len, 0.634 m) they are the
    arm model's own. Beyond it (D4, 2026-12-15, M843) the forearm keeps its length and the upper arm is stretched to the hand: a straight arm, whose
    elbow sits on the line. The real arm is nearly straight at its max reach (sum of the legs 749 mm against 745 mm straight; docs/reports/20261214_1610_arm_dimensions.md)."""
    if dist > arm.upper_len + arm.fore_len:
        return dist - arm.fore_len, arm.fore_len
    return arm.upper_len, arm.fore_len


def reach_pref_cost(dist, start=None, limit=None):
    """The soft reach preference (D4, M841): 0 up to reach_soft_start_m, linear to 1 at arm_max_reach_m. Beyond the limit the target is a hard fail
    (reach_terms), so the cost is only read inside the limit. dist: the largest target distance from the shoulder (m)."""
    start = C["reach_soft_start_m"] if start is None else start
    limit = C["arm_max_reach_m"] if limit is None else limit
    if dist <= start:
        return 0.0
    return min(1.0, (dist - start) / (limit - start))


def elbow_terms(shoulder, points, arm, obstacles, margin=C["arm_world_margin_m"], full=C["clearance_full_cost_m"]):
    """For each target: the best of the 12 elbow positions (clearance cost, the clear mask of the 12). Returns (cost_sum, masks, fail)."""
    cost, masks = 0.0, []
    for name, pt in points:
        up, fo = elbow_lengths(arm, float(np.linalg.norm(np.asarray(pt, float) - np.asarray(shoulder, float))))
        E = elbow_circle(shoulder, pt, up, fo)
        if E is None:
            return None, None, f"elbow: {name} out of reach"
        pt = np.asarray(pt, float)
        E = np.asarray(E, float)
        # the forearm capsule ends at the wrist; the hand is not an arm capsule
        wrist = np.array([pt - arm.hand_len * _unit(pt - e) for e in E])
        upper = capsule_clearances(np.repeat(np.asarray(shoulder, float)[None, :], len(E), axis=0), E, arm.arm_radius_upper, obstacles)
        fore = capsule_clearances(E, wrist, arm.arm_radius_fore, obstacles)
        clr = np.minimum(upper, fore)
        best = float(clr.max())
        c = clearance_cost(best, margin, full)
        if c is None:
            return None, None, f"elbow: {name} best clearance {1000 * best:.1f} mm (margin {1000 * margin:.0f} mm)"
        cost += c
        masks.append(clr >= margin)
    return cost, masks, None


def world_corridors(scene, margin=C["arm_world_margin_m"], sigma=C["sigma_m"], hand=C["hand_half_width_m"],
                    step=C["approach_step_deg"]):
    """The approach corridors for the pick and the place (M493). Depends only on object positions, so it is computed once per world.

    Returns: dict with "angles" (deg), "pick_clear" (bool per angle), "place_clear", "pick_clearance", "place_clearance" (metres
    beyond the hand's widened radius), "pick_choice", "place_choice" (index of the middle of the largest clear range, or None).
    """
    angles = np.arange(0.0, 360.0, step)
    b, p = scene.beaker, scene.hotplate
    obstacles = [scene.bench, *scene.others]
    d_pick = max(b.half[0], b.half[1]) + scene.standoff_m
    d_place = d_pick
    plate_top = p.centre[2] + p.half[2]
    out = {"angles": angles}
    for move in ("pick", "place"):
        clr = np.zeros(len(angles))
        for k, a in enumerate(np.radians(angles)):
            u = np.array([math.cos(a), math.sin(a)])
            if move == "pick":
                g = np.array([b.centre[0], b.centre[1], b.centre[2] - b.half[2] + scene.grasp_frac * 2 * b.half[2]])
                appr = g + np.array([u[0] * d_pick, u[1] * d_pick, 0.0])
                lift = g + np.array([0.0, 0.0, scene.lift_m])
                segs = [(appr, g), (g, lift)]
                obs = obstacles + [p]                         # the beaker is the object being picked; the hotplate is an obstacle
            else:
                st = np.array([p.centre[0], p.centre[1], plate_top + scene.grasp_frac * 2 * b.half[2]])
                appr = st + np.array([u[0] * d_place, u[1] * d_place, scene.lift_m])
                up = st + np.array([0.0, 0.0, scene.lift_m])
                segs = [(appr, st), (st, up)]
                obs = obstacles                               # the beaker is held and the hotplate is the target surface
            # M512 (David 2026-12-09): the hand's envelope extends sideways and upward from the path by the hand half-width and sigma, and nothing
            # downward (the fingertips are the bottom of the path). So an obstacle beside or above the path must be clear by hand + sigma + margin,
            # and an obstacle below the path (the bench top under the beaker) only by the margin (10 mm). The obstacle is therefore grown sideways
            # and toward the path from below (its underside, by hand + sigma), and not at its top (0). The target object is not an obstacle: the
            # pick obstacles are the bench, the others and the hotplate; the place obstacles are the bench and the others (the held beaker and the
            # target hotplate are excluded).
            c = min(min(segment_inflated_distance(s0, s1, bx, hand + sigma, 0.0, hand + sigma) for bx in obs) for (s0, s1) in segs)
            clr[k] = c
        out[f"{move}_clearance"] = clr
        out[f"{move}_clear"] = clr >= margin
        out[f"{move}_choice"] = _middle_of_largest_clear_range(out[f"{move}_clear"])
    return out


def _middle_of_largest_clear_range(clear):
    """The index of the middle angle of the largest circular run of True values; None if there is none."""
    n = len(clear)
    if not clear.any():
        return None
    if clear.all():
        return 0
    start = int(np.flatnonzero(~clear)[0])               # start the scan just after a blocked angle
    runs, cur = [], []
    for k in range(1, n + 1):
        i = (start + k) % n
        if clear[i]:
            cur.append(i)
        else:
            if cur:
                runs.append(cur)
            cur = []
    best = max(runs, key=len)
    return best[len(best) // 2]


def load_cost(shoulder, place_points, held_kg=None):
    """Held weight x horizontal shoulder-to-hand distance at the place targets; the worst of them, over the reference (M494)."""
    m = C["planning_held_kg"] if held_kg is None else float(held_kg)
    worst = 0.0
    for _name, pt in place_points:
        horiz = float(np.linalg.norm(np.asarray(pt)[:2] - np.asarray(shoulder)[:2]))
        worst = max(worst, m * horiz)
    return worst / (C["planning_held_kg"] * C["load_ref_lever_m"])


def ray_blocked(origin, targets, segments, boxes):
    """For each target point, True when the segment origin-target passes through a capsule or a box (sampled)."""
    t = np.linspace(0.0, 1.0, N_RAY_SAMPLES)[None, :, None]
    pts = origin + t * (targets[:, None, :] - origin)           # (R, S, 3)
    flat = pts.reshape(-1, 3)
    hit = np.zeros(len(flat), bool)
    for (p0, p1, r) in segments:
        p0 = np.asarray(p0, float)
        ab = np.asarray(p1, float) - p0
        ab2 = float(ab @ ab) or 1e-12
        s = np.clip(((flat - p0) @ ab) / ab2, 0.0, 1.0)
        closest = p0 + s[:, None] * ab
        hit |= np.linalg.norm(flat - closest, axis=1) <= r
    for bx in boxes:
        hit |= box_distance(flat, bx) <= 0.0
    return hit.reshape(len(targets), N_RAY_SAMPLES).any(axis=1)


def outline_points(box, n, sigma):
    """n points evenly around the box's footprint outline (grown by sigma), at the box's mid height."""
    hx, hy = box.half[0] + sigma, box.half[1] + sigma
    per = 2 * (2 * hx + 2 * hy)
    ss = np.linspace(0.0, per, n, endpoint=False)
    pts = []
    for s in ss:
        if s < 2 * hx:
            pts.append((-hx + s, -hy))
        elif s < 2 * hx + 2 * hy:
            pts.append((hx, -hy + (s - 2 * hx)))
        elif s < 4 * hx + 2 * hy:
            pts.append((hx - (s - 2 * hx - 2 * hy), hy))
        else:
            pts.append((-hx, hy - (s - 4 * hx - 2 * hy)))
    pts = np.array(pts)
    return np.column_stack([box.centre[0] + pts[:, 0], box.centre[1] + pts[:, 1], np.full(n, box.centre[2])])


def camera_terms(stance, arm, scene, sigma=C["sigma_m"], n=C["camera_rays"]):
    """Per object, the hidden share of the outline rays; returns (worst share, per-object dict)."""
    cam = camera_world(stance, arm)
    segs = []
    for (p0, p1, r) in arm.rest_segments:
        segs.append((to_world(stance, arm, p0), to_world(stance, arm, p1), r))
    torso_others = [scene.bench, *scene.others]
    shares = {}
    for obj in (scene.beaker, scene.hotplate):
        occ_boxes = [bx for bx in torso_others]
        if obj is scene.beaker:
            occ_boxes = occ_boxes + [scene.hotplate]
        else:
            occ_boxes = occ_boxes + [scene.beaker]
        pts = outline_points(obj, n, sigma)
        hit = ray_blocked(cam, pts, segs, occ_boxes)
        shares[obj.name] = float(hit.mean())
    return max(shares.values()), shares


VIEW_MODEL_PATH = Path(__file__).resolve().parents[1] / "data" / "stance_score" / "view_model.json"   # written by experiments/stance_view_model.py
_VIEW_CACHE = {}


def load_view_model(path=VIEW_MODEL_PATH):
    """The eagle camera's constants (fovy, resolution, near depth, the camera's rotation at heading 0), from experiments/stance_view_model.py (cached)."""
    key = str(path)
    if key not in _VIEW_CACHE:
        d = json.loads(Path(path).read_text())
        _VIEW_CACHE[key] = {"fovy_deg": float(d["fovy_deg"]), "resolution": [float(v) for v in d["resolution"]],
                            "near_depth_m": float(d["near_depth_m"]), "R_zero_heading": np.asarray(d["R_zero_heading"], float)}
    return _VIEW_CACHE[key]


def view_margins_analytic(stance, arm, points, vm=None):
    """The pipeline's view margin (src/eagle_view.view_margins) for world points, computed from the analytic camera pose: the camera is at camera_world(stance)
    and its axes are Rz(heading) @ R_zero_heading. Returns (N,) margins: the fraction of the image to the nearest edge (-1 closer than near_depth)."""
    vm = load_view_model() if vm is None else vm
    pos = camera_world(stance, arm)
    c, s = math.cos(stance.heading), math.sin(stance.heading)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    R = Rz @ vm["R_zero_heading"]
    P = np.asarray(points, float).reshape(-1, 3)
    pc = (P - pos) @ R
    depth = -pc[:, 2]
    W, H = vm["resolution"]
    th = math.tan(math.radians(vm["fovy_deg"]) / 2)
    safe = np.maximum(depth, 1e-6)
    u = pc[:, 0] / safe / (th * W / H)
    v = pc[:, 1] / safe / th
    return np.where(depth < vm["near_depth_m"], -1.0, np.minimum((1 - np.abs(u)) / 2, (1 - np.abs(v)) / 2))


def object_corners(scene):
    """The 8 corners of each object's box (beaker, then hotplate): the points the view rule checks (M530, David's answer)."""
    out = []
    for box in (scene.beaker, scene.hotplate):
        c = np.asarray(box.centre, float)
        h = np.asarray(box.half, float)
        out += [c + h * np.array([sx, sy, sz]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    return np.array(out)


def view_terms(scene, arm, stance, vm=None):
    """Hard rule (M530): both objects' corners inside the eagle image with the framing margin of the full check (view_min_margin, 10 % of the image).
    Returns (smallest margin, fail reason or None)."""
    mg = view_margins_analytic(stance, arm, object_corners(scene), vm)
    worst = float(mg.min())
    if worst < STANCE_REQUIREMENTS["view_min_margin"]:
        return worst, f"view: an object corner is {100 * worst:.1f} % from the image edge (min {100 * STANCE_REQUIREMENTS['view_min_margin']:.0f} %)"
    return worst, None


def to_world(stance, arm, base_point):
    """A base-frame point (at pedestal 0) in the world, at this stance: the torso and the arms rise with the pedestal."""
    p = np.asarray(base_point, float)
    xy = to_world_xy(stance, p[:2])
    return np.array([xy[0], xy[1], p[2] + stance.pedestal * arm.pedestal_slope])


def base_room(stance, arm, obstacles, margin, path_in_ok=None):
    """Hard pass/fail (M495): the base's rectangle, at the stance's heading, clears the obstacles (in plan) by the margin; path_in_ok
    from the caller (the path-in check). The rectangle's perimeter is sampled (32 points per edge): distance to each box in plan."""
    if path_in_ok is False:
        return "base room: the straight path in is blocked"
    hx, hy = arm.base_half
    ts = np.linspace(0.0, 1.0, 33)[:-1]
    edges = [((-hx, -hy), (hx, -hy)), ((hx, -hy), (hx, hy)), ((hx, hy), (-hx, hy)), ((-hx, hy), (-hx, -hy))]
    per = []
    for a, b in edges:
        a, b = np.asarray(a, float), np.asarray(b, float)
        per.append(a + ts[:, None] * (b - a))
    local = np.vstack(per)
    world = to_world_xy_many(stance, local)
    for bx in obstacles:
        dd = np.maximum(np.abs(world - np.asarray(bx.centre[:2])) - np.asarray(bx.half[:2]), 0.0)
        if float(np.linalg.norm(dd, axis=1).min()) < margin:
            return f"base room: footprint within {1000 * margin:.0f} mm of {bx.name}"
    return None


def to_world_xy_many(stance, pts_base):
    """Base-frame (N, 2) points in the world (plan), at the stance."""
    R, o = base_pose(stance)
    return (np.asarray(pts_base, float) @ R.T) + o


# ---------- the score ----------

def approach_bin(direction_xy, heading, n_bins=GRASP_MAP_CFG["n_bins"]):
    """The approach bin (src/grasp_rules: bin k centred at k x 360/n_bins degrees from the torso's forward axis, towards the left) of a hand motion
    direction (world, horizontal). The torso's forward axis is the base's x axis, so it turns with the stance heading (M513)."""
    v = np.asarray(direction_xy, float)
    c, s = math.cos(-heading), math.sin(-heading)
    x, y = c * v[0] - s * v[1], s * v[0] + c * v[1]
    ang = math.atan2(y, x) % (2.0 * math.pi)
    return int(round(ang / (2.0 * math.pi / n_bins))) % n_bins


def shoulder_frame(point, stance, shoulder_w):
    """A world point in the shoulder frame (axes parallel to the torso's: x forward, y left, z up), for the stance's heading (M513)."""
    d = np.asarray(point, float) - np.asarray(shoulder_w, float)
    c, s = math.cos(-stance.heading), math.sin(-stance.heading)
    return np.array([c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]])


def voxel_unreachable_share(p, vmap, sigma=C["voxel_sigma_m"]):
    """The share of the voxels whose centres lie within sigma of p (shoulder frame) that the map does not mark reachable. A voxel outside the map
    is not reachable. If no voxel centre is within sigma, the nearest one is used (M513)."""
    origin = np.asarray(vmap.origin, float)
    R = int(math.ceil(sigma / vmap.voxel)) + 1
    base = np.floor((np.asarray(p, float) - origin) / vmap.voxel).astype(int)
    off = np.arange(-R, R + 1)
    I, J, K = np.meshgrid(off, off, off, indexing="ij")
    idx = base + np.stack([I.ravel(), J.ravel(), K.ravel()], axis=1)
    cen = origin + (idx + 0.5) * vmap.voxel
    dist = np.linalg.norm(cen - np.asarray(p, float), axis=1)
    near = dist <= sigma
    if not near.any():
        near = np.zeros(len(idx), bool)
        near[int(np.argmin(dist))] = True
    idx = idx[near]
    inside = ((idx >= 0) & (idx < np.array(vmap.reached.shape))).all(axis=1)
    ok = np.zeros(len(idx), bool)
    ok[inside] = vmap.reached[tuple(idx[inside].T)]
    return float(1.0 - ok.mean())


def voxel_terms(points, shoulder_w, stance, maps, k, sigma=C["voxel_sigma_m"]):
    """For each target: the unreachable share of its voxels in approach bin k. Returns (worst share, the first hard-fail reason or None). Hard fail
    if any voxel within sigma of any target is unreachable (M513)."""
    vmap = maps[k]
    worst, fail = 0.0, None
    for name, pt in points:
        share = voxel_unreachable_share(shoulder_frame(pt, stance, shoulder_w), vmap, sigma)
        worst = max(worst, share)
        if share > 0.0 and fail is None:
            fail = f"voxel reach: {name} has {100 * share:.0f}% of the voxels within {100 * sigma:.0f} cm unreachable in approach bin {k}"
    return worst, fail


def _circ_run(flags):
    """The longest run of True on a circle of the bins (all True: the number of bins)."""
    n = len(flags)
    if n and all(flags):
        return n
    best = cur = 0
    for i in range(2 * n):
        if flags[i % n]:
            cur += 1
            best = max(best, min(cur, n))
        else:
            cur = 0
    return best


def place_proxy_terms(place_pts, stance, arm, maps, margin=C["place_proxy_margin_m"], min_run=C["place_proxy_min_run_bins"]):
    """Hard rule (M533, PROPOSED): the place targets must be reachable with the margin (every voxel within it) in a run of at least min_run adjacent
    approach bins. The place-window proxy chosen in experiments/place_proxy_study.py (run of bins with every place target reachable, 2 cm): it catches
    27 of 28 rank-0 place failures and rejects 4 of 24 passes. Returns (longest run, fail reason or None)."""
    sh = shoulder_world(stance, arm)
    pts = [shoulder_frame(pt, stance, sh) for _name, pt in place_pts]
    ok = [all(voxel_unreachable_share(p, maps[k], margin) == 0.0 for p in pts) for k in range(12)]
    run = _circ_run(ok)
    if run < min_run:
        return run, f"place proxy: no approach bin has every place target reachable at {100 * margin:.0f} cm (longest run {run} bins, need {min_run})"
    return run, None


def score_stance(scene, arm, stance, path_in_ok=None, base_margin_m=C["base_margin_m"], sigma=C["sigma_m"], corr=None, approach_required=True,
                 reach_maps=None, overext_frac=None, view_model=None, calc=None):
    """All the terms of one stance under score v2 (M519). Returns a dict: total (camera + load; None if a hard fail), fails (the hard fails, as reasons),
    terms (camera and load are the costs; the others are hard-rule values or diagnostics), pedestal, approach_angle_deg, approach_place_deg.
    corr: the world's corridors (world_corridors(scene)), computed once per world by the caller; computed here if None. reach_maps: bin -> VoxelMap
    (the voxel rule); None skips the voxel rule. overext_frac: the over-extension limit (default: overext_frac in the config)."""
    fails = []
    terms = {"overext": None, "elbow": None, "approach": None, "voxel": None, "load": None, "camera": None, "view": None, "reach_pref": None}
    S = shoulder_world(stance, arm)
    # the approach direction for the pre-grasp and retreat: from the base toward the beaker (M489)
    d = _horizontal_dir((stance.x, stance.y), scene.beaker.centre[:2])
    pts = move_targets(scene, d)
    pick_pts, place_pts = pts["pick"], pts["place"]
    all_pts = pick_pts + place_pts

    dists, f = reach_terms(S, all_pts, overext_frac)              # hard: max reach and over-extension (M515, M517)
    if f:
        fails.append(f)
    terms["overext"] = float(max(dists) / C["arm_max_reach_m"]) if dists else None
    terms["reach_pref"] = reach_pref_cost(max(dists)) if dists else None      # cost (M841): soft, inside the hard limit only

    obstacles = [scene.bench, *scene.others]
    elbow_cost, _mp, f1 = elbow_terms(S, pick_pts, arm, obstacles)   # hard: elbow clearance (the cost is diagnostic only)
    elbow_cost2, _mq, f2 = elbow_terms(S, place_pts, arm, obstacles)
    if f1:
        fails.append(f1)
    if f2:
        fails.append(f2)
    if not (f1 or f2):
        terms["elbow"] = float(elbow_cost + elbow_cost2)

    corr = world_corridors(scene) if corr is None else corr          # hard: the approach corridors (pick and place)
    angle_idx = {"pick": corr["pick_choice"], "place": corr["place_choice"]}
    approach_clr = {}
    for move in ("pick", "place"):
        if angle_idx[move] is None:
            if approach_required:                  # False only for the analysis (2026-12-09): the corridor depends on the objects alone, so it is the same for every stance in a layout
                fails.append(f"approach: no clear {move} angle")
        else:
            c = clearance_cost(float(corr[f"{move}_clearance"][angle_idx[move]]), C["arm_world_margin_m"], C["clearance_full_cost_m"])
            approach_clr[move] = c
    if len(approach_clr) == 2:
        terms["approach"] = float(approach_clr["pick"] + approach_clr["place"])
    elif not approach_required:
        terms["approach"] = 0.0

    terms["load"] = load_cost(S, place_pts)                          # cost

    terms_cam, shares = camera_terms(stance, arm, scene, sigma=sigma)   # cost; hard above camera_max_hidden (M496, M524)
    terms["camera"] = float(terms_cam)
    terms["camera_shares"] = shares
    if terms_cam > C["camera_max_hidden"]:
        fails.append(f"camera: {100 * terms_cam:.0f}% of the outline hidden (max {100 * C['camera_max_hidden']:.0f}%)")

    vmin, fv = view_terms(scene, arm, stance, view_model)   # hard, M530: both objects inside the eagle image with the full check's margin
    terms["view"] = vmin
    if fv:
        fails.append(fv)

    rr = base_room(stance, arm, list(scene.others), base_margin_m, path_in_ok)   # hard: the bench top is above the base; the legs are in the path-in check
    if rr:
        fails.append(rr)

    if reach_maps is not None:                              # hard, M516, pick targets only (M523, David decision c): the place feasibility is left to the exact check
        # The approach is the robot-side direction d that the pre-grasp and the retreat use (move_targets). The corridor's own angle is NOT used: it gave
        # 22 of 639 labelled good stances passing on the pick targets, against 522 with d (experiments/stance_score_followup2.py, bin_choice).
        kp = approach_bin(d, stance.heading)
        w1, f1 = voxel_terms(pick_pts, S, stance, reach_maps, kp)
        terms["voxel"] = w1
        if f1:
            fails.append(f1)
        run, fp = place_proxy_terms(place_pts, stance, arm, reach_maps)   # hard, M533 (PROPOSED): the place proxy
        terms["place_proxy"] = run
        if fp:
            fails.append(fp)
    if calc is not None:                                    # hard, M532: the pipeline's calculated checks (body, home, placed, eagle view with grippers, path-in)
        cfails, cdetail = calc(stance)
        terms["calc"] = cdetail
        fails += cfails

    total = None
    if not fails:
        total = terms["camera"] + terms["load"] + terms["reach_pref"]   # M519: equal weights, the costs (reach preference added by M841)
    return {"total": total, "fails": fails, "terms": terms, "pedestal": stance.pedestal,
            "approach_angle_deg": None if angle_idx["pick"] is None else float(corr["angles"][angle_idx["pick"]]),
            "approach_place_deg": None if angle_idx["place"] is None else float(corr["angles"][angle_idx["place"]])}


def best_pedestal(scene, arm, x, y, heading, path_in_ok=None, base_margin_m=C["base_margin_m"], ped_range=(0.0, 0.418)):
    """Pedestal is not a term (M499): try the 2 cm grid over the range; keep the feasible stance with the lowest total."""
    best = None
    for ped in np.arange(ped_range[0], ped_range[1] + 1e-9, C["pedestal_step_m"]):
        r = score_stance(scene, arm, Stance(x, y, heading, float(ped)), path_in_ok, base_margin_m, view_model=view_model)
        if r["total"] is not None and (best is None or r["total"] < best["total"]):
            best = r
    return best if best is not None else {"total": None, "fails": ["no pedestal height feasible"], "pedestal": None}


def search(scene, arm, base_spots, headings, ped_range=(0.0, 0.418), keep=None, path_in_ok=None, base_margin_m=C["base_margin_m"], view_model=None):
    """Full search (M500): base spots (x, y) x headings (radians) x the pedestal grid. Pre-filter (v2): the stances within the hard reach rules, ordered
    by their largest target distance (the nearest to the shoulder first); the full score on the best `keep` (default 300). Returns the feasible results
    sorted by total, best first (dicts from score_stance, with x, y, heading)."""
    keep = C["search_keep_best"] if keep is None else keep
    cheap = []
    for (x, y) in base_spots:
        for h in headings:
            for ped in np.arange(ped_range[0], ped_range[1] + 1e-9, C["pedestal_step_m"]):
                st = Stance(float(x), float(y), float(h), float(ped))
                S = shoulder_world(st, arm)
                d = _horizontal_dir((x, y), scene.beaker.centre[:2])
                pts = move_targets(scene, d)
                dists, f = reach_terms(S, pts["pick"] + pts["place"])
                if f is None:
                    cheap.append((max(dists), st))
    cheap.sort(key=lambda t: t[0])
    out = []
    for _c, st in cheap[:keep]:
        r = score_stance(scene, arm, st, path_in_ok, base_margin_m, view_model=view_model)
        if r["total"] is not None:
            out.append({**r, "x": st.x, "y": st.y, "heading": st.heading, "pedestal": st.pedestal})
    out.sort(key=lambda r: r["total"])
    return out


def rescore_neighbourhood(scene, arm, stance, path_in_ok=None, base_margin_m=C["base_margin_m"], view_model=None):
    """Re-score the stance and its neighbours (M500, while driving): +-10 cm in x and y, +-10 degrees heading, +-4 cm height."""
    best = None
    for dx in (-C["rescore_pos_m"], 0.0, C["rescore_pos_m"]):
        for dy in (-C["rescore_pos_m"], 0.0, C["rescore_pos_m"]):
            for dh in (-C["rescore_heading_deg"], 0.0, C["rescore_heading_deg"]):
                for dz in (-C["rescore_height_m"], 0.0, C["rescore_height_m"]):
                    st = Stance(stance.x + dx, stance.y + dy, stance.heading + math.radians(dh),
                                max(0.0, min(0.418, stance.pedestal + dz)))
                    r = score_stance(scene, arm, st, path_in_ok, base_margin_m, view_model=view_model)
                    if r["total"] is not None and (best is None or r["total"] < best["total"]):
                        best = {**r, "x": st.x, "y": st.y, "heading": st.heading, "pedestal": st.pedestal}
    return best
