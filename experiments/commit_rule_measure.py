"""Commit-rule measurement: how many good stances are still open along the approach, and how far out the last call is.

David's decided rule (this script MEASURES only; it chooses no final numbers): the robot locks in its stance at whichever comes first:
(1) the beaker and the hotplate are known within 2 cm, (2) the number of distinct good stances still reachable without a big maneuver drops to a
minimum, (3) a last-call distance that leaves time for the exact checks. This script measures (2) and (3). It uses the TRUE object positions of each
layout (a measurement, not a sensor).

Definitions (the numbers are in CONFIG below):
- GOOD stance: a candidate that passes the score's hard rules (experiments/missed_stance_check.py scored_rows) and whose total is at most
  best_total * (1 + good_tol_frac), best_total = min(optimizer best total, best grid total). The optimizer's chosen stance is always a candidate.
- DISTINCT: the reachable good stances, best score first, are clustered greedily: a stance joins the first cluster whose first member is within xy_m
  metres AND head_deg degrees of it (both, inclusive); otherwise it starts a new cluster. The count is the number of clusters.
- NORMAL APPROACH of the chosen stance S (heading hs): the pipeline's scripted drive: spawn P0 -> turn in place -> straight leg to the approach
  spot A = S - back * (cos hs, sin hs) -> turn in place to hs -> straight creep from A to S. Distance d is measured from S backwards along this
  path: creep [0, back], then the leg. Beyond the spawn (d > L = back + |A - P0|): no pose (flag "beyond spawn").
- REACHABLE from pose p = (x, y, h) without a big maneuver: there is a forward-only Dubins path (minimum turn radius R) from p to A' = S' - back *
  (cos h', sin h') arriving with heading h' + k * arrival_step_deg (|k * step| <= theta_final_deg), whose total absolute heading change is at most
  max_total_turn_deg; the footprint sampled every sample_step_m keeps at least clear_m from every obstacle outline except the bench top; the Dubins
  part never comes closer to the bench front edge line than A' itself does; and the straight creep A' -> S' keeps the same clearance. Reachable if
  ANY candidate passes. (The in-place correction at A' to h' is not swept-checked, as in the brief.)

Stages (run each alone through run_capped, from the repository root):
  geometry  MuJoCo build of each layout with a stance: footprint and obstacles -> data/commit_rule/geometry.json. Checks that all layouts share
            the same obstacles (the measure stage needs that).
  measure   calculation only: per layout the good set, the chosen stance's path, and the counts at each distance -> data/commit_rule/measure.jsonl
            (one line per finished layout; a restart skips finished layouts).
  planner   calculation only: the navigation planner's own route from the spawn to each approach spot -> data/commit_rule/planner.json.
  timing    MuJoCo: full check and dry run of the first 10 chosen stances -> data/commit_rule/timing.json.
  report    calculation only: data/commit_rule/summary.json and data/commit_rule/open_options_vs_distance.png.
  --selftest  unit checks that run in seconds without MuJoCo.

Usage (repository root):
    bash experiments/run_capped.sh data/logs/commit_rule_<stage>.log .venv/bin/python experiments/commit_rule_measure.py --stage <stage>
    .venv/bin/python experiments/commit_rule_measure.py --selftest
"""

import argparse
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src.task_config import TASK_CFG, NAV_CFG, STAGING_CFG  # noqa: E402

OUTDIR = ROOT / "data" / "commit_rule"
GEOMETRY = OUTDIR / "geometry.json"
MEASURE = OUTDIR / "measure.jsonl"
PLANNER = OUTDIR / "planner.json"
TIMING = OUTDIR / "timing.json"
TIMING_PARTIAL = OUTDIR / "timing_partial.jsonl"   # one line per layout from --stage timing --index i
SUMMARY = OUTDIR / "summary.json"
CHART = OUTDIR / "open_options_vs_distance.png"
SEARCH = ROOT / "data" / "stance_optimizer" / "search.json"
GRID = Path(os.path.expanduser("~/runs/camera_study/neck/grid"))

CONFIG = {
    # GOOD stance: its score total may be at most this fraction above the best total (lower total = better). Why: David's brief (within 10 %).
    "good_tol_frac": 0.10,
    # DISTINCT clustering, (xy metres, heading degrees). Both differences must be within these (inclusive) to join a cluster. Main count and two sensitivities.
    "cluster_main": (0.05, 10.0),
    "cluster_tight": (0.03, 5.0),
    "cluster_loose": (0.10, 15.0),
    # Distances from the chosen stance along its normal approach, metres, far to near. Why: brief.
    "distances_m": (3.0, 2.5, 2.0, 1.5, 1.25, 1.0, 0.75, 0.5, 0.25),
    # Largest final in-place correction at the approach spot, degrees (main). Why: p90 of the recorded final in-place turns, 44.7 deg (facts section 3).
    "theta_final_main_deg": 45.0,
    # Largest total absolute heading change along a Dubins path, degrees. Why: no loops and no turning back (brief).
    "max_total_turn_deg": 90.0,
    # Spacing of the arrival headings tried at the approach spot, degrees. Why: brief (5 deg).
    "arrival_step_deg": 5.0,
    # Clearance in metres from the footprint to every obstacle outline except the bench top. Read from STAGING_CFG: the base's live minimum (DRIVE and CREEP_IN).
    "clear_m": STAGING_CFG["correction_arms_min_base_clearance"],
    # Pose sampling spacing along each checked path, metres. Read from NAV_CFG: the dense verification step (2.5 cm).
    "sample_step_m": NAV_CFG["verify_step_m"],
    # Approach spot distance behind the stance, metres. Read from TASK_CFG (the scripted approach).
    "back_m": TASK_CFG["staging_approach_back_m"],
    # Spawn position and heading, read from TASK_CFG.
    "spawn_xy": TASK_CFG["spawn_xy"],
    "spawn_yaw_rad": TASK_CFG["spawn_yaw"],
    # Pedestal command of the footprint, metres. Read from TASK_CFG.
    "pedestal_q": TASK_CFG["pedestal_q"],
    # Drive speed (m/s) and linear deceleration (m/s^2) of the scripted drive, read from STAGING_CFG. NAV_CFG has the same values (desired_linear_vel, max_linear_decel).
    "drive_speed_mps": STAGING_CFG["drive_max_lin_vel"],
    "drive_decel_mps2": STAGING_CFG["drive_lin_decel"],
    # Turn radius of the main variant, metres. Read from NAV_CFG: the radius below which the route follower slows (the normal turn).
    "radius_main_m": NAV_CFG["regulated_linear_scaling_min_radius"],
    # Reachability variants: main, then the sensitivities (radius in m, final correction in deg).
    "variants": (
        {"name": "main", "radius_m": NAV_CFG["regulated_linear_scaling_min_radius"], "theta_final_deg": 45.0, "main": True},
        {"name": "radius_0.5", "radius_m": 0.5, "theta_final_deg": 45.0, "main": False},
        {"name": "radius_1.5", "radius_m": 1.5, "theta_final_deg": 45.0, "main": False},
        {"name": "theta_15", "radius_m": NAV_CFG["regulated_linear_scaling_min_radius"], "theta_final_deg": 15.0, "main": False},
        {"name": "theta_30", "radius_m": NAV_CFG["regulated_linear_scaling_min_radius"], "theta_final_deg": 30.0, "main": False},
    ),
    # Flags: a layout is counted as "reached <= k options" at these k values. Why: brief.
    "count_levels": (3, 2, 1),
    # Low percentile reported per distance (the 10th). Why: brief.
    "pct_low": 10.0,
    # Last-call margin factor (x1.5). Why: brief.
    "last_call_margin": 1.5,
    # Name of the bench top geom in the scene (the obstacle excluded from clearance, used for the bench front edge line).
    "bench_top_id": "bench_top",
    # Number of layouts timed in the timing stage. Why: brief (10 sample stances).
    "timing_layouts": 10,
    # Seed offset of the timing full check (seed = seed_base + index). Why: brief.
    "timing_seed_base": 1000,
    # Matplotlib figure size in inches (width, height).
    "chart_size": (9.0, 5.5),
    "chart_dpi": 120,
}

# -----------------------------------------------------------------------------------------------
# Geometry helpers (numpy only)
# -----------------------------------------------------------------------------------------------


def _mod(a):
    """Angle in [0, 2 pi)."""
    return a % (2.0 * math.pi)


def _wrap(a):
    """Angle in (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _angdiff_deg(a, b):
    """Absolute difference of two headings in degrees, in [0, 180]."""
    return abs(((a - b) + 180.0) % 360.0 - 180.0)


def ccw(poly):
    """The polygon as counter-clockwise (K, 2) array."""
    P = np.asarray(poly, dtype=float)
    area = 0.5 * float(np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]))
    return P if area >= 0 else P[::-1].copy()


def _cross(o, a, b):
    """z component of (a - o) x (b - o), broadcasting over the leading axes."""
    ax = a[..., 0] - o[..., 0]
    ay = a[..., 1] - o[..., 1]
    bx = b[..., 0] - o[..., 0]
    by = b[..., 1] - o[..., 1]
    return ax * by - ay * bx


def _pt_seg(P, A, B):
    """Distance from points P to segments AB (broadcast over leading axes)."""
    AB = B - A
    AP = P - A
    denom = np.sum(AB * AB, axis=-1)
    t = np.where(denom > 0.0, np.sum(AP * AB, axis=-1) / np.where(denom > 0.0, denom, 1.0), 0.0)
    t = np.clip(t, 0.0, 1.0)
    Q = A + t[..., None] * AB
    return np.linalg.norm(P - Q, axis=-1)


def _seg_intersect(P1, P2, P3, P4):
    """Whether segments P1P2 and P3P4 intersect (touching counts); broadcasting over leading axes."""
    d1 = _cross(P3, P4, P1)
    d2 = _cross(P3, P4, P2)
    d3 = _cross(P1, P2, P3)
    d4 = _cross(P1, P2, P4)
    orient = (d1 * d2 <= 0.0) & (d3 * d4 <= 0.0)
    bbox = ((np.maximum(np.minimum(P1[..., 0], P2[..., 0]), np.minimum(P3[..., 0], P4[..., 0]))
             <= np.minimum(np.maximum(P1[..., 0], P2[..., 0]), np.maximum(P3[..., 0], P4[..., 0])))
            & (np.maximum(np.minimum(P1[..., 1], P2[..., 1]), np.minimum(P3[..., 1], P4[..., 1]))
               <= np.minimum(np.maximum(P1[..., 1], P2[..., 1]), np.maximum(P3[..., 1], P4[..., 1]))))
    return orient & bbox


def poly_distances(F, O):
    """Distance between each footprint in F (N, K, 2) and one convex obstacle polygon O (M, 2), both counter-clockwise.

    Returns (N,): 0 where the two overlap or touch, else the minimum vertex-to-edge distance over both directions.
    """
    F = np.asarray(F, dtype=float)
    O = np.asarray(O, dtype=float)
    F1 = np.roll(F, -1, axis=1)
    O1 = np.roll(O, -1, axis=0)
    d_fv = _pt_seg(F[:, :, None, :], O[None, None, :, :], O1[None, None, :, :]).min(axis=(1, 2))
    d_ov = _pt_seg(O[None, :, None, :], F[:, None, :, :], F1[:, None, :, :]).min(axis=(1, 2))
    dist = np.minimum(d_fv, d_ov)
    inter = _seg_intersect(F[:, :, None, :], F1[:, :, None, :], O[None, None, :, :], O1[None, None, :, :]).any(axis=(1, 2))
    in_o = (_cross(O[None, None, :, :], O1[None, None, :, :], F[:, :, None, :]) >= 0.0).all(axis=2).any(axis=1)
    in_f = (_cross(F[:, :, None, :], F1[:, :, None, :], O[None, None, :, :]) >= 0.0).all(axis=1).any(axis=1)
    return np.where(inter | in_o | in_f, 0.0, dist)


def footprints(poses, poly):
    """Footprint polygons (N, K, 2) of poses (N, 3) = (x, y, heading); poly is the base-frame outline."""
    poses = np.asarray(poses, dtype=float).reshape(-1, 3)
    c = np.cos(poses[:, 2])[:, None]
    s = np.sin(poses[:, 2])[:, None]
    px = poly[None, :, 0]
    py = poly[None, :, 1]
    X = c * px - s * py + poses[:, 0:1]
    Y = s * px + c * py + poses[:, 1:2]
    return np.stack([X, Y], axis=-1)


def front_dist(F, front_y):
    """Distance of each footprint (N, K, 2) from the bench front edge line y = front_y (0 if it crosses the line)."""
    ymin = F[..., 1].min(axis=1)
    ymax = F[..., 1].max(axis=1)
    return np.maximum(0.0, np.maximum(ymin - front_y, front_y - ymax))


# -----------------------------------------------------------------------------------------------
# Dubins paths (forward only, closed form, each word checked by simulation)
# -----------------------------------------------------------------------------------------------


def _advance(pose, kind, value, R, frac):
    """The pose after fraction frac of one segment that starts at pose. kind 'L' or 'R': an arc of angle value (rad, counter-clockwise for L);
    kind 'S': a straight length value (m)."""
    x, y, h = pose
    if kind == "S":
        r = frac * value
        return (x + r * math.cos(h), y + r * math.sin(h), h)
    a = frac * value
    if kind == "L":
        cx, cy = x - R * math.sin(h), y + R * math.cos(h)
        h2 = h + a
        return (cx + R * math.sin(h2), cy - R * math.cos(h2), h2)
    cx, cy = x + R * math.sin(h), y - R * math.cos(h)
    h2 = h - a
    return (cx - R * math.sin(h2), cy + R * math.cos(h2), h2)


def _simulate(pose, segs, R):
    for kind, v in segs:
        pose = _advance(pose, kind, v, R, 1.0)
    return pose


def _sample(pose, segs, R, step):
    """Poses (N, 3) along the segments, from the start pose to the end, at most step metres apart."""
    pts = [tuple(pose)]
    for kind, v in segs:
        length = v if kind == "S" else R * v
        n = max(1, int(math.ceil(length / step - 1e-12)))
        start = pose
        for k in range(1, n + 1):
            pts.append(_advance(start, kind, v, R, k / n))
        pose = _advance(start, kind, v, R, 1.0)
    return np.array(pts, dtype=float)


def _dubins_words(alpha, beta, d):
    """The six words in normalised units (turn radius 1). Arcs are angles; straight parts are lengths. Walker's closed forms (mod 2 pi)."""
    sa, sb, ca, cb = math.sin(alpha), math.sin(beta), math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)
    two_pi = 2.0 * math.pi
    out = {}
    p2 = 2 + d * d - 2 * c_ab + 2 * d * (sa - sb)
    if p2 >= 0:
        tmp = math.atan2(cb - ca, d + sa - sb)
        out["LSL"] = [("L", _mod(-alpha + tmp)), ("S", math.sqrt(p2)), ("L", _mod(beta - tmp))]
    p2 = 2 + d * d - 2 * c_ab + 2 * d * (sb - sa)
    if p2 >= 0:
        tmp = math.atan2(ca - cb, d - sa + sb)
        out["RSR"] = [("R", _mod(alpha - tmp)), ("S", math.sqrt(p2)), ("R", _mod(-beta + tmp))]
    p2 = -2 + d * d + 2 * c_ab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp2 = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out["LSR"] = [("L", _mod(-alpha + tmp2)), ("S", p), ("R", _mod(-beta + tmp2))]
    p2 = d * d - 2 + 2 * c_ab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp2 = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out["RSL"] = [("R", _mod(alpha - tmp2)), ("S", p), ("L", _mod(beta - tmp2))]
    tmp = (6 - d * d + 2 * c_ab + 2 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1.0:
        p = _mod(two_pi - math.acos(tmp))
        t = _mod(alpha - math.atan2(ca - cb, d - sa + sb) + _mod(p / 2.0))
        q = _mod(alpha - beta - t + _mod(p))
        out["RLR"] = [("R", t), ("L", p), ("R", q)]
    tmp = (6 - d * d + 2 * c_ab + 2 * d * (sb - sa)) / 8.0
    if abs(tmp) <= 1.0:
        p = _mod(two_pi - math.acos(tmp))
        t = _mod(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
        q = _mod(_mod(beta) - alpha - t + _mod(p))
        out["LRL"] = [("L", t), ("R", p), ("L", q)]
    return out


def dubins(start, goal, R):
    """The forward-only Dubins words from start (x, y, h) to goal (x, y, h) with minimum turn radius R.

    Returns a list of {"word", "segments" [(kind, value)], "length" (m), "turn" (total absolute heading change, rad)}. Only words whose
    simulated end pose matches the goal (position 1e-6 m, heading 1e-6 rad) are returned.
    """
    x0, y0, h0 = start
    x1, y1, h1 = goal
    dx, dy = x1 - x0, y1 - y0
    D = math.hypot(dx, dy)
    phi = math.atan2(dy, dx) if D > 0.0 else 0.0
    alpha = _mod(h0 - phi)
    beta = _mod(h1 - phi)
    words = _dubins_words(alpha, beta, D / R)
    out = []
    for name, segs in words.items():
        real = [(k, (v * R if k == "S" else v)) for k, v in segs]
        end = _simulate((x0, y0, h0), real, R)
        pos_err = math.hypot(end[0] - x1, end[1] - y1)
        head_err = abs(_wrap(end[2] - h1))
        if pos_err > 1e-6 or head_err > 1e-6:
            continue
        length = sum(v for k, v in real if k == "S") + sum(R * v for k, v in real if k != "S")
        turn = sum(v for k, v in real if k != "S")
        out.append({"word": name, "segments": real, "length": float(length), "turn": float(turn)})
    return out


def normal_pose(S, hs, d, P0, back):
    """Pose (x, y, h) on the normal approach at distance d from S along the path, or None beyond the spawn.

    d in [0, back]: the creep from A to S, heading hs. d in [back, back + |A - P0|]: the leg from P0 to A, heading P0 -> A.
    """
    ux, uy = math.cos(hs), math.sin(hs)
    Ax, Ay = S[0] - back * ux, S[1] - back * uy
    leg = math.hypot(Ax - P0[0], Ay - P0[1])
    if d > back + leg + 1e-12:
        return None
    if d <= back:
        return (S[0] - d * ux, S[1] - d * uy, hs)
    t = d - back
    ex, ey = (P0[0] - Ax) / leg, (P0[1] - Ay) / leg
    return (Ax + t * ex, Ay + t * ey, math.atan2(Ay - P0[1], Ax - P0[0]))


def normal_length(S, hs, P0, back):
    """L = back + |A - P0| (m): the normal approach's length from S."""
    Ax, Ay = S[0] - back * math.cos(hs), S[1] - back * math.sin(hs)
    return back + math.hypot(Ax - P0[0], Ay - P0[1])


# -----------------------------------------------------------------------------------------------
# Clearance of a path, reachability and clustering
# -----------------------------------------------------------------------------------------------


def path_ok(poses, geo, front_ref=None):
    """True if every footprint along the poses keeps clear_m from every non-bench obstacle, and (when front_ref is given) stays at least
    front_ref from the bench front edge line."""
    poses = np.asarray(poses, dtype=float)
    F = footprints(poses, geo["poly"])
    if front_ref is not None:
        if (front_dist(F, geo["front_y"]) < front_ref - 1e-9).any():
            return False
    X0, Y0 = poses[:, 0].min(), poses[:, 1].min()
    X1, Y1 = poses[:, 0].max(), poses[:, 1].max()
    m = geo["r_max"] + geo["clear_m"]
    for o in geo["obs"]:
        x0, x1, y0, y1 = o["bbox"]
        if x0 > X1 + m or x1 < X0 - m or y0 > Y1 + m or y1 < Y0 - m:
            continue
        if (poly_distances(F, o["poly"]) < geo["clear_m"] - 1e-9).any():
            return False
    return True


def goal_info(x, y, h, geo):
    """The approach spot A' of a stance (x, y, h), its creep-in check and the bench front distance of the footprint at A'."""
    back = geo["back_m"]
    ax, ay = x - back * math.cos(h), y - back * math.sin(h)
    creep = _sample((ax, ay, h), [("S", back)], 1.0, geo["step_m"])
    creep_ok = path_ok(creep, geo, None)
    front_ref = float(front_dist(footprints(np.array([[ax, ay, h]]), geo["poly"]), geo["front_y"])[0])
    return {"x": x, "y": y, "h": h, "A": (ax, ay), "creep_ok": bool(creep_ok), "front_ref": front_ref}


def reachable(p, goal, variant, geo):
    """True if a forward-only Dubins path from pose p reaches the goal's approach spot within the variant's limits (see the module docstring)."""
    if not goal["creep_ok"]:
        return False
    R = variant["radius_m"]
    step_deg = geo["arrival_step_deg"]
    k_max = int(math.floor(variant["theta_final_deg"] / step_deg + 1e-9))
    max_turn = math.radians(geo["max_total_turn_deg"]) + 1e-12
    cands = []
    for k in range(-k_max, k_max + 1):
        h_arr = goal["h"] + math.radians(k * step_deg)
        for c in dubins(p, (goal["A"][0], goal["A"][1], h_arr), R):
            if c["turn"] <= max_turn:
                cands.append(c)
    cands.sort(key=lambda c: c["length"])
    for c in cands:
        poses = _sample(p, c["segments"], R, geo["step_m"])
        if path_ok(poses, geo, goal["front_ref"]):
            return True
    return False


def cluster_count(items, xy_m, head_deg):
    """items: (x, y, heading_deg), best first. Greedy leader clustering: a stance joins the first cluster whose first member is within xy_m metres
    AND head_deg degrees (both inclusive); otherwise it starts a new cluster. Returns the number of clusters."""
    leaders = []
    for x, y, hd in items:
        for lx, ly, lh in leaders:
            if math.hypot(x - lx, y - ly) <= xy_m and _angdiff_deg(hd, lh) <= head_deg:
                break
        else:
            leaders.append((x, y, hd))
    return len(leaders)


# -----------------------------------------------------------------------------------------------
# File helpers
# -----------------------------------------------------------------------------------------------


def write_atomic(path, text):
    """Write text to path through a temporary file, then rename it over the old one."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def read_jsonl(path):
    path = Path(path)
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def chosen_scenes():
    """The search scenes with an optimizer stance (29), sorted by layout name."""
    S = json.loads(SEARCH.read_text())
    return sorted((s for s in S["scenes"] if s.get("best") is not None), key=lambda s: s["layout"])


def grid_lj(name):
    return json.loads((GRID / f"{name}.json").read_text())


def blocks_robot_band(height_range, h_top, min_block_height):
    """Whether an obstacle with this height range lies in the robot's height band (0, h_top), as src/nav_grid.py NavGrid.blocks_floor:
    it reaches at least min_block_height above the floor and starts at or below h_top. Obstacles above h_top (overhead fixtures) do not count."""
    z0, z1 = height_range
    return bool(z1 >= min_block_height and z0 <= h_top)


def clearance_obstacles(obstacles, h_top, bench_id, min_block_height):
    """The obstacles that count for the footprint clearance: those in the robot's height band, without the bench top (the bench's own
    front-edge rule covers it). Each is returned with its counter-clockwise outline and bounding box."""
    out = []
    for o in obstacles:
        if o["id"] == bench_id:
            continue
        if not blocks_robot_band(o["height_range"], h_top, min_block_height):
            continue
        P = ccw(o["outline"])
        out.append({"id": o["id"], "poly": P, "bbox": (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max())})
    return out


def load_geo():
    """The footprint and obstacles of geometry.json as numpy arrays. Clearance obstacles are those in the robot's height band (0, h_top),
    the same test as the navigation grid; the bench top is excluded."""
    G = json.loads(GEOMETRY.read_text())
    if not G["shared_obstacles"]:
        raise SystemExit("geometry.json: the layouts do not share the same obstacles; the measure stage cannot use one set. Stop and ask.")
    fp = G["footprint"]
    poly = ccw(fp["polygon"])
    h_top = float(G["h_top"])
    obs_clear = clearance_obstacles(G["obstacles"], h_top, CONFIG["bench_top_id"], NAV_CFG["min_block_height"])
    return {"poly": poly, "r_max": float(np.linalg.norm(poly, axis=1).max()), "r_in": fp["r_in"], "r_out": fp["r_out"], "h_top": h_top,
            "front_y": float(G["bench_front_y"]), "obs": obs_clear, "raw": G,
            "clear_m": CONFIG["clear_m"], "step_m": CONFIG["sample_step_m"], "back_m": CONFIG["back_m"],
            "arrival_step_deg": CONFIG["arrival_step_deg"], "max_total_turn_deg": CONFIG["max_total_turn_deg"]}


def _free_memory():
    from src import scratch_state
    scratch_state._HEAD_SCRATCH.clear()
    gc.collect()


# -----------------------------------------------------------------------------------------------
# Stage: geometry (MuJoCo)
# -----------------------------------------------------------------------------------------------


def stage_geometry():
    import stance_calc as SC
    from src.nav_footprint import obstacles_from_model, robot_footprint

    scenes = chosen_scenes()
    first = None
    bench_ids_printed = False
    shared, max_diff = True, 0.0
    fp_out = None
    obs_out = None
    checked = []
    for scene in scenes:
        name = scene["layout"]
        env = SC.build(grid_lj(name))
        obs = obstacles_from_model(env.fc.model, env.fc.scene_data)
        fp = robot_footprint(env.fc.model, env.fc.scene_data, CONFIG["pedestal_q"])
        if not bench_ids_printed:
            print("obstacle ids containing 'bench' (" + name + "):", [o["id"] for o in obs if "bench" in o["id"]], flush=True)
            bench_ids_printed = True
        sig = {o["id"]: np.asarray(o["outline"], dtype=float) for o in obs}
        checked.append(name)
        if first is None:
            first = sig
            fp_out = fp
            obs_out = obs
        else:
            if set(sig) != set(first):
                shared = False
                print(f"{name}: obstacle ids differ from {checked[0]}", flush=True)
            else:
                for k in sig:
                    if sig[k].shape != first[k].shape:
                        shared = False
                        max_diff = float("inf")
                    else:
                        max_diff = max(max_diff, float(np.abs(sig[k] - first[k]).max()))
        print(f"{name}: {len(obs)} obstacles, footprint {len(fp['polygon'])} vertices", flush=True)
        del env
        _free_memory()
    if max_diff > 1e-6:
        shared = False
    bench = [o for o in obs_out if o["id"] == CONFIG["bench_top_id"]]
    if len(bench) != 1:
        raise SystemExit(f"bench top entry '{CONFIG['bench_top_id']}' not found once (found {len(bench)}); ids printed above")
    B = np.asarray(bench[0]["outline"], dtype=float)
    front_y = float(B[:, 1].max())
    print(f"bench top id {CONFIG['bench_top_id']}: x {B[:,0].min():.3f}..{B[:,0].max():.3f}, y {B[:,1].min():.3f}..{B[:,1].max():.3f}; "
          f"front edge line y = {front_y:.4f}", flush=True)
    G = {
        "layouts_checked": checked,
        "shared_obstacles": bool(shared),
        "max_obstacle_diff_m": float(max_diff),
        "footprint": {"polygon": np.asarray(fp_out["polygon"], dtype=float).tolist(), "r_in": float(fp_out["r_in"]),
                      "r_out": float(fp_out["r_out"]), "h_top": float(fp_out["h_top"])},
        "pedestal_q": CONFIG["pedestal_q"],
        "h_top": float(fp_out["h_top"]),
        "bench_top_id": CONFIG["bench_top_id"],
        "bench_front_y": front_y,
        "bench_x_range": [float(B[:, 0].min()), float(B[:, 0].max())],
        "obstacles": [{"id": o["id"], "outline": np.asarray(o["outline"], dtype=float).tolist(),
                       "height_range": [float(o["height_range"][0]), float(o["height_range"][1])], "found": "map"} for o in obs_out],
    }
    write_atomic(GEOMETRY, json.dumps(G, indent=1))
    print(f"wrote {GEOMETRY}; shared obstacles across {len(checked)} layouts: {shared} (max diff {max_diff:.2e} m)", flush=True)


# -----------------------------------------------------------------------------------------------
# Stage: measure (calculation)
# -----------------------------------------------------------------------------------------------


def measure_layout(scene, geo, arm, maps, MSC):
    t0 = time.time()
    name = scene["layout"]
    lj = grid_lj(name)
    rows = MSC.scored_rows(lj, arm, maps)
    opt = scene["best"]
    opt_total = float(opt["total"])
    best_grid = float(rows[0][0]) if rows else None
    best_total = min([opt_total] + ([best_grid] if best_grid is not None else []))
    limit = best_total * (1.0 + CONFIG["good_tol_frac"])
    raw = [(opt_total, 0, float(opt["x"]), float(opt["y"]), math.radians(float(opt["heading_deg"])), float(opt["pedestal"]))]
    raw += [(float(t), 1, st.x, st.y, st.heading, st.pedestal) for t, _row, st in rows]
    raw = [r for r in raw if r[0] <= limit + 1e-12]
    raw.sort(key=lambda r: (r[0], r[1]))
    goods, seen = [], set()
    for total, src, x, y, h, q in raw:
        key = (round(x, 9), round(y, 9), round(h, 9))
        if key in seen:
            continue
        seen.add(key)
        goods.append({"total": total, "source": "optimizer" if src == 0 else "grid", "x": x, "y": y, "h": h, "q": q})
    for g in goods:
        g["goal"] = goal_info(g["x"], g["y"], g["h"], geo)
    chosen = goal_info(float(opt["x"]), float(opt["y"]), math.radians(float(opt["heading_deg"])), geo)
    S = (chosen["x"], chosen["y"])
    hs = chosen["h"]
    P0 = CONFIG["spawn_xy"]
    L = normal_length(S, hs, P0, CONFIG["back_m"])
    dists = []
    for d in CONFIG["distances_m"]:
        p = normal_pose(S, hs, d, P0, CONFIG["back_m"])
        if p is None:
            dists.append({"d_m": d, "pose": None, "flag": "beyond spawn", "counts": None, "chosen_reachable": None})
            continue
        counts = {}
        chosen_reach = None
        for v in CONFIG["variants"]:
            flags = [reachable(p, g["goal"], v, geo) for g in goods]
            items = [(g["x"], g["y"], math.degrees(g["h"])) for g, f in zip(goods, flags) if f]
            if v["main"]:
                counts[v["name"]] = {"main": cluster_count(items, *CONFIG["cluster_main"]),
                                     "tight": cluster_count(items, *CONFIG["cluster_tight"]),
                                     "loose": cluster_count(items, *CONFIG["cluster_loose"])}
                chosen_reach = reachable(p, chosen, v, geo)
            else:
                counts[v["name"]] = {"main": cluster_count(items, *CONFIG["cluster_main"])}
        dists.append({"d_m": d, "pose": [p[0], p[1], p[2]], "flag": None, "counts": counts, "chosen_reachable": bool(chosen_reach)})
    first = next((r for r in dists if r["counts"] is not None), None)
    far_count = first["counts"][CONFIG["variants"][0]["name"]]["main"] if first else None
    return {
        "layout": name, "best_optimizer_total": opt_total, "best_grid_total": best_grid, "best_total": best_total,
        "good_tol_frac": CONFIG["good_tol_frac"], "n_grid_rows_scored": len(rows), "n_good": len(goods),
        "n_good_creep_ok": sum(1 for g in goods if g["goal"]["creep_ok"]),
        "chosen": {"x": chosen["x"], "y": chosen["y"], "heading_deg": math.degrees(hs), "pedestal": float(opt["pedestal"]), "total": opt_total},
        "approach_spot": list(chosen["A"]), "path_length_m": L,
        "distances": dists, "count_at_farthest": far_count,
        "count_is_1_from_start": bool(far_count == 1) if far_count is not None else None,
        "seconds": round(time.time() - t0, 1),
    }


def stage_measure():
    import stance_score_v2 as V2
    import stance_score_study as ST
    import stance_optimizer as O
    import missed_stance_check as MSC

    geo = load_geo()
    done = {r["layout"] for r in read_jsonl(MEASURE)}
    lines = [json.dumps(r) for r in read_jsonl(MEASURE)]
    arm = ST.load_arm()
    maps = V2.load_maps(O.MAPS)
    for scene in chosen_scenes():
        name = scene["layout"]
        if name in done:
            print(f"{name}: done, skipped", flush=True)
            continue
        rec = measure_layout(scene, geo, arm, maps, MSC)
        lines.append(json.dumps(rec))
        write_atomic(MEASURE, "\n".join(lines) + "\n")
        print(f"{name}: good {rec['n_good']}, counts at farthest {rec['count_at_farthest']} ({rec['seconds']} s)", flush=True)
        _free_memory()
    print(f"wrote {MEASURE}", flush=True)


# -----------------------------------------------------------------------------------------------
# Stage: planner (calculation)
# -----------------------------------------------------------------------------------------------


def _turn_deg(a, b):
    return None if a is None or b is None else math.degrees(_wrap(b - a))


def stage_planner():
    from src.nav_grid import NavGrid
    from src.nav_smooth import FineRaster, plan_route

    G = json.loads(GEOMETRY.read_text())
    obstacles = []
    for o in G["obstacles"]:
        obstacles.append({"id": o["id"], "outline": np.asarray(o["outline"], dtype=float), "height_range": tuple(o["height_range"]), "found": "map"})
    polygon = np.asarray(G["footprint"]["polygon"], dtype=float)
    xs = np.concatenate([o["outline"][:, 0] for o in obstacles])
    ys = np.concatenate([o["outline"][:, 1] for o in obstacles])
    bounds = (math.floor(xs.min()) - 0.5, math.ceil(xs.max()) + 0.5, math.floor(ys.min()) - 0.5, math.ceil(ys.max()) + 0.5)
    grid = NavGrid(polygon, NAV_CFG, bounds, G["footprint"]["h_top"])
    grid.rebuild(obstacles)
    fine = FineRaster(obstacles, grid.origin, (bounds[1] - bounds[0], bounds[3] - bounds[2]), polygon, grid.blocks_floor)
    P0 = CONFIG["spawn_xy"]
    recs = []
    for scene in chosen_scenes():
        opt = scene["best"]
        hs = math.radians(float(opt["heading_deg"]))
        S = (float(opt["x"]), float(opt["y"]))
        back = CONFIG["back_m"]
        A = (S[0] - back * math.cos(hs), S[1] - back * math.sin(hs))
        t0 = time.time()
        r = plan_route(grid, fine, (P0[0], P0[1], CONFIG["spawn_yaw_rad"]), (A[0], A[1], hs), NAV_CFG)
        rec = {"layout": scene["layout"], "chosen": {"x": S[0], "y": S[1], "heading_deg": math.degrees(hs)}, "approach_spot": list(A),
               "ok": bool(r["ok"]), "reason": r["reason"], "astar_reason": (r.get("astar") or {}).get("reason") if isinstance(r.get("astar"), dict) else None,
               "seconds": round(time.time() - t0, 2)}
        if r["ok"] and r["samples"] is not None:
            smp = np.asarray(r["samples"], dtype=float)
            curv = np.abs(smp[:, 3])
            rec.update({"length_m": float(r["length"]), "max_curvature": float(curv.max()), "p90_curvature": float(np.percentile(curv, 90)),
                        "lead_in_m": float(r["lead_in_m"]), "lead_out_m": float(r["lead_out_m"]),
                        "start_turn_deg": math.degrees(_wrap(smp[0, 2] - CONFIG["spawn_yaw_rad"])),
                        "final_turn_deg": math.degrees(_wrap(hs - smp[-1, 2])),
                        "turns": [{"where": t.get("where"), "at": t["at"], "angle_deg": _turn_deg(t.get("from"), t.get("to")), "clear": t["clear"]}
                                  for t in r["turns"]]})
        recs.append(rec)
        print(f"{scene['layout']}: ok {rec['ok']} {rec['reason']}", flush=True)
    ok = [x for x in recs if x["ok"]]
    out = {"route_settings": {"lead_in_m": NAV_CFG["lead_in_m"], "lead_out_m": NAV_CFG["lead_out_m"], "cell": NAV_CFG["cell"]},
           "n": len(recs), "n_ok": len(ok), "reasons": {}, "layouts": recs}
    for x in recs:
        out["reasons"][x["reason"]] = out["reasons"].get(x["reason"], 0) + 1
    write_atomic(PLANNER, json.dumps(out, indent=1))
    print(f"wrote {PLANNER}: {len(ok)} of {len(recs)} routes found", flush=True)


# -----------------------------------------------------------------------------------------------
# Stage: timing (MuJoCo)
# -----------------------------------------------------------------------------------------------


def stage_timing(index=None):
    """index None: every timing layout in this process (the old way). index i: only the i-th layout, appended to TIMING_PARTIAL (one process per
    layout: memory grows about 1.3 GB per layout in one process even with the scratch cache cleared, and the 4 GB cap was hit at the 4th layout,
    2026-12-11); then --stage timing_collect writes TIMING from the partial file."""
    import stance_calc as SC
    from src.stance_select import points_at_heading
    from src.approach_angle import choose_approach_angle, choose_place_angle
    from src.world_model import make_sim_world_model
    from src.trajectory_dryrun import dry_run_stance

    G = SC.G
    scenes = chosen_scenes()[: CONFIG["timing_layouts"]]
    rows = []
    for i, scene in enumerate(scenes):
        if index is not None and i != index:
            continue
        name = scene["layout"]
        lj = grid_lj(name)
        opt = scene["best"]
        row = {"layout": name, "heading_deg": float(opt["heading_deg"]), "pedestal": float(opt["pedestal"])}
        try:
            env = SC.build(lj)
            h = math.radians(float(opt["heading_deg"]))
            tup = G.stance_of(env, float(opt["x"]), float(opt["y"]), h, float(opt["pedestal"]))
            t = time.perf_counter()
            r = env.fc.check(tup, points_at_heading(env.pts, h), seed=CONFIG["timing_seed_base"] + i)
            row["full_check_s"] = round(time.perf_counter() - t, 3)
            row["full_check_ok"] = bool(r["ok"])
            row["full_check_reason"] = str(r.get("reason", ""))
            if not r["ok"]:                                  # a failing stance has no angle lists: no dry run (recorded, not an error)
                row["dry_run_skipped"] = "full check failed"
                row["total_s"] = row["full_check_s"]
                raise _SkipDryRun()
            lists = {int(a["task"]): list(a["angles"]) for a in (r.get("task_angle_lists") or []) if a.get("task") is not None}
            k = choose_approach_angle(lists[int(env.pick_i)])
            th = choose_place_angle(lists[int(env.place_i)]) if env.place_i is not None and lists.get(int(env.place_i)) else 0.0
            layout_cfg = G.sw.layout_cfg(tuple(lj["beaker_xy"]), tuple(lj["hotplate_xy"]))
            world = make_sim_world_model(env.fc.model, env.fc.scene_data, layout_cfg)
            t = time.perf_counter()
            dr = dry_run_stance(env.fc.chk, env.fc.model, tup, world, k, th)
            row["dry_run_s"] = round(time.perf_counter() - t, 3)
            row["dry_run_ok"] = bool(dr["ok"])
            row["dry_run_reason"] = str(dr.get("reason", ""))
            row["pick_k"] = int(k)
            row["place_theta_deg"] = float(th)
            row["total_s"] = round(row["full_check_s"] + row["dry_run_s"], 3)
        except _SkipDryRun:
            pass
        except Exception as e:  # recorded, not hidden: the stance is reported with its error
            row["error"] = f"{type(e).__name__}: {e}"
        finally:
            env = None
            _free_memory()
        if index is not None:
            with open(TIMING_PARTIAL, "a") as f:
                f.write(json.dumps(row) + "\n")
            print(f"{name}: {row}", flush=True)
            return
        rows.append(row)
        totals = [x["total_s"] for x in rows if "total_s" in x]
        out = {"rows": rows, "median_total_s": float(np.median(totals)) if totals else None, "max_total_s": float(max(totals)) if totals else None,
               "n": len(rows)}
        write_atomic(TIMING, json.dumps(out, indent=1))
        print(f"{name}: {row}", flush=True)
    print(f"wrote {TIMING}", flush=True)


def stage_timing_collect():
    """TIMING from TIMING_PARTIAL (the one-process-per-layout runs), the last line per layout wins, in the timing order."""
    order = [s["layout"] for s in chosen_scenes()[: CONFIG["timing_layouts"]]]
    by = {}
    for line in TIMING_PARTIAL.read_text().splitlines():
        if line.strip():
            r = json.loads(line)
            by[r["layout"]] = r
    rows = [by[n] for n in order if n in by]
    totals = [x["total_s"] for x in rows if "total_s" in x and "dry_run_s" in x]
    out = {"rows": rows, "median_total_s": float(np.median(totals)) if totals else None, "max_total_s": float(max(totals)) if totals else None,
           "n": len(rows), "note": "median and max over the stances that passed the full check and ran the dry run; failing stances have full_check_s only"}
    write_atomic(TIMING, json.dumps(out, indent=1))
    print(f"wrote {TIMING}: {len(rows)} rows", flush=True)


class _SkipDryRun(Exception):
    """Internal: the full check failed, so the dry run is not timed."""


# -----------------------------------------------------------------------------------------------
# Stage: report (calculation)
# -----------------------------------------------------------------------------------------------


def stage_report():
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    recs = read_jsonl(MEASURE)
    timing = json.loads(TIMING.read_text())
    planner = json.loads(PLANNER.read_text())
    dists = list(CONFIG["distances_m"])
    main_name = CONFIG["variants"][0]["name"]
    pct = CONFIG["pct_low"]

    keys_used = {
        "drive_speed_mps": "STAGING_CFG drive_max_lin_vel", "drive_decel_mps2": "STAGING_CFG drive_lin_decel",
        "nav_desired_linear_vel": NAV_CFG["desired_linear_vel"], "nav_max_linear_decel": NAV_CFG["max_linear_decel"],
        "clear_m": "STAGING_CFG correction_arms_min_base_clearance", "sample_step_m": "NAV_CFG verify_step_m",
    }
    v = CONFIG["drive_speed_mps"]
    a = CONFIG["drive_decel_mps2"]
    d_stop = v * v / (2.0 * a)
    t_totals = [x["total_s"] for x in timing["rows"] if "total_s" in x]
    t_med = float(np.median(t_totals)) if t_totals else None
    t_max = float(max(t_totals)) if t_totals else None
    last_med = v * t_med + d_stop if t_med is not None else None
    last_max = v * t_max + d_stop if t_max is not None else None
    m = CONFIG["last_call_margin"]

    per_dist = {}
    for var in CONFIG["variants"]:
        clus = ("main", "tight", "loose") if var["main"] else ("main",)
        per_dist[var["name"]] = {}
        for cl in clus:
            rows = []
            for j, dd in enumerate(dists):
                vals = [r["distances"][j]["counts"][var["name"]][cl] for r in recs
                        if r["distances"][j]["counts"] is not None]
                none = sum(1 for r in recs if r["distances"][j]["counts"] is None)
                if vals:
                    rows.append({"d_m": dd, "n_layouts": len(vals), "n_beyond_spawn": none, "median": float(np.median(vals)),
                                 f"p{int(pct)}": float(np.percentile(vals, pct)), "worst": int(min(vals))})
                else:
                    rows.append({"d_m": dd, "n_layouts": 0, "n_beyond_spawn": none, "median": None, f"p{int(pct)}": None, "worst": None})
            per_dist[var["name"]][cl] = rows

    per_layout = []
    for r in recs:
        entry = {"layout": r["layout"], "count_at_farthest": r["count_at_farthest"], "count_is_1_from_start": r["count_is_1_from_start"],
                 "n_good": r["n_good"], "path_length_m": r["path_length_m"]}
        for lv in CONFIG["count_levels"]:
            hit = None
            for dd in r["distances"]:
                if dd["counts"] is not None and dd["counts"][main_name]["main"] <= lv:
                    hit = dd["d_m"]
                    break
            entry[f"first_d_le_{lv}_m"] = hit
        per_layout.append(entry)

    ok_planner = [x for x in planner["layouts"] if x["ok"]]
    summary = {
        "config_keys_used": keys_used,
        "drive_speed_mps": v, "drive_decel_mps2": a, "stop_distance_m": d_stop,
        "check_time_median_s": t_med, "check_time_max_s": t_max,
        "last_call_median_check_m": last_med, "last_call_median_check_x_margin_m": last_med * m if last_med is not None else None,
        "last_call_max_check_m": last_max, "last_call_max_check_x_margin_m": last_max * m if last_max is not None else None,
        "per_distance": per_dist, "per_layout": per_layout,
        "n_layouts_measured": len(recs), "n_layouts_with_count_1_at_farthest": sum(1 for r in recs if r["count_is_1_from_start"]),
        "planner": {"n": planner["n"], "n_ok": planner["n_ok"], "reasons": planner["reasons"],
                    "median_length_m": float(np.median([x["length_m"] for x in ok_planner])) if ok_planner else None},
        "timing_n": timing["n"], "timing_errors": [x for x in timing["rows"] if "error" in x],
    }
    write_atomic(SUMMARY, json.dumps(summary, indent=1))

    fig, ax = plt.subplots(figsize=CONFIG["chart_size"])
    for r in recs:
        xs = [dd["d_m"] for dd in r["distances"] if dd["counts"] is not None]
        ys = [dd["counts"][main_name]["main"] for dd in r["distances"] if dd["counts"] is not None]
        ax.plot(xs, ys, color="0.8", lw=0.8, zorder=1)
    rows = per_dist[main_name]["main"]
    xs = [x["d_m"] for x in rows if x["median"] is not None]
    ax.plot(xs, [x["median"] for x in rows if x["median"] is not None], color="C0", lw=2.2, marker="o", label="median", zorder=3)
    ax.plot(xs, [x[f"p{int(pct)}"] for x in rows if x[f"p{int(pct)}"] is not None], color="C1", lw=1.8, ls="--", marker="s",
            label=f"{int(pct)}th percentile", zorder=3)
    ax.plot(xs, [x["worst"] for x in rows if x["worst"] is not None], color="C3", lw=1.8, ls=":", marker="^", label="worst (min)", zorder=3)
    if last_med is not None:
        ax.axvline(last_med, color="k", ls="-", lw=1.2, label=f"last call, median check ({last_med:.1f} m)")
        ax.axvline(last_med * m, color="k", ls="--", lw=1.2, label=f"last call x{m:g} ({last_med * m:.1f} m)")
    ax.set_xlabel("distance from the stance along the approach (m; far on the left, stance on the right)")
    ax.set_ylabel("distinct good stances reachable (main clustering)")
    mv = CONFIG["variants"][0]
    ax.set_title(f"Open stance options vs distance (main variant: R {mv['radius_m']:g} m, final turn {mv['theta_final_deg']:g} deg)")
    ax.invert_xaxis()
    ax.set_xlim(left=max(max(dists), last_med * m if last_med is not None else 0.0) * 1.05, right=0.0)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    tmp = CHART.with_name(CHART.stem + ".tmp.png")
    fig.savefig(tmp, dpi=CONFIG["chart_dpi"])
    plt.close(fig)
    os.replace(tmp, CHART)
    print(f"wrote {SUMMARY} and {CHART}", flush=True)
    print("config keys used:", json.dumps(keys_used), flush=True)


# -----------------------------------------------------------------------------------------------
# Self test (no MuJoCo)
# -----------------------------------------------------------------------------------------------


def selftest():
    results = []

    def check(name, ok, detail=""):
        results.append(bool(ok))
        print(("PASS" if ok else "FAIL"), name, detail, flush=True)

    rng = np.random.default_rng(7)
    R = 0.9
    # Dubins: every word that validates reaches its goal; some word always exists; LSL straight case has length = distance.
    word_hits = {}
    all_have = True
    max_err = 0.0
    for _ in range(300):
        start = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi))
        goal = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi))
        cands = dubins(start, goal, R)
        if not cands:
            all_have = False
        for c in cands:
            word_hits[c["word"]] = word_hits.get(c["word"], 0) + 1
            poses = _sample(start, c["segments"], R, 0.025)
            e = math.hypot(poses[-1, 0] - goal[0], poses[-1, 1] - goal[1])
            e2 = abs(_wrap(poses[-1, 2] - goal[2]))
            max_err = max(max_err, e, e2)
            if not (np.isfinite(poses).all()):
                all_have = False
    check("dubins: a valid word exists for random pairs", all_have)
    check("dubins: validated words reach the goal within 1e-6", max_err <= 1e-6, f"max error {max_err:.2e}")
    check("dubins: all six words validate at least once", len(word_hits) == 6, str(sorted(word_hits)))
    c = dubins((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), R)
    best = min(c, key=lambda z: z["length"]) if c else None
    check("dubins: straight ahead has length = distance", best is not None and abs(best["length"] - 2.0) < 1e-9 and best["turn"] < 1e-9,
          f"length {best['length'] if best else None}")
    rev = dubins((0.0, 0.0, 0.0), (0.2, 0.0, math.pi), R)
    shortest = min(rev, key=lambda z: z["length"]) if rev else None
    check("dubins: 180 deg reversal turns by pi and is not straight",
          shortest is not None and shortest["turn"] >= math.pi - 1e-9 and shortest["length"] > 0.2 + 1e-6,
          f"turn {shortest['turn'] if shortest else None}, length {shortest['length'] if shortest else None}")
    samp = _sample((0.0, 0.0, 0.0), shortest["segments"], R, 0.025)
    dh = np.abs(np.diff(np.unwrap(samp[:, 2])))
    ds = np.hypot(np.diff(samp[:, 0]), np.diff(samp[:, 1]))
    kappa = float(np.max(dh[ds > 1e-9] / ds[ds > 1e-9]))
    check("dubins: curvature never exceeds 1/R", kappa <= (1.0 / R) * (1.0 + 1e-3), f"max curvature {kappa:.4f} vs {1.0 / R:.4f}")
    # Polygon distance (numpy).
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=float)
    far = sq + np.array([2.0, 0.0])
    d1 = poly_distances(sq[None], far)[0]
    check("polygon: unit squares 1 m apart -> 1.0", abs(d1 - 1.0) < 1e-12, f"{d1}")
    over = sq + np.array([0.5, 0.5])
    d2 = poly_distances(sq[None], over)[0]
    check("polygon: overlapping squares -> <= 0", d2 <= 0.0, f"{d2}")
    cross_h = np.array([[-2, -0.1], [2, -0.1], [2, 0.1], [-2, 0.1]], dtype=float)
    cross_v = np.array([[-0.1, -2], [0.1, -2], [0.1, 2], [-0.1, 2]], dtype=float)
    d3 = poly_distances(cross_h[None], cross_v)[0]
    check("polygon: crossing rectangles (no vertex inside) -> 0", d3 <= 0.0, f"{d3}")
    d4 = poly_distances(sq[None] + np.array([0.0, 0.0]), sq + np.array([0.0, 1.0]))[0]
    check("polygon: touching squares -> 0", d4 <= 0.0, f"{d4}")
    # Clustering (inclusive boundary, greedy leader).
    a = (0.0, 0.0, 0.0)
    check("cluster: 3 cm / 5 deg apart -> one cluster at (0.05, 10)", cluster_count([a, (0.03, 0.0, 5.0)], 0.05, 10.0) == 1)
    check("cluster: boundary inclusive at (0.03, 5)", cluster_count([a, (0.03, 0.0, 5.0)], 0.03, 5.0) == 1)
    check("cluster: 3.1 cm at (0.03, 5) -> two clusters", cluster_count([a, (0.031, 0.0, 0.0)], 0.03, 5.0) == 2)
    check("cluster: chain 4 cm, 8 cm -> two clusters (leader rule)", cluster_count([a, (0.04, 0.0, 0.0), (0.08, 0.0, 0.0)], 0.05, 10.0) == 2)
    check("cluster: 12 deg apart -> two at main, one at loose", cluster_count([a, (0.0, 0.0, 12.0)], 0.05, 10.0) == 2
          and cluster_count([a, (0.0, 0.0, 12.0)], 0.10, 15.0) == 1)
    # Normal approach path: distance limits, continuity at the turn points.
    S = (0.5, 1.0)
    hs = -math.pi / 2
    P0 = (0.7, 3.4)
    back = 0.2063
    L = normal_length(S, hs, P0, back)
    check("normal: d = 0 is the stance", normal_pose(S, hs, 0.0, P0, back) == (S[0], S[1], hs))
    check("normal: d > L gives no pose (beyond spawn)", normal_pose(S, hs, L + 0.01, P0, back) is None)
    pL = normal_pose(S, hs, L, P0, back)
    check("normal: d = L is the spawn position", pL is not None and math.hypot(pL[0] - P0[0], pL[1] - P0[1]) < 1e-9)
    pa = normal_pose(S, hs, back, P0, back)
    pb = normal_pose(S, hs, back + 1e-6, P0, back)
    check("normal: continuous at the approach spot", math.hypot(pa[0] - pb[0], pa[1] - pb[1]) < 1e-5)
    # Reachability sanity on an empty floor: a stance 1 m ahead on the same heading is reachable from a pose on its approach.
    geo = {"poly": ccw(np.array([[0.3, 0.3], [-0.3, 0.3], [-0.3, -0.3], [0.3, -0.3]])), "r_max": 0.43, "front_y": 0.8, "obs": [],
           "clear_m": 0.05, "step_m": 0.025, "back_m": back, "arrival_step_deg": 5.0, "max_total_turn_deg": 90.0}
    geo["r_max"] = float(np.linalg.norm(geo["poly"], axis=1).max())
    goal = goal_info(0.0, 1.0, -math.pi / 2, geo)
    p = (0.0, 2.0, -math.pi / 2)
    variant = CONFIG["variants"][0]
    check("reach: straight approach on open floor is reachable", reachable(p, goal, variant, geo))
    # Front edge rule: an obstacle-free floor, a bench front edge at y = 0.8 blocks a path that crosses it.
    geo_bench = dict(geo, front_y=0.8)
    p_side = (-1.5, 0.5, 0.0)
    check("reach: path that would cross the bench front line is refused", not reachable(p_side, goal, variant, geo_bench))
    # Clearance: a square obstacle 0.2 m beside a pose blocks it; 0.6 m away does not.
    near_obs = ccw(np.array([[0.33, -0.5], [0.73, -0.5], [0.73, 0.5], [0.33, 0.5]], dtype=float))   # gap 0.03 m (footprint half-width 0.3 m)
    geo_obs = dict(geo, obs=[{"id": "box", "poly": near_obs, "bbox": (0.33, 0.73, -0.5, 0.5)}])
    check("clearance: an obstacle 0.03 m from the footprint blocks the creep", not path_ok(np.array([[0.0, 0.0, 0.0]]), geo_obs, None))
    far_obs = ccw(np.array([[0.9, -0.5], [1.3, -0.5], [1.3, 0.5], [0.9, 0.5]], dtype=float))
    geo_far = dict(geo, obs=[{"id": "box", "poly": far_obs, "bbox": (0.9, 1.3, -0.5, 0.5)}])
    check("clearance: an obstacle 0.6 m away does not block", path_ok(np.array([[0.0, 0.0, 0.0]]), geo_far, None))

    # Height band (as NavGrid.blocks_floor): overhead fixtures above h_top do not count for clearance.
    sq_at = lambda x0: [[x0, -0.1], [x0 + 0.2, -0.1], [x0 + 0.2, 0.1], [x0, 0.1]]   # noqa: E731
    obs_list = [
        {"id": "low_box", "outline": sq_at(0.5), "height_range": (0.0, 0.5)},
        {"id": "overhead_sink", "outline": sq_at(0.5), "height_range": (1.6, 1.9)},
        {"id": "bench_top", "outline": sq_at(0.5), "height_range": (0.84, 0.96)},
        {"id": "sub_cm", "outline": sq_at(0.5), "height_range": (0.0, 0.005)},
    ]
    kept = [o["id"] for o in clearance_obstacles(obs_list, 1.4, "bench_top", 0.01)]
    check("height band: only the low box counts (overhead, bench top and sub-1 cm excluded)", kept == ["low_box"], str(kept))
    check("height band: an entry whose top is inside the band blocks", blocks_robot_band((0.5, 1.5), 1.4, 0.01)
          and not blocks_robot_band((1.5, 2.0), 1.4, 0.01))

    n_fail = results.count(False)
    print(f"{len(results) - n_fail} of {len(results)} checks passed", flush=True)
    return 0 if n_fail == 0 else 1


def main():
    ap = argparse.ArgumentParser(description="Commit-rule measurement (see the module docstring).")
    ap.add_argument("--stage", choices=["geometry", "measure", "planner", "timing", "timing_collect", "report"])
    ap.add_argument("--index", type=int, default=None, help="timing only: run just this timing layout (0-based) in this process")
    ap.add_argument("--selftest", action="store_true", help="unit checks without MuJoCo")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    if not args.stage:
        ap.error("give --stage or --selftest")
    OUTDIR.mkdir(parents=True, exist_ok=True)
    if args.stage == "timing":
        stage_timing(args.index)
    else:
        {"geometry": stage_geometry, "measure": stage_measure, "planner": stage_planner, "timing_collect": stage_timing_collect, "report": stage_report}[args.stage]()


if __name__ == "__main__":
    main()
