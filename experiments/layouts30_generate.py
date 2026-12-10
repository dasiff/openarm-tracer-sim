"""The 30-layout generator (task brief section 2, 2026-12-03): draws the beaker and hotplate positions from a fixed seed and saves them, with every computed limit,
to one layout file. The same file is reused for every later comparison.

    source .venv/bin/activate
    python experiments/layouts30_generate.py [--out data/layouts30/layouts30_seed<seed>.json] [--quick]

Fixed for every layout: the default bench, the left arm, the hotplate square to the bench edge, beaker mass 0.200 kg, the robot start spot as in TASK_CFG, the default config.
Varied: the beaker position and the hotplate position (x and y each). The rules (LAYOUT30_CFG in src/task_config.py):
  a. edge margin: each object's centre is at least its own radius (beaker) or half-width (hotplate) plus the margin from every bench edge
  b. spacing floor: the edge-to-edge gap between beaker and hotplate is at least the floor
  c. depth band (reach model only): for each depth from the bench's front edge, the best A8 reach score over the base spots, headings and pedestal heights the sampler
     may use; the band is the depths scoring at least the band fraction of the peak; each object's centre must lie in its band
  d. physically reachable pair: one base spot, heading and pedestal reaches a grasp-band point of EACH object in the reach maps (voxel maps, not the score)
  e. the gap range [floor, G_max] split into equal ranges; the same number of layouts is drawn in each (the gap is drawn first)
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src import bench_stance as bs  # noqa: E402
from src.stance_finder import robot_geometry  # noqa: E402
from src.stance_sampling import a8_scores  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.edge_sampling import _edge_test  # noqa: E402  (the sampler's own edge test)
from src.nav_footprint import obstacles_from_model  # noqa: E402
from src.task_config import BEAKER_CFG, LAYOUT30_CFG  # noqa: E402
from src.usable_edges import base_length, furniture_tops, usable_segments  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

ARM = "left"


class Geometry:
    """The bench, the hotplate and the beaker, read from the compiled default scene (no simulation is run)."""

    def __init__(self):
        sim = load_task(cameras=False)
        m, d = sim.model, sim.data
        self.model = m
        self.robot = robot_geometry(m)
        g = m.geom("bench_top").id
        self.bench_cx, self.bench_cy = float(d.geom_xpos[g][0]), float(d.geom_xpos[g][1])
        self.bench_half_x, self.bench_half_y = float(m.geom_size[g][0]), float(m.geom_size[g][1])
        self.bench_top_z = float(d.geom_xpos[g][2] + m.geom_size[g][2])
        self.front_y = self.bench_cy + self.bench_half_y              # the robot's side (the +y edge, the robot faces -y)
        self.depth_m = 2 * self.bench_half_y
        hp = m.geom("task_hotplate_top_plate").id
        self.hotplate_top_z = float(d.geom_xpos[hp][2] + m.geom_size[hp][2])
        self.hotplate_half = float(m.geom_size[m.geom("task_hotplate_base").id][0])
        self.beaker_radius = 0.5 * BEAKER_CFG["outer_diameter"]
        self.beaker_height = BEAKER_CFG["height"]
        # the usable edges (src/usable_edges.py, as src/stance_select.py computes them): the floor strips the stance sampler draws base spots from
        obstacles = obstacles_from_model(m, d)
        self.usable = usable_segments(furniture_tops(obstacles), obstacles, base_length(m, d))
        # the furniture id is the geom name (src/nav_footprint.py); the bench's top geom is "bench_top" (as src/stance_select.py uses)
        self.usable_bench = [s for s in self.usable if s["furniture"] == "bench_top"]
        if not self.usable_bench:
            raise RuntimeError(f"the bench has no usable edge; furniture ids seen: {sorted({s['furniture'] for s in self.usable})}")


def allowed_base(geo, xs, ys):
    """(N,) bool: the base spots the stance sampler draws from: the floor in front of a usable bench edge, at least the sampler's margin out from its line and within
    the edge part (the sampler's own test, src/edge_sampling._edge_test). Under the brief's depth rule these are the only base spots."""
    keep = np.zeros(len(xs), bool)
    for seg in geo.usable_bench:
        ok, _ = _edge_test(seg, xs, ys, LAYOUT30_CFG["sampler_margin_m"])
        keep |= ok
    return keep


def depth_from_usable(geo, x, y):
    """Distance from a point to the nearest usable bench edge (metres); the depth the band is measured with."""
    best = np.inf
    for seg in geo.usable_bench:
        p0, p1 = np.asarray(seg["p0"], float), np.asarray(seg["p1"], float)
        d = p1 - p0
        L2 = float(d @ d)
        tt = float(np.clip(((x - p0[0]) * d[0] + (y - p0[1]) * d[1]) / L2, 0.0, 1.0))
        q = p0 + tt * d
        best = min(best, math.hypot(x - q[0], y - q[1]))
    return best


def band_heights():
    """The grasp-band heights as fractions of the beaker height above its support (the same band as the grasp check, 5 % steps)."""
    lo, hi = BEAKER_CFG["grasp_band"]
    return np.linspace(lo, hi, LAYOUT30_CFG["band_points"])


_ANY_BIN = {}


def any_bin_map(maps):
    """One voxel grid that is True where some bin's map is True (the reach test asks "some bin", so the bins can be merged once). All bins share one grid (checked)."""
    key = id(maps)
    if key not in _ANY_BIN:
        rms = [rm for (side, _), rm in maps.items() if side == ARM]
        if not rms:
            raise RuntimeError(f"no reach maps for the arm {ARM}")
        cube = rms[0].cube
        if any(abs(rm.cube - cube) > 1e-12 for rm in rms):
            raise RuntimeError("the reach maps have different cube sizes; the merged test would be wrong")
        lo = np.min([rm.origin for rm in rms], axis=0)
        hi = np.max([rm.origin + np.asarray(rm.cubes.shape) * cube for rm in rms], axis=0)
        shape = np.round((hi - lo) / cube).astype(int)
        anyb = np.zeros(tuple(shape), bool)
        for rm in rms:
            off = (rm.origin - lo) / cube
            k = np.round(off).astype(int)
            if np.max(np.abs(off - k)) > 1e-6:                       # the bins must sit on one lattice, or the shift is not exact
                raise RuntimeError("a reach map is off the common cube lattice; the merged test would be wrong")
            sl = tuple(slice(int(k[a]), int(k[a]) + rm.cubes.shape[a]) for a in range(3))
            anyb[sl] |= rm.cubes
        _ANY_BIN[key] = (lo, cube, anyb)
    return _ANY_BIN[key]


def voxel_reached(maps, geo, xs, ys, qs, heading, P):
    """(N,) bool: the point P = (x, y, z) world is in some bin's reach map from each base spot (xs, ys), heading and pedestal command. Same frame as the reach check in
    experiments/c1_validate_stance.py (base frame, shoulder offset, torso height from pedestal command)."""
    r = geo.robot
    c, s = np.cos(heading), np.sin(heading)
    dx, dy = P[0] - xs, P[1] - ys
    bx, by = c * dx + s * dy, -s * dx + c * dy
    sx, sy, sz = r["shoulder"][ARM]
    zs = r["base_z"] + r["torso_z0"] + r["lift_factor"] * qs + sz
    pts = np.stack([bx - sx, by - sy, P[2] - zs], axis=-1)
    origin, cube, cubes = any_bin_map(maps)
    shape = np.asarray(cubes.shape)
    i = np.floor((pts - origin) / cube).astype(int)
    inside = ((i >= 0) & (i < shape)).all(axis=-1)
    ic = np.clip(i, 0, shape - 1)
    return inside & cubes[ic[:, 0], ic[:, 1], ic[:, 2]]


def base_grid(cx, cy, half, step):
    g = np.arange(-half, half + 0.5 * step, step)
    gx, gy = np.meshgrid(cx + g, cy + g)
    return gx.ravel(), gy.ravel()


def pedestals():
    lo, hi = LAYOUT30_CFG["pedestal_range"]
    return np.linspace(lo, hi, LAYOUT30_CFG["pedestal_n"])


def object_points(geo, kind, x, y):
    """The grasp-band points of an object: the beaker's grasp heights on the bench (beaker) or its set-down heights on the hotplate top (hotplate)."""
    base = geo.bench_top_z if kind == "beaker" else geo.hotplate_top_z
    return [(x, y, base + f * geo.beaker_height) for f in band_heights()]


def mean_point(geo, kind, x, y):
    base = geo.bench_top_z if kind == "beaker" else geo.hotplate_top_z
    return (x, y, base + float(np.mean(band_heights())) * geo.beaker_height)


def depth_band(geo, kind, mode, quick=False):
    """Rule c: the best A8 score at each depth from the front edge (1 cm steps), the peak, and the band mask.

    mode "usable_strip" (David 2026-12-03, the default): the base spots the stance sampler draws from (allowed_base), depth measured from the nearest usable edge.
    mode "any_floor" (sensitivity only): every floor spot around the object, under the bench included.
    The object sits on the bench's centre line (x = bench centre): the depth band does not depend on x."""
    step_depth = LAYOUT30_CFG["depth_step_m"]
    depths = np.arange(0, geo.depth_m + 1e-9, step_depth)
    cfg = LAYOUT30_CFG
    base_step = cfg["base_grid_m_quick"] if quick else cfg["base_grid_m"]
    half = cfg["depth_window_m"]
    qs_one = pedestals()
    best = np.zeros(len(depths))
    x_obj = geo.bench_cx
    for k, dep in enumerate(depths):
        y_obj = geo.front_y - dep
        xs, ys = base_grid(x_obj, y_obj, half, base_step)
        if mode == "usable_strip":
            keep = allowed_base(geo, xs, ys)
            xs, ys = xs[keep], ys[keep]
        if len(xs) == 0:
            continue
        X = np.repeat(xs, len(qs_one))
        Y = np.repeat(ys, len(qs_one))
        Q = np.tile(qs_one, len(xs))
        H = np.arctan2(y_obj - Y, x_obj - X)
        zc = mean_point(geo, kind, x_obj, y_obj)[2]
        sc = a8_scores(X, Y, Q, H, [(x_obj, y_obj, zc)], geo.robot, ARM)
        best[k] = float(np.max(sc))
    peak = float(best.max())
    band = best >= LAYOUT30_CFG["band_fraction"] * peak
    return {"depths_m": depths, "best": best, "peak": peak, "band": band, "mode": mode}


def in_band(band_info, x_obj, y_obj, geo):
    dep = depth_from_usable(geo, x_obj, y_obj)
    k = int(round(dep / LAYOUT30_CFG["depth_step_m"]))
    return 0 <= k < len(band_info["band"]) and bool(band_info["band"][k])


def rule_a_limits(geo, kind):
    m = LAYOUT30_CFG["edge_margin_m"]
    r = geo.beaker_radius if kind == "beaker" else geo.hotplate_half
    return (geo.bench_half_x - r - m, geo.bench_half_y - r - m)


def edge_gap(bx, by, hx, hy, geo):
    """Edge-to-edge gap: the beaker's circle to the hotplate's square (axis aligned)."""
    dx = max(abs(bx - hx) - geo.hotplate_half, 0.0)
    dy = max(abs(by - hy) - geo.hotplate_half, 0.0)
    return math.hypot(dx, dy) - geo.beaker_radius


def pair_reachable(geo, maps, bx, by, hx, hy, quick=False):
    """Rule d: one base spot, heading and pedestal that reaches a grasp-band point of the beaker AND one of the hotplate in the voxel maps. Heading = the sampler's rule
    (the direction from the base to the centre of the two objects). Returns (passes, number of stances that pass)."""
    cfg = LAYOUT30_CFG
    cx, cy = 0.5 * (bx + hx), 0.5 * (by + hy)
    step = cfg["base_grid_m_quick"] if quick else cfg["base_grid_m"]
    xs, ys = base_grid(cx, cy, cfg["pair_window_m"], step)
    if cfg["band_region"] == "usable_strip":
        keep = allowed_base(geo, xs, ys)
        xs, ys = xs[keep], ys[keep]
    qs_one = pedestals()
    X = np.repeat(xs, len(qs_one))
    Y = np.repeat(ys, len(qs_one))
    Q = np.tile(qs_one, len(xs))
    H = np.arctan2(cy - Y, cx - X)
    rb = np.zeros(len(X), bool)
    for P in object_points(geo, "beaker", bx, by):
        rb |= voxel_reached(maps, geo, X, Y, Q, H, P)
    rh = np.zeros(len(X), bool)
    for P in object_points(geo, "hotplate", hx, hy):
        rh |= voxel_reached(maps, geo, X, Y, Q, H, P)
    both = rb & rh
    return bool(both.any()), int(both.sum())


def g_max(geo, maps, quick=False, log=print):
    """Rule e's limit: the largest edge-to-edge gap at which rule d passes for some placement on the bench. The placement matters (the usable-strip base spots
    are fixed by the bench), so the scan puts the beaker on a grid (LAYOUT30_CFG gmax_grid_m) inside its rule-a limits and tries every direction
    (direction_step_deg) of the hotplate with distances (distance_step_m) from the largest down; a gap no larger than the best so far is not tested."""
    cfg = LAYOUT30_CFG
    ax, ay = rule_a_limits(geo, "beaker")
    hax, hay = rule_a_limits(geo, "hotplate")
    step = cfg["gmax_grid_m_quick"] if quick else cfg["gmax_grid_m"]
    grid_x = np.linspace(-ax, ax, int(round(2 * ax / step)) + 1)
    grid_y = np.linspace(-ay, ay, int(round(2 * ay / step)) + 1)
    dists = np.arange(cfg["distance_step_m"], cfg["distance_max_m"] + 1e-9, cfg["distance_step_m"])[::-1]
    best = (-np.inf, None, None)
    for bx in grid_x:
        log(f"  G_max scan: beaker x {bx:+.2f} m, best so far {best[0]:.3f} m")
        for by in grid_y:
            if abs(bx) > ax or abs(by) > ay:
                continue
            for phi in np.arange(0.0, 360.0, cfg["direction_step_deg"]):
                u = (math.cos(math.radians(phi)), math.sin(math.radians(phi)))
                for D in dists:
                    hx, hy = bx + D * u[0], by + D * u[1]
                    if abs(hx) > hax or abs(hy) > hay:
                        continue
                    gap = edge_gap(bx, by, hx, hy, geo)
                    if gap <= best[0]:
                        break                                              # the rest of this direction is smaller
                    if gap < cfg["gap_floor_m"]:
                        continue
                    ok, _ = pair_reachable(geo, maps, bx, by, hx, hy, quick)
                    if ok:
                        best = (gap, (float(bx), float(by)), (float(hx), float(hy)))
                        break
    return {"G_max_m": float(best[0]), "beaker_xy_m": best[1], "hotplate_xy_m": best[2], "gmax_grid_m": step,
            "direction_step_deg": cfg["direction_step_deg"], "distance_step_m": cfg["distance_step_m"]}


def draw_layouts(geo, maps, bands, gmax, quick=False, log=print):
    cfg = LAYOUT30_CFG
    rng = np.random.default_rng(cfg["seed"])
    floor, n_ranges, per = cfg["gap_floor_m"], cfg["n_ranges"], cfg["per_range"]
    width = (gmax - floor) / n_ranges
    rejected = {"a": 0, "b": 0, "c": 0, "d": 0}
    layouts = []
    draws = 0
    for k in range(n_ranges):
        lo, hi = floor + k * width, floor + (k + 1) * width
        for j in range(per):
            tries = 0
            while True:
                tries += 1
                draws += 1
                if tries > cfg["max_tries_per_layout"]:
                    raise RuntimeError(f"range {k} layout {j}: no layout after {tries} draws")
                gap = float(rng.uniform(lo, hi))                                    # the gap first
                ax, ay = rule_a_limits(geo, "beaker")
                # positions along the bench and in the depth band (the band's own y span, then the exact band test)
                yb_lo, yb_hi = band_span(bands["beaker"], geo, ay)
                bx = float(rng.uniform(-ax, ax))
                by = float(rng.uniform(yb_lo, yb_hi))
                phi = float(rng.uniform(0.0, 2 * math.pi))
                D = distance_for_gap(geo, bx, by, phi, gap)
                if D is None:
                    rejected["b"] += 1
                    continue
                hx, hy = bx + D * math.cos(phi), by + D * math.sin(phi)
                hax, hay = rule_a_limits(geo, "hotplate")
                if not (abs(bx) <= ax and abs(by) <= ay and abs(hx) <= hax and abs(hy) <= hay):
                    rejected["a"] += 1
                    continue
                g = edge_gap(bx, by, hx, hy, geo)
                if g < floor - 1e-12:
                    rejected["b"] += 1
                    continue
                if not (in_band(bands["beaker"], bx, by, geo) and in_band(bands["hotplate"], hx, hy, geo)):
                    rejected["c"] += 1
                    continue
                ok, n_pass = pair_reachable(geo, maps, bx, by, hx, hy, quick)
                if not ok:
                    rejected["d"] += 1
                    continue
                layouts.append({"range": k, "index_in_range": j, "gap_drawn_m": gap, "beaker_xy": [bx, by], "hotplate_xy": [hx, hy],
                                "edge_gap_m": g, "tries": tries, "reach_stances_passing": n_pass})
                log(f"layout {len(layouts)} range {k} gap {gap:.3f} beaker ({bx:.3f}, {by:.3f}) hotplate ({hx:.3f}, {hy:.3f}) tries {tries}")
                break
    return layouts, rejected, draws


def band_span(band_info, geo, ylim):
    """The y range (world) of the band inside the rule-a limit, as (lo, hi)."""
    depths = band_info["depths_m"][band_info["band"]]
    if len(depths) == 0:
        raise RuntimeError("empty depth band")
    y_hi = geo.front_y - depths.min()
    y_lo = geo.front_y - depths.max()
    return max(y_lo, -ylim), min(y_hi, ylim)


def distance_for_gap(geo, bx, by, phi, gap):
    """The distance D along direction phi at which the hotplate's edge gap to the beaker first reaches `gap` (None if it never does on the grid)."""
    Ds = np.arange(0.0, 1.5 + 1e-9, 0.0005)
    hx, hy = bx + Ds * math.cos(phi), by + Ds * math.sin(phi)
    dx = np.maximum(np.abs(bx - hx) - geo.hotplate_half, 0.0)
    dy = np.maximum(np.abs(by - hy) - geo.hotplate_half, 0.0)
    g = np.hypot(dx, dy) - geo.beaker_radius
    idx = np.flatnonzero(g >= gap)
    return None if len(idx) == 0 else float(Ds[idx[0]])


def summary_stats(layouts):
    bx = np.array([l["beaker_xy"][0] for l in layouts]); by = np.array([l["beaker_xy"][1] for l in layouts])
    hx = np.array([l["hotplate_xy"][0] for l in layouts]); hy = np.array([l["hotplate_xy"][1] for l in layouts])
    gaps = np.array([l["edge_gap_m"] for l in layouts])
    return {"beaker_x_m": [float(bx.min()), float(bx.max())], "beaker_y_m": [float(by.min()), float(by.max())],
            "hotplate_x_m": [float(hx.min()), float(hx.max())], "hotplate_y_m": [float(hy.min()), float(hy.max())],
            "gap_m": [float(gaps.min()), float(gaps.max())]}


def generate(quick=False, out=None, log=print):
    t0 = time.time()
    geo = Geometry()
    maps = bs.load_maps(LAYOUT30_CFG["maps_dir"], sides=(ARM,))
    log(f"geometry: bench top z {geo.bench_top_z:.3f}, front edge y {geo.front_y:.3f}, depth {geo.depth_m:.3f} m, hotplate half {geo.hotplate_half:.3f}, "
        f"hotplate top z {geo.hotplate_top_z:.3f}, beaker radius {geo.beaker_radius:.3f}, maps {len(maps)} bins")
    bands = {}
    for kind in ("beaker", "hotplate"):
        bands[kind] = depth_band(geo, kind, LAYOUT30_CFG["band_region"], quick)
        log(f"{kind}: peak score {bands[kind]['peak']:.4f}; band cells {int(bands[kind]['band'].sum())} of {len(bands[kind]['band'])}")
    sensitivity = depth_band(geo, "beaker", "any_floor", quick)           # not used by the layouts: the brief's first reading, for the report
    gm = g_max(geo, maps, quick, log)
    log(f"G_max {gm['G_max_m']:.3f} m, beaker {gm['beaker_xy_m']}, hotplate {gm['hotplate_xy_m']} ({time.time() - t0:.0f} s)")
    layouts, rejected, draws = draw_layouts(geo, maps, bands, gm["G_max_m"], quick, log)
    doc = {
        "seed": LAYOUT30_CFG["seed"], "quick": quick, "config": {k: (list(v) if isinstance(v, tuple) else v) for k, v in LAYOUT30_CFG.items()},
        "fixed": {"bench": "default (models/scenes/chemistry_lab_beaker_hotplate.xml)", "arm": ARM, "hotplate_orientation": "square to the bench edge",
                  "beaker_mass_kg": 0.200, "robot_start": "TASK_CFG spawn (as today)", "config": "defaults", "safety_filter": True},
        "geometry": {"bench_top_z_m": geo.bench_top_z, "front_edge_y_m": geo.front_y, "bench_depth_m": geo.depth_m, "hotplate_half_m": geo.hotplate_half,
                     "hotplate_top_z_m": geo.hotplate_top_z, "beaker_radius_m": geo.beaker_radius, "beaker_height_m": geo.beaker_height},
        "depth_band": {kind: {"peak_score": bands[kind]["peak"], "band_cm": depth_band_cm(bands[kind], geo), "band_fraction": LAYOUT30_CFG["band_fraction"]} for kind in bands},
        "depth_band_any_floor_sensitivity_beaker": {"peak_score": sensitivity["peak"], "band_cm": depth_band_cm(sensitivity, geo)},
        "usable_edges_bench": [{"edge": s["edge"], "side": s["side"], "p0": [float(v) for v in s["p0"]], "p1": [float(v) for v in s["p1"]], "n": [float(v) for v in s["n"]],
                                "length_m": float(s["length"])} for s in geo.usable_bench],
        "G_max": gm, "rejected_draws": rejected, "total_draws": draws, "layouts": layouts, "summary": summary_stats(layouts),
        "generated_seconds": round(time.time() - t0, 1),
    }
    if out:
        out = Path(out)
        out.parent.mkdir(parents=True, exist_ok=True)
        tmp = out.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(doc, indent=1))
        os.replace(tmp, out)
    return doc


def depth_band_cm(info, geo):
    depths = info["depths_m"][info["band"]] * 100
    return [round(float(depths.min()), 1), round(float(depths.max()), 1)] if len(depths) else None


def check_layout(geo, maps, bands, lay):
    """Re-checks rules a to d for one saved layout. Returns the list of failed rules (empty = passes)."""
    bx, by = lay["beaker_xy"]
    hx, hy = lay["hotplate_xy"]
    fails = []
    ax, ay = rule_a_limits(geo, "beaker")
    hax, hay = rule_a_limits(geo, "hotplate")
    if not (abs(bx) <= ax and abs(by) <= ay and abs(hx) <= hax and abs(hy) <= hay):
        fails.append("a")
    if edge_gap(bx, by, hx, hy, geo) < LAYOUT30_CFG["gap_floor_m"] - 1e-12:
        fails.append("b")
    if not (in_band(bands["beaker"], bx, by, geo) and in_band(bands["hotplate"], hx, hy, geo)):
        fails.append("c")
    if not pair_reachable(geo, maps, bx, by, hx, hy)[0]:
        fails.append("d")
    return fails


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(PROJECT_ROOT / "data" / "layouts30" / f"layouts30_seed{LAYOUT30_CFG['seed']}.json"))
    ap.add_argument("--quick", action="store_true", help="coarser base grid (tests only; not the layout file used by the batch)")
    args = ap.parse_args()
    doc = generate(quick=args.quick, out=args.out, log=lambda *a: print(*a, flush=True))
    print(f"wrote {args.out}: {len(doc['layouts'])} layouts, G_max {doc['G_max']['G_max_m']:.3f} m, rejected {doc['rejected_draws']}, draws {doc['total_draws']}", flush=True)


if __name__ == "__main__":
    main()
