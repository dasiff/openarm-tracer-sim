"""Bench stance selection by the inverse-reach region: the planner's run logic (David 2026-10-23, step 3 part C3, decisions-log M170 to M175; replaces the measured bench rectangle).

    ctx = make_context(model, data, maps)                                       # once per scene: robot, camera silhouettes, furniture masks (src/bench_stance.py)
    sel = apply_stance_selection(tagged_plan, task_cfg, cfg=BENCH_STANCE_CFG, say=print)
    sel["ok"], sel["stop"]   # a stop message when the plan cannot be given a stance
    sel["task_cfg"]          # task_cfg with staging_xy, staging_yaw and pedestal_q set to the first run's stance (the staging goes there as today)
    sel["plan"]              # the tagged plan with "end_at_zombie" set on the picks that are followed by a navigation step that moves (M074)
    sel["report"]            # the runs, their stances, the null navigation steps, the full checks and what was tried
    task = apply_stance_selection(tagged, task_cfg, maps_dir, say)           # what make_pipeline_task calls

This is the pipeline's only way to choose a stance (the old fixed-stance mode "task_cfg" was deleted 2026-10-25, M179); TASK_CFG's staging_xy, staging_yaw and pedestal_q are a reference stance for tests and map
building, and the robot's fixed stance when navigation is off (below).

Rules (David 2026-10-23):
  * A run is consecutive manipulation steps served from one stance: the same root surface (src/support.py, G), each inside the bench_max_raise_m band, all objects covered by one overlay call. For k from
    min(max_run_steps (4), the steps left) down to 1 the overlay is called with the k steps' objects; the first k whose best score covers all k objects is the run.
  * A navigation step is NULL when the robot is already at a bench stance and the next steps' objects all have nonzero approach counts at the current (x, y, pedestal) on the same root surface: nothing
    drives, no new search. The null steps join the current run; a later step that is not covered there starts a new run (its navigation step moves).
  * Navigation off (BENCH_STANCE_CFG["navigation"] False): the robot stays at TASK_CFG's stance. A run it covers is served; otherwise the selection stops with "needs navigation on" and the two stances.
  * The full check (src/full_check.py) runs once on a run's chosen stance; if it fails the next ranked stances of the overlay (up to full_check_fallbacks, 3) are tried; if all fail the selection stops with the
    failing criterion and the stances tried.
  * The scripted staging supports ONE stance: a second run that has another stance is reported ("second stance not supported by the scripted staging") and the first run's stance is returned.

Contents:
    StanceSelectionError, StanceContext, make_context, step_target, apply_stance_selection.
"""

import copy
import math
import time

import numpy as np
from pathlib import Path

from src import bench_stance as bs
from src.grounding import resolve
from src.support import SupportError, band_points, check_band, stance_method, step_support, support_chain, top_of
from src.task_config import BEAKER_BODY, BEAKER_CFG, BEAKER_ID, BENCH_STANCE_CFG, FULLCHECK_CFG, HOTPLATE_ID, PICK_PLACE_CFG, STANCE_REQUIREMENTS, STANCE_SEARCH_CFG, TASK_CFG
from src.arm_collision import bench_geoms
from src.task_beaker_hotplate import bench_top_z, plate_top_z_world
from src.fixture_map import fixtures                                  # Part 2 (task aa62 follow-up): the bench top is a fixed fixture, read from the lab map
from src.task_points import CARRY_LIFT_M
from src.task_points import ABOVE_M


def path_in_clear_at(furn, footprint, stance, back_m, margin_m, heading_err_deg):
    """M370 (DECIDED 2026-12-01): True when the creep-in path of a candidate stance is clear. The robot creeps straight along the stance's own heading from the approach spot
    (back_m behind the stance) to the stance; the footprint, grown by the stopping error (margin_m, heading_err_deg), swept along that path must stay off the furniture's base
    layer (bench legs, walls, other fixed furniture). The sweep is bench_stance.creep_blocked, the one the overlay used. A stance outside the map counts as blocked.

    Args:
        furn (FurnitureMap): the scene's furniture map (base layer).
        footprint (array): the base footprint, base frame (robot_geometry(model)["footprint"]).
        stance (tuple): (x, y, heading, pedestal).
    """
    x, y, th, _q = stance
    mask = bs.creep_blocked(furn, footprint, th, float(back_m), margin_m=margin_m, heading_err_deg=heading_err_deg)
    iy, ix, inb = furn.cell_of((x, y))
    return bool(inb[0]) and not bool(mask[iy[0], ix[0]])


class StanceSelectionError(RuntimeError):
    """The plan cannot be given a stance; the message is the reason (the plan stops before it starts)."""


class StanceContext:
    """What the selection needs of the scene, built once (the simulation's model and data are only read).

    Attributes:
        model, data: The compiled model and its data (the test scene).
        rg (dict): robot_geometry.
        chk (StanceChecks): Places the robot at a stance with the arms at home.
        cams (dict): camera_poses with the silhouettes.
        maps (dict): The left arm's reach maps ({(side, bin): ReachMap}).
        world (WorldModel): The scene's objects read from the simulator (SimGroundTruthSource); the selection and the home clearance use it.
        near (float): The bench's near edge along the facing direction (the object's depth is its position along it minus this).
    """

    def __init__(self, model, data, maps, task_cfg=TASK_CFG, cfg=BENCH_STANCE_CFG, chk=None, say=print):
        from src.furniture_map import FurnitureMap
        from src.home_clearance_map import HomeClearanceMap
        from src.stance_checks import StanceChecks
        from src.stance_finder import robot_geometry
        self.model, self.data, self.cfg, self.task_cfg = model, data, cfg, task_cfg
        self.rg = robot_geometry(model)
        self.chk = chk or StanceChecks(model, data, self.rg["base_z"])
        self.yaw = float(task_cfg["staging_yaw"])
        self.cams = bs.camera_poses(model, bs.pedestal_commands(cfg), chk=self.chk, ref_stance=(*task_cfg["staging_xy"], self.yaw), cache_dir=cfg["cache_dir"])
        self.maps = {k: v for k, v in maps.items() if k[0] == cfg["arm"]}
        from src.scratch_state import scratch_state
        from src.world_model import SimGroundTruthSource, WorldModel
        self.world = WorldModel([SimGroundTruthSource(model, data, task_cfg)])      # the object positions of this scene, read from the simulator (M266); the stance search keeps truth under the perception switch (Job 13 step 2)
        self.world.refresh(data.time)
        # the loose furniture at the world model's poses (no-peeking rule: a scratch state from the world model, not a blank MjData at the scene file's pose)
        furn = FurnitureMap.from_model(model, scratch_state(model, self.world, {}), exclude_bodies=(BEAKER_BODY,))
        self.furniture = furn
        hcm = HomeClearanceMap(model, data, self.chk, np.array(self.world.object_pose(BEAKER_ID)["position"][:2], float), robot_geometry=self.rg, slack=0.0)
        self.home_clear = hcm.clear_mask
        self.hcm = hcm
        c, hs = fixtures().centre("bench_top"), fixtures().half("bench_top")     # Part 2: the bench top's centre and half sizes from the lab map (fixed fixture)
        n, _ = bs.bench_frame(self.yaw)
        corners = np.array([[c[0] + sx * hs[0], c[1] + sy * hs[1]] for sx in (-1, 1) for sy in (-1, 1)])
        self.near = float((corners @ n).min())



def make_context(model, data, maps, task_cfg=TASK_CFG, cfg=BENCH_STANCE_CFG, chk=None, say=print):
    """A StanceContext (see the class)."""
    return StanceContext(model, data, maps, task_cfg, cfg, chk, say)


def _footprint(shape):
    """The half sizes (x, y) of a shape's bounding box seen from above and the radius that covers it."""
    if shape["kind"] == "cylinder":
        r = float(shape["radius"])
        return (r, r), r
    hx, hy = shape["half"]
    return (float(hx), float(hy)), float(max(hx, hy))            # a box is a cylinder of its larger half size (the validated placeholder; the circumscribed circle blocks every approach to a neighbour)


def _body(entry, base_z):
    """An entry's footprint and heights as the region needs them: (xy, half sizes, covering radius, z0, z1, kind)."""
    sh = entry.properties.get("shape")
    if sh is None:
        return None
    half, rad = _footprint(sh)
    z0 = base_z
    return {"xy": np.asarray(entry.position, float)[:2], "half": half, "radius": rad, "z0": z0, "z1": z0 + float(entry.properties.get("height", 0.0)), "kind": sh["kind"], "shape": sh}


def step_target(ctx, world, seg, index, say=print):
    """The overlay's object for one manipulation step, from the world model (the LLM supplies only the phrases).

    Returns:
        dict: The overlay object (see bench_stance.overlay) plus "step", "surface", "info" (support information), "entry" (the target entry's id), "primitive", "points" (the full check's task points).

    Raises:
        SupportError: With the reason when the step has no surface, no target height in the band, or no stance method (src/support.py).
    """
    prim = seg["primitive"]
    ents = {}
    for o in seg.get("objects") or []:
        found = resolve(world, o["phrase"])
        if len(found) != 1:
            raise SupportError(f"surface unknown: {o['phrase']}")
        ents[o["role"]] = (found[0], o["phrase"])
    if "manipulated" not in ents:
        raise SupportError(f"surface unknown: {seg['description']}")
    obj, ph_obj = ents["manipulated"]
    dest, ph_dest = ents.get("destination", (None, None))
    phrase = ph_dest if prim == "place" else ph_obj
    info = step_support(world, prim, {"manipulated": obj, "destination": dest}, phrase)
    if info is None or info["surface"] == "held":
        raise SupportError(f"no stance method for surface: {'held' if info else 'unknown'}")
    check_band(info, phrase)
    method = stance_method(info, world, phrase, ctx.cfg)
    target = dest if prim == "place" else obj
    chain = support_chain(world, target, phrase)
    root_top = float(chain[-1].properties["top_z"])
    base_rel = top_of(chain, 1)                                       # the heights are the scene's (the world model reads them from task_beaker_hotplate.scene_heights)
    body = _body(target, base_rel)
    if body is None:
        raise SupportError(f"surface unknown: {phrase}")
    H_obj = float(obj.properties.get("height", BEAKER_CFG["height"]))
    target_h = info["target_height"]
    band = BEAKER_CFG["grasp_band"]
    z_pts = band_points(target_h, H_obj, band)
    gap = PICK_PLACE_CFG["setdown_gap_m"] if prim == "place" else 0.0
    surface_z = target_h - PICK_PLACE_CFG["grasp_height_frac"] * H_obj
    xy = body["xy"]
    hx, hy = body["half"]
    corners = np.array([[xy[0] + sx * hx, xy[1] + sy * hy, z] for sx in (-1, 1) for sy in (-1, 1) for z in (body["z0"], body["z1"])])
    samples = bs.cylinder_surface_samples(xy, hx, body["z0"], body["z1"]) if body["kind"] == "cylinder" else bs.box_surface_samples(corners)
    n, _ = bs.bench_frame(ctx.yaw)
    ob = {"name": f"{index}:{target.id}", "xy": xy, "depth": float(xy @ n - ctx.near), "z_points": z_pts, "surface_z": surface_z, "corners": corners, "samples": samples,
          "hidden_max": STANCE_REQUIREMENTS["occlusion_max_hidden"].get(target.id, 0.0), "radius": body["radius"], "z0": body["z0"], "z1": body["z1"], "height": H_obj, "step": index, "surface": info["surface"],
          "info": info, "entry": target.id, "primitive": prim, "raise_m": method["raise_m"], "supported_by": [e.id for e in chain[1:-1]]}
    if body["kind"] == "cylinder":
        ob["radius_shape"] = body["radius"]
    supports = []                                                     # H: the entries under the target (for a place, the destination itself carries the beaker)
    for e in (chain[0:-1] if prim == "place" else chain[1:-1]):
        sb = _body(e, top_of(chain, chain.index(e) + 1))
        if sb is not None:
            supports.append({"kind": "cylinder" if sb["kind"] == "cylinder" else "box", "xy": sb["xy"], "half": sb["half"], "radius": sb["radius"], "z0": sb["z0"], "z1": sb["z1"]})
    ob["supports"] = supports
    skip = {target.id, obj.id} | {e.id for e in chain}
    extra = []
    for e in world.entries():
        if e.id in skip or e.properties.get("surface") or e.properties.get("held_by") or e.kind == "fixture" and e.properties.get("supported_by") is None:
            continue
        ch = None
        try:
            ch = support_chain(world, e, e.name)
        except SupportError:
            pass
        b = _body(e, top_of(ch, 1) if ch and len(ch) > 1 else root_top)
        if b is not None:
            extra.append({"name": e.id, "xy": b["xy"], "radius": b["radius"], "z0": b["z0"], "z1": b["z1"]})
    ob["extra_obstacles"] = extra
    fwd = np.array([math.cos(ctx.yaw), math.sin(ctx.yaw)])         # the robot's forward direction; the pick approaches along its approach bin (M275), the place along this direction (plan_place: forward())
    zm = float(np.mean(z_pts))
    sd, rt = PICK_PLACE_CFG["standoff_m"], PICK_PLACE_CFG["retreat_m"]
    pt = lambda x, y, z, path, pose, **kw: {"p": [float(x), float(y), float(z)], "arm": "either", "bin": None, "path": path, "pose": pose, **kw}
    # Part 5 (M183, changed by M275): the place's stops are tested at the skill's own pose. The pick's stops (tagged "pose" "skill") are solved with a level hand along one approach bin, the bin the whole path passes at (M275); the place's stops with the hand turned by
    # theta about the vertical axis through the beaker's centre ("pose" "place", the pivot is the destination's centre), theta searched by the full check (FullCheck._place_window). The "above" points
    # of the old 12-point list are gone: the skill has no stop 10 cm above the set-down height (its OVER is at the carry height).
    if prim == "pick":
        # ONE pick path (shared-path task, 2026-11-08): the OVER, standoff, UP and BACK points are not built here. The grasp band is listed, and each of its points carries the
        # "pick_path" spec; the full check writes the path points for each approach angle from it (task_points.expand_pick_points, task_points.pick_waypoints), the same
        # function plan_pick uses. The stance's own heading is used there, not the staging yaw.
        band = [{"p": [float(xy[0]), float(xy[1]), float(z)], "arm": "either", "bin": None, "path": "grasp"} for z in z_pts]
        spec = {"beaker_xy": [float(xy[0]), float(xy[1])], "grasp_z": float(zm), "height": float(H_obj), "bench_top": float(bench_top_z(ctx.model)),
                "carry_z_ref": plate_top_z_world(world), "band": band, "task": index}          # no-peeking plan row S6: the plate top from the world model, not the simulator's scene copy (exactly equal in the stand-in: experiments/stance_nopeeking_compare.py)
        pts = [dict(b, pick_path=spec) for b in band]
    else:
        pv = [float(xy[0]), float(xy[1])]
        pts = [pt(xy[0], xy[1], surface_z + PICK_PLACE_CFG["grasp_height_frac"] * H_obj + PICK_PLACE_CFG["carry_gap_m"], "carry", "place", pivot=pv, task=index)]       # OVER: the beaker's bottom carry_gap_m above the plate
        pts += [pt(xy[0], xy[1], z, "setdown", "place", pivot=pv, task=index) for z in z_pts]                                                                      # DOWN and OPEN: the lowering and release stops
        pts += [pt(xy[0] - rt * fwd[0], xy[1] - rt * fwd[1], zm + gap, "back", "place", pivot=pv, task=index)]                                                     # BACK: the retreat after the release
    ob["points"] = pts
    return ob


def shoulder_xy(rg, arm, xy, yaw):
    """The world xy of an arm's shoulder when the robot stands at base position `xy` facing `yaw` (the shoulder's base-frame offset from robot_geometry; the pedestal only moves it vertically)."""
    n, t = bs.bench_frame(yaw)
    sx, sy, _ = rg["shoulder"][arm]
    return np.asarray(xy, float) + n * sx + t * sy


def slice_distance(x, apex, p0, p1):
    """Distance, seen from above, from the point `x` to the carry slice: the circular sector with its apex at the shoulder, its two straight edges toward the hand at `p0` and at `p1`, and its far edge an arc
    around the shoulder with the larger of the two shoulder-to-hand distances as radius. The sector spans the smaller angle between the two edges (the shorter edge is extended to the arc). 0 inside it.

    `x` and `apex` may each be an array of points (shape (..., 2)); the answer has their broadcast shape (a 0-d array for two single points).
    """
    A = np.asarray(apex, float)
    X = np.asarray(x, float)
    v0, v1, v = np.asarray(p0, float) - A, np.asarray(p1, float) - A, X - A
    n0, n1, r = np.hypot(v0[..., 0], v0[..., 1]), np.hypot(v1[..., 0], v1[..., 1]), np.hypot(v[..., 0], v[..., 1])
    R = np.maximum(n0, n1)
    a0, a1, av = np.arctan2(v0[..., 1], v0[..., 0]), np.arctan2(v1[..., 1], v1[..., 0]), np.arctan2(v[..., 1], v[..., 0])
    wrap = lambda d: (d + np.pi) % (2 * np.pi) - np.pi
    span, rel = wrap(a1 - a0), wrap(av - a0)
    inside = np.where(span >= 0.0, (rel >= 0.0) & (rel <= span), (rel <= 0.0) & (rel >= span))      # within the angle the slice spans
    d_in = np.maximum(r - R, 0.0)                                                                    # inside the angle: 0 inside the arc, the excess beyond it
    d_out = np.full(np.broadcast(r, R).shape, 9e9)
    for ang in (a0, a1):                                                                             # outside the angle: the nearest point is on one of the two straight edges (each as long as the arc's radius)
        ux, uy = np.cos(ang), np.sin(ang)
        t = np.clip(v[..., 0] * ux + v[..., 1] * uy, 0.0, R)
        d_out = np.minimum(d_out, np.hypot(v[..., 0] - t * ux, v[..., 1] - t * uy))
    return np.where(R == 0.0, r, np.where(inside, d_in, d_out))


def carry_bottom_z(a, b, cfg=BENCH_STANCE_CFG):
    """The height of the carried beaker's bottom during the carry between two steps: the higher of the two surfaces under the grasp points plus the carry gap (`carry_gap_m`: the beaker's bottom passes this far
    above the hotplate), and at least CARRY_LIFT_M above the lower one (the pick's lift above the surface it is picked from). The scripted carry's own height (plan_pick's z_carry less the grasp height)."""
    sa, sb = a["surface_z"], b["surface_z"]
    return max(max(sa, sb) + PICK_PLACE_CFG["carry_gap_m"], min(sa, sb) + CARRY_LIFT_M)


def carry_blocked(a, b, others, shoulder, cfg=BENCH_STANCE_CFG):
    """J1, revised (M180): does the carry between two steps' grasp points meet a cylinder that is not a target of either?

    The carry is the pie slice of `slice_distance`, seen from above (apex at the carrying arm's shoulder, edges to the two grasp points, an arc of the larger shoulder-to-hand distance), grown by the slice's
    own margin (`carry_slice_margin_m`, 120 mm). A cylinder in it blocks the carry when its top is above the carried beaker's bottom (`carry_bottom_z`).

    Args:
        a (dict): The first step's overlay object (step_target): "xy", "surface_z", "height", "entry", "extra_obstacles".
        b (dict): The second step's.
        others (list of dict): More cylinders {"name", "xy", "radius", "z0", "z1"} (the other targets of the run).
        shoulder (array-like): The carrying arm's shoulder, world xy, at the candidate stance (`shoulder_xy`).
        cfg (dict): BENCH_STANCE_CFG.

    Returns:
        dict or None: {"obstacle": name, "distance_m": the horizontal gap to the slice, "limit_m": the margin} of the nearest blocking cylinder, or None when the carry is clear.
    """
    rr = cfg["carry_slice_margin_m"]
    zb = carry_bottom_z(a, b, cfg)
    seen, worst = {a.get("entry"), b.get("entry")}, None                     # the two steps' own targets are not obstacles (the hotplate is the pick's obstacle but the place's target)
    for c in list(a.get("extra_obstacles") or []) + list(b.get("extra_obstacles") or []) + list(others):
        if c["name"] in seen:
            continue
        seen.add(c["name"])
        if c["z1"] <= zb:
            continue                                                         # its top is not above the beaker's bottom
        d = max(float(slice_distance(c["xy"], shoulder, a["xy"], b["xy"])) - c["radius"], 0.0)
        if d <= rr and (worst is None or d < worst["distance_m"]):            # "<=": an obstacle that overlaps the slice (gap 0) blocks even with a zero margin (M180, David 2026-10-26)
            worst = {"obstacle": c["name"], "distance_m": d, "limit_m": rr}
    return worst


def run_transit_blocked(objs, cfg=BENCH_STANCE_CFG, shoulder=None, prev=None):
    """J1: the first blocked carry between consecutive steps of a run (None when all are clear), for the stance whose shoulder is `shoulder`; `prev` is the step before the run's first one when no navigation separates them."""
    chain = ([prev] if prev is not None else []) + list(objs)
    for i in range(len(chain) - 1):
        a, b = chain[i], chain[i + 1]
        others = [{"name": o["name"], "xy": o["xy"], "radius": o["radius"], "z0": o["z0"], "z1": o["z1"]} for o in chain if o is not a and o is not b]
        r = carry_blocked(a, b, others, shoulder, cfg)
        if r:
            return {**r, "from_step": a["step"], "to_step": b["step"]}
    return None


def _manip_steps(tagged):
    return [i for i, s in enumerate(tagged["segments"]) if s["type"] == "manipulation"]



def _nav_before(segs, i):
    """The index of the navigation step right before manipulation step i (with no manipulation step between), or None."""
    j = i - 1
    while j >= 0 and segs[j]["type"] != "manipulation":
        if segs[j]["type"] == "navigation":
            return j
        j -= 1
    return None


def _plan_for_runs(tagged, runs, moving_nav):
    """The plan the robot runs, with the stance runs' navigation and approach angles written in (M074, M279; shared by the selection paths)."""
    plan2 = copy.deepcopy(tagged)
    for j, seg in enumerate(plan2["segments"]):                       # M074: a pick returns to the zombie pose unless the next navigation step is null
        nxt = plan2["segments"][j + 1] if j + 1 < len(plan2["segments"]) else None
        if seg["type"] == "manipulation" and seg.get("primitive") == "pick" and nxt is not None and nxt["type"] == "navigation" and (j + 1) in moving_nav and (j + 1) != min(moving_nav):
            seg["end_at_zombie"] = True
    for r in runs:                                                    # M279: each task's own list of passing approach angles goes to its step: pick angles as bin indices, place angles as turns in degrees
        for i in r["steps"]:
            lst = r.get("approach_angles", {}).get(i)
            if lst is None:
                continue
            prim = plan2["segments"][i].get("primitive")
            plan2["segments"][i]["approach_angles"] = [int(x) for x in lst] if prim == "pick" else [float(x) for x in lst]
    return plan2


def points_at_heading(points, heading):
    """The task points with each place's back-off point turned to the stance's heading (M300).

    The back-off point of a place (path "back") is the destination's centre `retreat_m` back along the robot's forward direction; step_target builds it along the staging yaw,
    so the sampler and the full check rebuild it for each stance's own heading. Every other point is unchanged.

    Args:
        points (list of dict): The task points (step_target's "points").
        heading (float): The stance's heading, radians.

    Returns:
        list of dict: New dicts for the back-off points, the same objects for the rest.
    """
    rt = PICK_PLACE_CFG["retreat_m"]
    out = []
    for p in points:
        if p.get("path") == "back" and p.get("pivot") is not None:
            px, py = p["pivot"]
            out.append(dict(p, p=[px - rt * math.cos(heading), py - rt * math.sin(heading), float(p["p"][2])]))
        else:
            out.append(p)
    return out


def _sampler_objects(world, tagged, segs, steps, targets):
    """The objects of the edge sampler (M300): the manipulated objects of the plan's steps, each with its task points, the usable edges of the furniture at the bottom of its
    support chain, and its pick and place points.

    The support root of a step is the root of its target's chain (the beaker for a pick, the hotplate for a place), so the beaker on the hotplate maps to the bench.

    Returns:
        tuple: (objects, labels, missing): missing is None, or the reason no usable edge was found.
    """
    objs, labels = {}, []
    for i in steps:
        t = targets[i]
        target = world.get(t["entry"])
        try:
            root = support_chain(world, target, t["entry"])[-1]
        except SupportError as e:
            return None, None, str(e)
        edges = root.properties.get("usable_edges") or []
        if not edges:
            return None, None, f"no usable edge: {root.id} (the furniture under {t['entry']}) has no open edge in front of it"
        man = next((o for o in (segs[i].get("objects") or []) if o.get("role") == "manipulated"), None)
        name = man["phrase"] if man else t["entry"]
        o = objs.setdefault(name, {"name": name, "points": [], "edges": edges, "pick": None, "place": None, "mid": None})
        for p in t["points"]:
            if p.get("path") == "back" and p.get("pivot") is not None:
                o["points"].append({"kind": "back", "pivot": [float(v) for v in p["pivot"]], "z": float(p["p"][2]), "rt": float(PICK_PLACE_CFG["retreat_m"])})
            else:
                o["points"].append({"kind": "fixed", "p": [float(v) for v in p["p"]]})
            labels.append(f"{name}:{t['primitive']}:{p.get('path')}")
        band = [p["p"] for p in t["points"] if p.get("path") in ("grasp", "setdown")]
        if band:
            mean = [float(v) for v in np.mean(np.asarray(band, float), axis=0)]
            if t["primitive"] == "pick":
                o["pick"] = mean
            elif t["primitive"] == "place":
                o["place"] = mean
    for o in objs.values():
        pts = [v for v in (o["pick"], o["place"]) if v is not None]
        o["mid"] = [float(v) for v in np.mean(np.asarray(pts, float), axis=0)]
    return list(objs.values()), labels, None


STANCE_SOURCES = ("oracle", "world_model")               # M931: the values of STANCE_SEARCH_CFG["source"]
STANCE_SOURCE_NOTE = {"oracle": "stance search source: ORACLE (simulator truth, labelled stand-in)", "world_model": "stance search source: world model"}


def stance_search_source():
    """The stance search's object source (STANCE_SEARCH_CFG["source"], row M931): "oracle" (the simulator's truth, as before) or "world_model".

    Raises:
        ValueError: If the configured value is neither.
    """
    value = STANCE_SEARCH_CFG["source"]
    if value not in STANCE_SOURCES:
        raise ValueError(f"STANCE_SEARCH_CFG source must be one of {STANCE_SOURCES}, got {value!r}")
    return value


def missing_for_search(world):
    """M932: the first of the entries the stance search needs (the beaker, then the hotplate) that the world model does not hold; None when both are there."""
    for name in (BEAKER_ID, HOTPLATE_ID):
        try:
            world.get(name)
        except KeyError:
            return name
    return None


def apply_stance_selection(tagged, task_cfg, maps_dir="data/reach_map", cfg=BENCH_STANCE_CFG, say=print, run_dir=None, seed=None):
    """What make_pipeline_task calls (2026-11-10, decisions-log M299): the Gaussian sampler only (src/stance_sampling.py). No overlay, no two-pass, no fallback.

    The heading is held at TASK_CFG's staging_yaw. One stance serves every manipulation step of the plan (the scripted staging parks one stance per plan).
    The objects the search reads come from STANCE_SEARCH_CFG["source"] (row M931): "oracle" (the simulator's truth, default) or "world_model" (the world
    model as the perception switch builds it; with the switch ON the beaker must be in the knowledge base, else the search stops, row M932).

    Args:
        run_dir (str, Path or None): the run's own folder, where the three log files go (M312); None: the search's own folder. The folder is in the sampler record ("stance_search_dir").

    Returns:
        dict: "ok", "stop" (the reason when not ok), "task_cfg" (staging_xy, staging_yaw, pedestal_q = the drawn stance's values, unchanged), "plan", "report"
        (runs, the sampler record under "sampler", chosen).
    """
    import gc
    import time
    from types import SimpleNamespace
    from pathlib import Path
    from src.full_check import FullCheck
    from src.stance_finder import robot_geometry
    from src.edge_sampling import select_edge_stance, pieces_for
    from src.approach_angle import ApproachAngleError, choose_approach_angle, choose_place_angle
    from src.edge_sampling import iter_verified_stances
    from src.trajectory_dryrun import dry_run_stance
    from src.world_model import SimGroundTruthSource, WorldModel
    from src.nav_footprint import obstacles_from_model
    from src.usable_edges import attach, base_length, furniture_tops, usable_segments
    from src.stance_search_logging import StanceSearchLogger, dryrun_record, solve_record
    from src.stance_sampling import write_record                     # 2026-12-03 (layout batch, layout 26): the clear-path stop below wrote the record with an unimported name (NameError)
    seed_s = int(seed) if seed is not None else int(cfg["run_seed"])     # 2026-12-02 (item 1a): the run's sampler seed (the draw and the checks' seeds derive from it; recorded). Part 2 (row M429): a fixed default, BENCH_STANCE_CFG run_seed, was the clock
    mode = stance_search_source()                             # M931: read first, so a bad value raises before any state is changed
    yaw = float(task_cfg["staging_yaw"])
    fc = FullCheck(maps={**bs.load_maps(maps_dir)}, task_cfg=task_cfg, maps_dir=maps_dir)
    logger = StanceSearchLogger(run_dir=run_dir)
    rec = None                                                # the sampler's record (set below); the finally block reads its seed (M319)
    from src.world_model import make_sim_world_model
    from src import base_pose_source
    from src.localizer_setup import RememberedBelief, remembered_start, seeds_for
    # NAV-12: the stance is chosen BEFORE the staging turn, so while the search runs the robot's base pose is its belief: the remembered start
    # (the turn has not happened). The staging's own localizer takes over in the episode. Restored in the finally block below.
    belief_previous = base_pose_source.registered()
    if base_pose_source.setting() == base_pose_source.LOCALIZER:
        base_pose_source.register(RememberedBelief(fc.model, remembered_start(seeds_for(seed_s)["remembered"])))
    # Job 13 step 2 (interim) and M931: the stance search reads the simulator's truth ("oracle", default) or the world model as the perception switch builds it ("world_model", source None).
    if mode == "world_model":
        dry_world = make_sim_world_model(fc.model, fc.scene_data, task_cfg, source=None)     # M931: the trial world as the perception switch builds it
    else:
        dry_world = make_sim_world_model(fc.model, fc.scene_data, task_cfg, source="sim_truth")     # WORLD MODEL for the trial run: the beaker and the plate from the check's own scene (STAND-IN: sim truth until perception)
    try:
        segs = tagged["segments"]
        steps = _manip_steps(tagged)
        rep = {"runs": [], "null_nav": [], "tried": [], "notes": [STANCE_SOURCE_NOTE[mode], "edge sampler (M300): the heading is the direction from each stance to the task centroid"], "sampler": None}
        out = {"ok": False, "stop": None, "task_cfg": task_cfg, "plan": tagged, "report": rep}
        if not steps:
            out["stop"] = "the plan has no manipulation step"
            return out
        if mode == "world_model":                                                   # M931: the world model as the perception switch builds it (source None: truth when the switch is OFF)
            world = make_sim_world_model(fc.model, fc.scene_data, task_cfg)
        else:
            world = WorldModel([SimGroundTruthSource(fc.model, fc.scene_data, task_cfg)])      # oracle: the simulator's truth, as before (Job 13 step 2)
        world.refresh(fc.scene_data.time)
        if mode == "world_model":
            missing = missing_for_search(world)                                     # M932: the beaker and the hotplate must be in the knowledge base (with the switch ON the beaker comes from the survey)
            if missing is not None:
                out["stop"] = f"object not in the knowledge base: {missing} (the survey must run first)"
                rep["notes"].append(out["stop"])
                return out
        from src.robot_sensors import joint_angles                                  # door 1: the robot's sensed joints
        from src.scratch_state import robot_joint_addresses
        _addr = list(robot_joint_addresses(fc.model).keys())
        sensed_q = dict(zip(_addr, joint_angles(fc.scene_data, _addr)))             # the full check's scene starts from these joints and the world model (no-peeking rule)
        fc.sync(world, sensed_q)                                                     # S4: the sampler's gate (body check) reads this world too, before any full check
        obstacles = obstacles_from_model(fc.model, fc.scene_data)                      # the scene's static geoms (walls, furniture, legs)
        tops = furniture_tops(obstacles)                                              # M300: floor-standing rectangular tops
        usable = usable_segments(tops, obstacles, base_length(fc.model, fc.scene_data))   # the open parts of their edges (the strip out from each edge, as deep as the base is long)
        attach(world, tops, usable)                                                   # stored in the world model: the surface entry's properties["usable_edges"]
        rep["usable_edges"] = [{k: (list(v) if isinstance(v, (tuple, np.ndarray)) else v) for k, v in s_.items()} for s_ in usable]
        c, hs = fixtures().centre("bench_top"), fixtures().half("bench_top")     # the bench's near edge along the facing direction (as StanceContext computes it); Part 2: from the lab map
        n_face, _ = bs.bench_frame(yaw)
        corners = np.array([[c[0] + sx * hs[0], c[1] + sy * hs[1]] for sx in (-1, 1) for sy in (-1, 1)])
        ctx = SimpleNamespace(model=fc.model, data=fc.scene_data, cfg=cfg, yaw=yaw, near=float((corners @ n_face).min()))
        try:
            targets = {i: step_target(ctx, world, segs[i], i, say) for i in steps}
        except SupportError as e:
            out["stop"] = str(e)
            rep["notes"].append(str(e))
            return out
        pts = [p for i in steps for p in targets[i]["points"]]
        results = []
        number_of = {}                                                    # stance -> candidate number (gate, check and verify get the same tuple)
        capture = {"stance": None, "solves": []}                          # logging (M314): the full check's solves at the candidate's own stance while it is checked
        solve_plain = fc._solve_stance

        def solve_logged(s, points, approach_bin, warm=None, theta=0.0):
            """The check's own solve, unchanged; at the candidate's own stance its answer is kept for the log."""
            info = solve_plain(s, points, approach_bin, warm, theta=theta)
            if capture["stance"] is not None and tuple(s) == capture["stance"]:
                capture["solves"].append(solve_record(cfg["arm"], points, info, approach_bin, theta))
            return info

        fc._solve_stance = solve_logged

        def clocks():
            """The simulator's clock (the scene data's time) and the clock of the check's own data, both in seconds (logging)."""
            return float(fc.scene_data.time), float(fc.chk.d.time)

        def check(stance):
            """The full check of one drawn stance, its values unchanged (the M283 seed is the check's own)."""
            fc.pose_ik_log.clear()                                             # memory (2026-11-10): the check's logs and the per-pedestal checkers grew with every candidate and hit the 6 GB cap
            fc.start_log.clear()
            if len(fc._checkers) > 4:
                fc._checkers.clear()                                       # a cache: rebuilt when needed, results unchanged
            n = number_of[stance]
            logger.begin_check(n, "full_check", clocks())
            capture["stance"], capture["solves"] = tuple(stance), []
            from src.full_check import derived_check_seed
            chk_seed = derived_check_seed(seed_s, n) if FULLCHECK_CFG["seed_from_sampler"] else None      # 2026-12-02 (item 1a): from the sampler's seed and the candidate's number
            r = fc.check(stance, points_at_heading(pts, stance[2]), world=world, robot_q=sensed_q, seed=chk_seed)           # M300: the place's back-off point turns with the stance's heading (not the staging yaw)
            results.append(r)
            logger.end_check(n, "full_check", r["ok"], r.get("reason", ""), clocks(), seed=r.get("seed"))
            logger.add_solutions(n, capture["solves"])
            capture["stance"] = None
            return {"ok": bool(r["ok"]), "failed": list(r.get("failed", [])), "reason": str(r.get("reason", "")), "seconds": (r.get("seconds") or {}).get("total"), "seed": r.get("seed"), "raw": r}

        pick_i = next((i for i in steps if targets[i]["primitive"] == "pick"), steps[0])
        place_i = next((i for i in steps if targets[i]["primitive"] == "place"), None)

        def verify(stance, raw):
            """The trajectory dry-run of one candidate that passed the full check (M302): the pick's approach bin and the place's hand turn are the ones the full check passed."""
            lists = {int(t["task"]): list(t["angles"]) for t in ((raw or {}).get("task_angle_lists") or []) if t.get("task") is not None}
            n = number_of[stance]
            logger.begin_check(n, "dry_run", clocks())
            try:
                k = choose_approach_angle(lists[int(pick_i)])
                th = choose_place_angle(lists[int(place_i)]) if place_i is not None and lists.get(int(place_i)) else 0.0
            except (KeyError, ApproachAngleError) as e:
                logger.end_check(n, "dry_run", False, f"approach angles missing: {e}", clocks())
                return {"ok": False, "failed": "angles", "reason": f"approach angles missing: {e}", "seconds": 0.0, "subtasks": []}
            res = dry_run_stance(fc.chk, fc.model, stance, dry_world, k, th, trace=True)
            logger.end_check(n, "dry_run", res["ok"], res["reason"], clocks())
            logger.add_dryrun(n, dryrun_record(k, th, res))
            return {"ok": res["ok"], "failed": res["failed"], "reason": res["reason"], "seconds": res["seconds"], "subtasks": res["subtasks"], "pick_k": int(k), "place_theta_deg": th}

        # M370 (DECIDED 2026-12-01): the path-in check. The robot creeps straight along the candidate's own heading from the approach spot (the stance moved back by
        # staging_approach_back_m, the existing staging setting) to the stance. The swept footprint (grown by the stopping error) must stay off the furniture's base layer
        # (bench legs, walls, other fixed furniture): bs.creep_blocked, the sweep the overlay used. Run right after the draw, before the body check and the arm checks.
        path_back = task_cfg.get("staging_approach_back_m")
        path_stats = {"checked": 0, "passed": 0}
        if path_back is not None:
            from src.furniture_map import FurnitureMap
            from src.scratch_state import scratch_state
            furn_path = FurnitureMap.from_model(fc.model, scratch_state(fc.model, world, {}), exclude_bodies=(BEAKER_BODY,))   # the world model's poses (no-peeking rule)
            rg_path = robot_geometry(fc.model)

            def path_in_clear(stance):
                """True when the creep-in path of this candidate is clear (see path_in_clear, module level)."""
                return path_in_clear_at(furn_path, rg_path["footprint"], stance, float(path_back), cfg["path_in_margin_m"], cfg["path_in_heading_err_deg"])

        def gate(stance):
            """The full check's own body check at the stance (FullCheck.clear.body_distance, the limit of its body group): a stance that touches the scene is discarded before the full check (M299).
            M370: the path-in check runs first (see above); a stance whose creep-in path is not clear is discarded with the pair "path-in" (not counted toward the body-check cap)."""
            n = logger.new_candidate(stance, clocks())
            if path_back is not None:
                logger.begin_check(n, "path_in", clocks())
                pin = path_in_clear(stance)
                path_stats["checked"] += 1
                path_stats["passed"] += int(pin)
                logger.end_check(n, "path_in", pin, "" if pin else "the creep-in path from the approach spot clips the furniture's base layer", clocks())
                if not pin:
                    return False, "path-in", float("nan")
            logger.begin_check(n, "body_check", clocks())
            bd, pair = fc.clear.body_distance(stance)
            passed = bd > fc.cfg["body_clearance"]
            logger.end_check(n, "body_check", passed, "" if passed else f"touches {pair} at {1000 * bd:.1f} mm (limit {1000 * fc.cfg['body_clearance']:.1f} mm)", clocks())
            if passed:
                number_of[stance] = n
            return passed, pair, bd

        record_dir = Path(__file__).resolve().parents[1] / "data" / "logs" / "sampler_records"       # logging only: the selection record is written here (M299, M300)
        tc, th_ = fixtures().centre("bench_top"), fixtures().half("bench_top")     # the bench top footprint: the base distance to its edge (negative: over it); Part 2: from the lab map
        def base_metric(x, y):
            dx, dy = abs(x - tc[0]) - th_[0], abs(y - tc[1]) - th_[1]
            outside = math.hypot(max(dx, 0.0), max(dy, 0.0))
            return outside if outside > 0 else max(dx, dy)
        objects, labels, missing = _sampler_objects(world, tagged, segs, steps, targets)
        if missing:
            out["stop"] = missing
            rep["notes"].append(missing)
            return out
        geom = robot_geometry(fc.model)
        pieces = pieces_for(objects, geom, cfg["arm"], cfg)
        if not any(p["feasible"] for p in pieces):
            out["stop"] = "needs travel between stances: the objects' regions do not overlap"
            rep["needs_travel"] = [{"object": o["name"], "edges": [{k: (list(v) if isinstance(v, (tuple, np.ndarray)) else v) for k, v in e.items()} for e in o["edges"]],
                                    "pieces_feasible": sum(p["feasible"] for p in pieces_for([o], geom, cfg["arm"], cfg))} for o in objects]
            rep["notes"].append(out["stop"])
            rep["sampler"] = {"ok": False, "stop": out["stop"], "pieces": None}
            return out
        import sys as _sys
        rec = {"stance_search_dir": str(logger.folder), "caller": Path(_sys._getframe(1).f_code.co_filename).stem}     # 2026-12-02 (item 7): who asked for this run (the record's file name)
        logger.start()
        if path_back is not None:                                             # M370: the path-in counts go into the record (the generator writes the record when it finishes; path_stats is updated in place)
            rec["path_in"] = path_stats
            rec["path_in_params"] = {"creep_back_m": float(path_back), "margin_m": cfg["path_in_margin_m"], "heading_err_deg": cfg["path_in_heading_err_deg"]}
        gen = iter_verified_stances(objects, pieces, geom, cfg["arm"], cfg, check, verify, gate=gate, say=say, record_dir=record_dir, base_metric=base_metric, point_labels=labels, rec=rec, seed=seed_s)
        got = next(gen, None)                                 # M301, M302: the first candidate that passes the full check and the dry-run; None when none does
        if path_back is not None and got is None and path_stats["checked"] > 0 and path_stats["passed"] == 0:
            rec["stop"] = "no stance with a clear path in"                     # M370: no drawn candidate has a clear creep-in path
            if rec.get("record_path"):
                write_record(rec, Path(rec["record_path"]))                    # the record file carries the stop reason too
        rep["sampler"] = rec
        if got is not None:
            logger.accept(number_of[got["stance"]])

        if got is None and rec.get("stop") == "no stance with a clear path in":
            out["stop"] = "no stance with a clear path in"
            rep["notes"].append(out["stop"])
            return out
        if got is None:
            out["stop"] = "stance sampler: " + str(rec.get("stop"))
            rep["notes"].append(out["stop"])
            return out
        passed = got["raw"]
        x, y, q, yaw_c = got["stance"][0], got["stance"][1], got["stance"][3], got["stance"][2]      # the chosen stance's own heading (M299 Revision 2; M301: drawn around the midpoint direction)
        lists = {int(t["task"]): list(t["angles"]) for t in (passed.get("task_angle_lists") or []) if t.get("task") is not None}
        tries = [{"xy": [row["x"], row["y"]], "q": row["pedestal"], "full_check_ok": row["ok"], "failed": row["failed"], "reason": row["reason"], "place": res.get("place"),
                  "task_lists": res.get("task_angle_lists"), "score": row["score"], "weight": row["weight"], "sampler_draw": row["draw"]}
                 for row, res in zip(rec["draws"], results)]
        rep["dryrun"] = got["dryrun"]
        nav = _nav_before(segs, steps[0])
        for i in steps[1:]:
            nj = _nav_before(segs, i)
            if nj is not None:
                rep["null_nav"].append(nj)
        place_theta = next((choose_place_angle(lists[int(i)]) for i in steps if targets[i]["primitive"] == "place" and lists.get(int(i))), None)
        run = {"stance": {"xy": (x, y), "q": q, "yaw": yaw_c}, "steps": list(steps), "nav": [nav] if nav is not None else [], "approach_angles": lists,
               "place_theta_deg": place_theta, "surface": targets[steps[0]]["surface"], "counts": None, "score": rec["chosen"]["score"], "full_check": tries,
               "ranked": [], "overlay_run_q": [], "seconds": None}
        rep["runs"].append(run)
        out["task_cfg"] = dict(task_cfg, staging_xy=(float(x), float(y)), staging_yaw=float(yaw_c), pedestal_q=float(q))      # M284: the pedestal the check passed is the one the staging parks at
        out["plan"] = _plan_for_runs(tagged, rep["runs"], {n for r in rep["runs"] for n in r["nav"]})
        if getattr(fc, "pose_ik_log", None):
            from src.full_check import pose_ik_summary
            rep["pose_ik"] = pose_ik_summary(fc.pose_ik_log, fc.cfg["pose_ik_iterations"])
            say(f"[stance] pose IK iterations: {rep['pose_ik']}")
        rep["chosen"] = {"xy": [float(x), float(y)], "yaw": float(yaw_c), "pedestal_q": float(q), "task_cfg_xy": list(task_cfg["staging_xy"]), "task_cfg_q": task_cfg["pedestal_q"]}
        out.update(ok=True)
        return out
    finally:
        base_pose_source.register(belief_previous)            # NAV-12: the belief is for the search only
        fc.__dict__.pop("_solve_stance", None)                # the check's own method again
        logger.set_seeds((rec or {}).get("seed"), FULLCHECK_CFG["seed_pin"])      # M319: the seeds, so that the search can be reproduced
        logger.save()                                         # the three files, also when the search stops early or raises (M313)
        del fc
        gc.collect()
