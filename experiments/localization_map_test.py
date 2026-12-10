"""Tests of the localization map (navigation stage 2; design plan 13.1; decision row M345).

    MUJOCO_GL=egl python experiments/localization_map_test.py [--json PATH]

Exits 0 when every check passes. Checks:
  1 known geometry: the bench legs' cells are occupied, the cells just outside them are free, the wall lines are occupied, and the bench
    top's footprint away from the legs is free;
  2 the distance grid at five known points, against the distance worked out from the scene's box and cylinder geometry (one cell, 0.02 m);
  3 the endpoint check (the pass test, M347): for every usable beam of a noise-free scan (not self-blocked, no return or too close), the
    beam's endpoint is looked up in the distance grid; it must read at most 0.02 m, at the three stage 1 poses and 20 random poses from the
    start mask (information with lidar noise on; the old beam-tracing check is a diagnostic only);
  4 the self-orientation start mask: the three stage 1 poses are inside; a bench leg, a point outside the room and a point closer to a
    wall than the base's half-width are not;
  5 the cache: a second load comes from the cache; a changed cell size rebuilds.
Check 6 (the manual baseline comparison) is run by hand; see the stage report.
"""

import argparse
import json
import math
import shutil
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import lidar_test as lt  # noqa: E402
from src import robot_specs  # noqa: E402
from src.lidar import Lidar, RANGE  # noqa: E402
from src.localization_map import (FREE, OCCUPIED, cell_of, endpoint_distances, fixed_geoms,  # noqa: E402
                                  load_or_build_localization_map, loose_furniture_bodies, predict_ranges)
from src.task_config import TASK_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

RESULTS = []
TEST_CACHE = ROOT / "data" / "logs" / "localization_map_test_cache"
POSES = None  # filled in main(): the three stage 1 poses


def check(name, ok, detail):
    """Records and prints one check."""
    RESULTS.append({"check": name, "pass": bool(ok), "detail": detail})
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def analytic_distance(model, data, geoms, z, px, py):
    """The distance from a point to the nearest surface of the given geoms at height z, worked out from their geometry (not from the map).

    Boxes (axis-aligned in this scene), cylinders and capsules are handled exactly at the plane's height; the point is outside them all.
    """
    p = np.array([px, py, z])
    best = math.inf
    for g in geoms:
        centre = data.geom_xpos[g]
        rot = data.geom_xmat[g].reshape(3, 3)
        local = rot.T @ (p - centre)
        size = model.geom_size[g]
        kind = int(model.geom_type[g])
        corners = centre + (model.geom_aabb[g, :3] + np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]) * model.geom_aabb[g, 3:]) @ rot.T
        if not (corners[:, 2].min() <= z <= corners[:, 2].max()):
            continue
        if kind == 6:  # box
            dx = max(abs(local[0]) - size[0], 0.0)
            dy = max(abs(local[1]) - size[1], 0.0)
            d = math.hypot(dx, dy)
        elif kind in (3, 5):  # capsule / cylinder: radius size[0] around a vertical axis
            d = max(math.hypot(local[0], local[1]) - size[0], 0.0)
        else:  # sphere
            d = max(float(np.linalg.norm(local)) - size[0], 0.0)
        best = min(best, d)
    return best


def check_geometry(maps, model, data):
    """Check 1: the bench legs, the walls and the bench top's footprint."""
    failures = []
    for name, (cx, cy) in [("fl", (-2.0, 0.7)), ("fr", (2.0, 0.7)), ("bl", (-2.0, -0.7)), ("br", (2.0, -0.7))]:
        ix, iy, on = cell_of(maps, (cx, cy))
        occ = on and maps["state"][iy, ix] == OCCUPIED
        out_x = cx - 0.10 * math.copysign(1.0, cx)  # 0.04 m beyond the leg's outer face
        jx, jy, on2 = cell_of(maps, (out_x, cy))
        free = on2 and maps["state"][jy, jx] == FREE
        if not (occ and free):
            failures.append(f"leg {name}: centre occupied {occ}, outside free {free}")
    for label, (x, y) in [("east wall", (5.99, 0.0)), ("west wall", (-5.99, 0.0)), ("north wall", (0.0, 5.99)), ("south wall", (0.0, -5.99))]:
        ix, iy, on = cell_of(maps, (x, y))
        if not (on and maps["state"][iy, ix] == OCCUPIED):
            failures.append(f"{label} not occupied")
    for label, (x, y) in [("bench top, centre", (0.0, 0.0)), ("bench top, right of centre", (1.0, 0.3))]:
        ix, iy, on = cell_of(maps, (x, y))
        if not (on and maps["state"][iy, ix] == FREE):
            failures.append(f"{label} not free")
    check("1 known geometry: leg cells occupied, cells outside the legs free, walls occupied, bench top footprint free",
          not failures, "all as expected" if not failures else "; ".join(failures))


def check_distances(maps, model, data, z, geoms):
    """Check 2: the stored distance at five known points against the geometry, within a fixed 0.02 m (not a cell size)."""
    points = [("1.0 m from the east wall", (4.92, 0.0)), ("between the front legs, 0.7 m out", (0.0, 0.7)),
              ("0.5 m from the front-left leg", (-1.44, 0.7)), ("0.3 m from the south wall", (0.0, -5.62)),
              ("in front of the back counter", (0.0, -2.0))]
    rows, worst = [], 0.0
    for label, (x, y) in points:
        ix, iy, on = cell_of(maps, (x, y))
        stored = float(maps["distance"][iy, ix]) if on else float("nan")
        expected = analytic_distance(model, data, geoms, z, x, y)
        err = abs(stored - expected)
        worst = max(worst, err)
        rows.append(f"{label}: stored {stored:.4f} m, geometry {expected:.4f} m")
    check("2 distance grid: five known points within 0.02 m of the geometry", worst <= 0.02,
          f"worst difference {worst:.4f} m; " + " | ".join(rows))


CABINET_CENTRE = (-4.4, 2.2)  # m: the centre of the storage cabinet (models/scenes/chemistry_lab_beaker_hotplate.xml, body storage_cabinet, solid box
                              # 0.7 x 0.6 m half-size); its nearest face is 0.6 m away, so a field-based start mask would have admitted it (NAV-5)


def check_field_and_cabinet(maps, half_width):
    """Check 4b (field rule, NAV-5): the grid under the rule in the config; and a point deep inside a solid cabinet is not in the start mask."""
    rule = robot_specs.LOCALIZATION_MAP_SPECS["field_rule"]
    ix, iy, on = cell_of(maps, CABINET_CENTRE)
    occupied = on and maps["state"][iy, ix] == OCCUPIED
    depth = float(maps["distance"][iy, ix]) if on else float("nan")
    in_mask = bool(on and maps["start_mask"][iy, ix])
    free_ix, free_iy, free_on = cell_of(maps, (-4.4, 2.2 + 0.6 + 0.3))  # 0.3 m beyond the cabinet's north face: in the room, free
    free_value = float(maps["distance"][free_iy, free_ix]) if free_on else float("nan")
    free_state = bool(free_on and maps["state"][free_iy, free_ix] == FREE)
    ok = occupied and in_mask is False and depth >= 0.5 and rule == maps["meta"]["field_rule"] and free_state and free_value > 0.0
    check("4b cabinet interior: the centre of the storage cabinet is occupied, its field depth is at least 0.5 m, and it is not in the start mask "
          "(the field's depths never count)", ok,
          f"rule {rule}; centre occupied {occupied}, depth {depth:.3f} m, in start mask {in_mask} (base half-width {half_width:.3f} m); "
          f"a free cell 0.3 m beyond the cabinet's north face reads {free_value:.3f} m")


RANDOM_POSE_SEED = 20261126  # the seed of the 20 random poses drawn from the start mask (recorded here and in the report)
RANDOM_POSE_COUNT = 20
NOISE_SEED = 7  # the lidar's noise seed for the noise-on information run
ENDPOINT_TOLERANCE_M = 0.02  # m: a fixed tolerance, the lidar's range noise scale; not a cell size (David, 2026-11-29)


def draw_random_poses(maps, count, seed):
    """Random poses drawn from the self-orientation start mask, with random headings, from a fixed seed. Each is checked to be in the mask."""
    rng = np.random.default_rng(seed)
    mask = maps["start_mask"]
    pick = rng.choice(np.flatnonzero(mask), size=count, replace=False)
    iy, ix = np.unravel_index(pick, mask.shape)
    assert bool(mask[iy, ix].all()), "a random pose was not drawn from the start mask"
    meta = maps["meta"]
    xs = meta["x0"] + (ix + 0.5) * meta["cell_m"]
    ys = meta["y0"] + (iy + 0.5) * meta["cell_m"]
    yaws = rng.uniform(-math.pi, math.pi, count)
    return [(f"random {k + 1:02d}", float(xs[k]), float(ys[k]), float(yaws[k])) for k in range(count)]


def endpoint_rows(maps, sim, poses, base_z, noise):
    """For each pose: the usable beams (RANGE state), the share whose endpoint reads within the tolerance, and the worst endpoint."""
    m, d = sim.model, sim.data
    loose_set = set(loose_furniture_bodies(m))
    loose_geoms = [g for g in range(m.ngeom) if int(m.geom_bodyid[g]) in loose_set]
    rows = []
    for label, x, y, yaw in poses:
        lt.place(sim, x, y, yaw, base_z, TASK_CFG["pedestal_q"])
        lidar = Lidar(m, seed=NOISE_SEED, noise=noise)
        scan = lidar.scan(d)
        dirs = np.stack([np.cos(scan.yaw + lidar.beam_angles), np.sin(scan.yaw + lidar.beam_angles)], axis=1)
        usable_all = scan.states == RANGE
        # DECIDED 2026-12-02 (loose furniture is not in the map): a beam that hits loose furniture has its endpoint off the map by design. Those beams are
        # counted apart (on_loose) and left out of the map check; the lidar still sees them.
        on_loose = usable_all & np.isin(scan.hit_geom, sorted(loose_geoms))
        usable = usable_all & ~on_loose
        measured = scan.ranges if noise else np.where(usable, scan.hit_dist, np.nan)
        values = endpoint_distances(maps, scan.origin[:2], dirs, measured)
        v = values[usable]
        n_usable = int(usable.sum())
        within = int(np.sum(v <= ENDPOINT_TOLERANCE_M + 1e-9))
        row = {"pose": label, "x": x, "y": y, "yaw_deg": math.degrees(yaw), "usable": n_usable, "within": within,
               "share_pct": 100.0 * within / max(n_usable, 1), "on_loose": int(on_loose.sum())}
        if n_usable:
            usable_idx = np.flatnonzero(usable)
            k = int(usable_idx[int(np.argmax(v))])
            row.update(worst_m=float(values[k]), beam_deg=k, hit=m.geom(scan.hit_geom[k]).name, real_m=float(scan.hit_dist[k]))
        rows.append(row)
    return rows


def beam_tracing_diagnostic(maps, sim, poses, base_z):
    """The old check, kept as a diagnostic only: each beam traced through the map, against the noise-free real range. No pass or fail."""
    m, d = sim.model, sim.data
    total_usable = total_agree = 0
    for label, x, y, yaw in poses:
        lt.place(sim, x, y, yaw, base_z, TASK_CFG["pedestal_q"])
        lidar = Lidar(m, seed=1, noise=False)
        scan = lidar.scan(d)
        dirs = np.stack([np.cos(scan.yaw + lidar.beam_angles), np.sin(scan.yaw + lidar.beam_angles)], axis=1)
        predicted = predict_ranges(maps, scan.origin[:2], dirs, lidar.specs["max_range_m"], step=0.002)
        usable = scan.states == RANGE
        agree = usable & np.isfinite(predicted) & (np.abs(predicted - scan.hit_dist) <= ENDPOINT_TOLERANCE_M)
        total_usable += int(usable.sum())
        total_agree += int(agree.sum())
    return {"agree": total_agree, "usable": total_usable, "share_pct": 100.0 * total_agree / max(total_usable, 1)}


def check_endpoints(maps, sim, poses, base_z, label_cell):
    """Check 3 (the pass test): every usable beam's endpoint reads at most 0.02 m in the distance grid, noise-free, at every pose."""
    rows = endpoint_rows(maps, sim, poses, base_z, noise=False)
    bad = [r for r in rows if r["within"] != r["usable"]]
    total_u = sum(r["usable"] for r in rows)
    total_w = sum(r["within"] for r in rows)
    total_loose = sum(r["on_loose"] for r in rows)
    worst = max((r for r in rows if r["usable"]), key=lambda r: r["worst_m"])
    check(f"3 endpoint check ({label_cell} map): every usable beam's endpoint reads at most 0.02 m in the distance grid, at every pose (beams that hit loose furniture are left out: {total_loose})",
          not bad,
          f"{total_w} of {total_u} usable endpoints within 0.02 m over {len(rows)} poses; poses failing: {len(bad)}; worst endpoint "
          f"{worst['worst_m']:.4f} m at {worst['pose']}, beam {worst['beam_deg']} deg, hit {worst['hit']}")
    return rows


def check_start_mask(maps, half_width):
    """Check 4: the self-orientation start mask. The three stage 1 poses are inside; a bench leg, a point outside the room and a point
    closer to a wall than the base's half-width are not."""
    bad = []
    for label, x, y, _ in POSES:
        ix, iy, on = cell_of(maps, (x, y))
        if not (on and maps["start_mask"][iy, ix]):
            bad.append(f"{label} not in the start mask")
    for label, (x, y) in [("bench leg", (-2.0, 0.7)), ("outside the room", (7.0, 0.0)),
                          ("closer to the east wall than the half-width", (5.92 - 0.5 * half_width, 0.0))]:
        ix, iy, on = cell_of(maps, (x, y))
        if on and maps["start_mask"][iy, ix]:
            bad.append(f"{label} wrongly in the start mask")
    check("4 start mask: the three stage 1 poses are inside; a bench leg, a point outside the room and a point closer to a wall than the "
          "half-width are not", not bad, f"base half-width {half_width:.4f} m; " + ("as expected" if not bad else "; ".join(bad)))


def main():
    """Runs the checks; prints a summary; exits 1 if any fails."""
    global POSES
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    t0 = time.time()
    sim = lt.load_task()
    m, d = sim.model, sim.data
    base_z = lt.settle_base_height(sim)
    sx, sy = TASK_CFG["staging_xy"]
    back = TASK_CFG["staging_approach_back_m"]
    POSES = [("staging stance", sx, sy, -math.pi / 2), ("staging approach spot", sx, sy + back, -math.pi / 2),
             ("middle of the room", 0.0, -2.2, 0.0)]
    lt.place(sim, sx, sy, -math.pi / 2, base_z, TASK_CFG["pedestal_q"])
    if TEST_CACHE.exists():
        shutil.rmtree(TEST_CACHE)
    maps, source, build_s = load_or_build_localization_map(m, d, cache_dir=TEST_CACHE)
    meta = maps["meta"]
    z = meta["slice_z_m"]
    geoms = fixed_geoms(m)
    print(f"map: {meta['shape'][1]} x {meta['shape'][0]} cells of {meta['cell_m']} m, x {meta['x0']:.3f} to {meta['x0'] + meta['shape'][1] * meta['cell_m']:.3f} m, "
          f"y {meta['y0']:.3f} to {meta['y0'] + meta['shape'][0] * meta['cell_m']:.3f} m; slice height {z:.4f} m; "
          f"{meta['fixed_geoms']} fixed geoms; source {source} in {build_s:.2f} s", flush=True)
    check_geometry(maps, m, d)
    check_distances(maps, m, d, z, geoms)
    random_poses = draw_random_poses(maps, RANDOM_POSE_COUNT, RANDOM_POSE_SEED)
    all_poses = POSES + random_poses
    print(f"random poses from the start mask: seed {RANDOM_POSE_SEED}, {RANDOM_POSE_COUNT} poses, headings uniform in -180..180 deg", flush=True)
    rows_2cm = check_endpoints(maps, sim, all_poses, base_z, f"{meta['cell_m'] * 100:.0f} cm")
    noise_rows = endpoint_rows(maps, sim, all_poses, base_z, noise=True)
    noise_within = sum(r["within"] for r in noise_rows)
    noise_usable = sum(r["usable"] for r in noise_rows)
    print(f"information only (no pass or fail): with lidar noise on (seed {NOISE_SEED}, sd {robot_specs.LIDAR_SPECS['range_noise_sd_m']} m), "
          f"{noise_within} of {noise_usable} usable endpoints within 0.02 m", flush=True)
    diagnostic = beam_tracing_diagnostic(maps, sim, POSES, base_z)
    print(f"diagnostic only (no pass or fail): the old beam-tracing check on the three stage 1 poses agrees on {diagnostic['agree']} of "
          f"{diagnostic['usable']} usable beams ({diagnostic['share_pct']:.2f} %)", flush=True)
    fallback = None
    check_start_mask(maps, meta["base_half_width_m"])
    check_field_and_cabinet(maps, meta["base_half_width_m"])
    # check 5: the cache
    cache_file = TEST_CACHE / "localization_map.npz"
    t1 = time.time()
    cached_maps, source2, _ = load_or_build_localization_map(m, d, cache_dir=TEST_CACHE)
    cache_s = time.time() - t1
    same = np.array_equal(cached_maps["state"], maps["state"]) and np.array_equal(cached_maps["start_mask"], maps["start_mask"]) \
        and np.array_equal(cached_maps["distance"], maps["distance"])
    check("5 cache: a second load comes from the cache and returns the same grids", source2 == "cache" and same,
          f"source {source2}, load {cache_s:.3f} s (build took {build_s:.2f} s); file {cache_file.stat().st_size / 1e6:.2f} MB")
    # a loose object moved in the running simulation (the scene file is unchanged) must not change the loaded map
    stool = m.body("lab_stool").id
    stool_adr = int(m.jnt_qposadr[int(m.body_jntadr[stool])])
    stool_geom = m.geom("stool_post").id
    before = d.geom_xpos[stool_geom].copy()
    d.qpos[stool_adr] += 0.6
    for _ in range(200):
        mujoco.mj_step(m, d)
    moved_m = float(np.linalg.norm(d.geom_xpos[stool_geom] - before))
    moved_maps, source_moved, _ = load_or_build_localization_map(m, d, cache_dir=TEST_CACHE)
    unchanged = np.array_equal(moved_maps["state"], maps["state"]) and np.array_equal(moved_maps["start_mask"], maps["start_mask"]) \
        and np.array_equal(moved_maps["distance"], maps["distance"])
    check("5 cache: moving a loose object in the running simulation does not change the loaded map (loose furniture is not in the map)",
          source_moved == "cache" and unchanged and moved_m > 0.1,
          f"the lab stool moved {moved_m:.2f} m in the running simulation; source {source_moved}; map identical {unchanged}")
    # the cell size changes the key and rebuilds
    changed = {**robot_specs.LOCALIZATION_MAP_SPECS, "cell_m": 0.03}
    _, source3, build3 = load_or_build_localization_map(m, d, specs=changed, cache_dir=TEST_CACHE)
    check("5 cache: a changed cell size (test copy of the config) rebuilds the maps", source3 == "built",
          f"source {source3} with cell 0.03 m, built in {build3:.2f} s")
    # the field rule changes the key and rebuilds (NAV-5); the other rule is the old field
    other_rule = "surface_distance_only" if robot_specs.LOCALIZATION_MAP_SPECS["field_rule"] != "surface_distance_only" else "two_sided_surface_depth"
    _, source_rule, build_rule = load_or_build_localization_map(m, d, specs={**robot_specs.LOCALIZATION_MAP_SPECS, "field_rule": other_rule},
                                                               cache_dir=TEST_CACHE)
    back_again, source_back, _ = load_or_build_localization_map(m, d, cache_dir=TEST_CACHE)
    check("5 cache: a changed field rule (test copy of the config) rebuilds the maps, and the config's rule rebuilds back",
          source_rule == "built" and source_back == "built" and back_again["meta"]["field_rule"] == robot_specs.LOCALIZATION_MAP_SPECS["field_rule"],
          f"source {source_rule} with rule {other_rule} (built in {build_rule:.2f} s); source {source_back} back to the config's rule")
    # a changed starting position of one loose object in a test copy of the scene does NOT rebuild (loose furniture is not in the map, DECIDED 2026-12-02)
    default_again, _, _ = load_or_build_localization_map(m, d, cache_dir=TEST_CACHE)
    scene_text = (ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml").read_text()
    old_pos = '<body name="lab_stool" pos="0.0 1.6 0.25"'
    assert scene_text.count(old_pos) == 1, "the lab stool's starting position is not as expected in the scene file"
    copy_path = ROOT / "models" / "scenes" / "_localization_test_stool_moved.xml"
    copy_path.write_text(scene_text.replace(old_pos, '<body name="lab_stool" pos="0.9 1.6 0.25"'))
    try:
        sim2 = lt.load_task(cfg={**TASK_CFG, "scene": "models/scenes/_localization_test_stool_moved.xml"})
        m2, d2 = sim2.model, sim2.data
        lt.place(sim2, TASK_CFG["staging_xy"][0], TASK_CFG["staging_xy"][1], -math.pi / 2, base_z, TASK_CFG["pedestal_q"])
        moved_start_maps, source_start, build_start = load_or_build_localization_map(m2, d2, cache_dir=TEST_CACHE)
        # The key hashes the whole model (src/run_record.model_hash), so this copy's different start rebuilds the cache; what must not change is the MAP itself.
        same_map = (np.array_equal(moved_start_maps["state"], default_again["state"]) and np.array_equal(moved_start_maps["start_mask"], default_again["start_mask"])
                    and np.array_equal(moved_start_maps["distance"], default_again["distance"]))
        check("5 cache: changing one loose object's starting position in a test copy of the scene does not change the map (loose furniture is not in the map)",
              same_map,
              f"lab stool start x 0.0 -> 0.9 m in a test copy; source {source_start} (the key covers the whole model, so a rebuild is expected); map identical {same_map}")
    finally:
        copy_path.unlink(missing_ok=True)
    excluded = [m.body(b).name for b in loose_furniture_bodies(m)]
    print("loose furniture, excluded from the map (DECIDED 2026-12-02): " + ", ".join(excluded), flush=True)
    check("6 loose furniture: the map's meta lists the loose bodies it leaves out and the lab stool is one of them",
          "lab_stool" in meta["loose_furniture_excluded"] and len(excluded) > 0,
          f"excluded {', '.join(excluded)}")
    failed = [r["check"] for r in RESULTS if not r["pass"]]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks pass; {time.time() - t0:.1f} s", flush=True)
    if args.json:
        Path(args.json).write_text(json.dumps({"results": RESULTS, "endpoint_rows": rows_2cm, "noise_rows": noise_rows,
                                               "diagnostic": diagnostic, "meta": meta, "build_s": build_s,
                                               "cache_load_s": cache_s, "cache_file_mb": cache_file.stat().st_size / 1e6}, indent=1, default=str))
    if failed:
        print("FAILED: " + "; ".join(failed), flush=True)
        sys.exit(1)
    sys.exit(0)


if __name__ == "__main__":
    main()
