"""Tests of the particle filter (navigation stage 4; design plan 13.1; decision rows NAV-3 and NAV-4).

    MUJOCO_GL=egl python experiments/localizer_test.py [--json PATH]

Exits 0 when every pass check passes. The filter tracks from a KNOWN start pose (a stage 4 stand-in; stage 5 replaces it). Its estimate is
logged only.

  A (quick, no physics: nothing is stepped). The scans are synthetic: each beam is ray-marched through the localization map (predict_ranges),
  and the odometry comes from src/odometry.py's sensor fed with the true poses of a planned path.
    A1 standing still: 50 scans, no odometry motion. The estimate is within 1 cm and 0.5 deg of the true pose; zero updates.
    A2 pull-in: the filter starts 5 cm and 2 deg off the true start. A drive (1.0 m, 90 deg left turn, 1.0 m) with realistic odometry error.
       At the last update the estimate is within 2 cm and 1 deg of the true pose at that update.
    A3 replay: the same seeds give bit-identical estimates.
    A4 timing: 200 updates with 500 particles and 60 beams: average and worst time. REPORTED; it passes when all 200 updates run.
  B (kinematics only, no stepping): the share of the filter's beams that hit loose furniture (which the map leaves out), at 50 poses drawn from the
    start mask with random headings. Noise-free scans; the labels come from the ORACLE (the geoms' bodies). REPORTED (average, worst, share of
    poses above 20 percent); no threshold was set for it. It passes when all 50 poses give usable beams.

The test seeds are fixed here, so the checks replay. The filter's own seed is saved in its run's log (stage 4 staging run), not here.
"""

import argparse
import json
import math
import os
import sys
import time
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
if not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402

import lidar_test as lt  # noqa: E402  (the scene loader and the base placement, kinematics only)
from src import robot_specs  # noqa: E402
from src.lidar import Lidar, NO_RETURN, RANGE  # noqa: E402
from src.localization_map import FREE, cell_of, load_or_build_localization_map, predict_ranges, base_rest_height  # noqa: E402
from src import localizer  # noqa: E402
from src.localizer import ParticleLocalizer  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.oracle import loose_furniture_geom_mask  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

RESULTS = []
RESULTS_EXTRA = {}
TICK_S = 0.02                 # s: the control tick of the synthetic drives (the odometry is read every tick)
SCAN_EVERY_TICKS = 15         # a new lidar scan every 15 ticks (0.3 s), the lidar's cadence in the staging runs
STEP_M = 0.004                # m: the straight-line step of the planned path (0.2 m/s at the tick)
TURN_STEP_RAD = math.radians(0.5)
A_ODOMETRY_SEED = 101         # the odometry seed of the A tests (fixed, so they replay)
A_FILTER_SEED = 202           # the filter seed of the A tests
B_SEED = 303                  # the seed of the B pose draw
B_POSES = 50


def check(name, ok, detail):
    """Records and prints one check."""
    RESULTS.append({"check": name, "pass": bool(ok), "detail": detail})
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def lidar_origin(pose, mount):
    """The lidar's world (x, y) for a base pose: the same mount rule as src/localizer.py and src/lidar.py."""
    x, y, h = pose
    return np.array([x + math.cos(h) * mount[0] - math.sin(h) * mount[1], y + math.sin(h) * mount[0] + math.cos(h) * mount[1]])


def synthetic_scan(maps, lidar, pose, time_s):
    """A noise-free scan for a true pose, ray-marched through the localization map (A tests only; no simulator)."""
    origin = lidar_origin(pose, lidar.mount)
    angles = pose[2] + lidar.beam_angles
    directions = np.stack([np.cos(angles), np.sin(angles)], axis=1)
    ranges = predict_ranges(maps, origin, directions, float(lidar.specs["max_range_m"]))
    states = np.where(np.isfinite(ranges), RANGE, NO_RETURN).astype(np.uint8)
    return types.SimpleNamespace(time=time_s, ranges=ranges, states=states)


def distance_at(maps, x, y):
    """The map's distance value at a world point, metres (inf off the grid)."""
    ix, iy, on = cell_of(maps, (x, y))
    return float(maps["distance"][iy, ix]) if on else math.inf


def free_clear(maps, x, y, half_width):
    """True when a world point is on the grid, in the free room, and at least half_width from any fixed geometry."""
    ix, iy, on = cell_of(maps, (x, y))
    return bool(on and maps["state"][iy, ix] == FREE and maps["distance"][iy, ix] >= half_width)


def planned_path(start, plan):
    """The true poses of a planned path: plan is a list of ("forward", metres) or ("turn", radians) legs, sampled every tick."""
    x, y, h = start
    poses = [(x, y, h)]
    for kind, amount in plan:
        if kind == "forward":
            for _ in range(int(round(amount / STEP_M))):
                x += STEP_M * math.cos(h)
                y += STEP_M * math.sin(h)
                poses.append((x, y, h))
        else:
            n = max(1, int(round(abs(amount) / TURN_STEP_RAD)))
            for _ in range(n):
                h = wrap_angle(h + amount / n)
                poses.append((x, y, h))
    return poses


A_PLAN = [("forward", 1.0), ("turn", math.pi / 2), ("forward", 1.0)]


def choose_path(maps, seed):
    """Picks a start pose from the start mask (seeded) whose planned path stays in the free room, clear of the base's half width.

    Returns:
        list: the true poses of the path (the first is the start).
    """
    half = float(maps["meta"]["base_half_width_m"])
    cells = np.argwhere(maps["start_mask"])
    rng = np.random.default_rng(seed)
    x0, y0, cell = float(maps["meta"]["x0"]), float(maps["meta"]["y0"]), float(maps["meta"]["cell_m"])
    for k in rng.permutation(len(cells))[:2000]:
        iy, ix = cells[k]
        start = (x0 + (ix + 0.5) * cell, y0 + (iy + 0.5) * cell, float(rng.uniform(-math.pi, math.pi)))
        path = planned_path(start, A_PLAN)
        if all(free_clear(maps, px, py, half) for px, py, _ in path[::5]):
            return path
    raise RuntimeError("no start pose from the start mask has a clear planned path")


def run_drive(maps, lidar, path, odometry_seed, filter_seed, filter_start, scan_every=SCAN_EVERY_TICKS):
    """Runs the filter along a true path: odometry every tick, a synthetic scan every scan_every ticks. Returns (records, localizer)."""
    sensor = OdometrySensor(None, seed=odometry_seed)
    sensor.reset(*path[0])
    loc = ParticleLocalizer(lidar, maps, filter_start, seed=filter_seed)
    records = []
    for i, pose in enumerate(path):
        time_s = i * TICK_S
        loc.add_odometry(sensor.step_true(time_s, pose[0], pose[1], pose[2]))
        if i % scan_every == 0:
            loc.add_scan(synthetic_scan(maps, lidar, pose, time_s))
        rec = loc.maybe_update()
        if rec is not None:
            records.append((i, rec))
    return records, loc


def pose_error(est_x, est_y, est_h, true_pose):
    """Position error (metres) and heading error (degrees) of an estimate against a true pose."""
    return math.hypot(est_x - true_pose[0], est_y - true_pose[1]), math.degrees(abs(wrap_angle(est_h - true_pose[2])))


def test_a1(maps, lidar, path):
    """A1: standing still, 50 scans, no odometry motion."""
    start = path[0]
    loc = ParticleLocalizer(lidar, maps, start, seed=A_FILTER_SEED)
    sensor = OdometrySensor(None, seed=A_ODOMETRY_SEED)
    sensor.reset(*start)
    updates = 0
    for i in range(50):
        time_s = i * TICK_S
        loc.add_odometry(sensor.step_true(time_s, start[0], start[1], start[2]))
        loc.add_scan(synthetic_scan(maps, lidar, start, time_s))
        if loc.maybe_update() is not None:
            updates += 1
    est = loc.estimate()
    pos_err, head_err = pose_error(est["x_m"], est["y_m"], est["heading_rad"], start)
    check("A1 standing still: 50 scans, estimate within 1 cm and 0.5 deg, zero updates",
          pos_err <= 0.01 and head_err <= 0.5 and updates == 0 and loc.updates == 0,
          f"position error {100 * pos_err:.3f} cm, heading error {head_err:.3f} deg, updates {updates} (scans 50)")


def test_a2(maps, lidar, path):
    """A2: the filter starts 5 cm and 2 deg off and is pulled in by the drive. Returns the records (used by A3)."""
    true_start = path[0]
    offset_start = (true_start[0] + 0.05, true_start[1], wrap_angle(true_start[2] + math.radians(2.0)))
    start_pos, start_head = pose_error(*offset_start, true_start)
    records, loc = run_drive(maps, lidar, path, A_ODOMETRY_SEED, A_FILTER_SEED, offset_start)
    last_i, last = records[-1]
    truth = path[last_i]
    pos_err, head_err = pose_error(last.estimate_x_m, last.estimate_y_m, last.estimate_heading_rad, truth)
    moved = sum(math.hypot(path[k + 1][0] - path[k][0], path[k + 1][1] - path[k][1]) for k in range(len(path) - 1))
    check("A2 pull-in: from 5 cm and 2 deg off, within 2 cm and 1 deg at the last update",
          pos_err <= 0.02 and head_err <= 1.0,
          f"start offset {100 * start_pos:.1f} cm and {start_head:.1f} deg; last update (tick {last_i}, {len(records)} updates, "
          f"{loc.resamples} resamples) error {100 * pos_err:.2f} cm and {head_err:.2f} deg; distance moved {moved:.3f} m")
    return records


def test_a3(maps, lidar, path, first_records):
    """A3: a second run with the same seeds gives bit-identical estimates."""
    offset_start = (path[0][0] + 0.05, path[0][1], wrap_angle(path[0][2] + math.radians(2.0)))
    again, _ = run_drive(maps, lidar, path, A_ODOMETRY_SEED, A_FILTER_SEED, offset_start)
    same = len(again) == len(first_records) and all(
        (a[0] == b[0]) and (a[1].estimate_x_m == b[1].estimate_x_m) and (a[1].estimate_y_m == b[1].estimate_y_m)
        and (a[1].estimate_heading_rad == b[1].estimate_heading_rad) and (a[1].position_spread_m == b[1].position_spread_m)
        for a, b in zip(first_records, again))
    check("A3 replay: the same seeds give identical estimates", same,
          f"{len(again)} updates in the second run, identical to the first: {same}")


def test_a4(maps, lidar, path):
    """A4: timing per update, 500 particles, 60 beams (reported; passes when all 200 updates run)."""
    loc = ParticleLocalizer(lidar, maps, path[0], seed=A_FILTER_SEED)
    scan = synthetic_scan(maps, lidar, path[0], 0.0)
    times = []
    x, y, h = path[0]
    for k in range(200):
        x += 0.06 * math.cos(h)                       # 6 cm of straight motion per update (above the 5 cm spacing)
        loc.add_odometry(types.SimpleNamespace(time=k * TICK_S, reported_forward_m=0.06, reported_turn_rad=0.0,
                                               odometry_x_m=x, odometry_y_m=y, odometry_heading_rad=h))
        loc.add_scan(scan)
        t0 = time.perf_counter()
        rec = loc.maybe_update()
        times.append(time.perf_counter() - t0)
        if rec is None:
            break
    times_ms = np.array(times) * 1000.0
    ok = len(times) == 200 and loc.updates == 200
    check("A4 timing per update (500 particles, 60 beams): reported; passes when all 200 updates run", ok,
          f"average {times_ms.mean():.2f} ms, worst {times_ms.max():.2f} ms over {loc.updates} updates")
    return {"average_ms": float(times_ms.mean()), "worst_ms": float(times_ms.max()), "updates": int(loc.updates)}


BELIEF_CHECK_PARTICLES = 20000   # particles in the believed-model check (no lidar): enough that the Monte Carlo error is well under 10 percent
BELIEF_CHECK_SEED = 707
PULL_IN_SEEDS = [1001 + 37 * k for k in range(20)]  # twenty fixed odometry seeds for the pull-in sweep; the filter's seed is the odometry seed plus 1
BELIEF_TOLERANCE = 0.10


def believed_model_spreads(motions):
    """The believed model alone (no lidar): particles all start at the origin, take the given AMCL motions, and the spreads are measured.

    Returns:
        tuple: (position spread in metres, heading spread in radians) of the particles after the motions.
    """
    specs = {**robot_specs.LOCALIZER_SPECS, "particle_count": BELIEF_CHECK_PARTICLES, "start_spread_xy_m": 0.0, "start_spread_heading_deg": 0.0}
    stub_lidar = types.SimpleNamespace(mount=(0.0, 0.0), beam_angles=np.zeros(360), specs={"beam_count": 360, "max_range_m": 12.0})
    stub_maps = {"distance": np.zeros((1, 1)), "meta": {"x0": 0.0, "y0": 0.0, "cell_m": 1.0, "shape": [1, 1]}}
    loc = ParticleLocalizer(stub_lidar, stub_maps, (0.0, 0.0, 0.0), seed=BELIEF_CHECK_SEED, specs=specs)
    for rot1, trans, rot2, _ in motions:
        loc._predict(rot1, trans, rot2)
    e = loc.estimate()
    return e["position_spread_m"], e["heading_spread_rad"]


def test_believed_model_spreads():
    """The believed model alone, over four reference motions made of real update sequences. Targets are written from the config (the believed
    factor, believed_error_factor, times the injected odometry targets, and the two cross-term targets), not from the derivation. Each measured value must be within 10 percent."""
    od, ls = robot_specs.ODOMETRY_SPECS, robot_specs.LOCALIZER_SPECS
    d_u = float(ls["update_after_moved_m"])
    t_u = math.radians(float(ls["update_after_turned_deg"]))
    drive3 = localizer._straight_drive_motions(float(od["straight_distance_m"]), d_u)
    turn90 = localizer._turn_in_place_motions(math.radians(float(od["turn_angle_deg"])), t_u)
    drive1 = localizer._straight_drive_motions(float(ls["cross_term_drive_m"]), d_u)
    targets = [
        ("3 m straight drive, 5 cm updates: position spread", float(ls["believed_error_factor"]) * float(od["straight_error_sd_m"]), "m", "pos", drive3),
        ("90 degree turn in place, 3 degree updates: heading spread", float(ls["believed_error_factor"]) * float(od["turn_error_sd_deg"]), "deg", "head", turn90),
        ("90 degree turn in place, 3 degree updates: position spread (cross term)", float(ls["believed_cross_turn_position_m"]), "m", "pos", turn90),
        ("1 m drive, 5 cm updates: heading spread (cross term)", float(ls["believed_cross_drive_heading_deg"]), "deg", "head", drive1),
    ]
    rows = []
    cache = {}
    for name, target, unit, kind, motions in targets:
        key = id(motions)
        if key not in cache:
            cache[key] = believed_model_spreads(motions)
        pos, head = cache[key]
        measured = pos if kind == "pos" else math.degrees(head)
        error = abs(measured - target) / target
        ok = error <= BELIEF_TOLERANCE
        rows.append({"motion": name, "target": target, "unit": unit, "measured": measured, "error_fraction": error, "pass": bool(ok)})
        check(f"believed model: {name}: target {target:.4f} {unit}, measured {measured:.4f} {unit} (within 10 percent)", ok,
              f"off by {100 * error:.2f} percent with {BELIEF_CHECK_PARTICLES} particles, no lidar")
    RESULTS_EXTRA["believed_model"] = rows


def test_pull_in_seed_sweep(maps, lidar, path):
    """A2 repeated with twenty odometry seeds (filter seed = odometry seed + 1). Reported per seed and in summary; no pass line for the share.
    The check itself passes when every run makes at least one update."""
    rows = []
    for seed in PULL_IN_SEEDS:
        offset_start = (path[0][0] + 0.05, path[0][1], wrap_angle(path[0][2] + math.radians(2.0)))
        records, _ = run_drive(maps, lidar, path, seed, seed + 1, offset_start)
        if not records:
            rows.append({"seed": seed, "position_cm": float("nan"), "heading_deg": float("nan"), "updates": 0})
            continue
        last_i, last = records[-1]
        pos_err, head_err = pose_error(last.estimate_x_m, last.estimate_y_m, last.estimate_heading_rad, path[last_i])
        rows.append({"seed": seed, "position_cm": 100 * pos_err, "heading_deg": head_err, "updates": len(records)})
    pos = np.array([r["position_cm"] for r in rows])
    head = np.array([r["heading_deg"] for r in rows])
    under = int(np.sum((pos < 2.0) & (head < 1.0)))
    ok = all(r["updates"] > 0 for r in rows)
    check("pull-in over 20 seeds: every run makes updates (the numbers are reported, no pass line for the share)", ok,
          f"median position {np.median(pos):.2f} cm, worst {np.max(pos):.2f} cm; median heading {np.median(head):.3f} deg, worst {np.max(head):.3f} deg; "
          f"under 2 cm and 1 deg: {under} of {len(rows)}")
    RESULTS_EXTRA["pull_in_seeds"] = {"rows": rows, "median_position_cm": float(np.median(pos)), "worst_position_cm": float(np.max(pos)),
                                      "median_heading_deg": float(np.median(head)), "worst_heading_deg": float(np.max(head)),
                                      "under_2cm_and_1deg": under, "runs": len(rows)}


def test_b(sim, maps):
    """B: the loose-furniture share at 50 poses from the start mask (noise-free scans, ORACLE labels). Reported."""
    m, d = sim.model, sim.data
    lidar = Lidar(m, seed=B_SEED, noise=False)
    loose = loose_furniture_geom_mask(m)
    stride = int(robot_specs.LOCALIZER_SPECS["beam_stride"])
    beams = np.arange(0, lidar.specs["beam_count"], stride)
    cells = np.argwhere(maps["start_mask"])
    rng = np.random.default_rng(B_SEED)
    chosen = cells[rng.choice(len(cells), size=B_POSES, replace=False)]
    base_z = base_rest_height(m)
    x0, y0, cell = float(maps["meta"]["x0"]), float(maps["meta"]["y0"]), float(maps["meta"]["cell_m"])
    shares = []
    usable_total = 0
    for iy, ix in chosen:
        pose = (x0 + (ix + 0.5) * cell, y0 + (iy + 0.5) * cell, float(rng.uniform(-math.pi, math.pi)))
        lt.place(sim, pose[0], pose[1], pose[2], base_z, TASK_CFG["pedestal_q"])
        scan = lidar.scan(d)
        idx = beams[np.asarray(scan.states)[beams] == RANGE]
        usable_total += idx.size
        shares.append(float(np.mean(loose[np.asarray(scan.hit_geom)[idx]])) if idx.size else float("nan"))
    shares = np.array(shares)
    ok = bool(np.all(np.isfinite(shares)))
    average = float(np.nanmean(shares))
    worst = float(np.nanmax(shares))
    above = float(np.mean(shares > 0.20))
    check("B loose-furniture share at 50 start-mask poses: reported (no threshold set)", ok,
          f"average {100 * average:.2f} %, worst {100 * worst:.2f} %, poses above 20 %: {100 * above:.1f} % "
          f"({int(np.sum(shares > 0.20))} of {B_POSES}); usable beams {usable_total} of {B_POSES * beams.size}")
    return {"average_share": average, "worst_share": worst, "share_of_poses_above_20pct": above, "pose_shares": shares.tolist(),
            "beams_per_pose": int(beams.size), "poses": B_POSES, "seed": B_SEED}


def main():
    """Runs A1 to A4 and B; prints a summary; writes the JSON if asked; exits 1 if a pass check fails."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=None, help="write the results here as JSON")
    args = ap.parse_args()
    t0 = time.time()
    sim = lt.load_task()
    m, d = sim.model, sim.data
    maps, source, build_s = load_or_build_localization_map(m, d)
    print(f"map: {maps['meta']['shape'][1]} x {maps['meta']['shape'][0]} cells, source {source}, build {build_s:.2f} s", flush=True)
    lidar = Lidar(m, seed=0, noise=False)
    path = choose_path(maps, seed=A_FILTER_SEED)
    print(f"path: start ({path[0][0]:.3f}, {path[0][1]:.3f}) heading {math.degrees(path[0][2]):.1f} deg, {len(path)} ticks", flush=True)

    test_believed_model_spreads()
    test_a1(maps, lidar, path)
    first = test_a2(maps, lidar, path)
    test_a3(maps, lidar, path, first)
    test_pull_in_seed_sweep(maps, lidar, path)
    timing = test_a4(maps, lidar, path)
    share = test_b(sim, maps)

    passed = sum(1 for r in RESULTS if r["pass"])
    print(f"{passed} of {len(RESULTS)} checks pass ({time.time() - t0:.1f} s)", flush=True)
    if args.json:
        Path(args.json).write_text(json.dumps({"checks": RESULTS, "extra": RESULTS_EXTRA, "timing": timing, "loose_share": share}, indent=1, default=str))
    return all(r["pass"] for r in RESULTS)


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
