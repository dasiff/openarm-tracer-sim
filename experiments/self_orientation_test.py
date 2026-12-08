"""Quick checks of the self-orientation pieces (navigation stage 5; src/self_orientation.py; no physics stepped).

    python experiments/self_orientation_test.py

Each check prints PASS or FAIL. The exit code is 0 when all pass. The study with the random starts, the error levels, the kidnap test,
the blocked turn and the timing is experiments/self_orientation_check.py.
"""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import numpy as np  # noqa: E402

import lidar_test as lt  # noqa: E402
from src import robot_specs  # noqa: E402
from src.lidar import Lidar, RANGE  # noqa: E402
from src.localization_map import load_or_build_localization_map, predict_ranges  # noqa: E402
from src.self_orientation import (SelfOrientationLocalizer, clear_circle, cluster_share, good_fit_share,  # noqa: E402
                                  home_sweep_radius_m, kld_guess_count, open_direction)

SO = robot_specs.SELF_ORIENTATION_SPECS
RESULTS = []


def check(name, ok, detail):
    RESULTS.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def main():
    sim = lt.load_task()
    m = sim.model
    maps, source, _ = load_or_build_localization_map(m, sim.data)
    lidar = Lidar(m, seed=1, noise=False)
    max_range = float(lidar.specs["max_range_m"])

    # 1. KLD bound: the formula at known k, the clamps, and monotone in k
    z = 2.3263478740408408  # the 0.99 normal quantile
    k = 60
    a = 2.0 / (9.0 * (k - 1))
    expect = math.ceil((k - 1) / (2 * 0.05) * (1 - a + math.sqrt(a) * z) ** 3)
    check("KLD bound at k=60 matches the formula (pf_err 0.05, pf_z 0.99)", kld_guess_count(k) == expect, f"bound {kld_guess_count(k)}, formula {expect}")
    check("KLD bound: one occupied bin gives the minimum", kld_guess_count(1) == SO["kld_min_guesses"], f"{kld_guess_count(1)}")
    check("KLD bound: a very spread cloud is capped at the maximum", kld_guess_count(5000) == SO["kld_max_guesses"], f"{kld_guess_count(5000)}")
    vals = [kld_guess_count(kk) for kk in range(2, 400, 7)]
    check("KLD bound grows with the occupied bins (never falls as k rises)", all(b >= a_ for a_, b in zip(vals[:-1], vals[1:])), f"{vals[0]} .. {vals[-1]}")

    # 2. the global start: every guess in the start mask, headings in range, the count set
    loc = SelfOrientationLocalizer(lidar, maps, seed=11)
    ix = np.floor((loc.particles[:, 0] - maps["meta"]["x0"]) / maps["meta"]["cell_m"]).astype(int)
    iy = np.floor((loc.particles[:, 1] - maps["meta"]["y0"]) / maps["meta"]["cell_m"]).astype(int)
    inside = bool(np.all(maps["start_mask"][iy, ix]))
    headings_ok = bool(np.all(np.abs(loc.particles[:, 2]) <= math.pi + 1e-9))
    check("global start: all 5000 guesses lie in the start mask with headings in -pi..pi",
          loc.count == 5000 and inside and headings_ok, f"count {loc.count}, all in mask {inside}, headings ok {headings_ok}")

    # 3. KLD resampling: a spread cloud keeps many guesses; a concentrated one falls to the minimum
    loc.weights = np.full(loc.count, 1.0 / loc.count)
    loc._resample()
    many = loc.count
    loc.particles = np.tile(np.array([[1.0, 1.0, 0.0]]), (5000, 1)) + np.random.default_rng(3).normal(0, 0.001, (5000, 3))
    loc.weights = np.full(5000, 1.0 / 5000)
    loc._resample()
    check("KLD resampling: a spread cloud keeps the maximum count, a concentrated one falls to the minimum",
          many == SO["kld_max_guesses"] and loc.count == SO["kld_min_guesses"], f"spread -> {many}, concentrated -> {loc.count}")

    # 4. the clear circle: the radius from the model, a near return blocks, a far return does not
    radius, detail = home_sweep_radius_m(m)
    check("clear circle radius is computed from the model (a positive radius with a named limiting geom)",
          radius > 0.2 and detail["limit_geom"] != "none", f"radius {radius:.4f} m, limiting geom {detail['limit_geom']}, shapes {detail['geoms_by_shape']}")
    near = SimpleNamespace(ranges=np.full(360, max_range), states=np.zeros(360, int))
    beam_front = int(np.argmin(np.abs(np.angle(np.exp(1j * lidar.beam_angles)))))  # the beam at 0 degrees
    near.ranges[beam_front] = 0.1
    near.states[beam_front] = RANGE
    blocked, nearest = clear_circle(lidar, near, radius + 0.05)
    far = SimpleNamespace(ranges=np.full(360, max_range), states=np.zeros(360, int))
    far.ranges[beam_front] = max_range - 1.0
    far.states[beam_front] = RANGE
    clear, _ = clear_circle(lidar, far, radius + 0.05)
    check("clear circle: a return inside the circle refuses the turn; a far return allows it",
          (not blocked) and clear, f"near return blocks {not blocked} ({nearest:.3f} m); far return clear {clear}")

    # 5. the open direction: the longest return among the clear directions
    scan = SimpleNamespace(ranges=np.full(360, 2.0), states=np.full(360, RANGE))
    front = int(np.argmin(np.abs(np.angle(np.exp(1j * lidar.beam_angles)))))
    scan.ranges[front] = 0.5          # a wall 0.5 m ahead blocks the front corridor
    scan.states[front] = RANGE
    scan.ranges[(front + 180) % 360] = 11.0   # the far back is open and long
    idx, angle, reach = open_direction(lidar, scan, 0.31, 0.6, 0.5, 0.10, max_range)
    check("open direction: skips the blocked front and takes the longest clear return",
          idx is not None and idx != front and abs(reach - 11.0) < 1e-9, f"beam {idx}, angle {math.degrees(angle):.1f} deg, range {reach}")

    # 6. the confidence functions on the map: a scan predicted from a pose fits that pose; a corrupted scan does not
    pose = (-4.0, -1.0, 0.7)
    origin = np.array([pose[0] + math.cos(pose[2]) * lidar.mount[0] - math.sin(pose[2]) * lidar.mount[1],
                       pose[1] + math.sin(pose[2]) * lidar.mount[0] + math.cos(pose[2]) * lidar.mount[1]])
    dirs = np.stack([np.cos(pose[2] + lidar.beam_angles), np.sin(pose[2] + lidar.beam_angles)], axis=1)
    predicted = predict_ranges(maps, origin, dirs, max_range)
    good = SimpleNamespace(ranges=np.where(np.isfinite(predicted), predicted, max_range), states=np.full(360, RANGE))
    share_good, n_good = good_fit_share(maps, lidar, pose, good)
    bad_ranges = good.ranges.copy()
    bad_ranges[::2] += 0.5
    bad = SimpleNamespace(ranges=bad_ranges, states=np.full(360, RANGE))
    share_bad, _ = good_fit_share(maps, lidar, pose, bad)
    check("good fit: a scan predicted from the pose fits it (share 1.0), half the beams off by 0.5 m fail (share about 0.5)",
          share_good >= 0.99 and 0.4 <= share_bad <= 0.6, f"predicted scan share {share_good:.3f} over {n_good} beams; corrupted share {share_bad:.3f}")
    parts = np.tile(np.array([[pose[0], pose[1], pose[2]]]), (100, 1))
    parts[:50] += np.array([0.20, 0.0, 0.0])
    cs_one = cluster_share(parts, np.full(100, 0.01), pose)
    check("cluster share: all guesses at the pose give 1.0; half of them 20 cm away give 0.5",
          abs(cluster_share(np.tile(np.array([[pose[0], pose[1], pose[2]]]), (100, 1)), np.full(100, 0.01), pose) - 1.0) < 1e-9
          and abs(cs_one - 0.5) < 1e-9, f"cluster share with the far half {cs_one:.3f}")

    failed = [name for name, ok in RESULTS if not ok]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks pass (map source {source})", flush=True)
    sys.exit(0 if not failed else 1)


if __name__ == "__main__":
    main()
