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
from src.odometry import wrap_angle  # noqa: E402
from src.self_orientation import (SelfOrientationLocalizer, clear_circle, cluster_share, good_fit_share,  # noqa: E402
                                  home_sweep_radius_m, kld_guess_count, open_direction)
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

SO = robot_specs.SELF_ORIENTATION_SPECS
RESULTS = []


def check(name, ok, detail):
    RESULTS.append((name, bool(ok)))
    print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


TICK_S = 0.02          # the control tick (150 per second in the sim; the turn is measured per tick)
SCAN_TICKS = 5         # a scan every 5 ticks (10 Hz)


def _tick(t, turn_rad):
    """A control tick of odometry: only the reported turn matters to the procedure (no forward motion)."""
    return SimpleNamespace(time=t, reported_turn_rad=turn_rad, reported_forward_m=0.0, odometry_x_m=0.0, odometry_y_m=0.0,
                           odometry_heading_rad=0.0)


def _run_procedure(so, lidar, sim, ticks, stop_when=None):
    """Feeds the procedure one tick at a time (the reported turn at the commanded rate while it is turning), with a real scan every 5 ticks.
    Returns the number of ticks run. stop_when(so) ends the run early."""
    rate = math.radians(float(SO["turn_rate_deg_s"]))
    for k in range(ticks):
        turn = rate * TICK_S if so.state in ("turn", "face") else 0.0
        t = so.time_s + TICK_S
        so.on_tick(_tick(t, turn))
        scan_now = k % SCAN_TICKS == 0
        if scan_now:
            so.on_scan(lidar.scan(sim.data))
        so.after_tick(scan_now)
        if stop_when is not None and stop_when(so):
            return k + 1
    return ticks


def turn_and_remembered_checks(sim, maps, lidar):
    """Navigation stage 6 checks, no physics: the finish-the-turn path after confidence (Part B2), and the remembered start (guesses around the
    remembered pose, the turn stops at confidence, a full turn without confidence falls back to the full procedure)."""
    import src.self_orientation as SOM
    saved = (SOM.cluster_share, SOM.good_fit_share, SOM.clear_circle)
    full_turn = 2.0 * math.pi
    try:
        # B2: confidence during the turn; the turn goes on to 360 degrees before the handover
        SOM.cluster_share = lambda *a, **k: 1.0
        SOM.good_fit_share = lambda *a, **k: (1.0, 100)
        SOM.clear_circle = lambda lidar_, scan, radius: (True, 9.9)
        so = SOM.SelfOrientation(lidar, maps, sim.model, seed=21)
        ticks_to_confidence = _run_procedure(so, lidar, sim, 10000, stop_when=lambda s: s.confident_time_s is not None)
        conf_turn = so.turn_done_rad
        state_at_conf = so.state
        turn_at_conf_ok = conf_turn < full_turn
        mid = _run_procedure(so, lidar, sim, 300)
        still_turning = so.state == "turn" and so.turn_done_rad < full_turn
        _run_procedure(so, lidar, sim, 10000, stop_when=lambda s: s.state == "confident")
        check("B2 finish-the-turn: confidence during the turn does not hand over; the turn runs to 360 degrees first",
              state_at_conf == "turn" and turn_at_conf_ok and still_turning and so.state == "confident"
              and so.handover_turn_rad is not None and so.handover_turn_rad >= full_turn - 1e-9,
              f"confident at {conf_turn * 180 / math.pi:.1f} deg (state {state_at_conf}), still turning mid-turn {still_turning}, "
              f"handover at {math.degrees(so.handover_turn_rad):.1f} deg, handover after confidence by "
              f"{so.handover_time_s - so.confident_time_s:.2f} s")

        # R1: the remembered start's guesses sit around the remembered pose (sd 0.20 m and 10 degrees, per the config)
        pose = (0.5, -0.3, 0.4)
        loc = SOM.SelfOrientationLocalizer(lidar, maps, seed=31, remembered_pose=pose)
        sd_xy = float(np.std(loc.particles[:, 0]))
        sd_h = math.degrees(float(np.std(loc.particles[:, 2])))
        mean_ok = abs(float(np.mean(loc.particles[:, 0])) - pose[0]) < 0.02 and abs(float(np.mean(loc.particles[:, 1])) - pose[1]) < 0.02
        check("remembered start: guesses around the remembered pose (sd 0.20 m in x and y, 10 degrees in heading, count 5000)",
              mean_ok and abs(sd_xy - SO["remembered_guess_sd_m"]) < 0.01 and abs(sd_h - SO["remembered_guess_sd_deg"]) < 0.5
              and loc.particles.shape[0] == SO["start_guess_count"],
              f"sd x/y {sd_xy:.3f} m (limit {SO['remembered_guess_sd_m']}), sd heading {sd_h:.2f} deg, count {loc.particles.shape[0]}")

        # R2: remembered start, confidence during the turn: the turn stops at once (no 360 degrees)
        SOM.cluster_share = lambda *a, **k: 1.0
        SOM.good_fit_share = lambda *a, **k: (1.0, 100)
        so = SOM.SelfOrientation(lidar, maps, sim.model, seed=41, remembered_pose=pose)
        _run_procedure(so, lidar, sim, 10000, stop_when=lambda s: s.state == "confident")
        check("remembered start: confidence in the turn hands over at once (the turn stops short of 360 degrees)",
              so.state == "confident" and so.remembered_pose is not None and so.handover_turn_rad < full_turn - 0.1
              and so.fallback_time_s is None,
              f"handed over at {math.degrees(so.handover_turn_rad):.1f} deg of turn, fallback {so.fallback_time_s}")

        # R3: remembered start, no confidence in the full turn: fall back to the full self-orientation (whole-map start, normal tries)
        SOM.cluster_share = lambda *a, **k: 0.0
        SOM.good_fit_share = lambda *a, **k: (0.0, 100)
        so = SOM.SelfOrientation(lidar, maps, sim.model, seed=51, remembered_pose=pose)
        _run_procedure(so, lidar, sim, 10000, stop_when=lambda s: s.fallback_time_s is not None)
        fell_back = so.fallback_time_s is not None and so.remembered_pose is None and so.state == "idle" and so.search is None
        turn_back = so.tries_log and so.tries_log[0][2] >= full_turn - 0.05
        SOM.cluster_share = lambda *a, **k: 1.0
        SOM.good_fit_share = lambda *a, **k: (1.0, 100)
        _run_procedure(so, lidar, sim, 2000, stop_when=lambda s: s.search is not None and s.state == "turn")
        whole = so.search is not None and so.search["picks"] and so.tries == 1
        inside = so.search is not None and len(so.search["picks"]) > 0
        check("remembered start: a full turn without confidence falls back to the full self-orientation (whole-map start, then try 1)",
              fell_back and turn_back and bool(whole) and inside,
              f"fallback at {so.fallback_time_s} s, remembered turn {so.tries_log[0][2] * 180 / math.pi if so.tries_log else None} deg, "
              f"whole-map picks {len(so.search['picks']) if so.search else 0}")
    finally:
        SOM.cluster_share, SOM.good_fit_share, SOM.clear_circle = saved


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

    # 3. KLD resampling (LOCATED only): a spread cloud keeps many guesses; a concentrated one falls to the minimum
    loc.phase = "located"
    loc.weights = np.full(loc.count, 1.0 / loc.count)
    loc._resample()
    many = loc.count
    loc.particles = np.tile(np.array([[1.0, 1.0, 0.0]]), (5000, 1)) + np.random.default_rng(3).normal(0, 0.001, (5000, 3))
    loc.weights = np.full(5000, 1.0 / 5000)
    loc._resample()
    check("KLD resampling (located): a spread cloud keeps the maximum count, a concentrated one falls to the minimum",
          many == SO["kld_max_guesses"] and loc.count == SO["kld_min_guesses"], f"spread -> {many}, concentrated -> {loc.count}")

    # 3b. LOST: the resampling keeps the full guess count (no KLD shrinking), and the tolerance while lost is the wide one
    loc.phase = "lost"
    loc.weights = np.full(loc.count, 1.0 / loc.count)
    loc.particles = np.tile(np.array([[1.0, 1.0, 0.0]]), (5000, 1)) + np.random.default_rng(4).normal(0, 0.001, (5000, 3))
    loc._resample()
    check("lost: resampling keeps the full guess count (5000) even for a concentrated cloud",
          loc.count == SO["start_guess_count"], f"count after resampling {loc.count}")
    used = []
    loc._correct_with_sigma = lambda sigma: (used.append(sigma), 0)[1]
    loc.phase = "lost"
    loc._correct()
    loc.phase = "located"
    loc._correct()
    check("hit tolerance: 0.20 m while lost (AMCL's default), the stage 4 0.04 m once located",
          abs(used[0] - SO["lost_hit_sd_m"]) < 1e-12 and abs(used[1] - robot_specs.LOCALIZER_SPECS["hit_sd_m"]) < 1e-12,
          f"tolerances used {used}")
    del loc._correct_with_sigma

    # 3c. the lost <-> located switch: a tight cloud (95 percent within 25 cm and 10 degrees) locates; a spread one returns to lost with 5000 guesses
    rng_t = np.random.default_rng(5)
    loc.phase = "lost"
    loc.particles = np.tile(np.array([[1.0, 1.0, 0.5]]), (3000, 1)) + rng_t.normal(0, 0.02, (3000, 3)) * np.array([1.0, 1.0, 0.1])
    loc.weights = np.full(3000, 1.0 / 3000)
    loc.count = 3000
    loc._update_phase()
    to_located = loc.phase == "located"
    loc.particles = np.stack([rng_t.uniform(-4, 4, 3000), rng_t.uniform(-4, 4, 3000), rng_t.uniform(-math.pi, math.pi, 3000)], axis=1)
    loc.weights = np.full(3000, 1.0 / 3000)
    loc._update_phase()
    back_lost = loc.phase == "lost" and loc.count == SO["start_guess_count"]
    check("phase switch: a tight cloud makes it located; a spread cloud returns it to lost with the full 5000 guesses",
          to_located and back_lost, f"to located {to_located}; back to lost {back_lost} with {loc.count} guesses; switches {loc.phase_log}")

    # 3d. the candidate picks: 0.30 m or 15 degrees apart; a pose closer in both is skipped
    px = np.array([0.0, 0.1, 0.0, 0.0])
    py = np.array([0.0, 0.0, 0.1, 0.0])
    ph = np.array([0.0, math.radians(5.0), math.radians(5.0), math.radians(20.0)])
    sc = np.array([4.0, 3.0, 2.0, 1.0])
    from src.self_orientation import pick_separated
    picks = pick_separated(px, py, ph, sc, 5, 0.30, 15.0)
    check("candidate picks: a close pose (0.1 m and 5 degrees from a better one) is skipped; one 20 degrees away is kept",
          len(picks) == 2 and picks[0][3] == 4.0 and picks[1][3] == 1.0, f"kept scores {[p[3] for p in picks]}")

    # 3e. the whole-map search on a noise-free scan from a grid pose: the scan is predicted from the pose (test-side construction only)
    mask = maps["start_mask"]
    meta = maps["meta"]
    truth = None
    for gx_ in np.arange(-3.0, 3.0, 0.1):
        for gy_ in np.arange(-3.0, 3.0, 0.1):
            ix_ = int(math.floor((gx_ - meta["x0"]) / meta["cell_m"]))
            iy_ = int(math.floor((gy_ - meta["y0"]) / meta["cell_m"]))
            if 0 <= iy_ < mask.shape[0] and 0 <= ix_ < mask.shape[1] and mask[iy_, ix_]:
                truth = (round(float(gx_), 1), round(float(gy_), 1), math.radians(35.0))
                break
        if truth is not None:
            break
    if truth is None:
        check("whole-map search: a grid pose in the start mask is available", False, "no grid pose found")
    else:
        tx, ty, th = truth
        origin = np.array([tx + math.cos(th) * lidar.mount[0] - math.sin(th) * lidar.mount[1],
                           ty + math.sin(th) * lidar.mount[0] + math.cos(th) * lidar.mount[1]])
        dirs = np.stack([np.cos(th + lidar.beam_angles), np.sin(th + lidar.beam_angles)], axis=1)
        pred = predict_ranges(maps, origin, dirs, max_range)
        r_full = np.where(np.isfinite(pred), pred, max_range)
        st_full = np.full(360, RANGE)
        loc.spread_global(5000)
        picks_m, info = loc.whole_map_candidates(r_full, st_full)
        d_best = [math.hypot(p[0] - tx, p[1] - ty) for p in picks_m]
        dh_best = [abs(wrap_angle(p[2] - th)) for p in picks_m]
        hit = [i for i, (dp, dh) in enumerate(zip(d_best, dh_best)) if dp <= 0.10 and math.degrees(dh) <= 5.0]
        check("whole-map search: the search runs and keeps the chunks under 1 GB of traced memory",
              len(picks_m) > 0 and info["peak_bytes"] < 1e9 and info["poses_scored"] > 0,
              f"{info['poses_scored']} poses, {info['positions']} positions, {len(picks_m)} picks, time {info['time_s']:.2f} s, peak "
              f"{info['peak_bytes'] / 1e6:.1f} MB; true pose among the picks: {bool(hit)} (rank {hit[0] + 1 if hit else 'none'})")

    # 3f. the creep corridor and TOO_CLOSE returns: a return just ahead blocks; a far one does not; a too-close object blocks the circle
    half_w = float(maps["meta"]["base_half_width_m"])
    radius, _ = home_sweep_radius_m(m)
    beam_front = int(np.argmin(np.abs(np.angle(np.exp(1j * lidar.beam_angles)))))  # the beam at 0 degrees
    from src.self_orientation import base_half_length_m, forward_clear
    half_l = base_half_length_m(m)
    from src.lidar import TOO_CLOSE
    ahead = SimpleNamespace(ranges=np.full(360, max_range), states=np.zeros(360, int))
    ahead.ranges[beam_front] = 0.1
    ahead.states[beam_front] = RANGE
    fwd_near = forward_clear(lidar, ahead, half_w, half_l, 0.10, 0.10)
    far_ahead = SimpleNamespace(ranges=np.full(360, max_range), states=np.zeros(360, int))
    far_ahead.ranges[beam_front] = 3.0
    far_ahead.states[beam_front] = RANGE
    fwd_far = forward_clear(lidar, far_ahead, half_w, half_l, 0.10, 0.10)
    too_close = SimpleNamespace(ranges=np.full(360, max_range), states=np.zeros(360, int))
    too_close.states[beam_front] = TOO_CLOSE
    circle_tc, nearest_tc = clear_circle(lidar, too_close, radius + 0.05)
    fwd_tc = forward_clear(lidar, too_close, half_w, half_l, 0.10, 0.10)
    check("creep corridor: a return just ahead blocks forward; a far return does not; a too-close object blocks the circle and the forward strip",
          (not fwd_near) and fwd_far and (not circle_tc) and (not fwd_tc),
          f"near return blocks forward {not fwd_near}; far clear {fwd_far}; too-close blocks circle {not circle_tc} (nearest {nearest_tc:.3f} m), forward {not fwd_tc}")
    check("speed while lost: the creep and the retry drive run at 0.15 m/s (config lost_drive_speed_mps)",
          abs(SO["lost_drive_speed_mps"] - 0.15) < 1e-12, f"lost_drive_speed_mps {SO['lost_drive_speed_mps']}")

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

    turn_and_remembered_checks(sim, maps, lidar)

    failed = [name for name, ok in RESULTS if not ok]
    print(f"{len(RESULTS) - len(failed)} of {len(RESULTS)} checks pass (map source {source})", flush=True)
    sys.exit(0 if not failed else 1)


if __name__ == "__main__":
    main()
