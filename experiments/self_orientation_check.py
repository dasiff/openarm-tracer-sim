"""Self-orientation study (navigation stage 5): random starts, error levels, false confidence, look-alikes, lost-again (kidnap), blocked turn and timing.

    python experiments/self_orientation_check.py --out <output folder> [--starts N] [--skip-kidnap] [--skip-timing]

No physics is stepped. The robot is placed kinematically at each true pose (lidar_test.place, mj_forward only), a lidar scan with noise is cast
from it at 10 Hz (every 5 control ticks of 0.02 s), and the odometry is synthesised from the true motion at the chosen error level. The turns
and the 0.5 m retry drive are moved kinematically: a turn at 15 degrees per second, a drive at NAV_CFG desired_linear_vel (0.3 m/s).

The ORACLE (this script only) reads the true pose to score the results. The procedure itself (src/self_orientation.py) never sees it.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import lidar_test as lt  # noqa: E402
import localizer_test as LT  # noqa: E402
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.self_orientation import SelfOrientation, home_sweep_radius_m  # noqa: E402
from src.task_config import NAV_CFG, TASK_CFG  # noqa: E402

TICK_S = LT.TICK_S
SCAN_TICKS = 5                 # a scan every 5 control ticks: 10 Hz at the 0.02 s tick
MAX_TICKS = 8000               # a safety cap per run (160 s); a full procedure needs about 3 turns of 24 s and 2 drives
POS_PASS_M = 0.10              # a confident handover within this and the heading limit is "right" (the false-confidence test)
HEAD_PASS_DEG = 5.0
DRIVE_SPEED_MPS = float(NAV_CFG["desired_linear_vel"])
TURN_RATE = math.radians(float(robot_specs.SELF_ORIENTATION_SPECS["turn_rate_deg_s"]))
START_SEED = 20261208          # the seed of the random start poses
RESULTS = []


def level_specs(level):
    """The odometry specs with this error level (the bias and the random error of ODOMETRY_SPECS, as the level says)."""
    return {**robot_specs.ODOMETRY_SPECS, "odometry_error_level": level}


def sample_starts(maps, count, seed):
    """Start poses drawn from the start mask: a random mask cell, a random point in it, a random heading (seeded)."""
    rng = np.random.default_rng(seed)
    mask = maps["start_mask"]
    pick = rng.choice(np.flatnonzero(mask), size=count, replace=False)
    iy, ix = np.unravel_index(pick, mask.shape)
    meta = maps["meta"]
    jitter = rng.random((count, 2)) - 0.5
    xs = meta["x0"] + (ix + 0.5 + jitter[:, 0]) * meta["cell_m"]
    ys = meta["y0"] + (iy + 0.5 + jitter[:, 1]) * meta["cell_m"]
    hs = rng.uniform(-math.pi, math.pi, count)
    return [(float(xs[k]), float(ys[k]), float(hs[k])) for k in range(count)]


class Rig:
    """The robot, kinematic: its true pose, its odometry sensor, its lidar and the procedure. step() moves it one control tick."""

    def __init__(self, sim, maps, base_z, start, seeds, level="realistic", so_specs=None):
        self.sim, self.maps, self.base_z = sim, maps, base_z
        self.x, self.y, self.h = start
        odo_seed, lidar_seed, filter_seed = seeds
        self.sensor = OdometrySensor(None, seed=odo_seed, specs=level_specs(level))
        self.sensor.reset(self.x, self.y, self.h)
        self.lidar = Lidar(sim.model, seed=lidar_seed, noise=True)
        self.so = SelfOrientation(self.lidar, maps, sim.model, seed=filter_seed, so_specs=so_specs)
        self.t = 0
        self.true_turn = 0.0
        self.true_forward = 0.0
        self.turn_commands = 0
        self.timed = []             # the seconds each filter update took
        original = self.so.loc.maybe_update

        def timed_update():
            t0 = time.perf_counter()
            record = original()
            if record is not None:
                self.timed.append(time.perf_counter() - t0)
            return record
        self.so.loc.maybe_update = timed_update

    def step(self, true_pose=None, odo_pose=None):
        """One control tick. Without true_pose the robot follows the procedure's command; with it, the test places the robot (a path).
        odo_pose, when given, is what the odometry sensor reads (the kidnap test: the odometry does not see the teleport)."""
        if true_pose is None:
            kind, value = self.so.command()
            if kind == "turn":
                self.h = wrap_angle(self.h + value * TICK_S)
                self.true_turn += abs(value * TICK_S)
                self.turn_commands += 1
            elif kind == "drive":
                self.x += value * TICK_S * math.cos(self.h)
                self.y += value * TICK_S * math.sin(self.h)
                self.true_forward += abs(value * TICK_S)
        else:
            self.x, self.y, self.h = true_pose
        odo = odo_pose if odo_pose is not None else (self.x, self.y, self.h)
        tick = self.sensor.step_true(self.t * TICK_S, odo[0], odo[1], odo[2])
        self.so.on_tick(tick)
        scan_now = self.t % SCAN_TICKS == 0
        if scan_now:
            lt.place(self.sim, self.x, self.y, self.h, self.base_z, TASK_CFG["pedestal_q"])
            self.so.on_scan(self.lidar.scan(self.sim.data))
        self.so.after_tick(scan_now)
        self.t += 1
        return scan_now


def error_to_truth(est, true_pose):
    """Position error (m) and heading error (degrees) of an estimate against the true pose (ORACLE)."""
    pos = math.hypot(est[0] - true_pose[0], est[1] - true_pose[1])
    head = abs(math.degrees(wrap_angle(est[2] - true_pose[2])))
    return pos, head


def run_random(sim, maps, base_z, index, start, seeds, level):
    """One self-orientation run from a random start (no tracking afterwards). The handover (or the stop) is scored by the ORACLE."""
    rig = Rig(sim, maps, base_z, start, seeds, level=level)
    handover = None
    while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
    so = rig.so
    if so.state == "confident":
        handover = (so.confident_estimate, (rig.x, rig.y, rig.h))
        pos_err, head_err = error_to_truth(so.confident_estimate, (rig.x, rig.y, rig.h))
    else:
        est = rig.so.loc.estimate()
        pos_err, head_err = error_to_truth((est["x_m"], est["y_m"], est["heading_rad"]), (rig.x, rig.y, rig.h))
    first = so.first_scan_time_s if so.first_scan_time_s is not None else 0.0
    confident = so.state == "confident"
    wrong = confident and (pos_err > POS_PASS_M or head_err > HEAD_PASS_DEG)
    row = {
        "index": index, "level": level, "seeds": list(seeds),
        "start_xy_h_deg": [round(start[0], 3), round(start[1], 3), round(math.degrees(start[2]), 1)],
        "status": so.status, "reason": so.reason, "confident": confident,
        "tries": so.tries, "time_to_confidence_s": round(so.confident_time_s - first, 2) if confident else None,
        "run_time_s": round(rig.t * TICK_S, 2),
        "true_turn_deg": round(math.degrees(rig.true_turn), 1), "reported_turn_deg": round(math.degrees(so.total_turn_rad), 1),
        "pos_err_cm": round(100 * pos_err, 2), "head_err_deg": round(head_err, 3),
        "clear_passed": bool(so.clear_nearest_m is not None and so.clear_nearest_m > so.clear_radius_m),
        "clear_nearest_m": None if so.clear_nearest_m is None else round(so.clear_nearest_m, 3),
        "open_choices": [(int(t), round(math.degrees(a), 1), round(r, 2)) for t, a, r in so.open_choices],
        "wrong_confidence": bool(wrong),
        "cluster_updates": [(t, st, n, c) for t, st, n, c in so.cluster_log],
        "max_clusters": max([n for _, _, n, _ in so.cluster_log], default=0),
        "guess_count_per_resample": [c for _, c in so.loc.kld_resamples_counts[-5:]],
        "update_s_mean": float(np.mean(rig.timed)) if rig.timed else None,
        "update_s_max": float(np.max(rig.timed)) if rig.timed else None,
    }
    if so.state == "stopped" and so.guess_snapshot is not None:
        out = Path(ARGS.out) / f"guesses_{level}_{index:02d}.npz"
        np.savez(out.with_suffix(".tmp.npz"), particles=so.guess_snapshot[0], weights=so.guess_snapshot[1])
        Path(out.with_suffix(".tmp.npz")).replace(out)
        row["guesses_file"] = out.name
    return row


def clear_radius_report(model):
    radius, detail = home_sweep_radius_m(model)
    return {"sweep_radius_m": round(radius, 4), "clear_radius_m": round(radius + float(robot_specs.SELF_ORIENTATION_SPECS["clear_circle_margin_m"]), 4),
            **detail}


def run_kidnap(sim, maps, base_z, start, seeds):
    """Track along an A2-shaped drive after a handover; at 1 m, teleport 1 m sideways and 45 degrees (the odometry does not see it).
    Count the scans until lost-again fires, then start self-orientation again from where the robot stopped."""
    rig = Rig(sim, maps, base_z, start, seeds, level="realistic")
    while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
    out = {"handover_state": rig.so.state, "handover_reason": rig.so.reason}
    if rig.so.state != "confident":
        out["note"] = "no handover from the start pose, so no kidnap test"
        return out
    x0, y0, h0 = rig.x, rig.y, rig.h
    plan = LT.planned_path((x0, y0, h0), LT.A_PLAN)
    half = float(maps["meta"]["base_half_width_m"])
    out["path_clear"] = all(LT.free_clear(maps, x, y, half) for x, y, _ in plan[::5])
    cum = np.cumsum([0.0] + [math.hypot(plan[i][0] - plan[i - 1][0], plan[i][1] - plan[i - 1][1]) for i in range(1, len(plan))])
    k0 = int(np.argmax(cum >= 1.0 - 1e-9))
    px, py, ph = plan[k0]
    qx, qy, qh = px + (-math.sin(ph)) * 1.0, py + math.cos(ph) * 1.0, wrap_angle(ph + math.radians(45.0))
    rig.so.start_tracking()
    lost_at = None
    scans_after = 0
    false_lost_before = False
    for i, (tx, ty, th) in enumerate(plan):
        if i < k0:
            true = (tx, ty, th)
        else:
            dx, dy = tx - px, ty - py
            rel_x = math.cos(ph) * dx + math.sin(ph) * dy
            rel_y = -math.sin(ph) * dx + math.cos(ph) * dy
            rel_h = wrap_angle(th - ph)
            true = (qx + math.cos(qh) * rel_x - math.sin(qh) * rel_y, qy + math.sin(qh) * rel_x + math.cos(qh) * rel_y, wrap_angle(qh + rel_h))
        scan_now = rig.step(true_pose=true, odo_pose=(tx, ty, th))
        if i >= k0 and scan_now:
            scans_after += 1
        if rig.so.state == "lost":
            lost_at = i
            break
    if lost_at is None:
        out["lost_again"] = False
        out["note"] = "lost-again did not fire on the drive"
        return out
    false_lost_before = lost_at < k0
    out.update({"kidnap_at_m": 1.0, "true_kidnapped_xy_h_deg": [round(qx, 3), round(qy, 3), round(math.degrees(qh), 1)],
                "lost_again": True, "false_lost_before_kidnap": bool(false_lost_before),
                "scans_after_kidnap_to_lost": scans_after if not false_lost_before else None,
                "seconds_after_kidnap_to_lost": round(scans_after * SCAN_TICKS * TICK_S, 2) if not false_lost_before else None})
    # start again where the robot stands (the odometry starts a new reference: the teleport is not motion)
    from src.self_orientation import SelfOrientation as SO2
    rig.sensor.reset(rig.x, rig.y, rig.h)
    rig.so = SO2(rig.lidar, maps, sim.model, seed=seeds[2] + 1000)
    original = rig.so.loc.maybe_update

    def timed_update():
        t0 = time.perf_counter()
        record = original()
        if record is not None:
            rig.timed.append(time.perf_counter() - t0)
        return record
    rig.so.loc.maybe_update = timed_update
    t_restart = rig.t
    while rig.t < t_restart + MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
    if rig.so.state == "confident":
        pos_err, head_err = error_to_truth(rig.so.confident_estimate, (rig.x, rig.y, rig.h))
        out.update({"self_orientation_after_lost": "confident", "tries": rig.so.tries,
                    "final_pos_err_cm": round(100 * pos_err, 2), "final_head_err_deg": round(head_err, 3),
                    "recovered": bool(pos_err <= POS_PASS_M and head_err <= HEAD_PASS_DEG)})
    else:
        out.update({"self_orientation_after_lost": rig.so.status, "reason": rig.so.reason, "recovered": False})
    return out


def run_blocked(sim_box, maps, base_z, start, seeds):
    """A test-only box inside the clear circle: the check must refuse to turn."""
    rig = Rig(sim_box, maps, base_z, start, seeds, level="realistic")
    while rig.t < 200 and rig.so.state not in ("confident", "stopped", "turn", "face", "drive"):
        rig.step()
    return {"status": rig.so.status, "reason": rig.so.reason, "turn_commands": rig.turn_commands,
            "clear_nearest_m": None if rig.so.clear_nearest_m is None else round(rig.so.clear_nearest_m, 3),
            "clear_radius_m": round(rig.so.clear_radius_m, 3), "refused": rig.so.state == "stopped" and rig.so.reason == "no clear circle to turn in"
            and rig.turn_commands == 0}


def make_box_scene(start):
    """A copy of the scene with one test-only box 0.40 m to the left of the start pose (90 degrees from its heading), inside the clear circle
    (the scene file is not changed). Not ahead: the lidar mount is 0.347 m ahead of the base origin and drops returns nearer than 0.15 m, so a box
    ahead within 0.50 m of the origin is never seen; behind, the robot's own chassis blocks the rays. Sideways the box is seen as range returns.
    The box is 1.0 m tall, so it crosses the scan plane."""
    scene_path = ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml"
    text = scene_path.read_text()
    x, y, h = start
    side = h + math.pi / 2
    bx, by = x + 0.40 * math.cos(side), y + 0.40 * math.sin(side)
    body = (f'<body name="self_orientation_test_box" pos="{bx:.4f} {by:.4f} 0.5">'
            f'<geom name="self_orientation_test_box_geom" type="box" size="0.05 0.05 0.5" rgba="1 0 0 1"/></body>')
    assert text.count("</worldbody>") == 1
    copy = ROOT / "models" / "scenes" / "_self_orientation_test_box.xml"
    copy.write_text(text.replace("</worldbody>", body + "\n  </worldbody>"))
    return copy


def main():
    global ARGS
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--starts", type=int, default=20)
    ap.add_argument("--skip-kidnap", action="store_true")
    ap.add_argument("--skip-timing", action="store_true")
    ap.add_argument("--json", default=None)
    ARGS = ap.parse_args()
    out = Path(ARGS.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = clear_radius_report(sim.model)
    print(f"map source {source}; home sweep radius {radius['sweep_radius_m']} m (limit geom {radius['limit_geom']}); "
          f"clear circle {radius['clear_radius_m']} m; geoms {radius['geoms_by_shape']}", flush=True)
    starts = sample_starts(maps, ARGS.starts, START_SEED)
    report = {"map_source": source, "radius": radius, "starts": [list(s) for s in starts], "random": [], "levels": [], "kidnap": None,
              "blocked": None, "timing": None}
    for k, start in enumerate(starts):
        seeds = (7000 + k, 8000 + k, 9000 + k)
        row = run_random(sim, maps, base_z, k, start, seeds, "realistic")
        report["random"].append(row)
        print(f"random {k:02d}: confident {row['confident']} tries {row['tries']} time {row['time_to_confidence_s']} s "
              f"turn {row['true_turn_deg']} deg; pos {row['pos_err_cm']} cm head {row['head_err_deg']} deg; clear {row['clear_passed']} "
              f"({row['status']}{' / ' + row['reason'] if row['reason'] else ''}); wrong {row['wrong_confidence']}; max clusters {row['max_clusters']}", flush=True)
    for level in ("none", "harsh"):
        for k in range(min(5, len(starts))):
            seeds = (7100 + k, 8100 + k, 9100 + k)
            row = run_random(sim, maps, base_z, k, starts[k], seeds, level)
            report["levels"].append(row)
            print(f"{level:6s} {k:02d}: confident {row['confident']} tries {row['tries']} time {row['time_to_confidence_s']} s "
                  f"turn {row['true_turn_deg']} deg; pos {row['pos_err_cm']} cm head {row['head_err_deg']} deg; clear {row['clear_passed']}; "
                  f"wrong {row['wrong_confidence']}", flush=True)
    if not ARGS.skip_kidnap:
        kidnap_start = None
        for k, start in enumerate(starts):
            if report["random"][k]["clear_passed"]:
                kidnap_start = (k, start)
                break
        if kidnap_start is None:
            report["kidnap"] = {"note": "no random start passed the clear-circle check"}
        else:
            report["kidnap"] = run_kidnap(sim, maps, base_z, kidnap_start[1], (6100, 6200, 6300))
            report["kidnap"]["start_index"] = kidnap_start[0]
            print("kidnap:", {k: v for k, v in report["kidnap"].items() if k != "note"}, flush=True)
    copy = None
    try:
        box_start = starts[0]
        copy = make_box_scene(box_start)
        sim_box = lt.load_task(cfg={**TASK_CFG, "scene": str(copy.relative_to(ROOT))})
        report["blocked"] = run_blocked(sim_box, maps, base_z, box_start, (5100, 5200, 5300))
        print("blocked:", report["blocked"], flush=True)
    finally:
        if copy is not None:
            copy.unlink(missing_ok=True)
    if not ARGS.skip_timing:
        timing = {}
        for n in (5000, 500):
            specs = {**robot_specs.SELF_ORIENTATION_SPECS, "start_guess_count": n, "kld_min_guesses": n, "kld_max_guesses": n}
            rig = Rig(sim, maps, base_z, starts[1], (5200, 5300, 5400), level="realistic", so_specs=specs)
            while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
                rig.step()
            timing[str(n)] = {"updates": len(rig.timed), "mean_ms": round(1000 * float(np.mean(rig.timed)), 2) if rig.timed else None,
                              "max_ms": round(1000 * float(np.max(rig.timed)), 2) if rig.timed else None, "state": rig.so.state}
            print(f"timing {n} guesses: {timing[str(n)]}", flush=True)
        report["timing"] = timing
    report["time_s"] = round(time.time() - t0, 1)
    target = out / "self_orientation_check.json"
    tmp = target.with_name(target.stem + ".tmp.json")
    tmp.write_text(json.dumps(report, indent=1, default=float))
    tmp.replace(target)
    print(f"wrote {target} ({report['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
