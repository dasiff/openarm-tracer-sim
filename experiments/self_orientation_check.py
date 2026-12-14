"""Self-orientation study (navigation stage 5; NAV-8 and NAV-9): 30 new seeded starts drawn under the parking rule (20 realistic, 5 none, 5 harsh),
the whole-map search as the only global start, the full turn before the handover, the error at confidence and at the handover, false confidence,
the lost-again test (kidnap), the blocked turn and the timing per phase.

    python experiments/self_orientation_check.py --out <output folder> [--skip-kidnap] [--skip-timing]

No physics is stepped. The robot is placed kinematically at each true pose (lidar_test.place, mj_forward only), a lidar scan with noise is cast
from it at 10 Hz (every 5 control ticks of 0.02 s), and the odometry is synthesised from the true motion at the chosen error level. The turns,
the creep and the retry drive are moved kinematically: a turn at 15 degrees per second, a drive at robot_specs lost_drive_speed_mps (0.15 m/s).

The parking rule for the starts (NAV-9): a start is drawn only if, from that pose, the creep forward would reach clear space to turn. The check
uses the raw lidar scan only, as the robot does: the creep moves in steps of lost_drive_speed_mps times the scan interval (one check per scan),
and each step checks the clear circle and the forward strip (creep_clearance_m, creep_max_m). The self-orientation start mask is unchanged.

The ORACLE (this script only) reads the true pose to score the results. The procedure itself (src/self_orientation.py) never sees it.
"""

import argparse
import ast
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
from experiments.depth_camera_standin import SimDepthCamera  # noqa: E402  (item 3g: the neck camera stand-in)
from src import robot_specs  # noqa: E402
from src.lidar import Lidar  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.odometry import OdometrySensor, wrap_angle  # noqa: E402
from src.self_orientation import (SelfOrientation, base_half_length_m, clear_circle, forward_clear,  # noqa: E402
                                  home_sweep_radius_m)
from src.task_config import TASK_CFG  # noqa: E402
from src import base_pose_source as _base_pose_source   # NAV-12: pinned to the sim-truth stand-in explicitly (not a normal run)
_base_pose_source.set_setting("sim_truth_stand_in")

TICK_S = LT.TICK_S
SCAN_TICKS = 5                 # a scan every 5 control ticks: 10 Hz at the 0.02 s tick
MAX_TICKS = 10000              # a safety cap per run (200 s): three turns of 24 s, the creep (up to 6.7 s) and two drives of 3.3 s
POS_PASS_M = 0.10              # a handover within this and the heading limit is "right" (the false-confidence test)
HEAD_PASS_DEG = 5.0
PASS_LINE = 0.95               # the pass line: this share of the starts succeed (handed over, right, within 3 tries)
SO_BASE = robot_specs.SELF_ORIENTATION_SPECS
START_SEED = 20261209          # the seed of the new start poses (drawn under the parking rule, NAV-9)
LEVELS = (("realistic", 20), ("none", 5), ("harsh", 5))   # starts 0-19 realistic, 20-24 none, 25-29 harsh
ARGS = None


def level_specs(level):
    """The odometry specs with this error level (the bias and the random error of ODOMETRY_SPECS, as the level says)."""
    return {**robot_specs.ODOMETRY_SPECS, "odometry_error_level": level}


def creep_step_m():
    """The creep's check step: the distance the robot creeps between two scans (one scan every SCAN_TICKS control ticks)."""
    return float(SO_BASE["lost_drive_speed_mps"]) * SCAN_TICKS * TICK_S


def parking_rule(sim, base_z, lidar, pose, clear_radius_m, half_width_m, half_length_m):
    """Whether the creep forward from this pose reaches clear space to turn (NAV-9). Raw lidar scans only, one check per scan, as the robot does:
    clear now -> True at 0 m; otherwise creep one step at a time while the forward strip is clear, up to creep_max_m. Returns (ok, creep m)."""
    x, y, h = pose
    step = creep_step_m()
    clearance = float(SO_BASE["creep_clearance_m"])
    max_creep = float(SO_BASE["creep_max_m"])
    creep = 0.0
    while True:
        lt.place(sim, x + creep * math.cos(h), y + creep * math.sin(h), h, base_z, TASK_CFG["pedestal_q"])
        scan = lidar.scan(sim.data)
        if clear_circle(lidar, scan, clear_radius_m)[0]:
            return True, creep
        if creep >= max_creep:
            return False, creep
        if not forward_clear(lidar, scan, half_width_m, half_length_m, step, clearance):
            return False, creep
        creep += step


def sample_starts_parking_rule(sim, base_z, maps, clear_radius_m, count, seed):
    """Start poses drawn from the start mask (a random mask cell, a random point in it, a random heading, seeded), kept only when the parking rule
    holds (NAV-9). A cell is drawn once. Returns the accepted list (dicts: pose, creep the rule needs, clear at the start) and the refused draws."""
    rng = np.random.default_rng(seed)
    mask = maps["start_mask"]
    cells = np.flatnonzero(mask)
    meta = maps["meta"]
    half_width_m = float(maps["meta"]["base_half_width_m"])
    half_length_m = base_half_length_m(sim.model)
    lidar = Lidar(sim.model, seed=seed, noise=True)
    accepted, used, refused = [], set(), 0
    while len(accepted) < count:
        cell = int(cells[rng.integers(len(cells))])
        if cell in used:
            continue
        used.add(cell)
        iy, ix = np.unravel_index(cell, mask.shape)
        jitter = rng.random(2) - 0.5
        x = meta["x0"] + (ix + 0.5 + jitter[0]) * meta["cell_m"]
        y = meta["y0"] + (iy + 0.5 + jitter[1]) * meta["cell_m"]
        h = float(rng.uniform(-math.pi, math.pi))
        ok, creep = parking_rule(sim, base_z, lidar, (float(x), float(y), h), clear_radius_m, half_width_m, half_length_m)
        if not ok:
            refused += 1
            continue
        accepted.append({"pose": (float(x), float(y), h), "creep_needed_m": round(creep, 3), "clear_at_start": creep == 0.0})
    print(f"parking rule: {len(accepted)} starts accepted, {refused} draws refused (no clear space by creep)", flush=True)
    return accepted, refused


_CAMERAS = {}


def _camera_for(sim):
    """One camera stand-in per simulator (its renderers are made once; the study runs 30 starts on one simulator)."""
    if id(sim) not in _CAMERAS:
        _CAMERAS[id(sim)] = (sim, SimDepthCamera(sim.model, sim.data, robot_specs.DEPTH_CHECK_SPECS["stride_px"]))
    return _CAMERAS[id(sim)][1]


class Rig:
    """The robot, kinematic: its true pose, its odometry sensor, its lidar and the procedure. step() moves it one control tick.
    timed holds (phase, seconds) for each filter update: the phase the update ran in (lost or located).
    With camera=True (item 3g) the procedure has the neck camera stand-in (the depth check and the camera confirmation)."""

    def __init__(self, sim, maps, base_z, start, seeds, level="realistic", so_specs=None, camera=False):
        self.sim, self.maps, self.base_z = sim, maps, base_z
        self.x, self.y, self.h = start
        odo_seed, lidar_seed, filter_seed = seeds
        self.sensor = OdometrySensor(None, seed=odo_seed, specs=level_specs(level))
        self.sensor.reset(self.x, self.y, self.h)
        self.lidar = Lidar(sim.model, seed=lidar_seed, noise=True)
        cam = _camera_for(sim) if camera else None
        self.so = SelfOrientation(self.lidar, maps, sim.model, seed=filter_seed, so_specs=so_specs, camera=cam)
        self.t = 0
        self.true_turn = 0.0
        self.true_forward = 0.0
        self.turn_commands = 0
        self.timed = []
        self._wrap_timing(self.so)

    def _wrap_timing(self, so):
        original = so.loc.maybe_update

        def timed_update():
            phase_before = so.loc.phase
            t0 = time.perf_counter()
            record = original()
            if record is not None:
                self.timed.append((phase_before, time.perf_counter() - t0))
            return record
        so.loc.maybe_update = timed_update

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
        # the simulator is put at the true pose every tick (kinematics only): the camera stand-in renders from it at any tick (item 3g)
        lt.place(self.sim, self.x, self.y, self.h, self.base_z, TASK_CFG["pedestal_q"])
        if scan_now:
            self.so.on_scan(self.lidar.scan(self.sim.data))
        self.so.after_tick(scan_now)
        self.t += 1
        return scan_now


def error_to_truth(est, true_pose):
    """Position error (m) and heading error (degrees) of an estimate against the true pose (ORACLE)."""
    pos = math.hypot(est[0] - true_pose[0], est[1] - true_pose[1])
    head = abs(math.degrees(wrap_angle(est[2] - true_pose[2])))
    return pos, head


def phase_timing(timed):
    """Mean and worst update time (ms) by the phase the update ran in."""
    out = {}
    for phase in ("lost", "located"):
        vals = [s for p, s in timed if p == phase]
        out[phase] = {"updates": len(vals),
                      "mean_ms": round(1000 * float(np.mean(vals)), 2) if vals else None,
                      "max_ms": round(1000 * float(np.max(vals)), 2) if vals else None}
    return out


def run_random(sim, maps, base_z, index, level, start, seeds, clear_radius_m, camera=False):
    """One self-orientation run from a start (no tracking afterwards). The error at confidence and at the handover are scored by the ORACLE."""
    rig = Rig(sim, maps, base_z, start, seeds, level=level, so_specs=None, camera=camera)
    conf_truth = None                 # the true pose AT confidence (item 3g: the error at confidence is scored there, not at the end of the run)
    truth_hist = []                   # the true pose at every tick (item 3g: the camera's refusals are scored at their own time)
    while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
        truth_hist.append((rig.x, rig.y, rig.h))
        if conf_truth is None and rig.so.confident_time_s is not None:
            conf_truth = (rig.x, rig.y, rig.h)
    so = rig.so
    truth = (rig.x, rig.y, rig.h)
    confirmed = so.confident_time_s is not None
    handed_over = so.state == "confident"
    conf_pos, conf_head = error_to_truth(so.confident_estimate, conf_truth) if confirmed else (None, None)
    if handed_over:
        hand_pos, hand_head = error_to_truth(so.handover_estimate, truth)
    else:
        est = so.loc.estimate()
        hand_pos, hand_head = error_to_truth((est["x_m"], est["y_m"], est["heading_rad"]), truth)
    first = so.first_scan_time_s if so.first_scan_time_s is not None else 0.0
    wrong = handed_over and (hand_pos > POS_PASS_M or hand_head > HEAD_PASS_DEG)
    success = handed_over and not wrong and so.tries <= int(SO_BASE["max_tries"])
    creep_first = so.creep_first_nearest_m
    row = {
        "index": index, "level": level, "seeds": list(seeds),
        "start_xy_h_deg": [round(start[0], 3), round(start[1], 3), round(math.degrees(start[2]), 1)],
        "status": so.status, "reason": so.reason, "confirmed": confirmed, "handed_over": handed_over, "success": bool(success),
        "tries": so.tries,
        "time_to_confidence_s": round(so.confident_time_s - first, 2) if confirmed else None,
        "time_to_handover_s": round(so.handover_time_s - first, 2) if handed_over else None,
        "run_time_s": round(rig.t * TICK_S, 2),
        "creep_m": round(so.creep_done_m, 3), "clear_at_start": creep_first is None or creep_first > clear_radius_m,
        "creep_first_nearest_m": None if creep_first is None else round(creep_first, 3),
        "turn_at_confidence_deg": None if so.confirmed_turn_rad is None else round(math.degrees(so.confirmed_turn_rad), 1),
        "turn_at_handover_deg": None if so.handover_turn_rad is None else round(math.degrees(so.handover_turn_rad), 1),
        "true_turn_deg": round(math.degrees(rig.true_turn), 1), "reported_turn_deg": round(math.degrees(so.total_turn_rad), 1),
        "conf_err_cm": None if conf_pos is None else round(100 * conf_pos, 2),
        "conf_head_deg": None if conf_head is None else round(conf_head, 3),
        "hand_err_cm": round(100 * hand_pos, 2), "hand_head_deg": round(hand_head, 3),
        "wrong_confidence": bool(wrong),
        "open_choices": [(int(t), round(math.degrees(a), 1), round(r, 2)) for t, a, r in so.open_choices],
        "phase_log": so.loc.phase_log,
        "max_clusters": max([n for _, _, n, _ in so.cluster_log], default=0),
        "search": None if so.search is None else {k: v for k, v in so.search.items() if k != "picks"},
        "timing": phase_timing(rig.timed),
        "camera": bool(camera),
        "camera_log": [(t, st, {k: v for k, v in res.items() if k != "aim_jumps"},
                        None if pose is None else [round(100 * error_to_truth(pose, truth_hist[min(len(truth_hist) - 1, int(round(t / TICK_S)))])[0], 2),
                                                   round(error_to_truth(pose, truth_hist[min(len(truth_hist) - 1, int(round(t / TICK_S)))])[1], 3)])
                       for t, st, res, pose in so.camera_log],
        "confirm_rejects": so.confirm_rejects,
        "upper_blocks": so.upper_blocks,
        "camera_renders": 0 if so.depth is None else so.depth.reads,
    }
    if so.state == "stopped" and so.guess_snapshot is not None:
        out = Path(ARGS.out) / f"guesses_{level}_{index:02d}.npz"
        tmp = out.with_suffix(".tmp.npz")
        np.savez(tmp, particles=so.guess_snapshot[0], weights=so.guess_snapshot[1])
        tmp.replace(out)
        row["guesses_file"] = out.name
    return row


def clear_radius_report(model):
    radius, detail = home_sweep_radius_m(model)
    return {"sweep_radius_m": round(radius, 4), "clear_radius_m": round(radius + float(SO_BASE["clear_circle_margin_m"]), 4),
            **detail}


def run_kidnap(sim, maps, base_z, start, seeds):
    """Track along an A2-shaped drive after a handover; at 1 m, teleport 1 m sideways and 45 degrees (the odometry does not see it).
    Count the scans until lost-again fires, then start self-orientation again from where the robot stopped."""
    rig = Rig(sim, maps, base_z, start, seeds, level="realistic", so_specs=None)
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
    rig.sensor.reset(rig.x, rig.y, rig.h)
    rig.so = SelfOrientation(rig.lidar, maps, sim.model, seed=seeds[2] + 1000, so_specs=None)
    rig._wrap_timing(rig.so)
    t_restart = rig.t
    while rig.t < t_restart + MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
    if rig.so.state == "confident":
        pos_err, head_err = error_to_truth(rig.so.handover_estimate, (rig.x, rig.y, rig.h))
        out.update({"self_orientation_after_lost": "confident", "tries": rig.so.tries,
                    "final_pos_err_cm": round(100 * pos_err, 2), "final_head_err_deg": round(head_err, 3),
                    "recovered": bool(pos_err <= POS_PASS_M and head_err <= HEAD_PASS_DEG)})
    else:
        out.update({"self_orientation_after_lost": rig.so.status, "reason": rig.so.reason, "recovered": False})
    return out


def run_blocked(sim_box, maps, base_z, start, seeds):
    """A test-only box in the clear circle: the robot creeps forward (no turn) until the circle is clear, or stops with
    "no clear space to turn" when forward is blocked. Runs until the procedure stops or hands over (no turn-command cap, NAV-9)."""
    rig = Rig(sim_box, maps, base_z, start, seeds, level="realistic", so_specs=None)
    while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
    so = rig.so
    return {"status": so.status, "reason": so.reason, "turn_commands": rig.turn_commands,
            "ticks": rig.t, "run_time_s": round(rig.t * TICK_S, 2),
            "creep_m": round(so.creep_done_m, 3), "tries": so.tries,
            "creep_first_nearest_m": None if so.creep_first_nearest_m is None else round(so.creep_first_nearest_m, 3),
            "clear_radius_m": round(so.clear_radius_m, 3),
            "refused": so.state == "stopped" and so.reason == "no clear space to turn" and rig.turn_commands == 0,
            "turned_after_creep": rig.turn_commands > 0, "true_turn_deg": round(math.degrees(rig.true_turn), 1),
            "open_choices": [(int(t), round(math.degrees(a), 1), round(r, 2)) for t, a, r in so.open_choices],
            "ended_by": so.state}


def make_box_scene(start, place):
    """A copy of the scene with one test-only box (1.0 m tall, so it crosses the scan plane), 0.40 m from the base origin: "ahead" (along the
    heading) or "left" (90 degrees from it). The scene file is not changed; the copy is removed after the run."""
    scene_path = ROOT / "models" / "scenes" / "chemistry_lab_beaker_hotplate.xml"
    text = scene_path.read_text()
    x, y, h = start
    angle = h if place == "ahead" else h + math.pi / 2
    bx, by = x + 0.40 * math.cos(angle), y + 0.40 * math.sin(angle)
    body = (f'<body name="self_orientation_test_box" pos="{bx:.4f} {by:.4f} 0.5">'
            f'<geom name="self_orientation_test_box_geom" type="box" size="0.05 0.05 0.5" rgba="1 0 0 1"/></body>')
    assert text.count("</worldbody>") == 1
    copy = ROOT / "models" / "scenes" / "_self_orientation_test_box.xml"
    copy.write_text(text.replace("</worldbody>", body + "\n  </worldbody>"))
    return copy


def _median(values):
    return round(float(np.median(values)), 2) if values else None


def summarise(rows):
    """Successes (handed over, right within 10 cm and 5 degrees, within 3 tries), the pass share against the 95 percent line, false
    confidence, the times, the errors at confidence and at the handover, and the endings."""
    successes = [r for r in rows if r["success"]]
    endings = {}
    for r in rows:
        key = "handed over" if r["handed_over"] else (r["reason"] or "none")
        endings[key] = endings.get(key, 0) + 1
    share = len(successes) / len(rows) if rows else None
    conf = [r for r in rows if r["confirmed"]]
    hand = [r for r in rows if r["handed_over"]]
    return {"runs": len(rows), "successes": len(successes), "pass_share": None if share is None else round(share, 3),
            "meets_pass_line": bool(share is not None and share >= PASS_LINE),
            "false_confidence": sum(bool(r["wrong_confidence"]) for r in rows),
            "confirmed": len(conf), "handed_over": len(hand),
            "median_time_to_confidence_s": _median([r["time_to_confidence_s"] for r in conf]),
            "median_time_to_handover_s": _median([r["time_to_handover_s"] for r in hand]),
            "median_error_at_confidence_cm": _median([r["conf_err_cm"] for r in conf]),
            "worst_error_at_confidence_cm": max([r["conf_err_cm"] for r in conf], default=None),
            "median_error_at_handover_cm": _median([r["hand_err_cm"] for r in hand]),
            "worst_error_at_handover_cm": max([r["hand_err_cm"] for r in hand], default=None),
            "worst_heading_error_at_handover_deg": max([r["hand_head_deg"] for r in hand], default=None),
            "endings": endings, "runs_that_crept": sum(1 for r in rows if r["creep_m"] > 0),
            "refused_at_start": sum(1 for r in rows if not r["clear_at_start"])}


def main():
    global ARGS
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--skip-kidnap", action="store_true")
    ap.add_argument("--skip-timing", action="store_true")
    ap.add_argument("--no-camera", action="store_true",
                    help="item 3g: run without the neck camera (the lidar-only procedure, the earlier builds); default is WITH the camera")
    ap.add_argument("--skip-blocked", action="store_true", help="item 3g: skip the test-box runs (the 30 starts only)")
    ap.add_argument("--depth-spec", action="append", default=[], metavar="KEY=VALUE",
                    help="item 3g follow-up (NAV-79): override one robot_specs DEPTH_CHECK_SPECS value for this process only (the threshold sweep); "
                         "the config is not changed. Repeatable. Booleans as True/False, numbers as numbers.")
    ap.add_argument("--allow-forward", action="store_true",
                    help="comparison only (NAV-15, NAV-40): run with allow_forward_before_confident True (the retry drive allowed) in this process; "
                         "with the creep on (the build) this is the old both-on behaviour; the config is not changed")
    ap.add_argument("--strict-n7", action="store_true",
                    help="comparison only (NAV-40): run with allow_creep_while_lost False and allow_forward_before_confident False (the N7 strict "
                         "behaviour: no creep, no retry drive); the config is not changed")
    ARGS = ap.parse_args()
    ARGS.camera = not ARGS.no_camera
    overrides = {}
    for item in ARGS.depth_spec:
        key, _, raw = item.partition("=")
        if key not in robot_specs.DEPTH_CHECK_SPECS or not raw:
            raise SystemExit(f"--depth-spec: unknown key or no value: {item!r} (keys: {sorted(robot_specs.DEPTH_CHECK_SPECS)})")
        value = ast.literal_eval(raw) if raw not in ("True", "False") else raw == "True"
        overrides[key] = value
        robot_specs.DEPTH_CHECK_SPECS[key] = value        # the shared dict, read when each DepthChecker is built (NAV-79)
    print(f"depth-spec overrides (this process only): {overrides}", flush=True)
    if ARGS.allow_forward and ARGS.strict_n7:
        raise SystemExit("--allow-forward and --strict-n7 cannot be combined")
    if ARGS.allow_forward:
        robot_specs.SELF_ORIENTATION_SPECS["allow_forward_before_confident"] = True   # the shared spec dict, read when each SelfOrientation is built
    if ARGS.strict_n7:
        robot_specs.SELF_ORIENTATION_SPECS["allow_creep_while_lost"] = False          # the same shared dict (NAV-40)
    print(f"allow_creep_while_lost = {robot_specs.SELF_ORIENTATION_SPECS['allow_creep_while_lost']}, "
          f"allow_forward_before_confident = {robot_specs.SELF_ORIENTATION_SPECS['allow_forward_before_confident']}", flush=True)
    out = Path(ARGS.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = clear_radius_report(sim.model)
    clear_radius = radius["clear_radius_m"]
    print(f"map source {source}; home sweep radius {radius['sweep_radius_m']} m (limit geom {radius['limit_geom']}); "
          f"clear circle {clear_radius} m; base half length {round(base_half_length_m(sim.model), 4)} m; geoms {radius['geoms_by_shape']}", flush=True)
    count = sum(n for _, n in LEVELS)
    accepted, refused = sample_starts_parking_rule(sim, base_z, maps, clear_radius, count, START_SEED)
    plan = []
    k = 0
    for level, n in LEVELS:
        for _ in range(n):
            plan.append((k, level, accepted[k]))
            k += 1
    report = {"map_source": source, "radius": radius, "base_half_length_m": round(base_half_length_m(sim.model), 4),
              "start_seed": START_SEED, "parking_rule_refused_draws": refused, "pass_line": PASS_LINE,
              "starts": [{"index": k, "level": level, "pose_xy_h_deg": [round(s["pose"][0], 3), round(s["pose"][1], 3),
                                                                        round(math.degrees(s["pose"][2]), 1)],
                          "creep_needed_m": s["creep_needed_m"], "clear_at_start_sampler": s["clear_at_start"]}
                         for k, level, s in plan],
              "rows": [], "summary": {}, "kidnap": None, "blocked": None, "timing": None}
    for k, level, s in plan:
        row = run_random(sim, maps, base_z, k, level, s["pose"], (7000 + k, 8000 + k, 9000 + k), clear_radius, camera=ARGS.camera)
        report["rows"].append(row)
        print(f"{level:9s} {k:02d}: success {row['success']} tries {row['tries']} confirmed {row['confirmed']} "
              f"time {row['time_to_confidence_s']}/{row['time_to_handover_s']} s creep {row['creep_m']} m; "
              f"at confidence {row['conf_err_cm']} cm {row['conf_head_deg']} deg; at handover {row['hand_err_cm']} cm "
              f"{row['hand_head_deg']} deg; end {row['reason'] or row['status']}; wrong {row['wrong_confidence']}; "
              f"phases {row['phase_log']}", flush=True)
    for level in [name for name, _ in LEVELS] + ["all"]:
        rows = [r for r in report["rows"] if level == "all" or r["level"] == level]
        report["summary"][level] = summarise(rows)
    print("summary:", json.dumps(report["summary"], indent=1), flush=True)
    if not ARGS.skip_kidnap:
        winner = next((r for r in report["rows"] if r["level"] == "realistic" and r["success"]), None)
        if winner is None:
            report["kidnap"] = {"note": "no realistic start succeeded, so no kidnap test"}
        else:
            report["kidnap"] = run_kidnap(sim, maps, base_z, accepted[winner["index"]]["pose"], (6100, 6200, 6300))
            report["kidnap"]["start_index"] = winner["index"]
            print("kidnap:", {k: v for k, v in report["kidnap"].items() if k != "note"}, flush=True)
    report["blocked"] = {}
    for place in (() if ARGS.skip_blocked else ("ahead", "left")):
        copy = make_box_scene(accepted[0]["pose"], place)
        try:
            sim_box = lt.load_task(cfg={**TASK_CFG, "scene": str(copy.relative_to(ROOT))})
            report["blocked"][place] = run_blocked(sim_box, maps, base_z, accepted[0]["pose"], (5100, 5200, 5300))
            print(f"blocked ({place}):", report["blocked"][place], flush=True)
        finally:
            copy.unlink(missing_ok=True)
    if not ARGS.skip_timing:
        timing = {}
        for n in (5000, 500):
            specs = {**SO_BASE, "start_guess_count": n, "kld_min_guesses": n, "kld_max_guesses": n}
            rig = Rig(sim, maps, base_z, accepted[1]["pose"], (5200, 5300, 5400), level="realistic", so_specs=specs)
            while rig.t < MAX_TICKS and rig.so.state not in ("confident", "stopped"):
                rig.step()
            timing[str(n)] = {"phase_timing": phase_timing(rig.timed), "state": rig.so.state}
            print(f"timing {n} guesses: {timing[str(n)]}", flush=True)
        report["timing"] = timing
    report["camera"] = bool(ARGS.camera)
    report["depth_spec_overrides"] = overrides
    report["depth_check_specs"] = dict(robot_specs.DEPTH_CHECK_SPECS)
    report["camera_summary"] = {"starts_with_camera_refusal": sum(1 for r in report["rows"] if r["confirm_rejects"]),
                                "confirm_rejects": sum(r["confirm_rejects"] for r in report["rows"]),
                                "upper_body_refusals": sum(len(r["upper_blocks"]) for r in report["rows"]),
                                "renders": sum(r["camera_renders"] for r in report["rows"])}
    report["time_s"] = round(time.time() - t0, 1)
    target = out / "self_orientation_check.json"
    tmp = target.with_name(target.stem + ".tmp.json")
    tmp.write_text(json.dumps(report, indent=1, default=float))
    tmp.replace(target)
    print(f"wrote {target} ({report['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
