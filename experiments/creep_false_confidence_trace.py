"""F3 (NAV-40 follow-up): per-scan trace of ONE self-orientation start, to explain the false confidence in the 28-of-30 variant.

Variant (c) of experiments/self_orientation_check.py (--allow-forward): the retry drive switch is True, the creep switch stays True (the build).
The study records (docs/reports/20261213_0746_forward_creep_build.md) hold only the end values of each start, not the pose during the run,
so this script re-runs start INDEX alone with the same start pose, the same seeds and the same kinematic rig as the study, and writes a
per-scan trace: the truth (ORACLE), the filter's estimate, the reported pose, the spreads, the two confidence tests, the phase and the state.
It then checks that its end values equal the study record for that start (conf_err_cm, conf_head_deg, tries, time).

    python experiments/creep_false_confidence_trace.py --out <folder>

The procedure itself (src/) is not changed. The ORACLE reads the true pose; the procedure never sees it.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import lidar_test as lt  # noqa: E402
import self_orientation_check as S  # noqa: E402
from src import robot_specs  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.odometry import wrap_angle  # noqa: E402

INDEX = 25                    # the false-confidence start of variant (c): harsh level, odometry error level "harsh"
RECORD = {"conf_err_cm": 15.52, "conf_head_deg": 0.093, "tries": 2, "time_to_confidence_s": 69.0, "turn_at_confidence_deg": 517.6,
          "creep_m": 0.0, "wrong_confidence": True}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    # variant (c): the retry drive switch on (the same as --allow-forward); the creep switch keeps its build value (True)
    robot_specs.SELF_ORIENTATION_SPECS["allow_forward_before_confident"] = True
    print(f"allow_creep_while_lost = {robot_specs.SELF_ORIENTATION_SPECS['allow_creep_while_lost']}, "
          f"allow_forward_before_confident = {robot_specs.SELF_ORIENTATION_SPECS['allow_forward_before_confident']}", flush=True)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    clear_radius = S.clear_radius_report(sim.model)["clear_radius_m"]
    # The sampler is sequential with one seed: the first INDEX+1 accepted starts are the same as in the 30-start study.
    accepted, _ = S.sample_starts_parking_rule(sim, base_z, maps, clear_radius, INDEX + 1, S.START_SEED)
    start = accepted[INDEX]["pose"]
    seeds = (7000 + INDEX, 8000 + INDEX, 9000 + INDEX)
    print(f"start {INDEX}: x {start[0]:.4f} y {start[1]:.4f} heading {math.degrees(start[2]):.2f} deg; seeds {seeds}", flush=True)

    rig = S.Rig(sim, maps, base_z, start, seeds, level="harsh", so_specs=None)
    so = rig.so
    rows, changes, snap = [], [], None
    last_state, last_fit_len = so.state, len(so.fit_log)
    while rig.t < S.MAX_TICKS and so.state not in ("confident", "stopped"):
        scan_now = rig.step()
        if so.state != last_state:
            changes.append({"t_s": round(rig.t * S.TICK_S, 2), "from": last_state, "to": so.state, "tries": so.tries,
                            "truth_xy_h_deg": [round(rig.x, 4), round(rig.y, 4), round(math.degrees(rig.h), 2)]})
            last_state = so.state
        if so.confident_time_s is not None and snap is None:
            # the moment of confidence: the reported pose that was declared, the truth then, and the test values of this scan
            snap = {"t_s": round(so.confident_time_s - so.first_scan_time_s, 2), "state_at_confidence": so.state,
                    "tries": so.tries, "truth": [rig.x, rig.y, rig.h], "declared": list(so.confident_estimate),
                    "turn_done_deg": round(math.degrees(so.turn_done_rad), 1)}
        if not scan_now:
            continue
        est = so.loc.estimate()
        rep = so.reported_pose()
        fit = so.fit_log[-1] if len(so.fit_log) != last_fit_len else None
        last_fit_len = len(so.fit_log)
        ep, eh = S.error_to_truth((est["x_m"], est["y_m"], est["heading_rad"]), (rig.x, rig.y, rig.h))
        rp, rh = S.error_to_truth(rep, (rig.x, rig.y, rig.h))
        rows.append({
            "t_s": round(rig.t * S.TICK_S, 2), "state": so.state, "tries": so.tries, "phase": so.loc.phase,
            "confirm_run": so.confirm_run,
            "cluster_share": None if fit is None else fit[1], "good_fit_share": None if fit is None else fit[2],
            "est_err_cm": round(100 * ep, 2), "est_head_deg": round(eh, 3),
            "est_pos_sd_cm": round(100 * float(est["position_spread_m"]), 2), "est_head_sd_deg": round(math.degrees(float(est["heading_spread_rad"])), 2),
            "reported_err_cm": round(100 * rp, 2), "reported_head_deg": round(rh, 3),
            "truth_xy_h_deg": [round(rig.x, 4), round(rig.y, 4), round(math.degrees(rig.h), 2)],
        })
    truth = (rig.x, rig.y, rig.h)
    conf_pos, conf_head = S.error_to_truth(so.confident_estimate, truth) if so.confident_time_s is not None else (None, None)
    end = {"state": so.state, "reason": so.reason, "tries": so.tries, "creep_m": round(so.creep_done_m, 3),
           "conf_err_cm": None if conf_pos is None else round(100 * conf_pos, 2),
           "conf_head_deg": None if conf_head is None else round(conf_head, 3),
           "turn_at_confidence_deg": None if so.confirmed_turn_rad is None else round(math.degrees(so.confirmed_turn_rad), 1),
           "time_to_confidence_s": None if so.confident_time_s is None else round(so.confident_time_s - so.first_scan_time_s, 2),
           "open_choices": [(int(t), round(math.degrees(a), 1), round(r, 2)) for t, a, r in so.open_choices],
           "phase_log": so.loc.phase_log, "tries_log": so.tries_log}
    match = {k: (end[k] == v) if not isinstance(v, float) else (end[k] is not None and abs(end[k] - v) < 0.01) for k, v in RECORD.items()
             if k not in ("wrong_confidence",)}
    match["wrong_confidence"] = bool(snap is not None and conf_pos is not None and (conf_pos > S.POS_PASS_M or conf_head > S.HEAD_PASS_DEG))
    report = {"index": INDEX, "level": "harsh", "source": source, "start": list(start), "seeds": list(seeds), "switches": {
              "allow_creep_while_lost": robot_specs.SELF_ORIENTATION_SPECS["allow_creep_while_lost"],
              "allow_forward_before_confident": robot_specs.SELF_ORIENTATION_SPECS["allow_forward_before_confident"]},
              "record_values": RECORD, "reproduces_record": match, "end": end, "at_confidence": snap,
              "state_changes": changes, "scans": rows, "time_s": round(time.time() - t0, 1)}
    target = out / "creep_false_confidence_trace.json"
    tmp = target.with_name(target.stem + ".tmp.json")
    tmp.write_text(json.dumps(report, indent=1, default=float))
    tmp.replace(target)
    print("end:", json.dumps(end, default=float)[:1500], flush=True)
    print("at confidence:", snap, flush=True)
    print("reproduces record:", match, flush=True)
    print(f"wrote {target} ({report['time_s']} s)", flush=True)


if __name__ == "__main__":
    main()
