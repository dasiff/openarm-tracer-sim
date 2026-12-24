"""Which turn ran, and how long it took, from one NORMAL (remembered) start and one LOST start (David 2026-12-24, Part 4e, row M1048).

    python experiments/self_orientation_turn_kind_demo.py --out <json file>

The same start pose (start 0 of the self-orientation study, camera on, realistic odometry). Lost start: no remembered pose (the whole-map search).
Normal start: the remembered pose is the true start pose moved by REMEMBERED_OFFSET (a demo choice, not a config value: 0.05 m along x, 3 degrees),
as if the robot had been pushed a little since it parked. For each run it reports from the procedure's own state per control tick: whether it
stopped for looks (state "look": the stepped turn), the number of stops, the time stopped, the time to confidence and to the handover, and the
camera renders. The same script runs on any tree: a tree without the stepped turn never has the state "look".
The true pose is used only to place the kinematic robot and to score the error (the ORACLE, this script only).
"""
import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import self_orientation_check as C  # noqa: E402
import lidar_test as lt  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.self_orientation import SelfOrientation, base_half_length_m  # noqa: E402

REMEMBERED_OFFSET = (0.05, 0.0, math.radians(3.0))      # demo choice: the remembered pose differs from the true pose by this much
SEEDS = (20261224, 20261225, 20261226)


def run(sim, maps, base_z, start, remembered):
    rig = C.Rig(sim, maps, base_z, start, SEEDS, level="realistic", so_specs=None, camera=True)
    if remembered is not None:
        cam = C._camera_for(sim)
        rig.so = SelfOrientation(rig.lidar, maps, sim.model, seed=SEEDS[2], so_specs=None, remembered_pose=remembered, camera=cam)
        rig._wrap_timing(rig.so)
    stops, stopped_ticks, in_look, turning_ticks = 0, 0, False, 0
    while rig.t < C.MAX_TICKS and rig.so.state not in ("confident", "stopped"):
        rig.step()
        if rig.so.state == "look":
            stopped_ticks += 1
            if not in_look:
                stops += 1
            in_look = True
        else:
            in_look = False
        if rig.so.state in ("turn", "face") and rig.turn_commands:
            turning_ticks += 1
    so = rig.so
    first = so.first_scan_time_s if so.first_scan_time_s is not None else 0.0
    truth = (rig.x, rig.y, rig.h)
    err = C.error_to_truth(so.handover_estimate, truth) if so.state == "confident" else (None, None)
    return {
        "kind": "normal (remembered pose)" if remembered is not None else "lost (no remembered pose)",
        "end_state": so.state, "status": so.status, "fell_back_to_full_search": so.fallback_time_s is not None,
        "stepped_turn_ran": stops > 0, "stops": stops, "time_stopped_s": round(stopped_ticks * C.TICK_S, 2),
        "time_to_confidence_s": None if so.confident_time_s is None else round(so.confident_time_s - first, 2),
        "time_to_handover_s": None if so.handover_time_s is None else round(so.handover_time_s - first, 2),
        "run_time_s": round(rig.t * C.TICK_S, 2), "turned_deg": round(math.degrees(rig.true_turn), 1),
        "turn_at_handover_deg": None if so.handover_turn_rad is None else round(math.degrees(so.handover_turn_rad), 1),
        "tries": so.tries, "creep_m": round(so.creep_done_m, 3),
        "hand_err_cm": None if err[0] is None else round(100 * err[0], 2),
        "camera_renders": 0 if so.depth is None else so.depth.reads, "camera_confirmations": len(so.camera_log),
        "confirm_rejects": so.confirm_rejects, "upper_blocks": len(so.upper_blocks),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = C.clear_radius_report(sim.model)["clear_radius_m"]
    accepted, _ = C.sample_starts_parking_rule(sim, base_z, maps, radius, 1, C.START_SEED)
    start = accepted[0]["pose"]
    remembered = (start[0] + REMEMBERED_OFFSET[0], start[1] + REMEMBERED_OFFSET[1], start[2] + REMEMBERED_OFFSET[2])
    rows = [run(sim, maps, base_z, start, remembered), run(sim, maps, base_z, start, None)]
    for r in rows:
        print(json.dumps(r), flush=True)
    tmp = Path(a.out).with_suffix(".tmp")
    tmp.write_text(json.dumps({"start_pose": start, "remembered_offset": REMEMBERED_OFFSET, "rows": rows}, indent=1))
    tmp.replace(a.out)


if __name__ == "__main__":
    main()
