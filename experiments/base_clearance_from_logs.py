"""Base clearance diagnosis, log part (pure numpy, no simulator): speed, route position and localizer handover of the failed DRIVE stages.

    python experiments/base_clearance_from_logs.py --runs ~/runs/layouts30_shabbat --layouts 0 1 3 4 5 7 11 16 19 --out data/base_clearance/from_logs.json

Reads, per layout: episode/episode_log.csv (the run's own per-tick log: sim_time, phase, base_x, base_y, base_yaw_deg, cmd_twist_lin,
cmd_twist_ang; the base pose is the simulator's true pose, as the log's pos= column shows) and episode/episode_summary.json (the run's
DRIVE minimum, the stage's failure message, the localizer events).
Writes the JSON via a temporary file and a rename. Nothing here is a clearance: the geom pair comes from base_clearance_diagnosis.py.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default=os.path.expanduser("~/runs/layouts30_shabbat"))
    ap.add_argument("--layouts", nargs="+", type=int, required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    runs = Path(args.runs).expanduser()
    result = {}
    for n in args.layouts:
        ep = runs / f"layout_{n:02d}" / "episode"
        summ = json.loads((ep / "episode_summary.json").read_text())
        nav = summ["navigation"]
        rows = []
        with open(ep / "episode_log.csv", newline="") as fh:
            for r in csv.DictReader(fh):
                rows.append({"t": float(r["sim_time"]), "phase": r["phase"], "x": float(r["base_x"]), "y": float(r["base_y"]),
                             "yaw": float(r["base_yaw_deg"]), "lin_cmd": float(r["cmd_twist_lin"]), "ang_cmd": float(r["cmd_twist_ang"])})
        drive = [r for r in rows if "DRIVE" in r["phase"]]
        if not drive:
            result[f"layout_{n:02d}"] = {"error": "no DRIVE rows"}
            continue
        # speed from the logged poses (finite difference between consecutive log rows), and the commanded linear speed
        for a, b in zip(rows, rows[1:]):
            dt = b["t"] - a["t"]
            b["speed_fd"] = math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / dt if dt > 0 else None
        d0 = drive[0]
        last = drive[-1]
        sg = nav  # staging goal from the run's task config is not in the summary; use the recording's task_cfg below
        rec_meta = json.loads((runs / f"layout_{n:02d}" / "recording" / "meta.json").read_text())
        tc = rec_meta["model"]["cfg"]["task_cfg"]
        back = tc.get("staging_approach_back_m") or 0.0
        ax = tc["staging_xy"][0] - back * math.cos(tc["staging_yaw"])
        ay = tc["staging_xy"][1] - back * math.sin(tc["staging_yaw"])
        L = math.hypot(ax - d0["x"], ay - d0["y"])
        ux, uy = (ax - d0["x"]) / L, (ay - d0["y"]) / L
        heading = math.degrees(math.atan2(uy, ux))

        def route(r):
            dx, dy = r["x"] - d0["x"], r["y"] - d0["y"]
            return {"along_m": dx * ux + dy * uy, "lateral_mm": 1000 * (-dx * uy + dy * ux), "to_approach_m": math.hypot(ax - r["x"], ay - r["y"])}

        speeds = [(r["speed_fd"], r["t"]) for r in drive if r.get("speed_fd") is not None]
        vmax, tmax = max(speeds) if speeds else (None, None)
        # localizer handover: the estimate the run used against the true pose at that time
        hand = []
        for ev in nav.get("localizer", {}).get("events", []):
            if "handover" in str(ev[1]) and isinstance(ev[2], dict):
                est = ev[2]["pose"]
                tr = min(rows, key=lambda r: abs(r["t"] - ev[0]))
                hand.append({"t_event": ev[0], "est_xy": [est[0], est[1]], "true_xy": [tr["x"], tr["y"]],
                             "err_xy_mm": 1000 * math.hypot(est[0] - tr["x"], est[1] - tr["y"]),
                             "err_yaw_deg": math.degrees(wrap(est[2] - math.radians(tr["yaw"])))})
        result[f"layout_{n:02d}"] = {
            "outcome": summ.get("outcome"), "staging_error": nav.get("staging_error"),
            "drive_t_start": d0["t"], "drive_t_end": last["t"], "drive_start_xy": [d0["x"], d0["y"]],
            "approach_xy": [ax, ay], "straight_heading_deg": heading, "approach_distance_at_start_m": L,
            "run_drive_min_base_mm": (nav.get("min_base_to_obstacle_clearance_mm_by_phase") or {}).get("DRIVE"),
            "fail_route": route(last), "fail_yaw_deg": last["yaw"], "fail_speed_fd_m_s": last.get("speed_fd"),
            "fail_lin_cmd_m_s": last["lin_cmd"], "drive_speed_max_fd_m_s": vmax, "drive_speed_max_t": tmax,
            "drive_lin_cmd_max_m_s": max(r["lin_cmd"] for r in drive), "first_turn_deg": nav.get("first_turn_deg"),
            "localizer_handover": hand,
        }
        print(f"layout {n}: fail at t={last['t']:.2f} s, speed {last.get('speed_fd') or 0:.3f} m/s, "
              f"along {route(last)['along_m']:.3f} m, to approach {route(last)['to_approach_m']:.3f} m, "
              f"run DRIVE min {result[f'layout_{n:02d}']['run_drive_min_base_mm']}")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(out.suffix + ".tmp")
    tmp.write_text(json.dumps(result, indent=1))
    os.replace(tmp, out)
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
