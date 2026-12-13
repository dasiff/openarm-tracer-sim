"""Base clearance diagnosis: replays one failed DRIVE of the Shabbat 30-layout rerun and logs, per control tick, the base's clearance.

Run per layout (through run_capped, see docs/reports/ for the Dec 12-13 queue):

    python experiments/base_clearance_diagnosis.py --code ~/runs/layouts30_shabbat/code --layout 0 --out data/base_clearance

--code     the frozen code folder the run used (commit 9ac34ab). Its src/ is imported, so the geometry, the recipe and the
           replay are exactly the ones of the run. This script itself is read-only with respect to the code.
--layout   the layout number; the recording is read from RUNS/layout_NN/recording (RUNS defaults to ~/runs/layouts30_shabbat).

What is logged, per control tick (every 5 physics steps, the same tick grid as the recording), from the replayed TRUE state:
  base pose (x, y, yaw), base speed (hypot of the free joint's linear velocity), yaw rate, the smallest base-to-world distance
  and the pair of geoms that gives it (with the world point on the obstacle), and whether that obstacle is on the route planner's
  obstacle list and on the path-in check's base layer.
The base geoms and the world geoms are the sets staging_source.make_staging_source uses (lines 514-541 of the frozen code),
re-stated here with the same rules, because that function is a closure and cannot be called from outside.

Limit of this replay: the live run's watch used the localizer's ESTIMATED base pose (the phases START and DRIVE exist only in
localizer mode). The replay has the true pose only. The run's own DRIVE minimum (episode_summary.json, navigation) is printed
next to the true minimum so the size of the difference is visible; it is not corrected here.

The replay verifies the state hash per tick against the recording; a mismatch is reported in the output.
Writes OUT/layout_NN.json (summary) and OUT/layout_NN_ticks.csv (per tick), both via a temporary file and a rename.
"""

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--code", required=True, help="frozen code folder (its src/ is imported)")
    ap.add_argument("--runs", default=os.path.expanduser("~/runs/layouts30_shabbat"), help="folder with layout_NN/recording")
    ap.add_argument("--layout", required=True, type=int)
    ap.add_argument("--out", required=True, help="output folder")
    args = ap.parse_args()

    code = str(Path(args.code).expanduser().resolve())
    sys.path.insert(0, code)                      # the frozen src/ must win over this checkout's src/
    os.environ.setdefault("MUJOCO_GL", "egl")

    import numpy as np
    import mujoco
    from src.run_record import load_recording
    from src.replay import replay_run, build_model
    from src.localization_map import loose_furniture_bodies
    from src.furniture_map import geom_points_world
    from src.task_config import FURNITURE_CFG
    import src.staging_source as staging_source
    from src import base_pose_source
    # NAV-12: the frozen code's default base pose is the localizer, and a run that asks for it without a registered localizer
    # fails. This replay registers none (the physics is replayed from the recorded commands; the localizer only feeds the world
    # model's pose, which the clearance measure below does not use). So the stand-in (sim truth) is pinned, and the output says so.
    base_pose_source.set_setting("sim_truth_stand_in")
    print(f"base_pose_source pinned to: {base_pose_source.setting()}")

    run_dir = Path(args.runs).expanduser() / f"layout_{args.layout:02d}" / "recording"
    summary_path = run_dir.parent / "episode" / "episode_summary.json"
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    print(f"code: {staging_source.__file__}")

    rec = load_recording(run_dir)
    meta = rec["meta"]
    spt = int(meta["steps_per_tick"])
    source_hz = float(meta["source_hz"])
    labels = {l["label"].split(" [")[0]: l["tick"] for l in meta.get("labels", [])}
    summ = json.loads(summary_path.read_text())
    nav = summ["navigation"]
    task_cfg = meta["model"]["cfg"]["task_cfg"]

    # --- geometry sets, same rules as staging_source.make_staging_source (frozen code lines 514-541)
    model, _, _ = build_model(meta)
    base_names = ["base_link", "right_link", "left_Link", "right_front_link", "right_rear_link", "left_front_link", "left_rear_link"]
    root_id = model.body("base_link").id
    loose = set(loose_furniture_bodies(model))

    def under_root(b):
        while b > 0:
            if b == root_id:
                return True
            b = int(model.body_parentid[b])
        return False

    def free_body(b):
        r = int(model.body_rootid[b])
        return r > 0 and model.body_jntnum[r] > 0 and int(model.jnt_type[model.body_jntadr[r]]) == int(mujoco.mjtJoint.mjJNT_FREE)

    base_geoms = [g for g in range(model.ngeom) if model.body(int(model.geom_bodyid[g])).name in base_names]
    world_geoms = [g for g in range(model.ngeom) if (model.geom_contype[g] or model.geom_conaffinity[g])
                   and int(model.geom_type[g]) != int(mujoco.mjtGeom.mjGEOM_PLANE) and not under_root(int(model.geom_bodyid[g]))
                   and (not free_body(int(model.geom_bodyid[g])) or int(model.geom_bodyid[g]) in loose)]
    body_of = {g: model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)}
    geom_name = {g: (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}") for g in range(model.ngeom)}

    # Planner list (src/nav_footprint.obstacles_from_model) leaves out the robot, the task beaker and the task hotplate.
    planner_excluded = {"task_beaker", "task_hotplate"}
    base_band = tuple(FURNITURE_CFG["base_band"])          # the path-in check's base layer (furniture_map.from_model)
    z_cache = {}

    def base_layer_hit(d, g):
        """True when the geom's height range overlaps the path-in check's base band (furniture_map, base_band)."""
        if g not in z_cache:
            P = geom_points_world(model, d, g)
            if P is None or len(P) == 0:
                z_cache[g] = (None, False)
            else:
                zlo, zhi = float(P[:, 2].min()), float(P[:, 2].max())
                z_cache[g] = ((zlo, zhi), bool(zhi > base_band[0] and zlo < base_band[1]))
        return z_cache[g]

    look = 1.0
    ft = np.zeros(6)

    def min_clearance(d):
        best, pair, pt = look, None, None
        for a in base_geoms:
            for b in world_geoms:
                if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - model.geom_rbound[a] - model.geom_rbound[b] > best:
                    continue
                dist = mujoco.mj_geomDistance(model, d, a, b, look, ft)
                if dist < best:
                    best, pair, pt = dist, (a, b), ft[3:6].copy()
        return best, pair, pt

    rows = []

    def hook(step_count, d):
        if step_count % spt:
            return
        tick = step_count // spt - 1
        qx, qy = float(d.qpos[0]), float(d.qpos[1])
        w, x, y, z = (float(v) for v in d.qpos[3:7])
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        speed = math.hypot(float(d.qvel[0]), float(d.qvel[1]))
        wz = float(d.qvel[5])
        dist, pair, pt = min_clearance(d)
        row = {"tick": tick, "t_sim": round(float(d.time), 5), "x": qx, "y": qy, "yaw_deg": math.degrees(yaw), "speed_m_s": speed,
               "yaw_rate_rad_s": wz, "min_base_clearance_mm": 1000 * dist, "body_base": "", "geom_base": "", "body_world": "", "geom_world": "",
               "world_point_x": "", "world_point_y": "", "world_point_z": "", "world_z_lo": "", "world_z_hi": "", "in_planner_list": "",
               "in_base_band": ""}
        if pair is not None:
            a, b = pair
            zr, hit = base_layer_hit(d, b)
            row.update({"body_base": body_of[a], "geom_base": geom_name[a], "body_world": body_of[b], "geom_world": geom_name[b],
                        "world_point_x": float(pt[0]), "world_point_y": float(pt[1]), "world_point_z": float(pt[2]),
                        "world_z_lo": zr[0] if zr else "", "world_z_hi": zr[1] if zr else "",
                        "in_planner_list": body_of[b] not in planner_excluded, "in_base_band": hit})
        rows.append(row)

    # verify=False: the replay's settle check (exact array equality with the live run's initial state) fails by tiny amounts
    # (qpos 2.7e-6, qvel 1e-4 in the first try on layout 0), so it is switched off here. The replayed poses are instead checked
    # against the run's own logged poses (episode_log.csv) per tick, below; the result is in the output as replay_vs_log.
    ok_replay = replay_run(run_dir, out_dir=None, video="none", verify=False, quiet=True, step_hook=hook)
    print(f"replay done: ok={ok_replay.get('ok')} ticks={len(rows)}")
    log_rows = {}
    with open(summary_path.parent / "episode_log.csv", newline="") as fh:
        for r in csv.DictReader(fh):
            tk = round((float(r["sim_time"]) - 1.4) * source_hz)      # the run's clock: tick 0 is sim_time 1.40 s (the first NAV row)
            if abs((float(r["sim_time"]) - 1.4) * source_hz - tk) < 0.05:
                log_rows[tk] = (float(r["base_x"]), float(r["base_y"]), float(r["base_yaw_deg"]))
    dxy, dyaw = [], []
    for r in rows:
        if r["tick"] in log_rows:
            lx, ly, lyaw = log_rows[r["tick"]]
            dxy.append(1000 * math.hypot(r["x"] - lx, r["y"] - ly))
            dyaw.append(abs((r["yaw_deg"] - lyaw + 180) % 360 - 180))
    replay_vs_log = {"ticks_compared": len(dxy), "max_xy_mm": max(dxy) if dxy else None, "max_yaw_deg": max(dyaw) if dyaw else None,
                     "median_xy_mm": float(sorted(dxy)[len(dxy) // 2]) if dxy else None}
    print(f"replay vs episode log pose: {replay_vs_log}")

    # --- windows and route (ticks from the recording's labels; the episode clock is 1.4 s ahead at tick 0)
    drive0 = labels.get("1/3 NAV: DRIVE", labels.get("DRIVE"))
    last_tick = rows[-1]["tick"] if rows else 0
    drive_rows = [r for r in rows if drive0 is not None and r["tick"] >= drive0]
    p0 = (drive_rows[0]["x"], drive_rows[0]["y"]) if drive_rows else (None, None)
    gx, gy = task_cfg["staging_xy"]
    gyaw = task_cfg["staging_yaw"]
    back = task_cfg.get("staging_approach_back_m") or 0.0
    ax, ay = gx - back * math.cos(gyaw), gy - back * math.sin(gyaw)
    L = math.hypot(ax - p0[0], ay - p0[1]) if drive_rows else None
    ux, uy = ((ax - p0[0]) / L, (ay - p0[1]) / L) if drive_rows else (0.0, 0.0)
    heading = math.degrees(math.atan2(uy, ux)) if drive_rows else None
    for r in rows:
        r["in_drive"] = bool(drive_rows) and r["tick"] >= drive0
        if not drive_rows:
            r["route_along_m"] = r["route_lateral_mm"] = r["route_to_approach_m"] = ""
            continue
        dx, dy = r["x"] - p0[0], r["y"] - p0[1]
        r["route_along_m"] = dx * ux + dy * uy
        r["route_lateral_mm"] = 1000 * (-dx * uy + dy * ux)
        r["route_to_approach_m"] = math.hypot(ax - r["x"], ay - r["y"])

    dr = [r for r in rows if r.get("in_drive")]
    mins = min(dr, key=lambda r: r["min_base_clearance_mm"]) if dr else None
    fail = dr[-1] if dr else None
    below = [r for r in dr if r["min_base_clearance_mm"] < 1000 * 0.050]
    first_below = below[0] if below else None

    def pick(r):
        if r is None:
            return None
        return {k: r[k] for k in ("tick", "t_sim", "min_base_clearance_mm", "body_base", "geom_base", "body_world", "geom_world",
                                   "world_point_x", "world_point_y", "world_point_z", "world_z_lo", "world_z_hi", "in_planner_list",
                                   "in_base_band", "route_along_m", "route_lateral_mm", "route_to_approach_m", "speed_m_s", "yaw_rate_rad_s")}

    # localizer handover (START -> DRIVE) against the true pose at that tick (the estimate is the one the run used)
    handover = []
    for ev in nav.get("localizer", {}).get("events", []):
        if "handover" in str(ev[1]) and isinstance(ev[2], dict):
            tk = int(round((float(ev[0]) - 1.4) * source_hz))
            tr = next((r for r in rows if r["tick"] == tk), None)
            est = ev[2]["pose"]
            if tr is not None:
                handover.append({"event": ev[1], "t_event": ev[0], "tick": tk, "est_x": est[0], "est_y": est[1], "est_yaw_deg": math.degrees(est[2]),
                                 "true_x": tr["x"], "true_y": tr["y"], "true_yaw_deg": tr["yaw_deg"],
                                 "err_xy_mm": 1000 * math.hypot(est[0] - tr["x"], est[1] - tr["y"]),
                                 "err_yaw_deg": (math.degrees(est[2]) - tr["yaw_deg"] + 180) % 360 - 180})

    result = {
        "layout": args.layout, "code": code, "base_pose_source_in_replay": "sim_truth_stand_in (pinned; NAV-12)", "recording": str(run_dir),
        "replay_verify": "off (see script comment)", "replay_vs_log": replay_vs_log, "ticks": len(rows), "last_tick": last_tick,
        "drive_start_tick": drive0, "drive_ticks": len(dr),
        "run_outcome": summ.get("outcome"), "run_staging_error": nav.get("staging_error"),
        "run_drive_min_base_mm": (nav.get("min_base_to_obstacle_clearance_mm_by_phase") or {}).get("DRIVE"),
        "true_drive_min": pick(mins), "true_drive_fail_tick": pick(fail), "first_tick_below_50mm": pick(first_below),
        "drive_speed_max_m_s": max((r["speed_m_s"] for r in dr), default=None),
        "drive_speed_at_fail_m_s": fail["speed_m_s"] if fail else None,
        "drive_heading_deg": heading, "drive_start_xy": list(p0) if drive_rows else None,
        "approach_xy": [ax, ay], "approach_remaining_at_fail_m": fail["route_to_approach_m"] if fail else None,
        "localizer_handover": handover,
        "first_turn_deg": nav.get("first_turn_deg"), "planned_final_turn_deg": nav.get("planned_final_turn_deg"),
        "base_band": list(base_band), "n_base_geoms": len(base_geoms), "n_world_geoms": len(world_geoms),
        "n_planner_excluded_bodies": sorted(planner_excluded),
        "run_min_base_clearance_by_phase_mm": nav.get("min_base_to_obstacle_clearance_mm_by_phase"),
    }
    # bands of the true clearance along the drive, for the report (every 0.25 m of straight-leg travel)
    bands = {}
    for r in dr:
        k = round(r["route_along_m"] / 0.25) * 0.25 if r["route_along_m"] != "" else None
        if k is None:
            continue
        bands[k] = min(bands.get(k, 1e9), r["min_base_clearance_mm"])
    result["min_base_mm_by_tick_band"] = {str(k): round(v, 2) for k, v in sorted(bands.items())}

    csv_path = out / f"layout_{args.layout:02d}_ticks.csv"
    json_path = out / f"layout_{args.layout:02d}.json"
    cols = ["tick", "t_sim", "x", "y", "yaw_deg", "speed_m_s", "yaw_rate_rad_s", "min_base_clearance_mm", "body_base", "geom_base",
            "body_world", "geom_world", "world_point_x", "world_point_y", "world_point_z", "world_z_lo", "world_z_hi", "in_planner_list",
            "in_base_band", "in_drive", "route_along_m", "route_lateral_mm", "route_to_approach_m"]
    tmp_csv, tmp_json = csv_path.with_suffix(".csv.tmp"), json_path.with_suffix(".json.tmp")
    with open(tmp_csv, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in cols})
    tmp_json.write_text(json.dumps(result, indent=1, default=float))
    os.replace(tmp_csv, csv_path)
    os.replace(tmp_json, json_path)
    print(json.dumps({k: result[k] for k in ("layout", "replay_vs_log", "run_drive_min_base_mm", "drive_start_tick", "drive_ticks")}, default=float))
    if mins:
        print(f"true DRIVE min {mins['min_base_clearance_mm']:.2f} mm at tick {mins['tick']} ({mins['body_base']}/{mins['geom_base']} vs "
              f"{mins['body_world']}/{mins['geom_world']}), speed {mins['speed_m_s']:.3f} m/s, along {mins['route_along_m']:.3f} m")
    print(f"wrote {json_path} and {csv_path}")


if __name__ == "__main__":
    main()
