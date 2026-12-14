"""Stool-foot clearance at the closest moment of each DRIVE failure: true pose against the localizer's estimate, and the planner's map.

Read-only. Uses the recordings of the Shabbat 30-layout rerun and the per-layout records of the base-clearance diagnosis
(data/base_clearance/layout_NN.json and layout_NN_ticks.csv, written by experiments/base_clearance_diagnosis.py).

    python experiments/stool_clearance_check.py --records <folder with layout_NN.json/_ticks.csv> --out <file.json>

For each layout:
  * the closest tick is the replayed true minimum (layout JSON, true_drive_min.tick); its true base pose and speed are the CSV's.
  * the scene at that tick is rebuilt from the recording's initial state (the frozen code's own model), with the base set to the
    TRUE pose. The base-to-world clearance is then recomputed and checked against the CSV (sanity: a mismatch means the initial
    state does not give the same scene, and the output says so).
  * the ESTIMATED pose is the run's episode_log.csv base pose (base_x, base_y, base_yaw_deg), interpolated to the tick's sim time.
    It is the localizer's estimate: at the handover it equals the estimate in the layout JSON (checked by this script against
    localizer_handover). The clearance at that estimated pose is computed with the same geometry rules.
  * the route planner's map (src/nav_footprint.obstacles_from_model, every static collidable geom with its convex outline from above)
    and the planner's footprint (src/nav_footprint.robot_footprint at TASK_CFG pedestal_q) are evaluated along the DRIVE route
    (the straight leg from drive_start_xy to approach_xy, the run's heading). The run used the scripted DRIVE (NAV_CFG follow = False),
    so this is the route the robot drove, measured the way the planner would measure it. No A* route was computed.

The geometry rules (base geoms, world geoms, loose furniture) are the same as experiments/base_clearance_diagnosis.py.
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
    ap.add_argument("--code", default=os.path.expanduser("~/runs/layouts30_shabbat/code"), help="frozen code folder (its src/ is imported)")
    ap.add_argument("--runs", default=os.path.expanduser("~/runs/layouts30_shabbat"), help="folder with layout_NN/recording and layout_NN/episode")
    ap.add_argument("--records", required=True, help="folder with layout_NN.json and layout_NN_ticks.csv (base clearance diagnosis)")
    ap.add_argument("--layouts", default="1,3,4,5,7,11,19")
    ap.add_argument("--out", required=True, help="output JSON (written via a temporary file and a rename)")
    ap.add_argument("--skip-planner", action="store_true", help="only the true and estimated clearance (the planner pass is slow)")
    args = ap.parse_args()

    code = str(Path(args.code).expanduser().resolve())
    sys.path.insert(0, code)                      # the frozen src/ must win over this checkout's src/
    os.environ.setdefault("MUJOCO_GL", "egl")

    import numpy as np
    import mujoco
    from scipy.spatial import ConvexHull
    from src.run_record import load_recording, STATE_SPEC
    from src.replay import build_model
    from src.localization_map import loose_furniture_bodies
    from src.nav_footprint import robot_footprint, obstacles_from_model
    from src.task_config import TASK_CFG, NAV_CFG

    records = Path(args.records).expanduser()
    runs = Path(args.runs).expanduser()
    layouts = [int(v) for v in args.layouts.split(",") if v.strip()]
    tmp_out = Path(args.out + ".tmp")

    # ---------- geometry helpers (planar, convex polygons with counter-clockwise vertices)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def point_seg(p, a, b):
        ab = b - a
        L2 = float(ab @ ab)
        t = 0.0 if L2 == 0 else min(1.0, max(0.0, float((p - a) @ ab) / L2))
        return float(np.linalg.norm(p - (a + t * ab)))

    def seg_cross(p1, p2, q1, q2):
        d1, d2 = cross(q1, q2, p1), cross(q1, q2, p2)
        d3, d4 = cross(p1, p2, q1), cross(p1, p2, q2)
        return (d1 * d2 < 0) and (d3 * d4 < 0)

    def inside(poly, p):
        n = len(poly)
        return all(cross(poly[i], poly[(i + 1) % n], p) >= 0 for i in range(n))

    def convex_dist(A, B):
        """Distance between two convex polygons (0 when they overlap)."""
        if any(inside(B, p) for p in A) or any(inside(A, q) for q in B):
            return 0.0
        best = math.inf
        for i in range(len(A)):
            a1, a2 = A[i], A[(i + 1) % len(A)]
            for j in range(len(B)):
                b1, b2 = B[j], B[(j + 1) % len(B)]
                if seg_cross(a1, a2, b1, b2):
                    return 0.0
                best = min(best, point_seg(a1, b1, b2), point_seg(a2, b1, b2), point_seg(b1, a1, a2), point_seg(b2, a1, a2))
        return best

    def point_dist(p, poly):
        if inside(poly, p):
            return 0.0
        n = len(poly)
        return min(point_seg(p, poly[i], poly[(i + 1) % n]) for i in range(n))

    results = {"layouts": {}, "notes": {}}
    for lay in layouts:
        tag = f"layout_{lay:02d}"
        print(f"== {tag}", flush=True)
        jl = json.loads((records / f"{tag}.json").read_text())
        with open(records / f"{tag}_ticks.csv", newline="") as fh:
            ticks = {int(r["tick"]): r for r in csv.DictReader(fh)}
        run_dir = runs / tag / "recording"
        rec = load_recording(run_dir)
        meta = rec["meta"]
        model, _, _ = build_model(meta)
        print("model built", flush=True)

        def fresh_data():
            d = mujoco.MjData(model)
            mujoco.mj_setState(model, d, rec["initial_state"], STATE_SPEC)
            mujoco.mj_kinematics(model, d)
            return d

        # ---------- the replay's geometry sets (same rules as experiments/base_clearance_diagnosis.py)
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
        geom_name = {g: (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}") for g in range(model.ngeom)}
        body_of = {g: model.body(int(model.geom_bodyid[g])).name for g in range(model.ngeom)}
        parents = {n: model.body(model.body_parentid[model.body(n).id]).name for n in base_names}
        print("base geom parents:", parents, flush=True)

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
            if pair is None:
                return best, None, None
            a, b = pair
            return best, (body_of[a], geom_name[a], body_of[b], geom_name[b]), [float(v) for v in pt]

        def place_base(d, x, y, yaw_deg):
            d.qpos[0], d.qpos[1] = x, y
            h = math.radians(yaw_deg) / 2.0
            d.qpos[3:7] = [math.cos(h), 0.0, 0.0, math.sin(h)]
            mujoco.mj_kinematics(model, d)

        d = fresh_data()
        z0 = float(d.qpos[2])
        yaw_init = math.degrees(math.atan2(2 * (d.qpos[3] * d.qpos[6]), 1 - 2 * d.qpos[6] ** 2))
        print(f"initial base z {z0:.4f} m, yaw {yaw_init:.2f} deg (not used: the pose is set from the records)", flush=True)

        # ---------- sanity: recompute the CSV clearance at sample DRIVE ticks with the true base pose
        drive_ticks = sorted(t for t, r in ticks.items() if r["in_drive"] == "True")
        sample = drive_ticks[::40] + [jl["true_drive_min"]["tick"]]
        dif, pair_ok = [], 0
        for t in sample:
            r = ticks[t]
            place_base(d, float(r["x"]), float(r["y"]), float(r["yaw_deg"]))
            dist, pair, _ = min_clearance(d)
            dif.append(abs(1000 * dist - float(r["min_base_clearance_mm"])))
            if pair and pair[1] == r["geom_base"] and pair[3] == r["geom_world"]:
                pair_ok += 1
        sanity = {"ticks_checked": len(sample), "max_abs_diff_mm": max(dif), "closest_pair_matches": pair_ok}
        print("sanity vs CSV:", sanity, flush=True)

        # ---------- closest moment: true and estimated clearance
        tk = jl["true_drive_min"]["tick"]
        r = ticks[tk]
        t_sim = float(r["t_sim"])
        tx, ty, tyaw, speed = float(r["x"]), float(r["y"]), float(r["yaw_deg"]), float(r["speed_m_s"])
        true_mm = float(r["min_base_clearance_mm"])
        log = []
        with open(runs / tag / "episode" / "episode_log.csv", newline="") as fh:
            for row in csv.DictReader(fh):
                log.append((float(row["sim_time"]), float(row["base_x"]), float(row["base_y"]), float(row["base_yaw_deg"])))
        log.sort()
        ts = [q[0] for q in log]
        if t_sim <= ts[-1]:
            # inside the log: interpolate the estimate between the two rows around the tick
            k = max(i for i in range(len(ts)) if ts[i] <= t_sim)
            k2 = min(k + 1, len(ts) - 1)
            f = 0.0 if ts[k2] == ts[k] else (t_sim - ts[k]) / (ts[k2] - ts[k])
            ex = log[k][1] + f * (log[k2][1] - log[k][1])
            ey = log[k][2] + f * (log[k2][2] - log[k][2])
            dyaw = (log[k2][3] - log[k][3] + 180.0) % 360.0 - 180.0
            eyaw = log[k][3] + f * dyaw
            bracket = [ts[k], ts[k2]]
        else:
            # the log stops before the tick (its last row is ts[-1], e.g. 32.6 s, the tick is 32.65 s): the estimate at the tick is the
            # last logged estimate plus the TRUE base displacement from the last row's time to the tick (assumes the localizer error is
            # unchanged over that gap; the gap is 40 to 60 ms, so the error moves by about a millimetre at most; PROVISIONAL)
            last = min(ticks.values(), key=lambda q: abs(float(q["t_sim"]) - ts[-1]))
            lx, ly, lyaw_t = float(last["x"]), float(last["y"]), float(last["yaw_deg"])
            ex = log[-1][1] + (tx - lx)
            ey = log[-1][2] + (ty - ly)
            eyaw = log[-1][3] + ((tyaw - lyaw_t + 180.0) % 360.0 - 180.0)
            bracket = [ts[-1], t_sim]
            print(f"  log ends at {ts[-1]:.4f} s, tick at {t_sim:.4f} s: estimate extrapolated with the true displacement over {1000 * (t_sim - ts[-1]):.0f} ms", flush=True)
        place_base(d, tx, ty, tyaw)
        tdist, tpair, tpt = min_clearance(d)
        place_base(d, ex, ey, eyaw)
        edist, epair, ept = min_clearance(d)
        xy_err_mm = 1000 * math.hypot(ex - tx, ey - ty)
        yaw_err = (eyaw - tyaw + 180.0) % 360.0 - 180.0
        # the localizer's estimate at the handover, as recorded in the layout JSON, against the log at the same time (cross-check)
        ho = (jl.get("localizer_handover") or [{}])[-1]
        ho_check = None
        if "est_x" in ho:
            hk = max(i for i in range(len(ts)) if ts[i] <= float(ho["t_event"]) + 1e-6)
            ho_check = {"log_t": ts[hk], "log_xy": [log[hk][1], log[hk][2]], "est_xy": [ho["est_x"], ho["est_y"]]}

        if args.skip_planner:
            results["layouts"][tag] = {"closest_tick": tk, "t_sim": t_sim, "true_csv_mm": true_mm, "true_recomputed_mm": 1000 * tdist,
                                       "true_pair": tpair, "true_world_point": tpt, "estimated_mm": 1000 * edist, "estimated_pair": epair,
                                       "estimated_world_point": ept, "difference_est_minus_true_mm": 1000 * (edist - tdist),
                                       "localizer_xy_error_mm": xy_err_mm, "localizer_yaw_error_deg": yaw_err, "log_bracket_t": bracket,
                                       "true_xy": [tx, ty], "est_xy": [ex, ey], "true_yaw_deg": tyaw, "est_yaw_deg": eyaw,
                                       "speed_m_s": speed, "run_drive_min_mm": jl.get("run_drive_min_base_mm"), "sanity": sanity,
                                       "handover_cross_check": ho_check}
            print(tag, {k: round(v, 2) for k, v in results["layouts"][tag].items() if isinstance(v, float)}, flush=True)
            continue
        # ---------- planner's map and footprint at the same scene
        dobs = fresh_data()
        obstacles = obstacles_from_model(model, dobs)
        dfp = fresh_data()
        fp = robot_footprint(model, dfp, float(TASK_CFG["pedestal_q"]))
        poly = np.asarray(fp["polygon"], float)
        r_in, r_out = float(fp["r_in"]), float(fp["r_out"])
        stool_entries = [e for e in obstacles if str(e["id"]).startswith("stool")]
        p0 = np.asarray(jl["drive_start_xy"], float)
        ap_ = np.asarray(jl["approach_xy"], float)
        L = float(np.linalg.norm(ap_ - p0))
        h = math.radians(float(jl["drive_heading_deg"]))
        u = (ap_ - p0) / L
        R = np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]])
        route_pts = [p0 + u * s for s in np.arange(0.0, L + 1e-9, 0.025)]
        route_polys = [p + poly @ R.T for p in route_pts]
        track_tol = float(NAV_CFG["track_tol"])
        per_obstacle = []
        route_arr = np.asarray(route_pts)
        for e in obstacles:
            O = np.asarray(e["outline"], float)
            # cheap reject: the obstacle's centre is farther from the route than the footprint's radius plus 0.5 m
            cen = O.mean(axis=0)
            seg_d = min(point_seg(cen, p0, ap_), math.inf)
            if seg_d > r_out + 0.5:
                continue
            ds = [convex_dist(list(P), list(O)) for P in route_polys]
            if min(ds) < 0.5:
                per_obstacle.append({"id": e["id"], "min_clearance_mm": 1000 * min(ds), "at_route_m": float(np.arange(0.0, L + 1e-9, 0.025)[int(np.argmin(ds))]),
                                     "height_range": [round(e["height_range"][0], 3), round(e["height_range"][1], 3)],
                                     "outline_vertices": int(len(O)), "outline_min_xy": O.min(axis=0).round(3).tolist(), "outline_max_xy": O.max(axis=0).round(3).tolist()})
        per_obstacle.sort(key=lambda z: z["min_clearance_mm"])
        origin_d = []
        for e in stool_entries:
            O = np.asarray(e["outline"], float)
            origin_d.append({"id": e["id"], "origin_min_m": min(point_dist(p, list(O)) for p in route_pts)})
        stool_geoms = {}
        for g in range(model.ngeom):
            n = geom_name[g]
            if n.startswith("stool"):
                stool_geoms[n] = {"type": mujoco.mjtGeom(int(model.geom_type[g])).name, "size": [round(float(v), 3) for v in model.geom_size[g]],
                                  "body": body_of[g]}
        # the planner's cost at the origin's closest approach (Nav2 inflation rule as nav_grid._update_fields, grid rounding ignored)
        cost = {}
        for od in origin_d:
            dd = od["origin_min_m"]
            cost[od["id"]] = round(252.0 * math.exp(-NAV_CFG["cost_scaling_factor"] * max(dd - r_in, 0.0)), 1) if dd <= NAV_CFG["inflation_radius_extra"] + r_in else 0.0

        results["layouts"][tag] = {
            "closest_tick": tk, "t_sim": t_sim, "true_csv_mm": true_mm, "true_recomputed_mm": 1000 * tdist,
            "true_pair": tpair, "true_world_point": tpt,
            "estimated_mm": 1000 * edist, "estimated_pair": epair, "estimated_world_point": ept,
            "difference_est_minus_true_mm": 1000 * (edist - tdist),
            "localizer_xy_error_mm": xy_err_mm, "localizer_yaw_error_deg": yaw_err,
            "log_bracket_t": bracket, "true_xy": [tx, ty], "est_xy": [ex, ey], "true_yaw_deg": tyaw, "est_yaw_deg": eyaw,
            "speed_m_s": speed, "run_drive_min_mm": jl.get("run_drive_min_base_mm"),
            "sanity": sanity, "handover_cross_check": ho_check,
            "planner_footprint": {"r_in_m": r_in, "r_out_m": r_out, "h_top_m": fp["h_top"], "vertices": int(len(poly)), "pedestal_q": float(TASK_CFG["pedestal_q"])},
            "route": {"start_xy": p0.tolist(), "approach_xy": ap_.tolist(), "heading_deg": float(jl["drive_heading_deg"]), "length_m": L},
            "planner_track_tol_m": track_tol,
            "stool_planner_entries": [{"id": e["id"], "height_range": [round(e["height_range"][0], 3), round(e["height_range"][1], 3)],
                                       "outline_vertices": int(len(e["outline"])), "outline_min_xy": np.asarray(e["outline"]).min(axis=0).round(3).tolist(),
                                       "outline_max_xy": np.asarray(e["outline"]).max(axis=0).round(3).tolist()} for e in stool_entries],
            "stool_geoms": stool_geoms, "origin_to_route_m": origin_d, "inflation_cost_at_origin_min": cost,
            "planner_obstacles_near_route": per_obstacle[:8],
            "stool_planner_clearance_mm": [{"id": pe["id"], "min_clearance_mm": pe["min_clearance_mm"], "at_route_m": pe["at_route_m"]} for pe in per_obstacle if str(pe["id"]).startswith("stool")],
            "planner_obstacle_count": len(obstacles),
        }
        print(json.dumps({k: results["layouts"][tag][k] for k in ("true_csv_mm", "true_recomputed_mm", "estimated_mm", "difference_est_minus_true_mm",
                                                                   "localizer_xy_error_mm", "speed_m_s")}), flush=True)
        print("sanity", sanity, flush=True)
        print("stool planner clearance", results["layouts"][tag]["stool_planner_clearance_mm"], flush=True)
        print("nearest planner obstacles", [(p["id"], round(p["min_clearance_mm"], 1), p["at_route_m"]) for p in per_obstacle[:5]], flush=True)
        print("origin to route", origin_d, cost, flush=True)

    results["notes"] = {"estimate": "episode_log.csv base pose (the localizer estimate), interpolated to the closest tick's sim time",
                        "planner_route": "scripted DRIVE straight leg (NAV_CFG follow = False in the run); no A* route computed",
                        "footprint": "planner footprint = convex hull from above of all robot collision geoms at TASK_CFG pedestal_q (src/nav_footprint.robot_footprint)",
                        "track_tol_m": float(NAV_CFG["track_tol"]), "inflation_radius_extra_m": float(NAV_CFG["inflation_radius_extra"]),
                        "cost_scaling_factor": float(NAV_CFG["cost_scaling_factor"]), "cell_m": float(NAV_CFG["cell"]),
                        "min_block_height_m": float(NAV_CFG["min_block_height"])}
    tmp_out.parent.mkdir(parents=True, exist_ok=True)
    tmp_out.write_text(json.dumps(results, indent=1, default=float))
    os.replace(tmp_out, args.out)
    print("wrote", args.out, flush=True)


if __name__ == "__main__":
    main()
