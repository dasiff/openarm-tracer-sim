"""Item 3g follow-up, option D (read-only): why the retry drive of start 25 stops.

    python experiments/start25_retry_diagnosis.py --out <folder>

Runs the 30-start study's start 25 (the same start draw, seeds and script as self_orientation_check.py; a harsh start) and, when the
procedure stops at a retry drive or its sweep check, looks at the simulator (ORACLE, diagnosis only: nothing here feeds the procedure):
the true pose at the stop, and along the drive's corridor (the robot's heading, the robot's own width plus the margin) the first
non-robot geom each ray hits (mj_ray, stepping past the robot's own geoms), with the distance. The question: is the corridor blocked by a real
object (named, at a distance inside the drive plus its margins), or by something the camera cannot see?
Writes <folder>/start25_diagnosis.json. Build nothing; the answer goes into the report.
"""

import argparse
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import self_orientation_check as SOC  # noqa: E402  (the study: starts, seeds, rig, procedure)
import lidar_test as lt  # noqa: E402
from src import robot_specs  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map, robot_body_ids  # noqa: E402
from src.self_orientation import base_half_length_m  # noqa: E402

START = 25


def first_outside_robot(model, data, origin, direction, own):
    """The first non-robot geom along the ray (mj_ray, stepping past the robot's own geoms). Returns (name or 'none', distance m or None)."""
    d = np.asarray(direction, float) / np.linalg.norm(direction)
    o = np.asarray(origin, float).copy()
    travelled = 0.0
    for _ in range(12):
        gid = np.zeros(1, dtype=np.int32)
        dist = mujoco.mj_ray(model, data, o, d, None, 1, -1, gid)
        if dist < 0 or int(gid[0]) < 0:
            return "none", None
        body = int(model.geom_bodyid[int(gid[0])])
        if body in own:
            o = o + d * (dist + 1e-3)
            travelled += dist + 1e-3
            continue
        gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(gid[0])) or "unnamed geom"
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or "unnamed body"
        return f"{bname} / {gname}", round(travelled + dist, 4)
    return "unresolved", None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ARGS = ap.parse_args()
    out = Path(ARGS.out)
    out.mkdir(parents=True, exist_ok=True)
    rigs = []
    original_init = SOC.Rig.__init__

    def keep_rig(self, *a, **k):
        original_init(self, *a, **k)
        rigs.append(self)
    SOC.Rig.__init__ = keep_rig

    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius = SOC.clear_radius_report(sim.model)
    clear_radius = radius["clear_radius_m"]
    accepted, _ = SOC.sample_starts_parking_rule(sim, base_z, maps, clear_radius, sum(n for _, n in SOC.LEVELS), SOC.START_SEED)
    level = [name for name, n in SOC.LEVELS for _ in range(n)][START]
    s = accepted[START]
    row = SOC.run_random(sim, maps, base_z, START, level, s["pose"], (7000 + START, 8000 + START, 9000 + START), clear_radius, camera=True)
    rig = rigs[-1]
    so = rig.so
    half_w = float(maps["meta"]["base_half_width_m"])
    half_l = base_half_length_m(sim.model)
    so_specs = robot_specs.SELF_ORIENTATION_SPECS
    dm = robot_specs.DEPTH_CHECK_SPECS
    drive = float(so_specs["open_check_drive_m"])
    margin = float(so_specs["open_check_margin_m"])
    corridor_end = drive + margin + half_l
    own = set(int(b) for b in robot_body_ids(sim.model))
    report = {"start": START, "level": level, "pose_xy_h_deg": [round(s["pose"][0], 3), round(s["pose"][1], 3), round(math.degrees(s["pose"][2]), 1)],
              "status": row["status"], "reason": row["reason"], "stop_time_s": row["run_time_s"], "upper_blocks": row["upper_blocks"],
              "open_choices": row["open_choices"], "map_source": source,
              "corridor": {"drive_m": drive, "margin_m": margin, "half_length_m": round(half_l, 4), "half_width_m": round(half_w, 4),
                           "end_from_origin_m": round(corridor_end, 4)},
              "depth_check_specs": {k: dm[k] for k in ("upper_band_low_m", "stride_px", "seen_tol_m") if k in dm}}
    # the true pose at the stop (oracle, diagnosis only)
    report["true_pose_at_end"] = [round(rig.x, 4), round(rig.y, 4), round(math.degrees(rig.h), 2)]
    # rays from the neck height (the camera is at about 1.47 m) and from the lower band (0.30 m), across the corridor
    lanes = np.linspace(-(half_w + margin), half_w + margin, 9)
    heights = [0.30, 0.60, 1.00, 1.30, 1.60, 2.00]
    hits = []
    for yl in lanes:
        for hz in heights:
            c, sn = math.cos(rig.h), math.sin(rig.h)
            origin = np.array([rig.x - sn * yl, rig.y + c * yl, hz])
            direction = np.array([c, sn, 0.0])
            name, dist = first_outside_robot(sim.model, sim.data, origin, direction, own)
            hits.append({"lane_y_m": round(float(yl), 3), "height_m": hz, "first_object": name, "distance_m": dist,
                         "inside_corridor": dist is not None and dist <= corridor_end})
    report["rays"] = hits
    inside = [h for h in hits if h["inside_corridor"]]
    report["summary"] = {"rays": len(hits), "rays_inside_corridor": len(inside),
                         "nearest_object_m": min((h["distance_m"] for h in hits if h["distance_m"] is not None), default=None),
                         "objects_in_corridor": sorted({h["first_object"] for h in inside})}
    target = out / "start25_diagnosis.json"
    tmp = target.with_suffix(".tmp.json")
    tmp.write_text(json.dumps(report, indent=1, default=float))
    tmp.replace(target)
    print(json.dumps(report["summary"], indent=1), flush=True)
    print(f"wrote {target}", flush=True)


if __name__ == "__main__":
    main()
