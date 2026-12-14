"""Geometry of NAV-76 (navigation item 3g follow-up, Dec 14): which parts of the upper-body checked volume the neck camera can see at all.

No depth image is used: each view is EMPTY (no return, no own body), so "seen" here means only "inside the camera's field at that pan and tilt, and
within the range". This is the largest set the camera could ever see; the scene can only make it smaller. Prints, for the clear circle (the
sweep and its margin, as the robot uses it), the creep strip and the retry corridor, the share of checked points inside the views, the share by
azimuth (the circle), the camera's height above the floor and its field limits, at level tilt (the build) and at the working tilt (50 deg below
level, M466) for comparison.

    python experiments/nav76_geometry.py --out data/logs/nav76_geometry/<name>
"""

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))

import lidar_test as lt  # noqa: E402
from src import head, robot_specs  # noqa: E402
from src.depth_check import DepthChecker, camera_pose  # noqa: E402
from src.localization_map import base_rest_height, load_or_build_localization_map  # noqa: E402
from src.self_orientation import base_half_length_m, home_sweep_radius_m  # noqa: E402
from src.task_config import TASK_CFG  # noqa: E402
from src.odometry import wrap_angle  # noqa: E402


def empty_view(dc, pan_rad):
    """A view with no return and no own body (the field only)."""
    shape = dc.dirs.shape[:2]
    return {"pan": float(pan_rad), "depth": np.full(shape, np.nan), "mask": np.zeros(shape, bool)}


def seen_share(dc, pts, pans_deg):
    """The share of the points that lie in the field of at least one of the pans (empty views)."""
    views = [empty_view(dc, math.radians(p)) for p in pans_deg]
    seen = np.zeros(pts.shape[0], bool)
    for v in views:
        seen |= dc._seen_empty(pts, v)
    return float(np.mean(seen)) if pts.shape[0] else None, seen


def checker_at_tilt(model, base_z, tilt_below_level_deg):
    """A DepthChecker whose camera is at the given tilt below level (no camera stand-in is used)."""
    dc = DepthChecker(model, None, base_z)
    dc.level_rad = math.radians(float(head.tilt_joint_from_below_level(float(tilt_below_level_deg))))
    dc._cache = {}
    return dc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    sim = lt.load_task()
    maps, source, _ = load_or_build_localization_map(sim.model, sim.data)
    base_z = base_rest_height(sim.model)
    radius, _ = home_sweep_radius_m(sim.model)
    margin = float(robot_specs.SELF_ORIENTATION_SPECS["clear_circle_margin_m"])
    clear_r = radius + margin
    hw = float(maps["meta"]["base_half_width_m"])
    hl = base_half_length_m(sim.model)
    step_creep = float(robot_specs.SELF_ORIENTATION_SPECS["creep_step_m"])     # the creep checks the next creep_step_m of forward travel
    creep_clear = float(robot_specs.SELF_ORIENTATION_SPECS["creep_clearance_m"])
    retry_len = float(robot_specs.SELF_ORIENTATION_SPECS["open_check_drive_m"]) + float(robot_specs.SELF_ORIENTATION_SPECS["open_check_margin_m"]) + hl
    retry_hw = hw + float(robot_specs.SELF_ORIENTATION_SPECS["open_check_margin_m"])
    result = {"sweep_radius_m": round(radius, 4), "clear_radius_m": round(clear_r, 4), "half_length_m": round(hl, 4),
              "half_width_m": round(hw, 4), "map_source": source, "tilts": {}}
    band_low = float(robot_specs.DEPTH_CHECK_SPECS["upper_band_low_m"])
    for tilt in (0.0, 50.0):
        dc = checker_at_tilt(sim.model, base_z, tilt)
        pos0, _ = dc._pose_for_pan(0.0)
        fovy = dc.fovy
        hfov = math.degrees(2.0 * math.atan(math.tan(math.radians(fovy) / 2.0) * dc.width / dc.height))
        raw_world, _ = camera_pose(sim.model, (0.0, 0.0, 0.0), (0.0, dc.level_rad), base_z)     # the same pose, in the world (base origin at base_z)
        entry = {"tilt_below_level_deg": tilt, "camera_z_world_m": round(float(raw_world[2]), 4), "camera_z_base_frame_m": round(float(pos0[2]), 4),
                 "camera_height_above_floor_m": round(float(raw_world[2]), 3),
                 "vertical_field_deg": [round(-(fovy / 2) + tilt, 1), round(fovy / 2 + tilt, 1)], "horizontal_field_half_deg": round(hfov / 2, 1),
                 "band_floor_m": band_low}
        circle = dc.checked_grid("circle", radius_m=clear_r, inner_m=radius)
        pans_sweep = tuple(float(p) for p in robot_specs.DEPTH_CHECK_SPECS["upper_check_pans_deg"])
        share_all, seen_c = seen_share(dc, circle, pans_sweep)
        entry["circle"] = {"points": int(circle.shape[0]), "seen_share_sweep_-90_0_90": round(share_all, 4) if share_all is not None else None}
        for p in pans_sweep:
            s_p, _ = seen_share(dc, circle, (p,))
            entry["circle"][f"seen_share_pan_{int(p)}"] = round(s_p, 4)
        az = np.degrees(np.arctan2(circle[:, 1], circle[:, 0]))
        by_az = {}
        for lo in range(-180, 180, 30):
            sel = (az >= lo) & (az < lo + 30)
            by_az[f"{lo}..{lo + 30}"] = None if not np.any(sel) else round(float(np.mean(seen_c[sel])), 3)
        entry["circle"]["seen_share_by_azimuth_deg"] = by_az
        strip = dc.checked_grid("strip", x_lo=hl, x_hi=hl + step_creep + creep_clear, half_width=hw + creep_clear)
        s_strip, _ = seen_share(dc, strip, (0.0,))
        entry["creep_strip"] = {"points": int(strip.shape[0]), "seen_share_pan_0": None if s_strip is None else round(s_strip, 4)}
        corr = dc.checked_grid("strip", x_lo=0.0, x_hi=retry_len, half_width=retry_hw, footprint=(hl, hw))
        s_corr, _ = seen_share(dc, corr, (0.0,))
        entry["retry_corridor"] = {"points": int(corr.shape[0]), "seen_share_pan_0": None if s_corr is None else round(s_corr, 4)}
        result["tilts"][str(tilt)] = entry
        print(json.dumps(entry, indent=1), flush=True)
    print("pan sweep (level tilt) sees the circle at a share of", result["tilts"]["0.0"]["circle"]["seen_share_sweep_-90_0_90"], flush=True)
    target = out / "nav76_geometry.json"
    tmp = target.with_suffix(".tmp.json")
    tmp.write_text(json.dumps(result, indent=1))
    tmp.replace(target)
    print(f"wrote {target}", flush=True)


if __name__ == "__main__":
    main()
