"""Does the camera still see the bench while the neck is held to the allowed angles? (NAV-82 step D, David 2026-12-14.) Geometry only: the base
and arm poses come from a recorded run (the manual baseline's CSV: base_x, base_y, base_yaw_deg, pedestal, arm joints), the scene is loaded
without stepping, the camera pose comes from MuJoCo's forward kinematics at the neck angles, and the bench top's sample points are
projected into the eagle camera's image (lens from robot_specs CAMERA_SPECS "eagle_cam": fovy, resolution). No occlusion test: the share
counts sample points inside the image, in front of the lens.

Commanded neck angles checked at each approach pose: the check's aim pans (HEAD_CFG-independent list DEPTH_CHECK_SPECS aim_pans_deg at
level tilt), the upper-body pans (upper_check_pans_deg at level), and the working pose (pan 0, tilt 50). Each is clamped with src/neck_drive.py
(the variant in force). If the table holds (no allowed angle), the neck stays at the working pose and that is the angle used.

    MUJOCO_GL=egl python experiments/neck_bench_view.py --csv <manual.csv> --out <json>   (through experiments/run_capped.sh, CAP_GB=3.3)
"""
import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src import head as H                     # noqa: E402
from src import neck_drive as nd              # noqa: E402
from src import robot_specs                   # noqa: E402
from src.localization_map import base_rest_height  # noqa: E402

ARMS = [f"openarm_{s}_joint{k}" for s in ("left", "right") for k in range(1, 8)]
WORK = (0.0, float(robot_specs.HEAD_CFG["home_tilt_below_level_deg"]))


def bench_geoms(model):
    """The bench's box geoms: any geom whose name or body name contains 'bench' and is a box."""
    out = []
    for g in range(model.ngeom):
        gn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        bn = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[g]) or ""
        if ("bench" in gn or "bench" in bn) and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
            out.append(g)
    return out


def top_points(model, data, geoms):
    """Sample points on the top faces of the bench boxes (world frame), 9 x 5 per box."""
    pts = []
    for g in geoms:
        c = data.geom_xpos[g]
        R = data.geom_xmat[g].reshape(3, 3)
        hx, hy, hz = model.geom_size[g]
        for u in np.linspace(-hx, hx, 9):
            for v in np.linspace(-hy, hy, 5):
                pts.append(c + R @ np.array([u, v, hz]))
    return np.array(pts)


def project(points, cam_pos, cam_R, fovy_deg, width, height):
    """Share of points inside the image and in front of the lens (MuJoCo camera: looks along -z, +x right, +y up)."""
    rel = (points - cam_pos) @ cam_R                  # camera-frame coordinates (columns of cam_R are the camera axes)
    z = -rel[:, 2]
    front = z > 1e-6
    tan_y = math.tan(math.radians(fovy_deg) / 2.0)
    tan_x = tan_y * width / height
    with np.errstate(divide="ignore", invalid="ignore"):
        u = rel[:, 0] / z
        v = rel[:, 1] / z
    inside = front & (np.abs(u) <= tan_x) & (np.abs(v) <= tan_y)
    return float(inside.mean()) if len(points) else 0.0


def base_to_bench_m(x, y):
    """Distance from the base origin to the bench top rectangle (TASK_CFG world frame: x +-2.2, y +-0.8)."""
    dx = max(abs(x) - 2.2, 0.0)
    dy = max(abs(y) - 0.8, 0.0)
    return math.hypot(dx, dy)


def approach_rows(step_m):
    """The DRIVE approach as poses (no run needed): the straight leg from the spawn (TASK_CFG spawn_xy, heading -90 deg while it drives
    toward the bench) to the approach spot (staging_approach_xy), then the creep-in to the staging pose (TASK_CFG staging_xy, yaw
    staging_yaw). Arms at the zombie pose (TASK_CFG home_q_left/right, src/staging_source.py DRIVE), pedestal at TASK_CFG pedestal_q."""
    from src.staging_source import staging_approach_xy
    from src.task_config import TASK_CFG
    sx, sy = TASK_CFG["spawn_xy"]
    ax, ay = staging_approach_xy(TASK_CFG)
    gx, gy = TASK_CFG["staging_xy"]
    yaw_drive = -90.0
    yaw_stage = math.degrees(TASK_CFG["staging_yaw"])
    n = max(2, int(math.hypot(ax - sx, ay - sy) / (0.1 * step_m)) + 1)
    pts = [(sx + (ax - sx) * k / (n - 1), sy + (ay - sy) * k / (n - 1), yaw_drive) for k in range(n)]
    m = max(2, int(math.hypot(gx - ax, gy - ay) / 0.1))
    pts += [(ax + (gx - ax) * k / m, ay + (gy - ay) * k / m, yaw_stage) for k in range(1, m + 1)]
    rows = []
    for i, (x, y, yaw) in enumerate(pts[::step_m]):
        r = {"sim_time": f"{i * 0.1:.2f}", "base_x": f"{x:.6f}", "base_y": f"{y:.6f}", "base_yaw_deg": f"{yaw:.6f}",
             "pedestal_m": f"{TASK_CFG['pedestal_q']:.6f}"}
        for k, v in enumerate(TASK_CFG["home_q_left"]):
            r[f"left_joint{k + 1}"] = f"{v:.9f}"
        for k, v in enumerate(TASK_CFG["home_q_right"]):
            r[f"right_joint{k + 1}"] = f"{v:.9f}"
        rows.append(r)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True, help="a manual CSV, or the word approach (the DRIVE approach poses from TASK_CFG, see approach_rows)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--variant", default=None, help="table variant to clamp with (default: the one in force)")
    ap.add_argument("--every", type=int, default=6, help="use every Nth CSV row (approach: every Nth 0.1 m step)")
    args = ap.parse_args()
    import lidar_test as lt                       # the scene loader (no stepping here)
    sim = lt.load_task()
    model = sim.model
    data = mujoco.MjData(model)
    geoms = bench_geoms(model)
    if not geoms:
        raise SystemExit("no bench box geoms found in the scene")
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in geoms]
    print(f"bench geoms ({len(geoms)}): {names}")
    base_j = model.joint("base_float").qposadr[0]
    base_z = base_rest_height(model)
    ped_adr = int(model.joint("pedestal_joint").qposadr[0])
    arm_adr = [int(model.joint(n).qposadr[0]) for n in ARMS]
    pan_adr = int(model.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(model.joint(H.TILT_JOINT).qposadr[0])
    cam_id = model.camera("eagle_cam").id
    lens = next(c for c in robot_specs.CAMERA_SPECS if c["name"] == "eagle_cam")
    width, height = (int(v) for v in lens["resolution"])
    fovy = float(lens["fovy"])
    variant = args.variant or robot_specs.NECK_DRIVE_SPECS["variant_in_force"]
    table = nd.load_table(variant=variant)
    dc = robot_specs.DEPTH_CHECK_SPECS
    cmds = [("aim", p, 0.0) for p in dc["aim_pans_deg"]] + [("upper", p, 0.0) for p in dc["upper_check_pans_deg"]] + [("work", WORK[0], WORK[1])]
    if args.csv == "approach":
        rows = approach_rows(args.every)
    else:
        rows = list(csv.DictReader(open(args.csv, encoding="utf-8")))[::args.every]
    out_rows = []
    for r in rows:
        x, y, yaw = float(r["base_x"]), float(r["base_y"]), math.radians(float(r["base_yaw_deg"]))
        data.qpos[:] = model.qpos0
        data.qpos[base_j:base_j + 3] = (x, y, base_z)
        data.qpos[base_j + 3:base_j + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        data.qpos[ped_adr] = float(r["pedestal_m"])
        for a, col in zip(arm_adr, [f"left_joint{k}" for k in range(1, 8)] + [f"right_joint{k}" for k in range(1, 8)]):
            data.qpos[a] = float(r[col])
        for kind, pn, tl in cmds:
            res_list = []
            clamp = nd.clamp(pn, tl, table)
            if clamp["hold"]:
                cp, ct = WORK
            else:
                cp, ct = clamp["pan_deg"], clamp["tilt_below_level_deg"]
            for lab, (p, t) in (("commanded", (pn, tl)), ("used", (cp, ct))):
                data.qpos[pan_adr] = math.radians(p)
                data.qpos[tilt_adr] = math.radians(H.tilt_joint_from_below_level(t))
                mujoco.mj_kinematics(model, data)
                mujoco.mj_comPos(model, data)
                mujoco.mj_camlight(model, data)                  # sets cam_xpos / cam_xmat (not set by mj_kinematics)
                cpos = data.cam_xpos[cam_id].copy()
                cR = data.cam_xmat[cam_id].reshape(3, 3).copy()
                pts = top_points(model, data, geoms)
                share = project(pts, cpos, cR, fovy, width, height)
                res_list.append({"which": lab, "pan_deg": round(float(p), 2), "tilt_below_level_deg": round(float(t), 2),
                                 "share": round(share, 4), "visible": bool(share > 0.0)})
            out_rows.append({"t": float(r["sim_time"]), "base_x": round(x, 4), "base_y": round(y, 4), "yaw_deg": round(math.degrees(yaw), 2),
                             "dist_to_bench_m": round(base_to_bench_m(x, y), 4), "kind": kind, "held": bool(clamp["hold"]),
                             "commanded": res_list[0], "used": res_list[1]})
    doc = {"variant": variant, "table_has_allowed": bool(any(table.values())),
           "poses_from": os.path.basename(args.csv), "rows": out_rows}
    tmp = Path(args.out).with_suffix(".json.tmp")
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, args.out)
    print(f"variant {doc['variant']}, table has allowed angles: {doc['table_has_allowed']}; poses {len(rows)}; wrote {args.out}")


if __name__ == "__main__":
    main()
