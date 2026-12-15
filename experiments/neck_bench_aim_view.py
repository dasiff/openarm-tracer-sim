"""Does the camera see the target bench while the neck is aimed at it during the DRIVE approach? (NAV-110, David 2026-12-15 item 1.)
Geometry only, the same method as experiments/neck_bench_view.py (the bench top's sample points projected into the eagle camera's image, no
occlusion test). Poses: the DRIVE approach from TASK_CFG (neck_bench_view.approach_rows). At each pose the aim is computed from the neck
pivot (neck_drive.neck_pivot, the base's rest height, the pedestal height), the bench top centre (neck_drive.bench_top_centre, lab map), and
clamped with neck_drive.clamp using the table in force (read through the existing loader; the table file is not edited here).
Reported per pose: the aim (commanded, before the clamp), the clamped aim (used), and the working pose clamped (the old choice), with the
bench share (fraction of sample points inside the image, in front of the lens).

    MUJOCO_GL=egl python experiments/neck_bench_aim_view.py --out <json> [--every N]   (through experiments/run_capped.sh, CAP_GB=3.3)
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src import head as H                     # noqa: E402
from src import neck_drive as nd              # noqa: E402
from src import robot_specs                   # noqa: E402
from src.localization_map import base_rest_height  # noqa: E402
import neck_bench_view as NBV                 # noqa: E402  (the projection and the approach poses)

ARMS = [f"openarm_{s}_joint{k}" for s in ("left", "right") for k in range(1, 8)]
WORK = (0.0, float(robot_specs.HEAD_CFG["home_tilt_below_level_deg"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--every", type=int, default=6, help="every Nth 0.1 m step of the approach")
    args = ap.parse_args()
    import lidar_test as lt
    sim = lt.load_task()
    model = sim.model
    data = mujoco.MjData(model)
    geoms = NBV.bench_geoms(model)
    if not geoms:
        raise SystemExit("no bench box geoms found in the scene")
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
    table = nd.load_table()
    bench = nd.bench_top_centre()
    rows = NBV.approach_rows(args.every)
    out_rows = []
    for r in rows:
        x, y, yaw = float(r["base_x"]), float(r["base_y"]), math.radians(float(r["base_yaw_deg"]))
        ped = float(r["pedestal_m"])
        pivot = nd.neck_pivot(x, y, yaw, base_z, ped)
        aim_p, aim_t = nd.aim_angles(pivot, yaw, bench)
        clamp = nd.clamp(aim_p, aim_t, table)
        used = WORK if clamp["hold"] else (clamp["pan_deg"], clamp["tilt_below_level_deg"])
        data.qpos[:] = model.qpos0
        data.qpos[base_j:base_j + 3] = (x, y, base_z)
        data.qpos[base_j + 3:base_j + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
        data.qpos[ped_adr] = ped
        for a, col in zip(arm_adr, [f"left_joint{k}" for k in range(1, 8)] + [f"right_joint{k}" for k in range(1, 8)]):
            data.qpos[a] = float(r[col])
        res = {}
        for lab, (p, t) in (("aim", (aim_p, aim_t)), ("clamped_aim", used), ("working_clamped", None)):
            if t is None:
                c = nd.clamp(WORK[0], WORK[1], table)
                p, t = (WORK if c["hold"] else (c["pan_deg"], c["tilt_below_level_deg"]))
            data.qpos[pan_adr] = math.radians(p)
            data.qpos[tilt_adr] = math.radians(H.tilt_joint_from_below_level(t))
            mujoco.mj_kinematics(model, data)
            mujoco.mj_comPos(model, data)
            mujoco.mj_camlight(model, data)
            cpos = data.cam_xpos[cam_id].copy()
            cR = data.cam_xmat[cam_id].reshape(3, 3).copy()
            share = NBV.project(NBV.top_points(model, data, geoms), cpos, cR, fovy, width, height)
            res[lab] = {"pan_deg": round(float(p), 2), "tilt_below_level_deg": round(float(t), 2), "share": round(share, 4)}
        out_rows.append({"t": float(r["sim_time"]), "base_x": round(x, 4), "base_y": round(y, 4), "yaw_deg": round(math.degrees(yaw), 2),
                         "dist_to_bench_m": round(NBV.base_to_bench_m(x, y), 4), "clamp_held": bool(clamp["hold"]), **res})
    doc = {"variant": robot_specs.NECK_DRIVE_SPECS["variant_in_force"], "table_has_allowed": bool(any(table.values())),
           "bench_top_centre": [round(v, 4) for v in bench], "poses": len(out_rows), "rows": out_rows}
    tmp = Path(args.out).with_suffix(".json.tmp")
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, args.out)
    shares = [r["clamped_aim"]["share"] for r in out_rows]
    work = [r["working_clamped"]["share"] for r in out_rows]
    print(f"poses {len(out_rows)}; clamped-aim share min {min(shares):.3f} median {sorted(shares)[len(shares)//2]:.3f} max {max(shares):.3f}; "
          f"working pose clamped share median {sorted(work)[len(work)//2]:.3f}; wrote {args.out}")


if __name__ == "__main__":
    main()
