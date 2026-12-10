"""Neck parts vs the robot's FIXED parts (David, camera-head neck, 2026-12-08): the smallest mesh distance for each pair over the whole
neck range, pan -90..+90 and tilt 0..82 deg below level, in 5 deg steps. Geometry only: the robot-only model, no stepping, the neck's
pan and tilt joints set and mj_forward. Distances are MuJoCo mesh distances between the convex collision hulls (mj_geomDistance), capped at
0.5 m (a value of 500 mm means "no closer than 500 mm").

Fixed parts: left and right shoulder mounts (the arms' link 0, torso-fixed), the torso (openarm_body_link0), and the mounting plate
(head_bracket_plate, fixed to the torso top). Neck parts: the pan servo case (fixed to the plate), the pan part (horn, side frame, tilt
servo), the tilt bracket and the camera box. Groups are the filter's boxes (neck_cad.json filter_boxes, the solids of each box).

    MUJOCO_GL=egl python experiments/neck_fixed_sweep.py          (run it through experiments/run_capped.sh)

Writes data/camera_head/neck_fixed_sweep.json (atomic) and prints the table: pair, smallest distance (mm), pan and tilt at that
smallest distance, and the solids. Changes nothing in the model or the filter.
"""
import json
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src import head as H                                        # noqa: E402
from src.safety_filter.robot_model import shared_robot_only_model  # noqa: E402

DISTMAX = 0.5                                                    # m: distances above this are reported as the cap
PAN_DEG = np.arange(-90.0, 90.0 + 1e-9, 5.0)                     # pan, deg (positive = left)
TILT_DEG = np.append(np.arange(0.0, 82.0, 5.0), 82.0)            # tilt, deg BELOW LEVEL (config range 0 to 82)
NECK_PARTS = ["head_pan_servo", "head_pan_part", "head_tilt_bracket", "eagle_cam_body_box", "head_bracket_plate"]
FIXED_GEOMS = {                                                  # fixed part -> collision geoms of the model
    "left_shoulder_mount": ["openarm_left_link0_collision"],
    "right_shoulder_mount": ["openarm_right_link0_collision"],
    "torso": ["openarm_body_link0_collision"],
    "plate": ["head_bracket_plate"],
}
OUT = ROOT / "data" / "camera_head" / "neck_fixed_sweep.json"


def main():
    from src.head import neck_cad
    rec = neck_cad()
    boxes = rec["filter_boxes"]                                   # shape id -> list of solid labels
    label_geoms = {shape: list(boxes[shape]["solids"]) for shape in NECK_PARTS}
    m = shared_robot_only_model()
    d = mujoco.MjData(m)
    gid = lambda name: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)
    for names in list(label_geoms.values()) + list(FIXED_GEOMS.values()):
        for n in names:
            if gid(n) < 0:
                raise SystemExit(f"geom not in the model: {n}")
    pan_adr = int(m.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(m.joint(H.TILT_JOINT).qposadr[0])
    pairs = []
    for part in NECK_PARTS:
        for fixed in FIXED_GEOMS:
            if part == "head_bracket_plate" and fixed == "plate":
                continue
            pairs.append((part, fixed))
    best = {p: None for p in pairs}
    fromto = np.zeros(6)
    for tl in TILT_DEG:
        for pn in PAN_DEG:
            mujoco.mj_resetData(m, d)
            d.qpos[pan_adr] = np.radians(pn)
            d.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tl))
            mujoco.mj_forward(m, d)
            for part, fixed in pairs:
                for a in label_geoms[part]:
                    for b in FIXED_GEOMS[fixed]:
                        dist = mujoco.mj_geomDistance(m, d, gid(a), gid(b), DISTMAX, fromto)
                        if best[(part, fixed)] is None or dist < best[(part, fixed)]["m"]:
                            best[(part, fixed)] = {"m": float(dist), "pan_deg": float(pn), "tilt_below_level_deg": float(tl),
                                                   "neck_solid": a, "fixed_geom": b}
    rows = []
    for (part, fixed), v in best.items():
        rows.append({"neck_part": part, "fixed_part": fixed, "min_mm": round(v["m"] * 1000.0, 2),
                     "capped": v["m"] >= DISTMAX - 1e-9, "pan_deg": v["pan_deg"], "tilt_below_level_deg": v["tilt_below_level_deg"],
                     "neck_solid": v["neck_solid"], "fixed_geom": v["fixed_geom"]})
    rows.sort(key=lambda r: r["min_mm"])
    doc = {"grid": {"pan_deg": [float(PAN_DEG[0]), float(PAN_DEG[-1]), 5.0],
                    "tilt_below_level_deg": [0.0, 82.0, 5.0], "poses": int(len(PAN_DEG) * len(TILT_DEG)), "distmax_m": DISTMAX},
           "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, OUT)
    print(f"{'neck part':22s} {'fixed part':22s} {'min mm':>9s} {'pan':>6s} {'tilt':>6s}  solids")
    for r in rows:
        mm = f">={r['min_mm']:.0f}" if r["capped"] else f"{r['min_mm']:.2f}"
        print(f"{r['neck_part']:22s} {r['fixed_part']:22s} {mm:>9s} {r['pan_deg']:6.0f} {r['tilt_below_level_deg']:6.0f}  "
              f"{r['neck_solid']} | {r['fixed_geom']}")
    print(f"poses {doc['grid']['poses']}; wrote {OUT}")


if __name__ == "__main__":
    main()
