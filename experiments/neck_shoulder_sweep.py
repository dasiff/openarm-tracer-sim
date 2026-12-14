"""Neck vs shoulders and upper arms at the driving pose (Dec 14 run, item 3g, NAV-75 step 1). A geometry calculation: forward kinematics
only (no stepping, no episode), read-only.

Shapes and distance: the safety filter's own. The robot shapes are src/safety_filter/shapes.py RobotShapes (the shape list of
data/safety_filter/robot_shapes.json, the same capsules and boxes the filter checks) and the pair distance is
src/safety_filter/touch.py gap_between (the same function the filter's pair rules use). The model is the filter's robot-only model
(src/safety_filter/robot_model.py shared_robot_only_model via RobotShapes).

Driving pose: the arms at the zombie pose, TASK_CFG home_q_left / home_q_right (src/task_config.py; DRIVE runs with the arms at home,
src/staging_source.py:35 and :458, home_targets src/task_beaker_hotplate.py:306, home_variation_rad zero by default). Pedestal at
TASK_CFG pedestal_q.

Neck: the three moving neck shapes of the filter (head_pan_part = the pan body, head_tilt_bracket = the tilt body, eagle_cam_body_box =
the camera head). The pan servo case (head_pan_servo) and the mounting plate (head_bracket_plate) are fixed to the torso top (M464, M467,
M470): reported as information only, not in the verdict. Pan from HEAD_CFG pan_range_deg (-90..+90), 1 deg
steps. Tilt: the verdict tilt is the top of HEAD_CFG tilt_below_level_range_deg (82 deg below level, the camera's optical axis; the
tilt joint reads 82 - 17 = 65 deg, see src/head.py tilt_joint_from_below_level). Level (0) and the working tilt (50) are also reported.

Shoulder and upper-arm shapes, per side: shoulder_mount, link1_1..3, link2, link3_1..2 (the verdict). Forearm, wrist and hand shapes
(link4 and up, palm, fingers) and the pan servo case vs every arm shape are reported as information only, not in the verdict.

Margin: src/safety_filter/config.py MARGINS["robot_robot_m"] = 0.03 m (PROVISIONAL, M288): the filter checks a robot-robot pair as
closing when its gap is below this. "Clear" here = the closest gap at or above it, at every pan, on each side. None of the verdict pairs is on
the filter's never-close list (src/safety_filter/config.py lines 174-190 list only plate, pan servo, pan part, tilt bracket and camera pairs,
and the pan servo case vs the shoulder mounts).

    MUJOCO_GL=egl python experiments/neck_shoulder_sweep.py    (through experiments/run_capped.sh)

Writes data/camera_head/neck_shoulder_sweep.json (atomic) and prints the summary and a table every 10 deg.
"""
import json
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from src import head as H                                          # noqa: E402
from src import robot_specs                                        # noqa: E402
from src.safety_filter import config as sf_cfg                     # noqa: E402
from src.safety_filter.shapes import ARM_JOINTS, PlacedShape, RobotShapes, RobotState  # noqa: E402
from src.safety_filter.touch import gap_between                    # noqa: E402
from src.task_config import TASK_CFG                               # noqa: E402

SHAPES = ROOT / "data" / "safety_filter" / "robot_shapes.json"
OUT = ROOT / "data" / "camera_head" / "neck_shoulder_sweep.json"
NECK = ["head_pan_part", "head_tilt_bracket", "eagle_cam_body_box"]          # the moving neck (pan part, tilt bracket, camera box)
NECK_FIXED = "head_pan_servo"   # the pan servo CASE: fixed to the plate (M467), reported as information only
SHOULDER_UPPER = {"shoulder_mount", "link1_1", "link1_2", "link1_3", "link2", "link3_1", "link3_2"}
MARGIN_M = sf_cfg.MARGINS["robot_robot_m"]
PAN_STEP_DEG = 1.0


def arm_part(shape_id, side):
    """The part name after the side prefix, e.g. link1_2 or shoulder_mount, for an arm shape of this side (else None)."""
    pre = f"{side}_"
    return shape_id[len(pre):] if shape_id.startswith(pre) else None


def placed_from_arrays(rs, A, B, C, Rw):
    """The PlacedShape list from the arrays of RobotShapes.place_arrays (the same fields place() fills)."""
    out = [None] * len(rs.specs)
    if len(rs._cap_idx):
        for n, k in enumerate(rs._cap_idx):
            sp = rs.specs[k]
            out[k] = PlacedShape(id=sp["id"], arm=sp["arm"], part=sp["part"], kind="capsule", body=sp["frame"], a=A[n], b=B[n],
                                 r=float(rs._cap_r[n]), geoms=tuple(sp["geoms"]), segment=sp.get("segment", ""))
    if len(rs._box_idx):
        for n, k in enumerate(rs._box_idx):
            sp = rs.specs[k]
            out[k] = PlacedShape(id=sp["id"], arm=sp["arm"], part=sp["part"], kind="box", body=sp["frame"], centre=C[n], rot=Rw[n],
                                 half=rs._box_h[n], geoms=tuple(sp["geoms"]), segment=sp.get("segment", ""))
    return out


def main():
    import src.safety_filter.robot_model as rm
    model = rm.shared_robot_only_model()
    rs = RobotShapes(model, SHAPES, use_never_close=False)
    doc = json.loads(SHAPES.read_text(encoding="utf-8"))
    by_id = {sp["id"]: i for i, sp in enumerate(rs.specs)}
    for name in NECK + [NECK_FIXED]:
        if name not in by_id:
            raise SystemExit(f"neck shape not in the filter's shapes: {name}")
    pan_adr = int(model.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(model.joint(H.TILT_JOINT).qposadr[0])
    state = RobotState(base_xyz=(0.0, 0.0, 0.0), pedestal_m=float(TASK_CFG["pedestal_q"]),
                       q_left=tuple(float(v) for v in TASK_CFG["home_q_left"]), q_right=tuple(float(v) for v in TASK_CFG["home_q_right"]))
    rs.set_state(state)                                             # arms at the zombie pose, neck at its qpos0
    hcfg = robot_specs.HEAD_CFG
    pans = np.arange(hcfg["pan_range_deg"][0], hcfg["pan_range_deg"][1] + 1e-9, PAN_STEP_DEG)
    tlo, thi = hcfg["tilt_below_level_range_deg"]
    tilts = [("top (verdict)", float(thi)), ("working", float(hcfg["home_tilt_below_level_deg"])), ("level", float(tlo))]

    def shapes_at(pan_deg, tilt_below_deg):
        """The filter's shapes with the neck at this pan and tilt (the arms and pedestal as in the state)."""
        rs.data.qpos[:] = rs._qbuf
        rs.data.qpos[pan_adr] = np.radians(pan_deg)
        rs.data.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(tilt_below_deg))
        mujoco.mj_kinematics(model, rs.data)
        A, B, C, Rw = rs.place_arrays()
        return placed_from_arrays(rs, A, B, C, Rw)

    # every pair: per tilt, per side, per pan: (gap, neck id, arm id) for the verdict set and the information set
    result = {}
    for label, tl in tilts:
        per_side = {s: {"verdict": [], "info": []} for s in ("left", "right")}
        for pn in pans:
            placed = shapes_at(pn, tl)
            for side in ("left", "right"):
                for ni in NECK + [NECK_FIXED]:
                    a = placed[by_id[ni]]
                    for sp in rs.specs:
                        part = arm_part(sp["id"], side)
                        if part is None:
                            continue
                        b = placed[by_id[sp["id"]]]
                        gap = float(gap_between(a, b)[0])
                        key = "verdict" if (part in SHOULDER_UPPER and ni in NECK) else "info"
                        per_side[side][key].append((gap, float(pn), ni, sp["id"], False))
        result[label] = {"tilt_below_level_deg": tl, **{s: {k: min(v, key=lambda x: x[0]) for k, v in per_side[s].items() if v}
                                                       for s in per_side}, "_raw": per_side}

    # tables, summary
    top = result["top (verdict)"]["_raw"]
    summary = {}
    for label, tl in tilts:
        summary[label] = {"tilt_below_level_deg": tl}
        for side in ("left", "right"):
            rows = result[label]["_raw"][side]["verdict"]
            g, pn, ni, ai, _ = min(rows, key=lambda x: x[0])
            clear_pans = sorted({r[1] for r in rows if r[0] < MARGIN_M})
            summary[label][side] = {"min_mm": round(g * 1000, 2), "pan_deg": pn, "closest_pair": [ni, ai],
                                    "under_30mm": g < MARGIN_M, "pans_under_margin": len(clear_pans),
                                    "pan_range_under_margin": [clear_pans[0], clear_pans[-1]] if clear_pans else None}
            ex = [r for r in rows if not (r[2] == "head_pan_part" and r[3].endswith("shoulder_mount"))]
            ge, pe, ne, ae, _ = min(ex, key=lambda x: x[0])
            summary[label][side]["min_mm_excl_pan_part_vs_shoulder_mount"] = round(ge * 1000, 2)
            summary[label][side]["excl_pair"] = [ne, ae, pe]
            info = result[label]["_raw"][side]["info"]
            gi, pni, nii, aii, _ = min(info, key=lambda x: x[0])
            summary[label][side]["info_min_mm_other"] = round(gi * 1000, 2)
            summary[label][side]["info_pair"] = [nii, aii, pni]
    verdict_clear = all(summary["top (verdict)"][s]["under_30mm"] is False for s in ("left", "right"))
    doc_out = {
        "grid": {"pan_deg": [float(pans[0]), float(pans[-1]), PAN_STEP_DEG], "tilts": summary and {k: v["tilt_below_level_deg"] for k, v in summary.items()}},
        "arms": "zombie pose (TASK_CFG home_q_left/right)", "pedestal_q_m": float(TASK_CFG["pedestal_q"]),
        "margin_mm": round(MARGIN_M * 1000, 1), "margin_source": "src/safety_filter/config.py MARGINS robot_robot_m (M288, PROVISIONAL)",
        "neck_shapes": NECK, "neck_info_only": NECK_FIXED, "shoulder_upper_parts": sorted(SHOULDER_UPPER), "verdict_clear_both_sides_at_top_tilt": verdict_clear,
        "summary": summary,
        "top_tilt_table": {f"{s}": [{"pan_deg": float(pn), "min_mm": round(min((r for r in top[s]["verdict"] if r[1] == pn), key=lambda x: x[0])[0] * 1000, 2),
                                     "pair": [min((r for r in top[s]["verdict"] if r[1] == pn), key=lambda x: x[0])[2],
                                              min((r for r in top[s]["verdict"] if r[1] == pn), key=lambda x: x[0])[3]]}
                                    for pn in pans] for s in ("left", "right")},
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    tmp = OUT.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc_out, indent=1) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, OUT)

    print(f"margin {MARGIN_M * 1000:.0f} mm; pans {pans[0]:+.0f}..{pans[-1]:+.0f} step {PAN_STEP_DEG:g}; arms at zombie pose; pedestal {TASK_CFG['pedestal_q']} m")
    for label, tl in tilts:
        for side in ("left", "right"):
            s = summary[label][side]
            print(f"[{label:13s} tilt {tl:4.0f}] {side:5s}: min {s['min_mm']:8.2f} mm at pan {s['pan_deg']:+5.0f}; pair {s['closest_pair'][0]} | {s['closest_pair'][1]}"
                  f"; under 30 mm: {s['under_30mm']}; pans under margin {s['pans_under_margin']}"
                  f"; other pairs (pan servo case, forearm and up) min {s['info_min_mm_other']:.1f} mm")
    print("top tilt, table every 10 deg (min mm over the verdict pairs):")
    print("  pan   " + "  ".join(f"{p:>6d}" for p in range(-90, 91, 10)))
    for s in ("left", "right"):
        vals = [x["min_mm"] for x in doc_out["top_tilt_table"][s] if int(x["pan_deg"]) % 10 == 0]
        print(f"  {s:5s} " + "  ".join(f"{v:6.1f}" for v in vals))
    for label, tl in tilts:
        for side in ("left", "right"):
            s_ = summary[label][side]
            print(f"  {label:13s} {side:5s} excluding head_pan_part vs shoulder_mount: min {s_['min_mm_excl_pan_part_vs_shoulder_mount']:.2f} mm "
                  f"{s_['excl_pair'][0]} | {s_['excl_pair'][1]} at pan {s_['excl_pair'][2]:+.0f}")
    print(f"verdict (top tilt, both sides, every pan at or above margin): {'CLEAR' if verdict_clear else 'NOT CLEAR'}")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
