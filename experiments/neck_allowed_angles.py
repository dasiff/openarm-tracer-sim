"""Allowed neck angles while the base drives (Dec 14 run, NAV-81 to NAV-83, David 2026-12-14): for each neck tilt, the pan intervals at which
the camera neck keeps at least the safety filter's robot-robot margin (30 mm) from BOTH arms' shoulder and upper-arm shapes, with the arms
at the zombie pose (the driving pose) and the pedestal at TASK_CFG pedestal_q. Geometry only: forward kinematics on the filter's shapes,
no stepping, nothing in the model or the filter is changed.

Same shapes, same distance and same sets as experiments/neck_shoulder_sweep.py (the neck's moving shapes head_pan_part, head_tilt_bracket,
eagle_cam_body_box; the arm shapes shoulder_mount, link1_1..3, link2, link3_1..2 per side; gap_between from src/safety_filter/touch.py).

Two variants, both written:
  "with_pan_part_shoulder": every pair counts (comparison only; the variant in force is the one below, NAV-81).
  "without_pan_part_shoulder": the pairs head_pan_part vs left/right shoulder_mount are left out (the pan body on the plate, about 21 mm from the
  shoulder mounts at every pan and tilt in the sweep). IN FORCE: the pair is on the filter's never-close list (src/safety_filter/config.py,
  M470) and its gap depends on pan only (docs/reports/20261214_2233_neck_geometry_checks.md).

Tilts: every whole degree of HEAD_CFG tilt_below_level_range_deg (0..82 below level). Pans: every whole degree of HEAD_CFG pan_range_deg
(-90..+90). A pose is allowed when its smallest gap over the variant's pairs is at least MARGIN (robot_robot_m). Each tilt gets its list of
allowed pan intervals [lo, hi] in degrees (a split interval is two entries; an empty list means no allowed pan at that tilt).

Writes src/neck_allowed_angles.json (atomic: a temporary file, then rename) with the header that says how it was made.

    MUJOCO_GL=egl python experiments/neck_allowed_angles.py    (through experiments/run_capped.sh, CAP_GB=3.3)
"""
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
from src import head as H                                           # noqa: E402
from src import robot_specs                                         # noqa: E402
from src.safety_filter import config as sf_cfg                      # noqa: E402
from src.safety_filter.shapes import RobotShapes, RobotState        # noqa: E402
from src.safety_filter.touch import gap_between                     # noqa: E402
from src.task_config import TASK_CFG                                # noqa: E402
from neck_shoulder_sweep import NECK, SHAPES, placed_from_arrays  # noqa: E402

OUT = ROOT / "src" / "neck_allowed_angles.json"
MARGIN_M = sf_cfg.MARGINS["robot_robot_m"]
PAN_PAIR_PART = "head_pan_part"
# the arm parts that count as shoulder and upper arm (the same set as neck_shoulder_sweep.SHOULDER_UPPER, by part name, so that
# the split of link 1 and link 2 into more capsules (M800) does not change the set; the old ids were shoulder_mount, link1_1..3, link2, link3_1..2)
UPPER_PARTS = {"shoulder_mount", "link1", "link2", "link3"}


def intervals(allowed_pans):
    """Contiguous runs of allowed whole degrees as [lo, hi] lists (inclusive)."""
    out, start, prev = [], None, None
    for p in allowed_pans:
        if start is None:
            start = prev = p
        elif p == prev + 1:
            prev = p
        else:
            out.append([start, prev])
            start = prev = p
    if start is not None:
        out.append([start, prev])
    return out


def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--shapes", default=str(SHAPES), help="the shapes file (default data/safety_filter/robot_shapes.json)")
    ap.add_argument("--out", default=str(OUT), help="the table file to write (default src/neck_allowed_angles.json)")
    args = ap.parse_args()
    out_path = Path(args.out)
    import src.safety_filter.robot_model as rm
    model = rm.shared_robot_only_model()
    rs = RobotShapes(model, Path(args.shapes), use_never_close=False)
    by_id = {sp["id"]: i for i, sp in enumerate(rs.specs)}
    pan_adr = int(model.joint(H.PAN_JOINT).qposadr[0])
    tilt_adr = int(model.joint(H.TILT_JOINT).qposadr[0])
    state = RobotState(base_xyz=(0.0, 0.0, 0.0), pedestal_m=float(TASK_CFG["pedestal_q"]),
                       q_left=tuple(float(v) for v in TASK_CFG["home_q_left"]), q_right=tuple(float(v) for v in TASK_CFG["home_q_right"]))
    rs.set_state(state)
    hcfg = robot_specs.HEAD_CFG
    pans = np.arange(int(hcfg["pan_range_deg"][0]), int(hcfg["pan_range_deg"][1]) + 1)
    tlo, thi = (int(v) for v in hcfg["tilt_below_level_range_deg"])
    tilts = list(range(tlo, thi + 1))
    # the pairs: (neck id, arm id, side, arm part)
    pairs = []
    for side in ("left", "right"):
        for ni in NECK:
            for sp in rs.specs:
                if sp["arm"] == side and sp["part"] in UPPER_PARTS:
                    pairs.append((ni, sp["id"]))
    result = {"with_pan_part_shoulder": {}, "without_pan_part_shoulder": {}}
    worst_pose2 = None                 # (tilt, pan, neck shape, arm shape) of the smallest gap of the variant in force
    worst_gap2 = None
    min_gap = {}                       # (tilt) -> smallest gap over all poses, variant 1 (for the header)
    for tl in tilts:
        ok1, ok2 = [], []
        worst1 = worst2 = None
        for pn in pans:
            rs.data.qpos[:] = rs._qbuf
            rs.data.qpos[pan_adr] = np.radians(pn)
            rs.data.qpos[tilt_adr] = np.radians(H.tilt_joint_from_below_level(float(tl)))
            mujoco.mj_kinematics(model, rs.data)
            A, B, C, Rw = rs.place_arrays()
            placed = placed_from_arrays(rs, A, B, C, Rw)
            g1 = None
            g2 = None
            pair2 = None
            for ni, ai in pairs:
                g = float(gap_between(placed[by_id[ni]], placed[by_id[ai]])[0])
                g1 = g if g1 is None or g < g1 else g1
                if not (ni == PAN_PAIR_PART and ai.endswith("shoulder_mount")):
                    if g2 is None or g < g2:
                        g2, pair2 = g, (ni, ai)
            if worst_gap2 is None or g2 < worst_gap2:
                worst_gap2, worst_pose2 = g2, (int(tl), int(pn)) + pair2
            if g1 >= MARGIN_M:
                ok1.append(int(pn))
            if g2 >= MARGIN_M:
                ok2.append(int(pn))
            worst1 = g1 if worst1 is None or g1 < worst1 else worst1
            worst2 = g2 if worst2 is None or g2 < worst2 else worst2
        result["with_pan_part_shoulder"][str(tl)] = intervals(ok1)
        result["without_pan_part_shoulder"][str(tl)] = intervals(ok2)
        min_gap[tl] = (round(worst1 * 1000, 2), round(worst2 * 1000, 2))
    n1 = sum(1 for t in tilts if result["with_pan_part_shoulder"][str(t)])
    n2 = sum(1 for t in tilts if result["without_pan_part_shoulder"][str(t)])
    doc = {
        "header": {
            "what": "Allowed neck (pan, tilt) while the base drives: per tilt (deg below level), the pan intervals [lo, hi] (deg, inclusive) at which "
                    "the neck's moving shapes (head_pan_part, head_tilt_bracket, eagle_cam_body_box) keep at least the margin from the left and right "
                    "shoulder and upper-arm shapes, arms at the zombie pose (TASK_CFG home_q_left/right), pedestal at TASK_CFG pedestal_q.",
            "made_by": "experiments/neck_allowed_angles.py (through experiments/run_capped.sh)",
            "date_utc": datetime.now(timezone.utc).strftime("%Y-%m-%d"),
            "margin_m": MARGIN_M, "margin_source": "src/safety_filter/config.py MARGINS robot_robot_m (M288, PROVISIONAL)",
            "pan_step_deg": 1, "tilts_deg": [tlo, thi], "pans_deg": [int(pans[0]), int(pans[-1])],
            "status": "PROVISIONAL (NAV-81 to NAV-83)",
            "variant_in_force": "without_pan_part_shoulder (the pair is on the never-close list, M470; set in robot_specs NECK_DRIVE_SPECS, see the header note of the file)",
            "tilts_with_any_allowed_pan": {"with_pan_part_shoulder": n1, "without_pan_part_shoulder": n2},
            "worst_gap_mm_per_tilt": {str(k): {"with_pan_part_shoulder": v[0], "without_pan_part_shoulder": v[1]} for k, v in min_gap.items()},
            "worst_pose_without": {"tilt_deg": worst_pose2[0], "pan_deg": worst_pose2[1], "neck_shape": worst_pose2[2], "arm_shape": worst_pose2[3],
                                   "gap_mm": round(worst_gap2 * 1000, 2)},
        },
        **result,
    }
    tmp = out_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8")
    json.loads(tmp.read_text(encoding="utf-8"))
    os.replace(tmp, out_path)
    print(f"tilts {tlo}..{thi} deg (1 deg), pans {int(pans[0])}..{int(pans[-1])} (1 deg), margin {MARGIN_M * 1000:.0f} mm")
    print(f"tilts with an allowed pan: with pan part vs shoulder {n1} of {len(tilts)}; without {n2} of {len(tilts)}")
    for tl in tilts:
        if tl % 5 == 0 or tl == thi:
            print(f"  tilt {tl:2d}: with {result['with_pan_part_shoulder'][str(tl)]}  without {result['without_pan_part_shoulder'][str(tl)]}"
                  f"  worst gap mm {min_gap[tl][0]:.1f} / {min_gap[tl][1]:.1f}")
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main()
