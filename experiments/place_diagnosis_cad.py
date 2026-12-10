"""Place diagnosis (read-only, 2026-12-09): the hand pose at the place targets of the successful default-layout episode with the CAD neck
(data/camera_head/episode_cad_20261208_2110). For each place target (above = PLACE: OVER, set_down = PLACE: DOWN, release_retreat = PLACE: BACK):
the logged left arm joints -> forward kinematics (the pad centre, the reach maps' point) -> the left shoulder frame (torso axes, origin at the
shoulder mount, the reach maps' frame); the planned target from the stance geometry (move_targets) in the same frame; the hand's approach
direction (azimuth, level or not); the approach bin of that azimuth; and whether the reach map of that bin (and of each of the 12 bins) holds the
voxel of the pad point as reached.

Writes data/camera_head/place_diagnosis_cad.json and prints a table. Changes nothing.

    bash experiments/run_capped.sh <log> python experiments/place_diagnosis_cad.py
"""

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments"))
import stance_score_study as ST  # noqa: E402
from src import stance_score as S  # noqa: E402
from src.arm_kinematics import arm_chain, batch_fk, shoulder_origin  # noqa: E402
from src.gripper_geometry import grasp_cfg  # noqa: E402
from src.grasp_rules import _axes, classify  # noqa: E402
from src.reach_map import load_map  # noqa: E402
from src.task_beaker_hotplate import load_task  # noqa: E402
from src.task_config import GRASP_MAP_CFG  # noqa: E402

EP = ROOT / "data" / "camera_head" / "episode_cad_20261208_2110" / "episode"
MAPS = ROOT / "data" / "reach_map_ext"
OUT = ROOT / "data" / "camera_head" / "place_diagnosis_cad.json"
PLACE_PHASE = {"above": "3/3 PLACE: OVER", "set_down": "3/3 PLACE: DOWN", "release_retreat": "3/3 PLACE: BACK"}


def main():
    sim = load_task(cameras=False)
    m = sim.model
    cfg = grasp_cfg(m, "left")
    chain = arm_chain(m, "left")
    sh = shoulder_origin(chain)
    pad = np.array(cfg["pad_center_in_tcp"])
    arm = ST.load_arm()
    maps = {}
    for k in range(12):
        _r, reached, grid, _i = load_map(MAPS / f"left_bin{k}.npz", voxels=True)
        maps[k] = (reached, np.asarray(grid["origin"], float), float(grid["voxel"]))

    rows = list(csv.DictReader(open(EP / "episode_log.csv")))
    head = json.loads((ROOT / "data" / "camera_head" / "episode_cad_20261208_2110" / "result.json").read_text())
    beaker_xy = tuple(head["beaker_hotplate_xy"]["beaker"])
    hot_xy = tuple(head["beaker_hotplate_xy"]["hotplate"])
    scene = ST.scene_for(list(beaker_xy), list(hot_xy))
    out = {"episode": str(EP.parent.name), "shoulder_torso_frame_m": [round(float(v), 4) for v in sh], "pad_in_tcp_m": [round(float(v), 5) for v in pad],
           "targets": {}}
    base_rows = rows
    for name, phase in PLACE_PHASE.items():
        cand = [r for r in base_rows if r["phase"].startswith(phase)]
        if not cand:
            out["targets"][name] = {"error": f"no rows in phase {phase}"}
            continue
        Q = np.array([[float(r[f"left_joint{j}"]) for j in range(1, 8)] for r in cand])
        base_x, base_y = float(cand[0]["base_x"]), float(cand[0]["base_y"])
        yaw = math.radians(float(cand[0]["base_yaw_deg"]))
        ped = float(cand[0]["pedestal_m"])
        st = S.Stance(base_x, base_y, yaw, ped)
        d = S._horizontal_dir((base_x, base_y), scene.beaker.centre[:2])
        planned_w = dict(S.move_targets(scene, d)["place"])[name]
        sh_w = S.shoulder_world(st, arm)
        planned_sf = S.shoulder_frame(np.asarray(planned_w, float), st, sh_w)
        p_t, R = batch_fk(chain, Q, pad)                      # torso frame, pad centre and tool rotations
        pts_sf = p_t - sh                                      # the reach maps' frame
        err = np.linalg.norm(pts_sf - planned_sf, axis=1)
        i = int(np.argmin(err))
        a, _y = _axes(R[i:i + 1], cfg)
        a = a[0]
        level, kk = classify(R[i:i + 1], cfg)
        azim = math.degrees(math.atan2(a[1], a[0]))
        p = pts_sf[i]
        per_bin = {}
        for k in range(12):
            reached, origin, v = maps[k]
            idx = np.floor((p - origin) / v).astype(int)
            inside = bool(np.all(idx >= 0) and np.all(idx < reached.shape))
            per_bin[k] = bool(inside and reached[tuple(idx)])
        out["targets"][name] = {
            "phase": phase, "row_index_in_phase": i, "sim_time_s": float(cand[i]["sim_time"]),
            "planned_world_m": [round(float(v), 4) for v in planned_w],
            "planned_shoulder_frame_m": [round(float(v), 4) for v in planned_sf],
            "actual_pad_shoulder_frame_m": [round(float(v), 4) for v in p],
            "tracking_error_mm": round(1000 * float(err[i]), 1),
            "approach_axis_torso": [round(float(v), 3) for v in a],
            "approach_azimuth_deg": round(azim, 1),
            "approach_elevation_deg": round(math.degrees(math.asin(max(-1.0, min(1.0, a[2])))), 1),
            "level_grasp": bool(level[0]),
            "bin_of_azimuth": int(kk[0]),
            "bin_robot_side_d": int(S.approach_bin(d, yaw)),
            "reached_in_bin": {str(k): v for k, v in per_bin.items()},
            "reached_in_any_bin": bool(any(per_bin.values())),
            "reached_in_robot_side_bin": per_bin[int(S.approach_bin(d, yaw))],
        }
        print(name, json.dumps(out["targets"][name], default=str)[:600], flush=True)
    tmp = Path(str(OUT) + ".tmp")
    tmp.write_text(json.dumps(out, indent=1))
    tmp.replace(OUT)
    print("wrote", OUT, flush=True)


if __name__ == "__main__":
    main()
